from pathlib import Path
import sys
import numpy as np
import pytest
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
import project_paths
from command_deadline import Deadline
from blind_reserve import project
from blind_fast import Together
from control_candidates import DelayedStateFilter
from blind_lift_bound import evaluate
from accept_trial import trial

def test_deadline_rejects_first_miss_and_bad_data():
    q=Deadline()
    with pytest.raises(RuntimeError):q.dispatch(np.ones(3),np.zeros((3,3)),.011)
    for dt in (-.01,np.nan,np.inf):
        with pytest.raises(ValueError):q.dispatch(np.ones(3),np.zeros((3,3)),dt)

def test_no_stale_command_after_recovery():
    q=Deadline()
    for j,(dt,k) in enumerate(zip([10,24,3,2,11,10,8],[0,0,0,3,3,3,6])):
        a,b=q.dispatch(np.full(3,j),np.full((3,3),-j),dt/1000)
        assert (a==k).all() and (b==-k).all()
        a.fill(-55)
        b.fill(25)
        assert q.log[-1][-1]==k

@pytest.mark.parametrize('method',['constant_rate','constant_acceleration'])
def test_kalman(method):
    a,b=(c(local_imu=True,attitude_prediction=method) for c in (Together,DelayedStateFilter))
    rng=np.random.default_rng(72)
    for i in range(500):
        z=rng.normal(size=52)
        a.delay=b.delay=rng.uniform(0.,.12)
        np.testing.assert_allclose(a.update(z),b.update(z),rtol=0,atol=1e-12)

def test_angle_cost_minimizer():
    rng=np.random.default_rng(85)
    for _ in range(200):
        request=rng.uniform(610.,940.,3)
        cap=rng.uniform(775.,850.,3)
        z=rng.uniform(.87,1.,3)
        G=rng.normal(size=(3,3))*.01
        f=project(request,cap,z,G,336.,20.)
        A=np.vstack([np.eye(3),np.sqrt(20.)*z,336*G[:2]])
        grad=A.T@(A@(f-request))
        assert np.min(f)>=0 and np.max(f-cap)<=1.e-10
        assert (grad[f>1.e-8]<=1.e-6).all() and (grad[f<cap-1.e-8]>=-1.e-6).all()

def test_weight_bound():
    t=np.arange(41)*.1
    w=np.minimum(t,4.-t)
    z=.5*t**2
    for acceleration in (1.,0.):
        r=evaluate(z,.1,w,0.,240*(9.81+acceleration),0.)
        assert r['高度误差下界米']==pytest.approx(1.-acceleration)
    with pytest.raises(ValueError):evaluate(z,.1,w-1,0.,2000.)
    with pytest.raises(ValueError):evaluate(-z,.1,w,0.,2000.)

def test_id_is_plant_only():
    for budget in ('保守九成','保守八五'):
        configs=[]
        for level in (85,90):
            for i in (1,2,3):
                c=trial(7241,budget,level,i,'裕度')[0].case_config
                assert c['未知扰动控制']['组']=='D'
                assert c['未知扰动控制']['参考秒']==251.
                r=c['执行器'].pop('可用推力比例')
                assert r[i-1]==level/100 and sum(x==1 for x in r)==2
                configs.append(c)
        assert all(c==configs[0] for c in configs)

def test_compiled_geometry_and_force():
    from blind_kernels import geometry,Model
    from native_inner_force import NativeInnerForceModel
    from scipy.spatial.transform import Rotation
    from types import SimpleNamespace
    rng=np.random.default_rng(97)
    u=[SimpleNamespace(mass=65.,l=5.,Kxi=np.diag([1.,2.,3.]),Kw=np.diag([2.,1.,.5])) for _ in range(3)]
    for _ in range(30):
        x=rng.normal(size=(4,13))
        arm=rng.normal(size=(3,3))
        R,q,dq,P=geometry(x,arm,np.full(3,5.))
        expected=Rotation.from_quat(x[:,[7,8,9,6]]).as_matrix()
        np.testing.assert_allclose(R,expected,atol=1.e-13,rtol=0.)
        delta=x[0,:3]+arm@expected[0].T-x[1:,:3]
        np.testing.assert_allclose(q,delta/np.linalg.norm(delta,axis=1)[:,None],atol=1.e-13,rtol=0.)
        np.testing.assert_allclose(dq,(x[0,3:6]+np.cross(x[0,10:],arm)@expected[0].T-x[1:,3:6])/5.,atol=1.e-13,rtol=0.)
        qd={i:dict(xi=q[i],xidot=dq[i],xixiT=P[i],rot=R[i+1]) for i in range(3)}
        attach=rng.normal(size=(3,3))
        mu=rng.normal(size=(3,3))*160.
        a,b=(c.from_feedback(qd,attach,u).vectors(mu) for c in (NativeInnerForceModel,Model))
        np.testing.assert_allclose(a,b,atol=1.e-9,rtol=0.)


def test_collective_impulse_constant_force():
    from blind_collective import correction
    for load in (np.array([10.,-35.,-20.]),np.zeros(3)):
        times=np.arange(21)*.01
        body=np.c_[120.*times,70.*times,2354.4+30.*times]
        rate=body+load-[0.,0.,2354.4]
        momentum=np.cumsum(np.vstack((np.zeros(3),.005*(rate[1:]+rate[:-1]))),axis=0)
        np.testing.assert_allclose(correction(list(zip(momentum,body)),240.,9.81),load,atol=1.e-10)
