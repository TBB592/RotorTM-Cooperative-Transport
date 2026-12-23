from pathlib import Path
from types import SimpleNamespace
import sys
import numpy as np
import pytest
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
import project_paths
import joint_guard as g
import joint_flight as f
from accept_trial import trial
from mountain_profile import independent_parameters
from blind_transport import Route

def build(module,name):
    cfg=trial(7248,'原预留',100,0)[0].case_config
    p,u=independent_parameters(root/'参数设置'/cfg['重载基准'])
    path=SimpleNamespace(duration=1.,motion_duration=1.,sample=lambda t:(np.zeros(3),))
    return module.choose(name)(Route(path,1.),p,u,cfg['未知扰动控制'])

def test_vertical_minimum_norm():
    rng=np.random.default_rng(511)
    for _ in range(300):
        z=rng.uniform(.87,1.,3)
        b=rng.uniform(700.,880.,3)
        dz=rng.uniform(-150.,210.)
        alpha=rng.uniform()
        f0=g.support(b,z,dz,alpha)
        np.testing.assert_allclose(z@(f0-b),alpha*dz,atol=1.e-10)
        np.testing.assert_allclose(np.cross(f0-b,z),0.,atol=1.e-10)
        np.testing.assert_array_equal(g.support(b,z,dz,0.),b)

def test_measured_geometry():
    q=np.array([[0.,0.,1.]]*3)
    r=np.array([[0.,0.,0.],[6.,0.,0.],[0.,6.,0.]])
    a=(q,0.*q,q,r,np.eye(3),5.)
    assert g.shape_risk(*a)==(0.,6.)
    dq=np.zeros_like(q);dq[1,0]=-2.
    risk,d=g.shape_risk(q,dq,*a[2:])
    assert risk==1. and d<4.5
    i=[1,2,0]
    np.testing.assert_allclose((risk,d),g.shape_risk(q[i],dq[i],q[i],r[i],np.eye(3),5.))

@pytest.mark.parametrize('name',list(g.OPTIONS))
def test_fused_equivalence(name):
    t1,t2=[build(mod,name) for mod in [g,f]]
    rng=np.random.default_rng(145)
    for k in range(35):
        qd={}
        pl=dict(pos=rng.normal(0.,.05,(3,1)),vel=rng.normal(0.,.1,(3,1)),omega=rng.normal(0.,.05,(3,1)),rot=np.eye(3),pos_des=np.zeros((3,1)),vel_des=np.zeros((3,1)),acc_des=np.zeros((3,1)))
        q=t1.static/np.linalg.norm(t1.static,axis=1,keepdims=True)
        for i in range(3):
            qd[i]=dict(xi=-q[i,:,None],xidot=rng.normal(0.,.02,(3,1)),omega=rng.normal(0.,.1,(3,1)),rot=np.eye(3))
        orig=t1.static+np.array([0.,0.,635.])
        extra=rng.normal(0.,12.,3)
        outputs=[]
        for team in (t1,t2):
            team.obs.status='有效' if k%5 else '失效'
            team.obs.extra=extra.copy()
            team.obs.direction=q
            team.base=team.static
            team.tracker.cfg['混合']=.2
            u=team.recover(team,pl,qd,orig.copy())
            team.last_request=u
            outputs.append((u,team.tracker.axial.copy()))
        for a,b in zip(*outputs):np.testing.assert_allclose(a,b,atol=1.e-10,rtol=0.)
