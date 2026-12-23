"""Week 5/6: same information under hidden caps and geometry-constrained preload."""
from pathlib import Path
from types import SimpleNamespace
import sys
import numpy as np
import pytest
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
import project_paths
from accept_trial import trial,MARGINS,ROOT
from accept_climb import necessary
from accept_control import choose
from mountain_profile import independent_parameters
from blind_transport import Route

def make(budget='原预留',grade=100,index=0):
    job,_=trial(7241,budget,grade,index,'前导')
    cfg=job.case_config
    p,u=independent_parameters(ROOT/'参数设置'/cfg['重载基准'])
    mission=SimpleNamespace(duration=1.,motion_duration=1.,sample=lambda t:(np.zeros(3),))
    team=choose('前导')(Route(mission,1.),p,u,cfg['未知扰动控制'])
    team.obs.observe(0.,0.,np.zeros(52),None)
    return team

def test_same_information_without_vehicle_identity():
    nominal=trial(7241,'保守八五',100,0)[0].case_config
    a=make('保守八五')
    for level in [95,90,85]:
        for index in range(4):
            job,_=trial(7241,'保守八五',level,index)
            cfg=job.case_config
            cfg['执行器']['可用推力比例']=[1.]*3
            assert cfg==nominal
            assert not {'协同调速','爬升参考限速'}&cfg['未知扰动控制'].keys()
    b=make('保守八五',85,2)
    for k in range(50):
        np.testing.assert_array_equal(a.mu(.01*k),b.mu(.01*k))
    assert a.goal==b.goal==1.
    np.testing.assert_allclose(a.cap,[792.064305]*3)

@pytest.mark.parametrize('budget',list(MARGINS))
def test_preserves_wrench_and_preload_budget(budget):
    a=make(budget)
    original=a.static.copy()
    for k in range(720):
        a.mu(.01*k)
        row=a.internal_rows[-1]
        assert row[19]<=row[18]+1.e-8
        assert row[19]<=.95+1.e-8
        np.testing.assert_allclose(row[10:16],0.,atol=1.e-9)
        # Simulate the no-trim, no-axial-correction branch.
        assert np.linalg.norm(a.base-a.last,axis=1).max()<=.21500001
        a.last=a.base.copy()
    np.testing.assert_array_equal(a.static,original)
    assert 0<a.inner_level<=.95
    assert a.tracker.gain.shape==(9,36) and a.rateK.shape==(9,45)

def test_differential_stabilizer_releases_on_invalid_samples():
    a=make()
    a.mu(0.)
    tr=a.tracker
    tr.cfg['混合']=0.
    a.obs.status='有效'
    a.obs.direction=a.base/np.linalg.norm(a.base,axis=1,keepdims=True)
    a.obs.direction[0]=[0.,1.,0.]
    tr.axial=np.zeros(3)
    gains=[]
    def helper(*args):
        gains.append(tr.gain.shape)
        return np.zeros((3,3))
    a.track=helper
    a.recover(a,None,None,None)
    assert a.activity==1. and gains==[(9,36),(9,45)]
    a.obs.status='测力无效'
    a.recover(a,None,None,None)
    assert a.activity==tr.cfg['混合']==0.

def test_climb_constant_and_quadratic():
    # When drag and offset variation vanish, the 3-point inequality is exact.
    z=np.arange(21,dtype=float)**2*.5
    e,g,d=necessary(z,1.,240*9.81,0.,0.)
    np.testing.assert_allclose([e,g,d],[25.,100.,0.],atol=1.e-9)
    assert necessary(z,1.,240*10.81,0.,0.)[0]<1.e-8
    assert necessary(z,1.,240*9.81,1.,0.)[0]<e
    with pytest.raises(ValueError):necessary(-z,1.,240*9.81,0.)
    with pytest.raises(ValueError):necessary(z[:-1],1.,240*9.81,0.)

def test_changing_design_floor_changes_budget_only():
    a=trial(7246,'原预留',90,1)[0].case_config
    b=trial(7246,'保守九成',90,1)[0].case_config
    a['未知扰动控制']['余量控制']['预留比例']=.101
    assert a==b
    with pytest.raises(ValueError):trial(7301,'保守九成',90,1)
    with pytest.raises(ValueError):trial(7241,'保守九成',100,2)

def test_climb_bound_under_nonuniform_vertical_speed():
    # Integrate a smooth monotone trajectory and bound the available force
    # using the largest exact instantaneous demand. The test must not reject it.
    t=np.linspace(0.,8.,4001)
    z=.4*t-.15*np.sin(1.5*t)
    v=.4-.225*np.cos(1.5*t)
    a=.3375*np.sin(1.5*t)
    thrust=(240*(9.81+a)+7.7175*v**2).max()+.01
    for stride in (4,20,50):
        assert necessary(z[::stride],.002*stride,thrust,0.)[0]<=1.e-7
    with pytest.raises(ValueError):necessary(z,.002,np.nan,0.)
