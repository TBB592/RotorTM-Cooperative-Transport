"""Offline tests for a fixed reserve, causality and per-cycle limit handling."""
from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from plan_grade import ratios,GRADES
from plan_grade_report import paired_prefix,check_actuator
from plan_lag import useful_shift
from plan_direction import DirectionWarning
from plan_progress_audit import replay
from actuator_dynamics import AggregateActuators

def test_single_and_fleet():
    assert len(set(tuple(ratios(*k)) for k in GRADES))==12
    for g,i in GRADES:
        assert ratios(g,i).count(g/100)==(1 if i else 3)
    with pytest.raises(ValueError):ratios(95,4)

def test_prefix_stops_at_first_saturation():
    a=np.zeros((10,37))
    a[5:,2]=9.
    b=a.copy()
    b[5,5]=8.
    b[6:,1:4]=7.
    assert paired_prefix(b,a,[10.,8.,10.])==5
    b[4,7]=.01
    with pytest.raises(AssertionError):paired_prefix(b,a,[10.,8.,10.])

def test_reject_modified_applied_torque():
    cfg={'研究实验配置':{'执行器':{'可用推力比例':[1.]*3,'假设角加速度预算_弧度每二次方秒':3.,
         '时间常数_秒':.05,'推力变化率_牛每秒':3000.,'力矩变化率_牛米每秒':1000.}},
         '执行器模型':{'逐机可用推力上限_牛':[931.95]*3},'统一基准':{'机体惯量':[np.eye(3)]*3}}
    dyn=AggregateActuators([931.95]*3,3*np.ones((3,3)))
    for i in range(5):
        dyn.step([100. if i==0 else 950.]*3,np.full((3,3),5.),.01,i*.01)
    a=np.array(dyn.rows)
    check_actuator(a,cfg)
    a[2,36]+=.01
    with pytest.raises(AssertionError):check_actuator(a,cfg)

def test_projection_removes_already_compensated_and_orthogonal_part():
    lag=np.array([4.,0.,20.])
    for gap,expected in (([-2.,0.,0.],0.),([0.,4.,0.],0.),([3.,0.,-90.],2.),([9.,0.,1.],4.)):
        np.testing.assert_allclose(useful_shift(lag,np.asarray(gap),1.),[expected,0.,0.])

def test_time_window_and_delay():
    d=DirectionWarning()
    target=np.eye(3)*150.
    for i in range(21):
        q=np.eye(3)
        a=np.deg2rad(i*.25)
        q[0]=[np.cos(a),np.sin(a),0.]
        y=d.step(.04+i*.01,i*.01,q,target,True)
        if i<20:assert y is None
    np.testing.assert_allclose([y[0][0],y[1][0]],[5.,12.25],atol=1.e-7)
    assert d.step(.25,.27,q,target,True) is None
    assert d.step(.26,.22,q,target,True) is None
    assert d.step(.27,.23,q,target,False) is None
    assert not d.past

def test_progress_no_future_data():
    t=np.arange(501)*.01-2.
    goal=np.ones_like(t)
    a=replay(t,goal,201.)
    goal[250:]=.2
    b=replay(t,goal,201.)
    np.testing.assert_array_equal(a[:251],b[:251])
    assert b[251,1]<1 and b[-1,1]<1
    assert (np.diff(b[:,0])>=0.).all()
    assert abs(b[:,3]).max()<=.1+1.e-9
    assert abs(b[:,2]).max()<=.14+1.e-9
    with pytest.raises(ValueError):replay(t[1:],goal[1:],201.)
