"""Tests for the opt-in progress governor and independent audit."""
from pathlib import Path
from types import SimpleNamespace
import sys
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from blind_transport import Route
from week7_progress import DEFAULT,Governor
from week7_check import verify_clock,verify_risk
from week7_trial import trial,base_trial

@pytest.mark.parametrize('channel,value',[(0,.945),(1,[120.,240.,180.]),(3,.45),(4,.28),(5,89.)])
def test_independent_inputs(channel,value):
    g=Governor(DEFAULT)
    args=[.85,[180.]*3,True,0.,0.,0.]
    assert g.step(*args)[0]==1.
    trigger=args.copy()
    trigger[channel]=value
    assert g.step(*trigger)[0]==pytest.approx(.76)
    restored=[g.step(*args)[0] for _ in range(2000)]
    assert .76<restored[0]<.77 and restored[-1]>.9999

def test_loss_clears_history():
    g=Governor(DEFAULT)
    for _ in range(20):g.step(.83,[170.,190.,180.],True,0.,0.,0.)
    assert g.step(.83,[np.nan]*3,False,0.,0.,0.)[0]==.76
    assert not g.history
    assert g.step(.83,[190.,170.,180.],True,0.,0.,0.)[1][0]==20.

def test_causal_clock_and_tampering():
    route=Route(SimpleNamespace(duration=4.,motion_duration=4.,
             sample=lambda t:(np.array([.01*np.sin(t*np.pi/4.)**4,0.,0.]),)),4.)
    g=Governor(DEFAULT)
    goal=1.
    logs=[]
    T=[]
    for k in range(-200,500):
        t=k*.01
        route.advance(t,goal)
        reading=np.array([180.,180.+.1*k,180.])
        u=.945 if 10<=k<80 else .84
        if k<0:info=(0.,)*7
        else:
            goal,info=g.step(u,reading,True,0.,0.,0.)
            T.append(reading)
        logs.append([t,route.progress,route.rate,route.accel,route.jerk,goal,
                     u,0.,0.,0.,1.,*info,*route.ref[2],*route.ref[3]])
    a=np.asarray(logs)
    assert a[210,2]==1. and a[211,2]<1.
    verify_clock(route,a)
    verify_risk(a[200:],np.asarray(T),DEFAULT)
    a[210,5]=1.
    with pytest.raises(AssertionError):verify_clock(route,a)
    with pytest.raises(AssertionError):verify_risk(a[200:],np.asarray(T),DEFAULT)

def test_only_governor_settings_differ():
    for seed in range(7241,7251):
        current=trial(seed)[0].case_config
        old=base_trial(seed,'原预留',100,0,'裕度')[0].case_config
        assert current['未知扰动控制'].pop('在线进度')==DEFAULT
        assert current==old
