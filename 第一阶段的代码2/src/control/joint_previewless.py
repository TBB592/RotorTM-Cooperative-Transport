"""Measured impulse + shape consensus + common vertical authority. D only."""
from pathlib import Path
import joint_coupled
from blind_transport import Observer
FILES=[Path(joint_coupled.__file__)]
MODES={'回归':(.2,True,True,'空间'),'短窗':(.1,False,False,'空间'),'短推':(.1,True,True,'空间'),'短均':(.1,False,False,'竖补'),'短归':(.1,True,False,'竖补')}
class Measured(joint_coupled.Coupled):
    def __init__(self,route,p,u,settings):
        window,regression,predict,self.version=MODES[self.design]
        super().__init__(route,p,u,settings)
        self.obs=Observer(p,window)
        self.obs.regression=regression
        self.obs.predict=predict

def choose(name):
    class Candidate(Measured):design=name
    return Candidate
