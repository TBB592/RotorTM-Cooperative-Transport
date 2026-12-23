"""Distribute a common fraction of the correction within each original force envelope."""
import sys
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from pathlib import Path
from unittest.mock import patch
import numpy as np
import accept_damping as alg

def project(request,increment,limits):
    z=request[:,2]
    bound=np.minimum(z*np.tan(np.deg2rad(28.)),np.sqrt(np.maximum(0.,(.994*limits)**2-z*z)))
    xy=request[:,:2]
    a=(increment**2).sum(axis=1)
    b=(increment*xy).sum(axis=1)
    c=np.minimum(0.,(xy**2).sum(axis=1)-bound**2)
    lam=np.divide(np.sqrt(np.maximum(0.,b*b-a*c))-b,a,out=np.ones(3),where=a>1.e-14)
    return increment*np.clip(lam.min(),0.,1.)

def recover(self,team,pl,qd,original):
    f=alg.ac.PreloadTeam.recover(self,team,pl,qd,original)
    if self.obs.status=='有效' and self.obs.valid.all():
        n=self.base/np.linalg.norm(self.base,axis=1,keepdims=True)
        dq=-np.stack([qd[i]['xidot'].ravel() for i in range(3)])
        correction=alg.damp(self.obs.direction,dq,n,self.lever,self.vehicle_mass,self.style)
        f[:,:2]+=project(f,correction,self.limits)
    return f

if __name__=='__main__':
    seed=int(sys.argv[1])
    mode=sys.argv[2]
    with patch.object(alg.Screen,'recover',recover):
        alg.run(seed,mode,'短段八')
    d=alg.seg.DATA/'短段八'/f'{seed}_原预留_{mode}'
    (d/Path(__file__).name).write_bytes(Path(__file__).read_bytes())
