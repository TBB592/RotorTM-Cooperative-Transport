"""Short paired screens only. Apply measured differential damping to the three aircraft."""
import sys
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import numpy as np
import accept_segment as seg
import accept_control as ac
from pathlib import Path
from unittest.mock import patch

def damp(q,dq,n,length,mass,mode):
    # Look ahead by sensor + actuator lag + 0.2 s trend window.
    # Remove the radial velocity and oppose outward motion relative to current goal.
    v=dq-q*(q*dq).sum(axis=1,keepdims=True)
    e=q-n
    potential=np.linalg.norm(e+.29*v,axis=1)
    risk=np.clip((potential-2.*np.sin(np.deg2rad(3.)))/(2.*np.sin(np.deg2rad(5.))-2.*np.sin(np.deg2rad(3.))),0.,1.)
    field=2.4*v+1.44*e
    field-=q*(field*q).sum(axis=1,keepdims=True)
    xy=-mass*length*field[:,:2]*risk[:,None]
    if mode=='差动':xy-=xy.mean(axis=0)
    return xy*min(1.,60./max(1.e-6,np.linalg.norm(xy,axis=1).max()))

class Screen(ac.PreloadTeam):
    mode='前导'
    def recover(self,team,pl,qd,original):
        f=super().recover(team,pl,qd,original)
        if self.obs.status=='有效' and self.obs.valid.all():
            n=self.base/np.linalg.norm(self.base,axis=1,keepdims=True)
            dq=-np.stack([qd[i]['xidot'].ravel() for i in range(3)])
            f[:,:2]+=damp(self.obs.direction,dq,n,self.lever,self.vehicle_mass,self.style)
        return f

def run(seed,style,batch):
    assert style in ('差动','独立','前导')
    Screen.style=style
    choice=ac.choose('前导') if style=='前导' else Screen
    with patch.dict(ac.PRELOAD,{style:ac.PRELOAD['前导']}),patch.dict(ac.RECOVERY,{style:ac.RECOVERY['前导']}),patch.object(ac,'choose',return_value=choice):
        seg.run(seed,style,'原预留',batch)
    d=seg.DATA/batch/f'{seed}_原预留_{style}'
    (d/Path(__file__).name).write_bytes(Path(__file__).read_bytes())

if __name__=='__main__':run(int(sys.argv[1]),*sys.argv[2:])
