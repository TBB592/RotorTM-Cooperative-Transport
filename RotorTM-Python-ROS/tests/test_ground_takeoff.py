import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_sim/src/rotor_tm_sim'))
from types import SimpleNamespace
from flexible_cables import FlexibleTransport,CableParameters
def model():
 p=SimpleNamespace(mass=.278,I=np.diag([.00625,.00625,.01246]),rho_vec_list=np.array([[-.154,.3083,-.154],[-.267,0,.267],[.01125,.01125,.01125]]),cable_length=np.ones(3),grav=9.81)
 u=[SimpleNamespace(mass=.25,I=np.diag([.000601,.000589,.001076]),maxF=4.239) for _ in range(3)]
 return FlexibleTransport(p,u,CableParameters(segments=1,axial_rigidity=500,axial_viscosity=5,max_substep=.001))
from ground_takeoff import initialize_ground,TakeoffController,smooth_reference
class GroundTests(unittest.TestCase):
 def test_ground_initialization_is_slack_and_supported(self):
  m=model();initialize_ground(m)
  b=m.geometry()[0];np.testing.assert_allclose(b[:,2],[.04,.08,.08,.08])
  np.testing.assert_allclose(m.diagnostics()['segment_tensions'],0)
  before=m.state.copy();m.step(.03,np.zeros(3),np.zeros((3,3)))
  np.testing.assert_allclose(m.state,before,atol=1e-9)
 def test_support_does_not_prevent_liftoff(self):
  m=model();initialize_ground(m);z=m.geometry()[0][1,2]
  m.step(.03,m.body_masses[1:]*m.gravity*1.2,np.zeros((3,3)))
  self.assertGreater(m.geometry()[0][1,2],z)
 def test_smooth_reference_has_no_endpoint_velocity_or_acceleration(self):
  for t in [0,20]:
   p,v,a=smooth_reference(t,20,np.zeros((3,3)),np.ones((3,3)))
   np.testing.assert_allclose(v,0,atol=1e-10);np.testing.assert_allclose(a,0,atol=1e-10)
 def test_no_state_teleport_in_controller(self):
  m=model();initialize_ground(m);c=TakeoffController(m);before=m.state.copy()
  force,moments=c.commands(2.)
  np.testing.assert_array_equal(m.state,before);self.assertTrue(np.isfinite(force).all());self.assertTrue(np.isfinite(moments).all())
if __name__=='__main__':unittest.main()
