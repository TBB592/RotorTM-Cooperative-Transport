import sys,time,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_control/src/rotor_tm_control'))
from controller import controller
from tension_feedback import TensionFeedback
class TensionIntegration(unittest.TestCase):
 def test_sensor_error_changes_actual_thrust_command(self):
  c=controller();c.quadrotor_attitude_controller=lambda q,p:np.zeros((3,1))
  params=SimpleNamespace(mass=.25,l=1.,Kxi=np.eye(3),Kw=np.eye(3))
  q={0:{'xi':np.array([[0.],[0.],[-1.]]),'xidot':np.zeros((3,1)),'rot':np.eye(3),'mu_des':np.array([[0.],[0.],[1.]]),'xixiT':np.diag([0.,0.,1.]),'attach_accel':np.array([[0.],[0.],[9.81]]),'yaw_des':0.,'yawdot_des':0.}}
  base=float(c.cooperative_attitude_controller(q,0,params)[0].item())
  c.tension_feedback=TensionFeedback();c.tension_feedback.update([0,0,-.5],1,time.monotonic());c.tension_feedback_enabled=True
  actual=float(c.cooperative_attitude_controller(q,0,params)[0].item())
  self.assertAlmostEqual(actual-base,.15)
  c.tension_feedback_enabled=False
  self.assertAlmostEqual(float(c.cooperative_attitude_controller(q,0,params)[0].item()),base)
if __name__=='__main__':unittest.main()
