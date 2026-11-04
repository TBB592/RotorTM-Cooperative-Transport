import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_control/src/rotor_tm_control'))
from height_bias import HeightBiasIntegrator
class HeightBiasTests(unittest.TestCase):
 def test_clock_and_constant_error_accumulate_without_true_mass(self):
  q=HeightBiasIntegrator(gain=2.,limit=2.)
  q.update(.1,0.,True)
  for k in range(1,101):q.update(.1,k*.01,True)
  self.assertAlmostEqual(q.value,.2,places=10)
  before=q.value;q.update(.1,1.,True);self.assertEqual(q.value,before)
 def test_ground_and_disabled_reset(self):
  q=HeightBiasIntegrator();q.update(.1,0,True);q.update(.1,.1,True)
  self.assertGreater(q.value,0);q.update(.1,.2,False);self.assertEqual(q.value,0)
 def test_limit_and_directional_antiwindup(self):
  q=HeightBiasIntegrator(gain=2.,limit=.1);q.update(1,0,True)
  for k in range(1,100):q.update(1,k*.01,True)
  self.assertAlmostEqual(q.value,.1)
  q.update(-1,1.,True,upper_saturated=True);self.assertLess(q.value,.1)
  before=q.value;q.update(1,1.01,True,upper_saturated=True);self.assertEqual(q.value,before)
 def test_bad_measurements_and_clock_reversal_do_not_build_bias(self):
  q=HeightBiasIntegrator();q.update(.1,1.,True);q.update(.1,1.1,True)
  v=q.value;q.update(float('nan'),1.2,True);self.assertEqual(q.value,v)
  q.update(.1,.5,True);self.assertEqual(q.value,0.)

 def test_bias_changes_real_controller_thrust_without_changing_reference(self):
  import numpy as np
  from types import SimpleNamespace
  from controller import controller
  rho=np.array([[-.154,.3083,-.154],[-.267,0,.267],[.01125,.01125,.01125]])
  def skew(v):return np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
  P=np.vstack((np.hstack([np.eye(3)]*3),np.hstack([skew(rho[:,i]) for i in range(3)])))
  params=SimpleNamespace(sim_start=False,grav=9.81,mass=.287,nquad=3,Kp=np.eye(3)*6.25,Kd=np.eye(3)*3.42,Kpe=np.eye(3),Kde=np.eye(3),rho_vec_list=rho,pseudo_inv_P=np.linalg.pinv(P))
  u=[SimpleNamespace(mass=.253,l=1.,Kxi=np.eye(3),Kw=np.eye(3),I=np.eye(3)*.001,Kpe=np.eye(3),Kde=np.eye(3)) for _ in range(3)]
  def force(bias):
   c=controller();c.height_acceleration_bias=bias
   ql={k:np.zeros((3,1)) for k in ['omega','pos_des','pos','vel_des','vel','acc_des','omega_des']};ql.update(quat_des=np.array([[1.],[0],[0],[0]]),rot=np.eye(3))
   qd={i:dict(xi=np.array([[0.],[0],[-1.]]),xidot=np.zeros((3,1)),xixiT=np.diag([0.,0.,1.]),rot=np.eye(3),omega=np.zeros((3,1))) for i in range(3)}
   return sum(float(c.cooperative_suspended_payload_controller(ql,qd,params,u,i)[2][i]) for i in range(3))
  self.assertAlmostEqual(force(.5)-force(0.),(.287+3*.253)*.5,places=9)
