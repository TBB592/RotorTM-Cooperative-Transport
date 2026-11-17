import unittest,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from sitl_interface import world_to_ned,attitude_to_ned_frd,normalized_thrust,ActuatorWatchdog
class SitlInterfaceTests(unittest.TestCase):
 def test_px4_external_simulator_is_tcp_server(self):
  from sitl_interface import simulator_endpoint
  self.assertEqual(simulator_endpoint(4563),'tcpin:127.0.0.1:4563')
 def test_offboard_uses_telemetry_not_hil_socket(self):
  from sitl_interface import offboard_endpoint
  self.assertEqual(offboard_endpoint(3),'udpout:127.0.0.1:14583')
 def test_frames_and_thrust(self):
  np.testing.assert_array_equal(world_to_ned([1,2,3]),[1,-2,-3]);np.testing.assert_allclose(attitude_to_ned_frd(np.eye(3)),np.eye(3));self.assertAlmostEqual(normalized_thrust(50,100),.5)
  with self.assertRaises(ValueError):normalized_thrust(-1,100)
 def test_stale_and_out_of_order(self):
  w=ActuatorWatchdog(.1);self.assertIsNone(w.value(0.));self.assertTrue(w.accept(.01,1.,[.2]*8));self.assertFalse(w.accept(.02,.5,[.3]*8));np.testing.assert_allclose(w.value(.05),.2);self.assertIsNone(w.value(.2))
 def test_future_clock_and_nonfinite(self):
  w=ActuatorWatchdog(.1)
  with self.assertRaises(ValueError):w.accept(0.,0.,[float('nan')]*8)
if __name__=='__main__':unittest.main()
