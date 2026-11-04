import sys
import unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_control/src/rotor_tm_control'))
from reference_kinematics import DirectionJet,AttitudeJet


class ReferenceKinematicsTests(unittest.TestCase):
    def test_rotating_direction_derivatives_obey_sphere_geometry(self):
        tracker=DirectionJet(tau=.02)
        for t in np.arange(0,4,.005):
            force=np.array([.1*np.cos(t),.1*np.sin(t),1.])
            q,d,dd=tracker.update(-force,t)
        truth=np.array([.1*np.sin(t),-.1*np.cos(t),0.])/np.sqrt(1.01)
        np.testing.assert_allclose(d,truth,atol=.004)
        self.assertAlmostEqual(float(q@d),0.,places=12)
        self.assertAlmostEqual(float(q@dd),-float(d@d),places=12)
        self.assertGreater(np.linalg.norm(np.cross(q,dd)),.05)

    def test_rotating_attitude_has_body_rate_without_reading_plant(self):
        tracker=AttitudeJet(tau=.02)
        for t in np.arange(0,2,.005):
            w,a=tracker.update(Rotation.from_rotvec([0,0,.7*t]).as_matrix(),t)
        np.testing.assert_allclose(w,[0,0,.7],atol=1e-6)
        np.testing.assert_allclose(a,0,atol=1e-5)

    def test_reset_duplicate_and_gap_cannot_create_derivative_spikes(self):
        for cls,value in [(DirectionJet,np.array([0.,0.,1.])),(AttitudeJet,np.eye(3))]:
            track=cls(tau=.02)
            for t in [1,1,1.01,0,3]:
                outputs=track.update(value,t)
                for x in outputs[1:] if cls is DirectionJet else outputs:
                    np.testing.assert_allclose(x,0,atol=1e-12)


if __name__=='__main__':unittest.main()
