import sys
import unittest
from types import SimpleNamespace
from pathlib import Path

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from large_ground_cycle import controls_from_feedback

class GroundFeedbackControlsTests(unittest.TestCase):
    def test_same_reference_measures_position_and_velocity_residual(self):
        craft=[SimpleNamespace(mass=2.,grav=9.81,I=np.eye(3),Kpe=np.eye(3),Kde=np.eye(3))]
        states=np.zeros((2,13));states[:,6]=1.;states[1,2]=1.
        target=np.array([[0.,0.,1.]])
        zero=np.zeros((1,3))
        anchors=np.array([[0.],[0.],[0.]])
        thrust,moment=controls_from_feedback(states,anchors,craft,target,zero,zero,np.array([2.]),1.)
        np.testing.assert_allclose(thrust,[21.62])
        np.testing.assert_allclose(moment,0.)
        states[1,5]=.1
        observed,_=controls_from_feedback(states,anchors,craft,target,zero,zero,np.array([2.]),1.)
        np.testing.assert_allclose(observed,[20.82])

    def test_supported_body_can_exit_horizontal_tracking_without_losing_vertical_control(self):
        craft=[SimpleNamespace(mass=2.,grav=9.81,I=np.eye(3),Kpe=np.eye(3),Kde=np.eye(3))]
        states=np.zeros((2,13));states[:,6]=1.;states[1,2]=1.
        states[1,3]=.2
        states[1,5]=.1
        target=np.array([[1.,0.,1.]])
        zero=np.zeros((1,3))
        anchors=np.zeros((3,1))
        off_thrust,off_moment=controls_from_feedback(states,anchors,craft,target,zero,zero,np.array([0.]),.65, horizontal_weight=0.)
        _,on_moment=controls_from_feedback(states,anchors,craft,target,zero,zero,np.array([0.]),.65)
        np.testing.assert_allclose(off_thrust,[.65*18.82])
        np.testing.assert_allclose(off_moment,0.)
        self.assertGreater(np.linalg.norm(on_moment),0.)


if __name__=='__main__':
    unittest.main()
