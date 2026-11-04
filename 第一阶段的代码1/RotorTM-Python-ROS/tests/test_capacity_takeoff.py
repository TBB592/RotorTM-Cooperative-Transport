"""Regressions for low thrust margin, using the actual elastic plant."""
import sys
import unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'rotor_tm_sim/src/rotor_tm_sim'),str(ROOT/'experiments/stage1')]
from model_factory import model
from ground_takeoff import initialize_ground,TakeoffController


class CapacityTakeoffTests(unittest.TestCase):
    def make(self,mass=.5):
        m=model();m.body_masses[0]=mass+sum(m.parameters.linear_density*m.lengths/2)
        m.total_mass=float(m.body_masses.sum());initialize_ground(m)
        return m,TakeoffController(m)

    def test_payload_is_not_lifted_with_unnecessary_slanted_ropes(self):
        m,c=self.make()
        self.assertIn('slack_alignment',c.phase_names)
        i=c.phase_names.index('load_lifting')
        t=(c.boundaries[i-1]+c.boundaries[i])/2
        target,_,_=c.reference(t)
        np.testing.assert_allclose(target[:,:2],c.payload_goal[:2]+c.rho[:,:2],atol=1e-12)

    def test_slack_alignment_preserves_unstretched_length_and_continuity(self):
        m,c=self.make()
        i=c.phase_names.index('slack_alignment')
        for t in np.linspace(c.boundaries[i-1],c.boundaries[i],31):
            p,v,a=c.reference(t)
            anchors=c.initial_payload+c.rho
            np.testing.assert_allclose(np.linalg.norm(p-anchors,axis=1),c.lengths-c.parameters.capture_margin,atol=1e-10)
        for t in c.boundaries[:-1]:
            for x,y in zip(c.reference(t-1e-7),c.reference(t+1e-7)):
                np.testing.assert_allclose(x,y,atol=2e-5)

    def test_lift_acceleration_respects_nominal_thrust_headroom(self):
        m,c=self.make()
        self.assertLess(c.lift_acceleration_limit,c.parameters.lift_acceleration)
        i=c.phase_names.index('load_lifting')
        for t in np.linspace(c.boundaries[i-1],c.boundaries[i],101):
            _,_,a=c.reference(t)
            need=(c.nominal_masses[1:]+c.vertical_load/c.gravity)*(c.gravity+a[:,2])
            self.assertTrue(np.all(need<=c.max_thrust+1e-9))

    def test_static_overload_rejected_without_faking_success(self):
        with self.assertRaisesRegex(ValueError,'thrust'):
            self.make(2.)


if __name__=='__main__':unittest.main()
