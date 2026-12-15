import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from mountain_feedback import MountainFeedback


def snapshot(step):
    state = np.zeros((4,13))
    state[:,0] = step+np.arange(4)
    state[:,6] = 1.
    state[:,9] = .01*step
    state[:,6] = np.sqrt(1.-state[:,9]**2)
    state[:,10:13] = step
    return state


class MountainFeedbackTests(unittest.TestCase):
    def test_ideal_returns_truth_and_zero_age(self):
        receiver = MountainFeedback()
        truth = snapshot(0)
        packet = receiver.sample(0, truth)
        np.testing.assert_array_equal(packet.feedback, truth)
        np.testing.assert_array_equal(packet.measured, truth)
        self.assertEqual(packet.time, packet.source_time)
        np.testing.assert_array_equal(packet.imu_time, np.zeros(4))
        with self.assertRaises(ValueError):
            packet.feedback[0,0] = -99
        truth[0,0] = -99
        self.assertEqual(packet.feedback[0,0], 0.)
        self.assertEqual(packet.measured[0,0], 0.)

    def test_full_delay_has_causal_first_sample_and_exact_mature_age(self):
        receiver = MountainFeedback('sensor_delay', position_std=0., velocity_std=0.)
        for k in range(7):
            packet = receiver.sample(k, snapshot(k))
            observed = max(0, k-4)
            np.testing.assert_array_equal(packet.feedback, snapshot(observed))
            self.assertAlmostEqual(packet.source_time, .01*observed)
            np.testing.assert_allclose(packet.imu_time, packet.source_time)

    def test_local_imu_uses_only_current_flight_body_attitude_channels(self):
        receiver = MountainFeedback('local_imu_delay', position_std=0., velocity_std=0.)
        for k in range(6):
            packet = receiver.sample(k, snapshot(k))
        np.testing.assert_array_equal(packet.feedback[:,:6], snapshot(1)[:,:6])
        np.testing.assert_array_equal(packet.feedback[0,6:], snapshot(1)[0,6:])
        np.testing.assert_array_equal(packet.feedback[1:,6:], snapshot(5)[1:,6:])
        np.testing.assert_allclose(packet.imu_time, [.01,.05,.05,.05])

    def test_noise_without_delay_uses_current_measurement(self):
        receiver = MountainFeedback('local_imu_delay', seed=1, delay=0.)
        for step in range(10):
            truth = snapshot(step)
            packet = receiver.sample(step, truth)
            np.testing.assert_array_equal(packet.feedback, packet.measured)
            self.assertEqual(packet.source_time, packet.time)
            self.assertFalse(np.shares_memory(packet.feedback, packet.measured))
        self.assertGreater(np.linalg.norm(packet.feedback[:,:6]-truth[:,:6]), 0.)

    def test_seeded_samples_and_unit_quaternions_with_configured_noise(self):
        spec = dict(seed=6100, attitude_std_deg=.5, angular_rate_std=.02)
        a,b = (MountainFeedback('local_imu_delay', **spec) for _ in range(2))
        for k in range(9):
            truth = snapshot(k)
            later = a.sample(k, truth)
            repeat = b.sample(k, truth)
            np.testing.assert_array_equal(later.feedback, repeat.feedback)
            np.testing.assert_allclose(np.linalg.norm(later.measured[:,6:10],axis=1), 1.)
            np.testing.assert_allclose(np.linalg.norm(later.feedback[:,6:10],axis=1), 1.)
        self.assertGreater(np.linalg.norm(later.measured[:,:6]-truth[:,:6]), 0.)
        self.assertGreater(np.linalg.norm(later.measured[:,6:]-truth[:,6:]), 0.)

    def test_imu_stress_keeps_position_and_velocity_noise_paired(self):
        nominal = MountainFeedback('local_imu_delay', seed=6300)
        stress = MountainFeedback('local_imu_delay', seed=6300, separate_imu=True,
                                  attitude_std_deg=.1, angular_rate_std=.01)
        for step in range(8):
            first = nominal.sample(step, snapshot(step))
            other = stress.sample(step, snapshot(step))
            np.testing.assert_array_equal(first.measured[:, :6], other.measured[:, :6])
            self.assertFalse(np.array_equal(first.measured[:, 6:], other.measured[:, 6:]))

    def test_rejects_implicit_delay_rounding_and_broken_control_clock(self):
        with self.assertRaises(ValueError):
            MountainFeedback('sensor_delay', delay=.045)
        receiver = MountainFeedback('local_imu_delay')
        receiver.sample(0, snapshot(0))
        with self.assertRaises(ValueError):
            receiver.sample(2, snapshot(2))
        receiver.sample(1, snapshot(1))
        with self.assertRaises(ValueError):
            receiver.sample(1, snapshot(1))


if __name__ == '__main__':
    unittest.main()
