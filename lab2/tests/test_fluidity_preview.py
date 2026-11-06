"""Offline trajectory endpoints and continuity; sockets are forbidden."""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.fluidity_preview import build_comparison, Continuous, simulate


class FluidityPreviewTests(unittest.TestCase):
    def test_same_points_duration_and_endpoints_without_network(self):
        with patch('socket.socket', side_effect=AssertionError('No robot connection')):
            _, stopped, continuous = build_comparison()
            np.testing.assert_allclose(stopped.points, continuous.points)
            self.assertEqual(stopped.duration, continuous.duration)
            for curve in (stopped, continuous):
                np.testing.assert_allclose(curve.at(curve.times), curve.points, atol=1e-12)
                np.testing.assert_allclose(curve.at([0, curve.duration], 1), 0, atol=1e-12)

    def test_continuous_curve_has_no_all_joint_rest_at_interior_points(self):
        _, stopped, continuous = build_comparison()
        np.testing.assert_allclose(stopped.at(stopped.times[1:-1], 1), 0, atol=1e-12)
        self.assertTrue(np.all(np.max(abs(continuous.at(continuous.times[1:-1], 1)), axis=1) > 1e-4))
        for derivative in (0, 1, 2):
            for t in continuous.times[1:-1]:
                np.testing.assert_allclose(continuous.at(t-1e-7, derivative),
                                           continuous.at(t+1e-7, derivative), atol=1e-6)

    def test_duration_must_be_finite_and_within_requested_window(self):
        for duration in (0, 19, 31, float('nan')):
            with self.subTest(duration=duration), self.assertRaises(ValueError):
                build_comparison(duration)

    def test_stationary_initialization_is_gravity_compensated(self):
        swing, stopped, _ = build_comparison()
        stationary = Continuous([0., .02], np.array([stopped.points[0], stopped.points[0]]))
        with patch('socket.socket', side_effect=AssertionError('No robot connection')):
            metrics, _ = simulate(stationary, swing.ball)
        self.assertTrue(metrics['passed'], metrics)
        self.assertLess(metrics['max_joint_acceleration_rad_s2'], .01)

    def test_float_duration_does_not_create_a_near_duplicate_endpoint(self):
        swing, stopped, _ = build_comparison()
        for duration in (.020000000000000004, .021):
            stationary = Continuous([0., duration], np.array([stopped.points[0], stopped.points[0]]))
            metrics, arrays = simulate(stationary, swing.ball)
            self.assertTrue(metrics['passed'], metrics)
            self.assertGreater(np.diff(arrays['t']).min(), .0009)
            self.assertAlmostEqual(arrays['t'][-1], duration)


if __name__ == '__main__':
    unittest.main()
