"""Time change preserves geometry and its analytic physical derivatives."""
import unittest
import numpy as np

from lite6lab.robot.path_retiming import RetimedPath, RetimingLimits, optimize


class AnalyticPath:
    duration = 2.
    times = np.array([0., 1., 2.])

    def at(self, s, derivative=0):
        # One rest-to-rest quintic, with zero endpoint acceleration.
        coefficients = [0., 0., 0., 10., -15., 6.]
        c = np.polynomial.polynomial.polyder(coefficients, derivative)
        value = np.polynomial.polynomial.polyval(np.asarray(s)/2, c)/2**derivative
        return value[..., None]*np.array([1., -.5, .3, 0., 0., 0.])


class PathRetimingTests(unittest.TestCase):
    def test_geometry_and_derivatives_under_nonuniform_time_change(self):
        curve = RetimedPath(AnalyticPath(), np.linspace(0, 2, 5), [2., 1.5, 1.1, 1.4, 1.8])
        t = np.linspace(.02, curve.duration-.02, 150)
        s = curve.parameter_at(t)
        np.testing.assert_allclose(curve.at(t), curve.path.at(s), atol=1e-13)
        self.assertTrue(np.all(np.diff(s) > 0))
        h = 1e-5
        for derivative in (1, 2, 3):
            fd = (curve.at(t+h, derivative-1)-curve.at(t-h, derivative-1))/(2*h)
            np.testing.assert_allclose(curve.at(t, derivative), fd, atol=2e-7)
        np.testing.assert_allclose(curve.at([0., curve.duration], 1), 0., atol=1e-12)
        np.testing.assert_allclose(curve.at([0., curve.duration], 2), 0., atol=1e-12)

    def test_optimizer_respects_independent_joint_acceleration_tcp_and_jerk_caps(self):
        path = AnalyticPath()
        limits = RetimingLimits(joint_speed=.6, acceleration=.8, tcp_speed=.12, jerk=5.)
        curve, metrics = optimize(path, lambda s: abs(path.at(s, 1)[:, 0])*.3,
                                  limits, grid_size=101)
        t = np.linspace(0., curve.duration, 10001)
        self.assertTrue(metrics['dense_validation_passed'])
        self.assertLessEqual(abs(curve.at(t, 1)).max(), limits.joint_speed+1e-6)
        self.assertLessEqual(abs(curve.at(t, 2)).max(), limits.acceleration+1e-6)
        self.assertLessEqual(abs(curve.at(t, 3)).max(), limits.jerk+1e-6)
        self.assertLessEqual(abs(curve.at(t, 1)[:, 0]).max()*.3, limits.tcp_speed+1e-6)
        self.assertFalse(metrics['hardware_qualified'])

    def test_nonmonotonic_or_above_rated_inputs_are_rejected(self):
        with self.assertRaises(ValueError):
            RetimedPath(AnalyticPath(), [0., 1., 2.], [1., -1., 1.])
        with self.assertRaises(ValueError):
            RetimingLimits(tcp_speed=.50001)
        with self.assertRaises(ValueError):
            RetimingLimits(joint_speed=float('nan'))


if __name__ == '__main__':
    unittest.main()
