"""Adaptive geometry sampling and explicit profile gates; no hardware or dynamics."""
from types import SimpleNamespace
import unittest
import numpy as np

from lite6lab.core.kinematics import Kinematics
from lite6lab.robot.continuous_swing import adaptive_path_times, build_plan, physical_fast_feedback


class AdaptiveProfileTests(unittest.TestCase):
    def curve(self, quadratic):
        def at(t):
            t = np.asarray(t)
            q = np.zeros(t.shape+(6,))
            q[..., 0] = t*t if quadratic else t*.05
            q[..., 1], q[..., 2], q[..., 4] = .2, .7, -.8
            return q
        return SimpleNamespace(duration=1., times=np.array([0., .5, 1.]), at=at)

    def test_straight_joint_sections_do_not_gain_unnecessary_via_points(self):
        times, metrics = adaptive_path_times(self.curve(False), Kinematics('nominal'))
        np.testing.assert_array_equal(times, [0., .5, 1.])
        self.assertLess(metrics['maximum_sampled_joint_chord_error_rad'], 1e-12)

    def test_curved_sections_are_refined_without_changing_phase_knots(self):
        curve = self.curve(True)
        times, metrics = adaptive_path_times(curve, Kinematics('nominal'))
        self.assertGreater(len(times), 3)
        self.assertTrue(np.all(np.diff(times) > 0))
        self.assertTrue(set(curve.times).issubset(set(times)))
        self.assertLessEqual(metrics['maximum_sampled_joint_chord_error_rad'], .006)
        self.assertLessEqual(metrics['maximum_sampled_tcp_chord_error_mm'], 2.)
        self.assertLessEqual(metrics['maximum_sampled_orientation_chord_error_deg'], .5)

    def test_profile_and_radius_changes_are_explicit(self):
        reference = (SimpleNamespace(), self.curve(False))
        for options in (dict(command_profile='unknown'), dict(blend_mm=5),
                        dict(command_profile='continuous_fast', blend_mm=100)):
            with self.assertRaises(ValueError):
                build_plan(np.zeros(6), reference=reference, **options)

    def test_actual_physical_feedback_is_distinguished_from_controller_targets(self):
        from unittest.mock import Mock
        arm = Mock()
        arm.get_servo_angle.return_value = (0, [.2]*7)
        value = physical_fast_feedback(arm, dict(firmware_version='6,9,TEST,TEST,v2.7.1'),
                                       dict(q_measured_rad=[.3]*6))
        arm.get_servo_angle.assert_called_once_with(is_radian=True, is_real=True)
        self.assertEqual(value['q_measured_rad'], [.2]*6)
        self.assertEqual(value['q_controller_target_rad'], [.3]*6)
        with self.assertRaises(ValueError):
            physical_fast_feedback(arm, dict(firmware_version='1.8.0'), dict(q_measured_rad=[.3]*6))

    def test_public_cli_forwards_the_exact_selected_profile(self):
        from unittest.mock import patch
        from lite6lab.cli.main import main
        with patch('lite6lab.cli.main.load_approved'), \
             patch('lite6lab.cli.robot.main', return_value=dict(passed=True)) as run:
            self.assertEqual(main(['plan', '--command-profile', 'continuous_fast_adaptive', '--blend-mm', '5',
                                   '--start-deg', '0', '0', '0', '0', '0', '0']), 0)
            args = run.call_args.args[0]
            self.assertEqual(args[args.index('--command-profile')+1], 'continuous_fast_adaptive')
            self.assertEqual(args[args.index('--blend-mm')+1], '5.0')

    def test_public_cli_forwards_smooth_profile_without_using_old_review(self):
        from unittest.mock import patch
        from lite6lab.cli.main import main
        with patch('lite6lab.cli.main.load_approved'), \
             patch('lite6lab.cli.robot.main', return_value=dict(passed=True)) as run:
            self.assertEqual(main(['plan', '--command-profile', 'continuous_smooth_adaptive', '--blend-mm', '50',
                                   '--start-deg', '0', '0', '0', '0', '0', '0']), 0)
            args = run.call_args.args[0]
            self.assertEqual(args[args.index('--command-profile')+1], 'continuous_smooth_adaptive')
            self.assertNotIn('--review', args)

    def test_profile_flags_cannot_silently_apply_to_diagnostics(self):
        import contextlib
        import io
        from lite6lab.cli.main import main
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            main(['diagnose', '--command-profile', 'continuous_fast_adaptive'])

    def test_smooth_profile_cannot_execute_without_matching_native_review(self):
        import contextlib
        import io
        from unittest.mock import patch
        from lite6lab.cli.main import main
        with patch('lite6lab.cli.robot.main') as run, contextlib.redirect_stderr(io.StringIO()), \
             self.assertRaises(SystemExit):
            main(['run', '--connect', '--execute', '--command-profile', 'continuous_smooth_adaptive',
                  '--blend-mm', '50'])
        run.assert_not_called()
