"""Offline capture lifecycle tests: partial evidence, diagnostic scope and stop order."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from lite6lab.robot import native_capture
from lite6lab.robot.continuous_swing import command_digest, load_review
from lite6lab.cli.main import main
from .test_fast_swing import fast_config


class CaptureRecordingTests(unittest.TestCase):
    def setUp(self):
        self.time = 0.
        self.phase = 'ready'
        self.actual_duration = .05
        self.queue = []
        self.commands = []
        self.arm = SimpleNamespace(arm=None, is_simulation_robot=True,
            set_state=self.set_state, set_servo_angle=self.set_servo_angle)
        self.config = fast_config()
        self.plan = dict(passed=True, address_rad=[0.] * 6,
            final_rad=[.02, 0, 0, 0, 0, 0], ball_m=[.3, 0, .1],
            target_swing_duration_s=.05, startup_hold_s=12., preload_timeout_s=10.,
            preload_strategy='active_nonmotion_hold_then_owned_pause_v1',
            commands=[dict(target_rad=[.01, 0, 0, 0, 0, 0], source_time_s=.025,
                           speed_rad_s=.1, acceleration_rad_s2=1., radius_mm=.1),
                      dict(target_rad=[.02, 0, 0, 0, 0, 0], source_time_s=.05,
                           speed_rad_s=.1, acceleration_rad_s2=1., radius_mm=-1.)])
        self.plan['command_sha256'] = command_digest(self.plan)
        self.journal = Mock()
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)/'capture.json'

    def clock(self):
        return self.time

    def sleep(self, seconds):
        self.time += seconds

    def set_state(self, value):
        self.commands.append(('state', value))
        self.phase = {0: 'playing', 3: 'paused', 4: 'stopped'}[value]
        return 0

    def set_servo_angle(self, **kwargs):
        self.queue.append(kwargs)
        return 0

    def snapshot(self, arm):
        elapsed = max(0., self.time-12.)
        fraction = min(1., elapsed/self.actual_duration) if self.phase == 'playing' else 0.
        state = {'ready': 2, 'paused': 3, 'stopped': 4}.get(self.phase, 2 if fraction >= 1. else 1)
        return dict(q_measured_rad=[.02*fraction, 0, 0, 0, 0, 0], state=state,
            mode=0, error_code=0, warning_code=0, simulation_robot=arm.is_simulation_robot,
            axis=6, device_type=9, robot_serial='TEST_ONLY', firmware_version='2.7.103')

    def read_value(self, arm, name):
        self.assertEqual(name, 'get_cmdnum')
        return len(self.queue) if self.phase == 'paused' else 0

    def begin(self, *args):
        self.phase = 'paused'
        return 0.

    def wait(self, *args, **kwargs):
        self.time = 12.

    def invoke(self, **kwargs):
        with patch.object(native_capture.diag, 'inspect', side_effect=self.snapshot), \
             patch.object(native_capture.diag, 'snapshot', side_effect=self.snapshot), \
             patch.object(native_capture.diag, 'read_value', side_effect=self.read_value), \
             patch.object(native_capture, 'preflight'), \
             patch.object(native_capture.queue_admission, 'begin', side_effect=self.begin), \
             patch.object(native_capture.queue_admission, 'wait_for_motion_window', side_effect=self.wait), \
             patch('socket.socket', side_effect=AssertionError('Offline test')), \
             contextlib.redirect_stdout(io.StringIO()):
            return native_capture.capture(self.arm, self.config, self.plan, self.path,
                self.journal, input_fn=lambda _: 'SIMULATE TEST_ONLY',
                clock=self.clock, sleep=self.sleep, **kwargs)

    def test_timeout_stops_before_saving_unqualified_partial_measurements(self):
        self.actual_duration = 1.4
        with self.assertRaises(TimeoutError):
            self.invoke()
        partial = json.loads(self.path.with_suffix('.partial.json').read_text())
        self.assertEqual(partial['source'], native_capture.PARTIAL_SOURCE)
        self.assertFalse(partial['capture_complete'])
        self.assertFalse(partial['native_review_passed'])
        self.assertGreater(len(partial['t_s']), 10)
        self.assertEqual(partial['failure']['type'], 'TimeoutError')
        self.assertEqual(self.commands[-1], ('state', 4))
        events = [call.args[0] for call in self.journal.write.call_args_list]
        self.assertLess(events.index('software_stop_requested'), events.index('partial_capture_saved'))
        self.assertFalse(self.path.exists())
        with self.assertRaisesRegex(ValueError, 'native controller/Studio trace'):
            load_review(self.path.with_suffix('.partial.json'), self.plan, self.config)

    def test_long_diagnostic_can_complete_without_becoming_a_review(self):
        self.actual_duration = 1.4
        with patch.object(native_capture, 'load_review') as review:
            result = self.invoke(diagnostic=True, capture_timeout_s=2.)
        review.assert_not_called()
        self.assertTrue(result['capture_complete'])
        self.assertFalse(result['native_review_passed'])
        data = json.loads(self.path.read_text())
        self.assertEqual(data['source'], native_capture.DIAGNOSTIC_SOURCE)
        self.assertGreater(data['t_s'][-1], self.plan['target_swing_duration_s']+1.)
        with self.assertRaisesRegex(ValueError, 'native controller/Studio trace'):
            load_review(self.path, self.plan, self.config)

    def test_diagnostic_still_refuses_real_robot_before_commands(self):
        self.arm.is_simulation_robot = False
        with self.assertRaisesRegex(RuntimeError, 'physical motion is forbidden'):
            self.invoke(diagnostic=True)
        self.assertEqual(self.commands, [])

    def test_long_timeout_cannot_extend_normal_review_mode(self):
        with self.assertRaisesRegex(ValueError, 'requires simulation-only diagnostic'):
            self.invoke(capture_timeout_s=90.)
        self.assertEqual(self.commands, [])

    def test_diagnostic_budgets_are_bounded_before_commands(self):
        for timeout in (0., 181., float('nan'), float('inf')):
            with self.subTest(timeout=timeout), self.assertRaises(ValueError):
                self.invoke(diagnostic=True, capture_timeout_s=timeout)
        self.assertEqual(self.commands, [])

    def test_existing_partial_is_preserved_even_on_timeout(self):
        path = self.path.with_suffix('.partial.json')
        path.write_text('existing evidence')
        self.actual_duration = 1.4
        with self.assertRaises(TimeoutError):
            self.invoke()
        self.assertEqual(path.read_text(), 'existing evidence')
        self.assertTrue(any(call.args[0] == 'partial_capture_save_failed'
                            for call in self.journal.write.call_args_list))

    def test_cli_rejects_diagnostic_flags_for_physical_run_before_loading(self):
        for args in (['run', '--diagnostic'], ['run', '--capture-timeout-s', '90'],
                     ['record-studio', '--capture-timeout-s', '90'],
                     ['run', '--diagnostic-nodes', '65'],
                     ['record-studio', '--diagnostic-nodes', '65'],
                     ['record-studio', '--diagnostic', '--diagnostic-nodes', '32'],
                     ['run', '--diagnostic-speed-scale', '1.25'],
                     ['run', '--diagnostic-fluidity'],
                     ['record-studio', '--diagnostic-fluidity'],
                     ['record-studio', '--diagnostic', '--diagnostic-fluidity', '--diagnostic-speed-scale', '1.25'],
                     ['record-studio', '--diagnostic', '--diagnostic-speed-scale', 'nan'],
                     ['record-studio', '--diagnostic', '--diagnostic-speed-scale', '2']):
            with self.subTest(args=args), \
                 patch('lite6lab.cli.main.load_geometry') as load, \
                 contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                main(args)
            load.assert_not_called()

    def test_speed_experiment_preserves_targets_and_caps_speeds_and_changes_digest(self):
        import copy
        original = copy.deepcopy(self.plan)
        cap = 1.1*max(row['speed_rad_s'] for row in self.plan['commands'])
        scaled = native_capture.scale_diagnostic_speeds(self.plan, 1.25, cap)
        self.assertEqual(self.plan, original)
        self.assertNotEqual(scaled['command_sha256'], self.plan['command_sha256'])
        for before, after in zip(self.plan['commands'], scaled['commands']):
            self.assertEqual(before['target_rad'], after['target_rad'])
            self.assertEqual(before['radius_mm'], after['radius_mm'])
            self.assertEqual(before['acceleration_rad_s2'], after['acceleration_rad_s2'])
            self.assertLessEqual(after['speed_rad_s'], cap)
        self.plan = scaled
        with self.assertRaisesRegex(ValueError, 'simulation-only diagnostic'):
            self.invoke()
        self.assertEqual(self.commands, [])

    def test_reported_speeds_preserve_units_and_do_not_invent_missing_telemetry(self):
        from types import SimpleNamespace
        self.assertFalse(native_capture.reported_speeds(object())['controller_speed_report_available'])
        arm = SimpleNamespace(realtime_joint_speeds=[.1]*7, realtime_tcp_speed=250.)
        report = native_capture.reported_speeds(arm)
        self.assertEqual(report['reported_joint_speed_rad_s'], [.1]*6)
        self.assertEqual(report['reported_tcp_speed_m_s'], .25)
        arm.realtime_tcp_speed = float('nan')
        self.assertFalse(native_capture.reported_speeds(arm)['controller_speed_report_available'])

    def test_fluidity_experiment_keeps_geometry_and_positive_radii_and_is_diagnostic_only(self):
        import copy
        original = copy.deepcopy(self.plan)
        with patch('lite6lab.simulation.simulation.make_model'), patch('mujoco.MjData'), \
             patch('lite6lab.simulation.simulation.CollisionAudit'), \
             patch('lite6lab.core.kinematics.Kinematics'), \
             patch('lite6lab.robot.fast_swing._audit_segment', return_value=dict(
                 speed_rad_s=.08, failures=[])) as audit:
            result = native_capture.fluidity_diagnostic_plan(self.plan)
        self.assertEqual(original, self.plan)
        self.assertNotEqual(result['command_sha256'], original['command_sha256'])
        for before, after in zip(original['commands'], result['commands']):
            self.assertEqual(before['target_rad'], after['target_rad'])
            self.assertEqual(before['radius_mm'], after['radius_mm'])
            self.assertEqual(after['acceleration_rad_s2'], .1)
            self.assertEqual(after['speed_rad_s'], .08)
        self.assertEqual(audit.call_args.args[-3:], (.1, .1, .05))
        self.assertFalse(result['hardware_qualified'])
        self.assertFalse(result['execution_ready'])
        self.plan = result
        with self.assertRaisesRegex(ValueError, 'simulation-only diagnostic'):
            self.invoke()
        self.assertEqual(self.commands, [])


if __name__ == '__main__':
    unittest.main()
