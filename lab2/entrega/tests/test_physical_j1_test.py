"""Small commissioning protocol tests with no network or physical movement."""
import importlib.util
from pathlib import Path
import unittest
import copy
from unittest.mock import Mock, patch

SPEC = importlib.util.spec_from_file_location('physical_j1_test', Path(__file__).resolve().parents[2]/'research/tools/physical_j1_test.py')
trial = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(trial)


class PhysicalJ1Tests(unittest.TestCase):
    def setUp(self):
        self.arm = Mock(is_simulation_robot=False)
        self.q = [0.]*6
        self.arm.set_servo_angle.side_effect = self.move
        self.arm.set_state.return_value = 0
        row = lambda q: dict(target_rad=q, speed_rad_s=.03, acceleration_rad_s2=.05, failures=[])
        self.plan = dict(test='test', start_rad=[0.]*6,
                         targets=[row([trial.STEP,0,0,0,0,0]), row([0.]*6)])

    def move(self, **kwargs):
        self.q = kwargs['angle']
        return 0

    def run_test(self, confirm=True):
        with patch.object(trial.fast_swing, 'live_preflight', return_value=dict(robot_serial='TEST')), \
             patch.object(trial.diag, 'snapshot', side_effect=lambda _: dict(
                 q_measured_rad=self.q, state=2, mode=0, error_code=0, warning_code=0)), \
             patch.object(trial.diag, 'read_value', return_value=0):
            return trial.execute_test(self.arm, {}, self.plan, Mock(),
                    input_fn=lambda _: 'TEST J1 TEST' if confirm else '', sleep=lambda _: None)

    def test_exactly_two_small_moves_and_no_enabling_or_state_reset(self):
        self.run_test()
        self.assertEqual(self.arm.set_servo_angle.call_count, 2)
        self.assertEqual(self.q, [0.]*6)
        for call in self.arm.set_servo_angle.call_args_list:
            self.assertEqual(call.kwargs['speed'], .03)
            self.assertEqual(call.kwargs['mvacc'], .05)
            self.assertEqual(call.kwargs['radius'], -1)
        self.arm.motion_enable.assert_not_called()
        self.arm.set_state.assert_not_called()

    def test_refusal_and_tampered_target_send_no_motion(self):
        with self.assertRaises(RuntimeError):
            self.run_test(confirm=False)
        self.arm.set_servo_angle.assert_not_called()
        self.plan['targets'][0]['target_rad'][0] = 1.
        with self.assertRaises(ValueError):
            self.run_test()
        self.arm.set_servo_angle.assert_not_called()

    def test_preflight_rejection_never_sends_motion(self):
        with patch.object(trial.fast_swing, 'live_preflight', side_effect=RuntimeError('Sim/invalid setup')):
            with self.assertRaises(RuntimeError):
                trial.execute_test(self.arm, {}, self.plan, Mock())
        self.arm.set_servo_angle.assert_not_called()

    def test_sdk_rejection_stops_without_return_move_or_retry(self):
        self.arm.set_servo_angle.side_effect = None
        self.arm.set_servo_angle.return_value = 1
        with self.assertRaises(RuntimeError):
            self.run_test()
        self.arm.set_servo_angle.assert_called_once()
        self.arm.set_state.assert_called_once_with(4)


class PhysicalStandbyTests(unittest.TestCase):
    def setUp(self):
        self.info = dict(simulation_robot=False, axis=6, device_type=9, state=5,
                         mode=0, error_code=0, warning_code=0, q_measured_rad=[0.]*6)
        self.arm = Mock()
        def standby(value):
            self.info['state'] = 2
            return 0
        self.arm.set_state.side_effect = standby
        self.config = dict(joint_speed_limit_rad_s=.65, tcp_speed_limit_m_s=.25)
        for mocked in (
            patch.object(trial.fast_swing, 'validate_fast_config'),
            patch.object(trial, 'preflight'),
            patch.object(trial, 'motors_ready', return_value=True),
            patch.object(trial.diag, 'inspect', side_effect=lambda _: copy.deepcopy(self.info)),
            patch.object(trial.diag, 'read_value', side_effect=lambda _, name, **kw:
                0 if name == 'get_cmdnum' else [1, [], 250., .64577])):
            mocked.start()
            self.addCleanup(mocked.stop)

    def test_config_state_sends_one_standby_and_no_motion(self):
        result = trial.prepare_standby(self.arm, self.config, Mock())
        self.assertEqual(result['state'], 2)
        self.arm.set_state.assert_called_once_with(0)
        self.arm.set_servo_angle.assert_not_called()
        self.arm.motion_enable.assert_not_called()

    def test_stop_pause_simulation_and_faults_never_send_standby(self):
        for change in ({'state': 4}, {'state': 3}, {'simulation_robot': True},
                       {'error_code': 31}, {'warning_code': 11}, {'mode': 1}):
            original = copy.deepcopy(self.info)
            with self.subTest(change=change):
                self.info.update(change)
                with self.assertRaises(RuntimeError):
                    trial.prepare_standby(self.arm, self.config, Mock())
                self.arm.set_state.assert_not_called()
                self.info = original

    def test_existing_queue_is_never_resumed(self):
        with patch.object(trial.diag, 'read_value', return_value=1):
            with self.assertRaises(RuntimeError):
                trial.prepare_standby(self.arm, self.config, Mock())
        self.arm.set_state.assert_not_called()

    def test_standby_timeout_stops_without_retries(self):
        self.arm.set_state.side_effect = None
        self.arm.set_state.return_value = 0
        ticks = iter([0., 3.])
        with self.assertRaises(TimeoutError):
            trial.prepare_standby(self.arm, self.config, Mock(), clock=lambda: next(ticks))
        self.assertEqual([call.args for call in self.arm.set_state.call_args_list], [(0,), (4,)])
        self.arm.set_servo_angle.assert_not_called()
