"""Testes com protocolo simulado; nunca ligam ao controlador."""
import copy
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

SPEC = importlib.util.spec_from_file_location(
    'studio_standby', Path(__file__).resolve().parents[1]/'scripts/studio_standby.py')
standby = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(standby)


class StudioStandbyTests(unittest.TestCase):
    def setUp(self):
        self.arm = Mock()
        self.info = dict(simulation_robot=True, axis=6, device_type=9, mode=0,
                         state=5, error_code=0, warning_code=0,
                         q_measured_rad=[0.] * 6)
        self.arm.set_state.side_effect = self.resume
        self.inspect = patch.object(standby.diag, 'inspect', side_effect=lambda _: copy.deepcopy(self.info))
        self.preflight = patch.object(standby, 'preflight')
        self.motors = patch.object(standby, 'motors_ready', return_value=True)
        self.queue = patch.object(standby.diag, 'read_value', return_value=0)
        for mocked in (self.inspect, self.preflight, self.motors, self.queue):
            mocked.start()
            self.addCleanup(mocked.stop)

    def resume(self, state):
        self.info['state'] = 2
        return 0

    def test_simulated_state5_sends_one_standby_and_no_motion(self):
        result = standby.prepare(self.arm, {}, Mock())
        self.assertEqual(result['state'], 2)
        self.arm.set_state.assert_called_once_with(0)
        self.assertEqual([call[0] for call in self.arm.mock_calls], ['set_state'])

    def test_already_ready_sends_no_command(self):
        self.info['state'] = 2
        standby.prepare(self.arm, {}, Mock())
        self.assertEqual(self.arm.mock_calls, [])

    def test_address_sends_one_slow_simulated_move_and_confirms_arrival(self):
        self.info['state'] = 2
        target = [.1] * 6
        def arrived(**kwargs):
            self.info['q_measured_rad'] = kwargs['angle']
            return 0
        self.arm.set_servo_angle.side_effect = arrived
        result = standby.return_to_address(self.arm, {}, Mock(), target, sleep=lambda _: None)
        self.assertEqual(result['q_measured_rad'], target)
        self.arm.set_servo_angle.assert_called_once_with(angle=target, is_radian=True,
            relative=False, speed=.15, mvacc=.3, radius=-1, wait=False)
        self.arm.set_state.assert_not_called()

    def test_address_refuses_real_robot_without_sending_motion(self):
        self.info.update(state=2, simulation_robot=False)
        with self.assertRaises(RuntimeError):
            standby.return_to_address(self.arm, {}, Mock(), [.1] * 6)
        self.arm.set_servo_angle.assert_not_called()

    def test_address_loss_of_simulation_requests_stop_without_retry(self):
        self.info['state'] = 2
        def lost(**kwargs):
            self.info['simulation_robot'] = False
            return 0
        self.arm.set_servo_angle.side_effect = lost
        with self.assertRaises(RuntimeError):
            standby.return_to_address(self.arm, {}, Mock(), [.1] * 6)
        self.arm.set_servo_angle.assert_called_once()
        self.arm.set_state.assert_called_once_with(4)

    def test_real_robot_faults_modes_and_stops_never_send_standby(self):
        for change in ({'simulation_robot': False}, {'state': 3}, {'state': 4},
                       {'state': 1}, {'mode': 1}, {'error_code': 31},
                       {'warning_code': 11}, {'device_type': 8}):
            with self.subTest(change=change):
                original = copy.deepcopy(self.info)
                self.info.update(change)
                with self.assertRaises(RuntimeError):
                    standby.prepare(self.arm, {}, Mock())
                self.assertEqual(self.arm.mock_calls, [])
                self.info = original

    def test_queued_commands_are_never_resumed(self):
        with patch.object(standby.diag, 'read_value', return_value=1):
            with self.assertRaisesRegex(RuntimeError, 'Fila'):
                standby.prepare(self.arm, {}, Mock())
        self.assertEqual(self.arm.mock_calls, [])

    def test_simulation_lost_between_checks_never_sends_standby(self):
        physical = dict(self.info, simulation_robot=False)
        with patch.object(standby.diag, 'inspect', side_effect=[self.info, physical]):
            with self.assertRaises(RuntimeError):
                standby.prepare(self.arm, {}, Mock())
        self.assertEqual(self.arm.mock_calls, [])

    def test_identity_mismatch_and_disabled_motors_block(self):
        with patch.object(standby, 'preflight', side_effect=RuntimeError('identity')):
            with self.assertRaisesRegex(RuntimeError, 'identity'):
                standby.prepare(self.arm, {}, Mock())
        with patch.object(standby, 'motors_ready', return_value=False):
            with self.assertRaisesRegex(RuntimeError, 'Motores'):
                standby.prepare(self.arm, {}, Mock())
        self.assertEqual(self.arm.mock_calls, [])

    def test_sdk_rejection_is_not_retried(self):
        self.arm.set_state.side_effect = None
        self.arm.set_state.return_value = 1
        with self.assertRaisesRegex(RuntimeError, 'SDK code 1'):
            standby.prepare(self.arm, {}, Mock())
        self.arm.set_state.assert_called_once_with(0)

    def test_simulated_stop_requires_explicit_recovery(self):
        self.info['state'] = 4
        with self.assertRaises(RuntimeError):
            standby.prepare(self.arm, {}, Mock())
        self.arm.set_state.assert_not_called()
        result = standby.prepare(self.arm, {}, Mock(), recover_stop=True)
        self.assertEqual(result['state'], 2)
        self.arm.set_state.assert_called_once_with(0)

    def test_recovery_opt_in_still_refuses_real_robot(self):
        self.info.update(state=4, simulation_robot=False)
        with self.assertRaises(RuntimeError):
            standby.prepare(self.arm, {}, Mock(), recover_stop=True)
        self.arm.set_state.assert_not_called()

    def test_explicit_recovery_waits_for_acknowledged_stop_to_become_ready(self):
        stopped = dict(self.info, state=4)
        ready = dict(self.info, state=2)
        with patch.object(standby.diag, 'inspect', side_effect=[stopped, stopped, stopped, ready]):
            result = standby.prepare(self.arm, {}, Mock(), recover_stop=True, sleep=lambda _: None)
        self.assertEqual(result['state'], 2)
        self.arm.set_state.assert_called_once_with(0)

    def test_pause_probe_only_pauses_and_stops_without_motion_or_resume(self):
        self.info['state'] = 2
        def set_state(value):
            self.info['state'] = value
            return 0
        self.arm.set_state.side_effect = set_state
        result = standby.probe_pause(self.arm, {}, Mock(), sleep=lambda _: None)
        self.assertEqual(result['states'], [3] * 12)
        self.assertTrue(result['pause_confirmed'])
        self.assertEqual(self.arm.mock_calls, [unittest.mock.call.set_state(3),
                                               unittest.mock.call.set_state(4)])

    def test_pause_probe_retains_ready_feedback_without_resuming(self):
        self.info['state'] = 2
        self.arm.set_state.side_effect = None
        self.arm.set_state.return_value = 0
        result = standby.probe_pause(self.arm, {}, Mock(), sleep=lambda _: None)
        self.assertEqual(result['states'], [2] * 12)
        self.assertFalse(result['pause_confirmed'])
        self.assertEqual(self.arm.mock_calls, [unittest.mock.call.set_state(3),
                                               unittest.mock.call.set_state(4)])

    def test_pause_probe_stops_on_fault_and_records_rejected_feedback(self):
        self.info['state'] = 2
        def fault(value):
            if value == 3:
                self.info.update(state=4, error_code=31)
            return 0
        self.arm.set_state.side_effect = fault
        journal = Mock()
        with self.assertRaisesRegex(RuntimeError, 'error=31'):
            standby.probe_pause(self.arm, {}, journal, sleep=lambda _: None)
        self.assertTrue(any(call.args[0] == 'studio_pause_probe'
                            for call in journal.write.call_args_list))
        self.assertEqual(self.arm.mock_calls, [unittest.mock.call.set_state(3),
                                               unittest.mock.call.set_state(4)])


if __name__ == '__main__':
    unittest.main()
