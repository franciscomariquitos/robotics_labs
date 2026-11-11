"""Regression of active-hold admission; no hardware or socket connections."""
import unittest
from unittest.mock import Mock, patch

from lite6lab.robot import queue_admission as admission


class QueueAdmissionTests(unittest.TestCase):
    def setUp(self):
        self.time = 0.
        self.arm = Mock()
        self.info = dict(state=2, q_measured_rad=[0.] * 6)
        self.arm.set_pause_time.side_effect = self.hold
        self.arm.set_state.side_effect = self.set_state
        self.plan = dict(startup_hold_s=admission.STARTUP_HOLD_S,
                         preload_timeout_s=admission.PRELOAD_TIMEOUT_S,
                         preload_strategy=admission.PRELOAD_STRATEGY,
                         address_rad=[0.] * 6, commands=[{}, {}])
        self.read = patch.object(admission.diag, 'read_value', return_value=0)
        self.read.start()
        self.addCleanup(self.read.stop)

    def clock(self):
        return self.time

    def sleep(self, seconds):
        self.time += seconds

    def state(self, allowed):
        if self.info['state'] not in allowed:
            raise RuntimeError('Unexpected state')
        return dict(self.info)

    def hold(self, seconds, wait=False):
        self.info['state'] = 1
        return 0

    def set_state(self, value):
        self.info['state'] = value
        return 0

    def begin(self):
        return admission.begin(self.arm, self.plan, Mock(), self.state, self.clock, self.sleep)

    def test_active_nonmotion_hold_precedes_the_owned_pause(self):
        self.assertEqual(self.begin(), 0.)
        self.assertEqual(self.arm.mock_calls, [
            unittest.mock.call.set_pause_time(12., wait=False),
            unittest.mock.call.set_state(3)])

    def test_inactive_hold_is_not_treated_as_a_valid_pause(self):
        self.arm.set_pause_time.side_effect = None
        self.arm.set_pause_time.return_value = 0
        with self.assertRaisesRegex(RuntimeError, 'not confirmed'):
            self.begin()
        self.arm.set_state.assert_not_called()

    def test_changed_pose_during_hold_aborts_before_pause(self):
        def moved(*args, **kwargs):
            self.info.update(state=1, q_measured_rad=[.01] * 6)
            return 0
        self.arm.set_pause_time.side_effect = moved
        with self.assertRaisesRegex(RuntimeError, 'moved'):
            self.begin()
        self.arm.set_state.assert_not_called()

    def test_existing_queue_or_unreviewed_protocol_sends_no_hold(self):
        with patch.object(admission.diag, 'read_value', return_value=1):
            with self.assertRaisesRegex(RuntimeError, 'Empty queue'):
                self.begin()
        self.plan['startup_hold_s'] = .25
        with self.assertRaisesRegex(ValueError, 'Unreviewed'):
            self.begin()
        self.arm.set_pause_time.assert_not_called()

    def test_resume_deadline_is_stricter_than_hold_expiry(self):
        self.assertLess(admission.PRELOAD_TIMEOUT_S, admission.STARTUP_HOLD_S)
        self.time = admission.PRELOAD_TIMEOUT_S
        with self.assertRaises(TimeoutError):
            admission.check_resume_deadline(0., self.clock)
        self.arm.set_state.assert_not_called()

    def test_startup_wait_observes_full_stationary_queue_without_sending_commands(self):
        self.info['state'] = 1
        with patch.object(admission.diag, 'read_value', return_value=2):
            admission.wait_for_motion_window(self.arm, self.plan, Mock(), self.state,
                                            0., self.clock, self.sleep)
        self.assertGreaterEqual(self.time, admission.STARTUP_HOLD_S)
        self.assertEqual(self.arm.mock_calls, [])

    def test_startup_queue_loss_aborts_before_collecting_swing(self):
        self.info['state'] = 1
        with self.assertRaisesRegex(RuntimeError, 'Queue or stationary pose changed'):
            admission.wait_for_motion_window(self.arm, self.plan, Mock(), self.state,
                                            0., self.clock, self.sleep)
        self.assertEqual(self.arm.mock_calls, [])

    def test_simulation_resume_transition_is_bounded_and_keeps_queue_checks(self):
        def transient(allowed):
            self.info['state'] = 0 if self.time < .1 else 1
            return self.state(allowed)
        with patch.object(admission.diag, 'read_value', return_value=2):
            admission.wait_for_motion_window(self.arm, self.plan, Mock(), transient,
                                            0., self.clock, self.sleep, allow_resume_transition=True)
        self.assertEqual(self.arm.mock_calls, [])
        self.time = 0.
        self.info['state'] = 0
        with patch.object(admission.diag, 'read_value', return_value=2):
            with self.assertRaisesRegex(TimeoutError, 'Resume transition'):
                admission.wait_for_motion_window(self.arm, self.plan, Mock(), self.state,
                                                0., self.clock, self.sleep, allow_resume_transition=True)
        self.assertLess(self.time, .6)


if __name__ == '__main__':
    unittest.main()
