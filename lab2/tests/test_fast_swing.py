"""Automatic approach, timing rejection and fault handling; no physical robot."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab import fast_swing
from lite6lab.experiments import load_final
from lite6lab.kinematics import transform
from test_lab_session import MotionArm, ReadArm, session_config
from test_hardware_task4 import FakeClock
import robot_lab


def fast_config():
    result = session_config()
    result.update(motion_profile='mode0_fast_swing', reference_frame='robot_base',
                  operator_authorized=True, joint_speed_limit_rad_s=.65,
                  joint_acc_limit_rad_s2=1., tcp_speed_limit_m_s=.25)
    return result


class FastSwingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.swing, cls.reference = load_final()
        cls.address = cls.reference.at(0)
        start = cls.address.copy()
        start[0] -= .1
        cls.planned_start = start
        cls.plan = fast_swing.build_plan(start)

    def test_approach_is_first_and_uses_the_supplied_current_pose(self):
        self.assertTrue(self.plan['passed'], self.plan['failures'])
        np.testing.assert_allclose(self.plan['start_rad'], self.planned_start)
        first = self.plan['segments'][0]
        self.assertEqual(first['stage'], 'approach')
        np.testing.assert_allclose(first['target_rad'], self.address)
        self.assertTrue(all(row['stage'] == 'swing' for row in self.plan['segments'][1:]))
        self.assertLess(len(self.plan['segments']), 20)
        self.assertLessEqual(self.plan['ideal_total_duration_s'], 29.+1e-9)
        self.assertGreaterEqual(self.plan['target_swing_duration_s'], 20.)
        for row in self.plan['segments']:
            self.assertGreaterEqual(row['minimum_clearance_m'], .008)
            self.assertLessEqual(row['tcp_speed_bound_m_s'], .25+1e-10)
        self.assertFalse(self.plan['duration_measured_on_hardware'])

    def test_already_at_address_has_no_approach_command(self):
        plan = fast_swing.build_plan(self.address)
        self.assertTrue(plan['passed'], plan['failures'])
        self.assertTrue(all(row['stage'] == 'swing' for row in plan['segments']))

    def test_current_low_clearance_pose_cannot_be_hidden_by_auto_approach(self):
        current = np.array([-2.32986, .288681, .955108, 2.627669, -.062198, -2.888055])
        plan = fast_swing.build_plan(current)
        self.assertFalse(plan['passed'])
        self.assertIn('approach:clearance', plan['failures'])
        self.assertLess(plan['approach_audit']['minimum_clearance_m'], .008)

    def test_twenty_second_budget_does_not_silently_raise_slow_limits(self):
        plan = fast_swing.build_plan(self.address, speed=.01, acceleration=.02)
        self.assertFalse(plan['passed'])
        self.assertIn('duration_budget', plan['failures'])
        self.assertTrue(all(row['speed_rad_s'] <= .01 for row in plan['segments']))

    def test_invalid_duration_and_speed_are_rejected(self):
        for arguments in ({'duration': 19}, {'duration': 31}, {'total_budget': 31},
                          {'speed': 1.1}, {'acceleration': 1.1}, {'tcp_speed': .3}, {'duration': np.nan}):
            with self.subTest(arguments=arguments), self.assertRaises(ValueError):
                fast_swing.build_plan(self.address, **arguments)

    def test_fast_profile_does_not_modify_the_slow_profile(self):
        with self.assertRaisesRegex(ValueError, 'motion_profile'):
            fast_swing.validate_fast_config(session_config())
        self.assertEqual(fast_swing.validate_fast_config(fast_config())['motion_profile'], 'mode0_fast_swing')
        config = fast_config(); config['T_flange_tcp'] = np.eye(4).tolist()
        fast_swing.validate_fast_config(config)
        config['T_flange_tcp'] = transform(p=[0, 0, .2]).tolist()
        with self.assertRaisesRegex(ValueError, 'TCP frame'):
            fast_swing.validate_fast_config(config)

    def test_live_preflight_rejects_reduced_limits_that_would_slow_the_plan(self):
        arm = ReadArm()
        with self.assertRaisesRegex(RuntimeError, 'would slow'):
            fast_swing.live_preflight(arm, fast_config(), arm.q, .4, .2)
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))

    def test_solo_operator_needs_no_supervisor_or_calibration_record_ids(self):
        config = fast_config()
        for key in ('instructor_authorized', 'calibration_id', 'frame_validation_id',
                    'physical_review_id', 'firmware_compatibility_review_id',
                    'ik_pose_frame', 'ik_frame_verified'):
            config.pop(key, None)
        fast_swing.validate_fast_config(config)
        config['operator_authorized'] = False
        with self.assertRaisesRegex(ValueError, 'operator_authorized'):
            fast_swing.validate_fast_config(config)

    def test_solo_operation_still_requires_actual_operator_checks(self):
        for key in fast_swing.OPERATOR_CHECKS:
            config = fast_config(); config[key] = False
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                fast_swing.validate_fast_config(config)

    def test_confirmation_requires_only_the_operator_and_can_be_declined(self):
        prompts = []
        def decline(prompt):
            prompts.append(prompt)
            return ''
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(RuntimeError, 'declined'):
            fast_swing.confirm_execution(dict(robot_serial='TEST_ONLY', firmware_version='2.7.103'), self.plan, decline)
        self.assertNotIn('Instructor', prompts[0])
        self.assertIn('MOVE TEST_ONLY', prompts[0])

    def test_record_ids_cannot_replace_invalid_frames_or_controller_readback(self):
        for key, value in (('T_world_base', None), ('T_flange_tcp', None),
                           ('controller_world_offset_mm_rad', [1, 0, 0, 0, 0, 0]),
                           ('payload_kg', np.nan), ('payload_cog_mm', [0, np.nan, 0]),
                           ('robot_ip', 'invalid')):
            config = fast_config(); config[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                fast_swing.validate_fast_config(config)

    def test_live_preflight_accepts_reviewed_fast_limits(self):
        arm = ReadArm()
        arm.get_reduced_states = lambda **kw: (0, [1, [0]*6, 250., .65])
        info = fast_swing.live_preflight(arm, fast_config(), arm.q, .4, .2)
        self.assertEqual(info['reduced_states'][0], 1)

    def test_live_preflight_rejects_faults_disabled_reduction_and_changed_start(self):
        for field, value in (('state', 4), ('mode', 1), ('error_code', 31), ('is_simulation_robot', True)):
            arm = ReadArm(); setattr(arm, field, value)
            with self.subTest(field=field), self.assertRaises(RuntimeError):
                fast_swing.live_preflight(arm, fast_config(), arm.q)
        arm = ReadArm(); arm.get_reduced_states = lambda **kw: (0, [0, [0]*6, 250., .65])
        with self.assertRaisesRegex(RuntimeError, 'Reduced mode'):
            fast_swing.live_preflight(arm, fast_config(), arm.q)
        arm = ReadArm()
        with self.assertRaisesRegex(RuntimeError, 'start changed'):
            fast_swing.live_preflight(arm, fast_config(), arm.q+.01)

    def run_mock(self, arm, plan=None, clock=None, preflight=None):
        plan = copy.deepcopy(plan or self.plan)
        clock = clock or FakeClock()
        arm.q = np.array(plan['start_rad'])
        info = dict(robot_serial='TEST_ONLY', firmware_version='2.7.103')
        self.journal = Mock()
        self.journal.base = {}
        with patch.object(fast_swing, 'build_plan', return_value=plan), \
             patch.object(fast_swing, 'live_preflight', side_effect=preflight or [info, info]), \
             contextlib.redirect_stdout(io.StringIO()):
            return fast_swing.execute(arm, fast_config(), self.journal,
                                      input_fn=lambda prompt: 'MOVE TEST_ONLY', clock=clock.now, sleep=clock.sleep)

    def test_success_approaches_before_swing_and_remains_ready(self):
        arm = MotionArm()
        self.run_mock(arm)
        moves = [call for call in arm.calls if isinstance(call, tuple) and call[0] == 'move']
        np.testing.assert_allclose(moves[0][1], self.plan['address_rad'])
        np.testing.assert_allclose(moves[-1][1], self.plan['final_rad'])
        self.assertEqual(arm.state, 2)
        self.assertNotIn(('stop', 4), arm.calls)
        self.assertTrue(all(move[2]['radius'] == -1 for move in moves))
        self.assertNotIn('enable', arm.calls)

    def test_success_can_be_followed_by_a_new_confirmed_run_from_finish(self):
        arm = MotionArm()
        self.run_mock(arm)
        np.testing.assert_allclose(arm.q, self.plan['final_rad'])
        next_plan = fast_swing.build_plan(arm.q)
        self.assertTrue(next_plan['passed'], next_plan['failures'])
        self.run_mock(arm, next_plan)
        moves = [call for call in arm.calls if isinstance(call, tuple) and call[0] == 'move']
        np.testing.assert_allclose(moves[len(self.plan['segments'])][1], next_plan['address_rad'])
        self.assertEqual(arm.state, 2)
        self.assertNotIn(('stop', 4), arm.calls)

    def test_installed_sdk_public_motor_flags_without_connecting(self):
        from xarm.wrapper import XArmAPI
        with patch('socket.socket', side_effect=AssertionError('No network')), \
             contextlib.redirect_stdout(io.StringIO()):
            arm = XArmAPI(do_not_open=True, is_radian=True)
            arm.arm._arm_axis = 6
            arm.arm._arm_motor_enable_states = [1]*6+[0, 0]
            arm.arm._arm_motor_brake_states = [1]*6+[0, 0]
            self.assertFalse(hasattr(arm, 'is_ready'))
            self.assertTrue(fast_swing.motors_ready(arm))
            arm.arm._arm_motor_brake_states[5] = 0
            self.assertFalse(fast_swing.motors_ready(arm))

    def test_disabled_braked_or_unknown_motor_sends_no_motion(self):
        for field in ('motor_enable_states', 'motor_brake_states'):
            for values in ([1]*5+[0, 0, 0], [1]*5+[-1, 0, 0], [1]*5):
                arm = MotionArm()
                setattr(arm, field, values)
                with self.subTest(field=field, values=values), \
                     self.assertRaisesRegex(RuntimeError, 'Motors must be ready'):
                    self.run_mock(arm)
                self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))
                self.assertNotIn('enable', arm.calls)

    def test_rejected_approach_sends_no_enable_or_motion(self):
        plan = copy.deepcopy(self.plan); plan['passed'] = False; plan['failures'] = ['approach:clearance']
        arm = MotionArm()
        with self.assertRaisesRegex(ValueError, 'approach:clearance'):
            self.run_mock(arm, plan)
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))
        self.assertNotIn('enable', arm.calls)

    def test_start_changed_during_confirmation_sends_no_motion(self):
        info = dict(robot_serial='TEST_ONLY', firmware_version='2.7.103')
        arm = MotionArm()
        with self.assertRaisesRegex(RuntimeError, 'changed'):
            self.run_mock(arm, preflight=[info, RuntimeError('Start changed')])
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))

    def test_failed_approach_never_starts_the_swing(self):
        arm = MotionArm(); arm.command_code = 42
        with self.assertRaisesRegex(RuntimeError, 'code 42'):
            self.run_mock(arm)
        moves = [call for call in arm.calls if isinstance(call, tuple) and call[0] == 'move']
        self.assertEqual(len(moves), 1)
        self.assertEqual(arm.calls[-1], ('stop', 4))

    def test_expired_budget_stops_without_continuing_the_swing(self):
        arm = MotionArm(); clock = FakeClock()
        arm.after_command = lambda a: clock.sleep(31)
        with self.assertRaisesRegex(TimeoutError, 'execution budget'):
            self.run_mock(arm, clock=clock)
        self.assertEqual(sum(isinstance(call, tuple) and call[0] == 'move' for call in arm.calls), 1)
        self.assertEqual(arm.calls[-1], ('stop', 4))

    def test_keyboard_interrupt_still_requests_a_stop(self):
        arm = MotionArm()
        def interrupt(_):
            raise KeyboardInterrupt()
        arm.after_command = interrupt
        with self.assertRaises(KeyboardInterrupt):
            self.run_mock(arm)
        self.assertEqual(sum(isinstance(call, tuple) and call[0] == 'move' for call in arm.calls), 1)
        self.assertEqual(arm.calls[-1], ('stop', 4))

    def test_offline_cli_opens_no_socket_and_requires_a_known_start(self):
        with tempfile.TemporaryDirectory() as directory, \
             patch('socket.socket', side_effect=AssertionError('No network')), \
             patch.object(fast_swing, 'build_plan', return_value=self.plan), \
             contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                robot_lab.main(['swing-fast'])
            output = Path(directory)/'plan.json'
            robot_lab.main(['swing-fast', '--start-deg', *map(str, np.rad2deg(self.planned_start)), '--output', str(output)])
            self.assertTrue(json.loads(output.read_text())['automatic_approach'])


if __name__ == '__main__':
    unittest.main()
