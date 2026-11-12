"""Stopped physical commissioning tests use synthetic protocol objects only."""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

SPEC = importlib.util.spec_from_file_location('physical_slow_swing', Path(__file__).resolve().parents[2]/'research/tools/physical_slow_swing.py')
trial = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(trial)


class SlowPathTests(unittest.TestCase):
    def setUp(self):
        self.q = [0.]*6
        self.time = 0.
        self.arm = Mock(is_simulation_robot=False)
        self.arm.set_servo_angle.side_effect = self.move
        self.arm.set_state.return_value = 0
        rows = [dict(target_rad=[x,0,0,0,0,0], speed_rad_s=.1, acceleration_rad_s2=.1,
                     tcp_speed_bound_m_s=.02, ideal_duration_s=1., failures=[]) for x in (.01,.02)]
        self.plan = dict(test='synthetic fixture', start_rad=[0.]*6, final_rad=[.02,0,0,0,0,0],
                         ball_m=[.3,0,.1], segments=rows, ideal_duration_s=2., minimum_model_clearance_m=.02)

    def move(self, **kw):
        self.q = kw['angle']
        return 0

    def clock(self):
        self.time += .02
        return self.time

    def invoke(self, confirm=True, collision=False):
        with patch.object(trial.fast_swing, 'live_preflight', return_value=dict(robot_serial='TEST')), \
             patch.object(trial.diag, 'snapshot', side_effect=lambda _: dict(
                 q_measured_rad=self.q, state=2, mode=0, error_code=0, warning_code=0)), \
             patch.object(trial.diag, 'read_value', return_value=0), \
             patch.object(trial, 'make_model'), patch.object(trial.mujoco, 'MjData'), \
             patch.object(trial, 'set_configuration'), patch.object(trial, 'CollisionAudit') as audit:
            audit.return_value.measure.return_value = (.02, None, ['contact'] if collision else [])
            return trial.execute_trial(self.arm, {}, self.plan, Mock(),
                input_fn=lambda _: 'SLOW PATH TEST' if confirm else '',
                clock=self.clock, sleep=lambda _: None)

    def test_stopped_targets_never_enable_or_resume_and_use_bounded_limits(self):
        self.invoke()
        self.assertEqual(self.arm.set_servo_angle.call_count, 2)
        for call in self.arm.set_servo_angle.call_args_list:
            self.assertEqual(call.kwargs['radius'], -1)
            self.assertEqual(call.kwargs['speed'], .1)
            self.assertEqual(call.kwargs['mvacc'], .1)
        self.arm.set_state.assert_not_called()
        self.arm.motion_enable.assert_not_called()

    def test_refusal_or_overspeed_sends_no_target(self):
        with self.assertRaises(RuntimeError):
            self.invoke(confirm=False)
        self.arm.set_servo_angle.assert_not_called()
        self.plan['segments'][0]['speed_rad_s'] = .2
        with self.assertRaises(ValueError):
            self.invoke()
        self.arm.set_servo_angle.assert_not_called()

    def test_collision_after_start_stops_without_next_target(self):
        with self.assertRaises(RuntimeError):
            self.invoke(collision=True)
        self.arm.set_servo_angle.assert_called_once()
        self.arm.set_state.assert_called_once_with(4)

    def test_preflight_rejection_never_sends_targets(self):
        with patch.object(trial.fast_swing, 'live_preflight', side_effect=RuntimeError('Sim or invalid setup')):
            with self.assertRaises(RuntimeError):
                trial.execute_trial(self.arm, {}, self.plan, Mock())
        self.arm.set_servo_angle.assert_not_called()

    def test_acknowledgement_failure_stops_and_never_retries(self):
        self.arm.set_servo_angle.side_effect = None
        self.arm.set_servo_angle.return_value = 1
        with self.assertRaises(RuntimeError):
            self.invoke()
        self.arm.set_servo_angle.assert_called_once()
        self.arm.set_state.assert_called_once_with(4)
