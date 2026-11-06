"""Buffered native blending, atomic queue admission and mandatory fluidity.

All controller behavior and review responses below are synthetic protocol
fixtures. No fixture is exported or represented as a real Studio/robot trial.
"""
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

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from lite6lab import continuous_swing as continuous
from lite6lab import native_capture
from lite6lab.approved_swing import load_approved
from test_fast_swing import fast_config
from test_lab_session import ReadArm
from test_hardware_task4 import FakeClock
import golf
import robot_lab


class BufferedArm(ReadArm):
    """A queue that only starts after resume and plays a synthetic reference."""
    def __init__(self, plan, curve, clock):
        super().__init__()
        self.plan, self.curve, self.clock = plan, curve, clock
        self.q = np.array(plan['address_rad'])
        self.queue = []; self.started = None
        self.reject_at = self.drop_at = None
        self.fault_at = None; self.stop_code = 0
        self.admission_delay = 0.

    def update(self):
        if self.started is not None and self.state not in (3, 4):
            elapsed = self.clock.now()-self.started
            self.q = self.curve.at(min(elapsed, self.curve.duration))
            self.state = 2 if elapsed >= self.curve.duration else 1
            if self.fault_at is not None and elapsed >= self.fault_at:
                self.error_code = 31; self.state = 4

    def get_servo_angle(self, **kwargs):
        self.update()
        return 0, self.q.tolist()

    def get_state(self):
        self.update()
        return 0, self.state

    def get_cmdnum(self):
        self.update()
        if self.state == 3:
            return 0, len(self.queue)-(1 if self.drop_at == len(self.queue) else 0)
        if self.started is None or self.state in (2, 4):
            return 0, 0
        elapsed = self.clock.now()-self.started
        return 0, sum(row['source_time_s'] > elapsed for row in self.plan['commands'])

    def set_servo_angle(self, angle, **kwargs):
        self.calls.append(('move', angle, kwargs))
        if self.state != 3:
            raise AssertionError('Every swing command must be preloaded while stationary')
        if self.reject_at == len(self.queue):
            return 42
        self.queue.append((angle, kwargs))
        self.clock.sleep(self.admission_delay)
        return 0

    def set_state(self, state):
        self.calls.append(('state', state))
        if state == 0:
            if self.state != 3 or len(self.queue) != len(self.plan['commands']):
                raise AssertionError('Resume without the complete owned queue')
            self.started = self.clock.now(); self.state = 1
        else:
            self.state = state
        if state == 4:
            self.queue.clear()
            return self.stop_code
        return 0


class ContinuousSwingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch('socket.socket', side_effect=AssertionError('Offline only')):
            cls.reference, cls.metadata = load_approved()
            cls.swing, cls.path = cls.reference
            cls.plan = continuous.build_plan(cls.path.at(0), reference=cls.reference)
            cls.curve = continuous.ScaledReference(cls.path, 25.)
            cls.t = np.linspace(0., 25., 2501)
            cls.q = cls.curve.at(cls.t)
            cls.review = dict(source='SYNTHETIC_UNIT_TEST_ONLY', sha256='fixture-only',
                             max_tcp_speed_m_s=.20)

    def test_native_plan_contains_positive_blends_and_only_one_final_stop(self):
        p = self.plan
        self.assertTrue(p['passed'], p['failures'])
        self.assertFalse(p['execution_ready'])
        self.assertTrue(p['fluidity_required'])
        self.assertLessEqual(len(p['commands']), continuous.MAX_QUEUE)
        self.assertEqual(p['intermediate_settling_waits'], 0)
        self.assertTrue(all(row['radius_mm'] > 0 for row in p['commands'][:-1]))
        self.assertEqual(p['commands'][-1]['radius_mm'], -1)
        self.assertTrue(all(row['speed_rad_s'] > 0 for row in p['commands']))
        times = np.array([row['source_time_s'] for row in p['commands']])
        actual = np.array([row['target_rad'] for row in p['commands']])
        np.testing.assert_allclose(actual, self.curve.at(times), atol=1e-12)
        self.assertTrue(continuous.assess_fluidity(self.t, self.q)['passed'])
        self.assertLessEqual(p['reference_audit']['max_joint_speed_rad_s'], .65)
        self.assertLessEqual(p['reference_audit']['max_tcp_speed_m_s'], .25)

    def test_digest_detects_changes_to_blending_or_the_native_targets(self):
        for key in ('radius_mm', 'speed_rad_s'):
            changed = copy.deepcopy(self.plan)
            changed['commands'][10][key] *= 1.1
            self.assertNotEqual(continuous.command_digest(changed), self.plan['command_sha256'])

    def test_sustained_dwell_is_rejected_but_a_single_reversal_is_allowed(self):
        t = np.linspace(0, 2, 201)
        q = np.zeros((len(t), 6)); q[:, 0] = (t-1)**2
        self.assertTrue(continuous.assess_fluidity(t, q)['passed'])
        q[(t >= .8) & (t <= 1.2)] = q[80]
        self.assertFalse(continuous.assess_fluidity(t, q)['passed'])
        with self.assertRaises(ValueError):
            continuous.assess_fluidity([0., 0., 1.], np.zeros((3, 6)))

    def invoke(self, arm, input_fn=lambda _: 'MOVE TEST_ONLY'):
        journal = Mock(); journal.base = {}
        info = dict(robot_serial='TEST_ONLY', firmware_version='2.7.103')
        with patch.object(continuous, 'build_plan', return_value=copy.deepcopy(self.plan)), \
             patch.object(continuous, 'load_review', return_value=(self.review, (self.t, self.q))), \
             patch.object(continuous.fast_swing, 'live_preflight', return_value=info), \
             patch('socket.socket', side_effect=AssertionError('Offline only')), \
             contextlib.redirect_stdout(io.StringIO()):
            result = continuous.execute(arm, fast_config(), journal, reference=self.reference,
                reference_metadata=self.metadata, review_path='mock-review-only.json',
                input_fn=input_fn, clock=arm.clock.now, sleep=arm.clock.sleep)
        return result, journal

    def test_all_targets_are_queued_before_one_resume_and_no_host_wait_occurs_between_them(self):
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        result, journal = self.invoke(arm)
        resume = arm.calls.index(('state', 0))
        moves = [(i, call) for i, call in enumerate(arm.calls) if isinstance(call, tuple) and call[0] == 'move']
        self.assertEqual(len(moves), len(self.plan['commands']))
        self.assertTrue(all(index < resume for index, _ in moves))
        self.assertTrue(all(call[2]['wait'] is False for _, call in moves))
        self.assertTrue(all(call[2]['radius'] > 0 for _, call in moves[:-1]))
        self.assertEqual(sum(call == ('state', 0) for call in arm.calls), 1)
        self.assertNotIn(('state', 4), arm.calls)
        self.assertTrue(result['measured_fluidity']['passed'])
        np.testing.assert_allclose(arm.q, self.path.at(self.path.duration), atol=1e-10)
        events = [call.args[0] for call in journal.write.call_args_list]
        self.assertIn('whole_swing_preloaded', events)
        self.assertIn('completed_continuous_swing', events)

    def test_failed_admission_or_missing_queue_entry_never_resumes(self):
        for field in ('reject_at', 'drop_at'):
            arm = BufferedArm(self.plan, self.curve, FakeClock()); setattr(arm, field, 2)
            with self.subTest(field=field), self.assertRaises(RuntimeError):
                self.invoke(arm)
            self.assertNotIn(('state', 0), arm.calls)
            self.assertEqual(arm.calls[-1], ('state', 4))
            self.assertFalse(arm.queue)

    def test_timeout_during_stationary_preload_discards_queue_without_starting(self):
        arm = BufferedArm(self.plan, self.curve, FakeClock()); arm.admission_delay = .1
        with self.assertRaises(TimeoutError):
            self.invoke(arm)
        self.assertNotIn(('state', 0), arm.calls)
        self.assertEqual(arm.calls[-1], ('state', 4))

    def test_fault_during_playback_stops_and_does_not_resume_or_retry(self):
        arm = BufferedArm(self.plan, self.curve, FakeClock()); arm.fault_at = 1.
        with self.assertRaisesRegex(RuntimeError, 'Fault'):
            self.invoke(arm)
        self.assertEqual(arm.calls[-1], ('state', 4))
        self.assertEqual(sum(call == ('state', 0) for call in arm.calls), 1)

    def test_operator_refusal_and_missing_review_send_no_pause_or_motion(self):
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        with self.assertRaisesRegex(RuntimeError, 'declined'):
            self.invoke(arm, input_fn=lambda _: '')
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))

    def test_old_firmware_cannot_silently_dispatch_blends_as_stopped_moves(self):
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        config = fast_config(); config['firmware_version'] = '1.5.19'
        with self.assertRaisesRegex(ValueError, 'stopped fallback is forbidden'):
            continuous.execute(arm, config, Mock(), review_path='not-read.json')
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))
        config['firmware_version'] = '6,9,LI1006,DL1000,v2.7.1'
        continuous.require_native_firmware(config)
        with self.assertRaisesRegex(ValueError, '--review'):
            continuous.execute(arm, fast_config(), Mock())
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))

    def test_review_rejects_model_only_data_changed_commands_and_stopped_traces(self):
        fixture = dict(source='MUJOCO_SIMULATION_ONLY', command_sha256=self.plan['command_sha256'],
            robot_serial='TEST_ONLY', firmware_version='2.7.103', t_s=self.t.tolist(), q_rad=self.q.tolist())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'mock-only.json'
            path.write_text(json.dumps(fixture))
            with self.assertRaisesRegex(ValueError, 'MuJoCo'):
                continuous.load_review(path, self.plan, fast_config())
            fixture.update(source='UFACTORY_STUDIO_SIMULATION', command_sha256='wrong')
            path.write_text(json.dumps(fixture))
            with self.assertRaisesRegex(ValueError, 'different commands'):
                continuous.load_review(path, self.plan, fast_config())
            fixture['command_sha256'] = self.plan['command_sha256']
            fixture['q_rad'][1000:1050] = [fixture['q_rad'][1000]]*50
            path.write_text(json.dumps(fixture))
            with self.assertRaisesRegex(ValueError, 'standstill'):
                continuous.load_review(path, self.plan, fast_config())

    def test_protocol_fixture_exercises_native_trace_geometry_and_limits_audit(self):
        # A mock of the Studio export format, generated from a known curve ONLY
        # for this unit test. It is never offered as native-controller evidence.
        fixture = dict(source='UFACTORY_STUDIO_SIMULATION', command_sha256=self.plan['command_sha256'],
            robot_serial='TEST_ONLY', firmware_version='2.7.103', t_s=self.t.tolist(), q_rad=self.q.tolist())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'synthetic-protocol-fixture.json'
            path.write_text(json.dumps(fixture))
            audit, trace = continuous.load_review(path, self.plan, fast_config())
        self.assertTrue(audit['native_geometry_verified'])
        self.assertTrue(audit['fluidity']['passed'])
        self.assertGreaterEqual(audit['minimum_clearance_m'], .008)
        np.testing.assert_allclose(trace[1], self.q)

    def test_launcher_selects_continuous_and_refuses_an_unreviewed_live_run(self):
        with patch.object(robot_lab, 'main', return_value=self.plan) as run, contextlib.redirect_stdout(io.StringIO()):
            golf.main(['plan', '--start-deg', *map(str, np.rad2deg(self.path.at(0)))])
        self.assertEqual(run.call_args.args[0][0], 'swing-continuous')
        with patch.object(robot_lab.diag, 'connect_readonly') as connect, \
             contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            golf.main(['run', '--connect', '--execute'])
        connect.assert_not_called()

    def test_studio_capture_refuses_a_physical_robot_before_any_state_or_motion_command(self):
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        with tempfile.TemporaryDirectory() as directory, \
             self.assertRaisesRegex(RuntimeError, 'physical motion is forbidden'):
            native_capture.capture(arm, fast_config(), self.plan, Path(directory)/'review.json', Mock())
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))

    def test_studio_capture_records_native_protocol_samples_without_changing_simulation_flag(self):
        arm = BufferedArm(self.plan, self.curve, FakeClock()); arm.is_simulation_robot = True
        journal = Mock(); journal.base = {}
        with tempfile.TemporaryDirectory() as directory, \
             patch.object(native_capture, 'load_review', return_value=(self.review, (self.t, self.q))), \
             contextlib.redirect_stdout(io.StringIO()):
            path = Path(directory)/'mock-controller-protocol-only.json'
            native_capture.capture(arm, fast_config(), self.plan, path, journal,
                input_fn=lambda _: 'SIMULATE TEST_ONLY', clock=arm.clock.now, sleep=arm.clock.sleep)
            recorded = json.loads(path.read_text())
        self.assertEqual(recorded['source'], 'UFACTORY_STUDIO_SIMULATION')
        self.assertEqual(recorded['command_sha256'], self.plan['command_sha256'])
        self.assertFalse(recorded['physical_motion'])
        self.assertGreater(len(recorded['t_s']), 101)
        self.assertTrue(np.all(np.diff(recorded['t_s']) > 0))
        self.assertTrue(arm.is_simulation_robot)
        self.assertEqual(sum(call == ('state', 0) for call in arm.calls), 1)


if __name__ == '__main__':
    unittest.main()
