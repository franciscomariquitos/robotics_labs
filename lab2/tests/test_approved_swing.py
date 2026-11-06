"""Selected reference integrity and the complete mode-0 path, without sockets."""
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
from lite6lab import approved_swing, fast_swing
from test_fast_swing import fast_config
from test_lab_session import MotionArm
from test_hardware_task4 import FakeClock
import golf
import robot_lab


class ApprovedSwingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch('socket.socket', side_effect=AssertionError('Offline only')):
            cls.reference, cls.metadata = approved_swing.load_approved()
            cls.swing, cls.path = cls.reference
            cls.plan = fast_swing.build_plan(cls.path.at(0), reference=cls.reference, nodes=5)

    def test_approved_curve_matches_the_recorded_dynamic_reference(self):
        with np.load(LAB/'approved/motion.npz') as data:
            np.testing.assert_allclose(self.path.at(data['t']), data['q_ref'], atol=1e-12)
        self.assertAlmostEqual(self.path.duration, 11.85)
        self.assertFalse(self.metadata['reference_hardware_qualified'])
        self.assertEqual(self.metadata['source'], 'APPROVED_SIMULATION_REFERENCE')

    def test_mode0_plan_uses_approved_finish_and_checks_its_different_segments(self):
        self.assertTrue(self.plan['passed'], self.plan['failures'])
        np.testing.assert_allclose(self.plan['final_rad'], self.path.at(self.path.duration))
        self.assertFalse(self.plan['baseline_time_law_preserved'])
        self.assertAlmostEqual(self.plan['ideal_total_duration_s'], 25.)
        for row in self.plan['segments']:
            self.assertGreaterEqual(row['minimum_clearance_m'], .008)
            self.assertLessEqual(row['tcp_speed_bound_m_s'], .25)

    def test_edited_profile_is_rejected_before_connecting(self):
        with tempfile.TemporaryDirectory() as directory:
            changed = Path(directory)/'changed.json'
            config = json.loads(approved_swing.DEFAULT_PROFILE.read_text())
            config['duration_s'] = 12.
            changed.write_text(json.dumps(config))
            with patch.object(robot_lab.diag, 'connect_readonly') as connect, \
                 self.assertRaisesRegex(ValueError, 'differs from the approved'):
                robot_lab.main(['swing-fast', '--trajectory', str(changed), '--connect',
                                '--ip', '192.0.2.1', '--output', str(Path(directory)/'log.jsonl')])
            connect.assert_not_called()

    def test_approved_finish_has_an_audited_wrist_first_approach_within_budget(self):
        plan = fast_swing.build_plan(self.path.at(self.path.duration), reference=self.reference,
            nodes=5, speed=.6457718014717102)
        self.assertTrue(plan['passed'], plan['failures'])
        self.assertEqual(plan['approach_route'], 'wrist_first')
        self.assertLess(plan['direct_approach_audit']['minimum_clearance_m'], .008)
        approach = [row for row in plan['segments'] if row['stage'] == 'approach']
        self.assertEqual(len(approach), 2)
        initial = self.path.at(self.path.duration)
        prepared = np.array(approach[0]['target_rad'])
        np.testing.assert_allclose(np.delete(prepared, 4), np.delete(initial, 4))
        self.assertGreaterEqual(plan['approach_audit']['minimum_clearance_m'], .008)
        self.assertLessEqual(plan['ideal_total_duration_s'], 29.+1e-9)
        # A wrist waypoint cannot hide an unsafe endpoint or relax a gate.
        self.assertTrue(all(not row['failures'] for row in approach))

    def test_changed_evidence_or_curve_code_fails_integrity(self):
        manifest = json.loads(approved_swing.MANIFEST.read_text())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'manifest.json'
            for name in ('approved/motion.npz', 'lite6lab/swing_profile.py'):
                damaged = copy.deepcopy(manifest)
                damaged['files'][name] = '0'*64
                path.write_text(json.dumps(damaged))
                with self.subTest(name=name), patch.object(approved_swing, 'MANIFEST', path), \
                     self.assertRaisesRegex(ValueError, 'integrity check failed'):
                    approved_swing.load_approved()

    def test_fake_controller_reaches_approved_finish_and_records_reference_identity(self):
        arm, clock, journal = MotionArm(), FakeClock(), Mock()
        journal.base = {}
        arm.q = self.path.at(0).copy()
        info = dict(robot_serial='TEST_ONLY', firmware_version='2.7.103')
        with patch('socket.socket', side_effect=AssertionError('Offline only')), \
             patch.object(fast_swing, 'build_plan', return_value=copy.deepcopy(self.plan)) as build, \
             patch.object(fast_swing, 'live_preflight', return_value=info), \
             contextlib.redirect_stdout(io.StringIO()):
            result = fast_swing.execute(arm, fast_config(), journal, reference=self.reference,
                reference_metadata=self.metadata, nodes=5, input_fn=lambda _: 'MOVE TEST_ONLY',
                clock=clock.now, sleep=clock.sleep)
        self.assertIs(build.call_args.kwargs['reference'], self.reference)
        self.assertEqual(result['reference_sha256'], self.metadata['reference_sha256'])
        np.testing.assert_allclose(arm.q, self.path.at(self.path.duration))
        self.assertNotIn(('stop', 4), arm.calls)

    def test_launcher_routes_only_the_approved_reference_and_propagates_rejection(self):
        with patch.object(robot_lab, 'main', return_value={'passed': False}) as run, \
             contextlib.redirect_stdout(io.StringIO()):
            status = golf.main(['plan', '--start-deg', '0', '0', '0', '0', '0', '0'])
        self.assertEqual(status, 1)
        arguments = run.call_args.args[0]
        self.assertEqual(arguments[arguments.index('--trajectory')+1], str(approved_swing.DEFAULT_PROFILE))
        self.assertNotIn('--connect', arguments)
        self.assertNotIn('--execute', arguments)

    def test_run_needs_explicit_motion_flags_and_preview_cannot_connect(self):
        for arguments in (['run'], ['run', '--connect'], ['preview', '--connect'],
                          ['plan', '--execute'], ['check', '--enable'], ['plan', '--connect',
                           '--start-deg', '0', '0', '0', '0', '0', '0']):
            with self.subTest(arguments=arguments), patch.object(robot_lab, 'main') as run, \
                 contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                golf.main(arguments)
            run.assert_not_called()


if __name__ == '__main__':
    unittest.main()
