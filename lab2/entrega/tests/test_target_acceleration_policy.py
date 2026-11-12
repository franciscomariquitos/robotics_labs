import unittest
import json
import tempfile
from pathlib import Path
import numpy as np
from unittest.mock import patch

from lite6lab.robot.target_acceleration import diagnostic_only
from lite6lab.robot.selected_swing import native_realism
from tests import test_smooth_braking_backend as braking_fixtures
from tests.test_golf_backends import IdentityKin


class TargetAccelerationPolicyTests(unittest.TestCase):
    def test_policy_requires_explicit_config_and_simulation_source(self):
        sim = dict(source='UFACTORY_STUDIO_SIMULATION')
        config = dict(simulation_target_acceleration_policy='diagnostic_only')
        self.assertFalse(diagnostic_only(sim, {}))
        self.assertTrue(diagnostic_only(sim, config))
        self.assertFalse(diagnostic_only(dict(source='PHYSICAL_CONTROLLER_FEEDBACK'), config))
        self.assertFalse(diagnostic_only({}, config))
        with self.assertRaises(ValueError):
            diagnostic_only(sim, dict(simulation_target_acceleration_policy='ignore_everything'))

    def fixture(self):
        plan, review, q = braking_fixtures.SmoothBrakingBackendTests().fixture()
        review['source'] = 'UFACTORY_STUDIO_SIMULATION'
        plan['native_phase_criteria']['minimum_allowed_tangential_acceleration_m_s2'] = -.5
        review['target_qdd_rad_s2'][50][0] = -100.
        return plan, review, q

    def test_virtual_peak_is_reported_without_rejecting(self):
        plan, review, q = self.fixture()
        with patch('lite6lab.core.kinematics.Kinematics', IdentityKin):
            with self.assertRaisesRegex(ValueError, 'braking exceeds'):
                native_realism(review, plan, q)
            result = native_realism(review, plan, q, target_acceleration_diagnostic=True)
        self.assertTrue(result['passed'])
        self.assertFalse(result['smooth_braking']['passed'])
        self.assertTrue(result['smooth_braking']['diagnostic_only'])
        self.assertEqual(result['smooth_braking']['minimum_measured_m_s2'], -100.)

    def test_physical_acceleration_is_still_enforced(self):
        plan, review, q = self.fixture()
        review.update(source='PHYSICAL_CONTROLLER_FEEDBACK',
                      actual_qd_rad_s=review['target_qd_rad_s'],
                      actual_qdd_rad_s2=review['target_qdd_rad_s2'])
        with patch('lite6lab.core.kinematics.Kinematics', IdentityKin):
            with self.assertRaisesRegex(ValueError, 'braking exceeds'):
                native_realism(review, plan, q, target_acceleration_diagnostic=True)

    def test_virtual_standstill_still_rejected(self):
        plan, review, q = self.fixture()
        review['target_qd_rad_s'] = [[0.]*6 for _ in q]
        with patch('lite6lab.core.kinematics.Kinematics', IdentityKin):
            with self.assertRaisesRegex(ValueError, 'stands still'):
                native_realism(review, plan, q, target_acceleration_diagnostic=True)

    def test_load_review_skips_only_virtual_acceleration_guard(self):
        from lite6lab.robot.continuous_swing import load_review
        from lite6lab.robot.active_tcp import review_binding
        from tests.test_active_tcp import ActiveTcpTests
        config = ActiveTcpTests().config()
        config.update(payload_kg=.3, payload_cog_mm=[0,0,30], robot_serial='TEST',
                      controller_world_offset_mm_rad=[0]*6, joint_acc_limit_rad_s2=1.,
                      firmware_version='2.7.1', simulation_target_acceleration_policy='diagnostic_only')
        t = np.linspace(0,1,101)
        q = np.outer(t, np.full(6,.1))
        qdd = np.zeros_like(q); qdd[50,2] = 100.
        plan = dict(address_rad=q[0].tolist(), final_rad=q[-1].tolist(),
                    commands=[dict(target_rad=q[-1].tolist())],
                    command_sha256='same', target_swing_duration_s=2.)
        review = dict(source='UFACTORY_STUDIO_SIMULATION', command_sha256='same',
                      robot_serial='TEST', firmware_version='2.7.1',
                      active_tcp_binding=review_binding(config), t_s=t.tolist(), q_rad=q.tolist(),
                      target_qd_rad_s=np.full_like(q,.1).tolist(), target_qdd_rad_s2=qdd.tolist())
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'review.json'
            path.write_text(json.dumps(review))
            # Reaching geometry proves the acceleration guard was bypassed;
            # geometry itself still runs and can reject the trace.
            with patch('lite6lab.robot.continuous_swing.project_trace', side_effect=ValueError('geometry reached')):
                with self.assertRaisesRegex(ValueError, 'geometry reached'):
                    load_review(path, plan, config)
            review['target_qd_rad_s'][50][0] = 2.
            path.write_text(json.dumps(review))
            with self.assertRaisesRegex(ValueError, 'Unfiltered native'):
                load_review(path, plan, config)
            review.update(source='PHYSICAL_CONTROLLER_FEEDBACK',
                          actual_qd_rad_s=np.full_like(q,.1).tolist(), actual_qdd_rad_s2=qdd.tolist())
            path.write_text(json.dumps(review))
            with self.assertRaisesRegex(ValueError, 'Unfiltered native'):
                load_review(path, plan, config)
