"""Reject the nearly constant-speed loophole without any hardware calls."""
import unittest
import json,tempfile
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import patch
import numpy as np
from lite6lab.analysis.positive_acceleration import assess_positive_acceleration,tangential_acceleration
from lite6lab.robot.accelerating_retiming import stable_grid
from lite6lab.robot.golf_candidate import native_realism,require_candidate_limits
from lite6lab.robot.golf_candidate import native_plan

class IdentityKin:
    def jacobian(self,q):return np.column_stack([np.eye(3),np.zeros((3,3))])

class PositiveAccelerationTests(unittest.TestCase):
    def test_native_mean_speed_uses_the_candidate_clock_without_a_twenty_second_slowdown(self):
        curve=SimpleNamespace(duration=10.,parameter_at=lambda x:x,
            path=SimpleNamespace(times=[0.,2.,6.,10.],phase_indices=dict(top=1,passage=2)))
        plan=dict(address_rad=[0.]*6,ball_m=[0.]*3,target_swing_duration_s=20.,commands=[
            dict(target_rad=[.1,0,0,0,0,0],source_time_s=10.,speed_rad_s=.64),
            dict(target_rad=[.3,0,0,0,0,0],source_time_s=20.,speed_rad_s=.64)])
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d);(folder/'servo-targets.json').write_text(json.dumps(dict(minimum_downswing_acceleration_m_s2=.02)))
            with patch('lite6lab.robot.golf_candidate.load',return_value=(None,curve,{})),patch('lite6lab.robot.continuous_swing.build_plan',return_value=plan):
                actual=native_plan([0.]*6,duration=20.,folder=folder)
        self.assertAlmostEqual(actual['commands'][0]['speed_rad_s'],.02)
        self.assertAlmostEqual(actual['commands'][1]['speed_rad_s'],.04)
        self.assertEqual(actual['native_clock_reference_duration_s'],10.)
        self.assertEqual(actual['native_phase_criteria']['reference_minimum_tangential_acceleration_m_s2'],.02)
    def test_legacy_limits_remain_and_linux_opt_in_never_exceeds_manufacturer_ranges(self):
        from tests.test_fast_swing import fast_config
        from lite6lab.robot.fast_swing import validate_fast_config
        config=fast_config();config.update(joint_speed_limit_rad_s=2.,joint_acc_limit_rad_s2=4.,tcp_speed_limit_m_s=.5)
        with self.assertRaisesRegex(ValueError,'Invalid fast profile'):validate_fast_config(config)
        validate_fast_config(config,nominal_joint_limits=True)
        config['joint_speed_limit_rad_s']=3.2
        with self.assertRaisesRegex(ValueError,'Invalid fast profile'):validate_fast_config(config,nominal_joint_limits=True)

    def test_nominal_limit_table_is_rejected_by_saved_low_speed_configuration(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'servo-targets.json').write_text(json.dumps(dict(limits=dict(joint_speed=np.pi,acceleration=4.,tcp_speed=.5))))
            config=dict(joint_speed_limit_rad_s=.64,joint_acc_limit_rad_s2=1.,tcp_speed_limit_m_s=.5)
            with self.assertRaisesRegex(ValueError,'No controller limits are changed'):require_candidate_limits(p,config)

    def test_native_review_does_not_approve_constant_speed_as_acceleration(self):
        from tests.test_golf_backends import GolfBackendTests
        plan,review,q=GolfBackendTests().phase_fixture()
        plan['native_phase_criteria']['minimum_tangential_acceleration_m_s2']=.01
        review['target_qdd_rad_s2']=np.zeros_like(q).tolist()
        with patch('lite6lab.core.kinematics.Kinematics',return_value=IdentityKin()):
            with self.assertRaisesRegex(ValueError,'positive acceleration'):native_realism(review,plan,q)
            a=np.zeros_like(q);a[:,0]=.05;review['target_qdd_rad_s2']=a.tolist()
            self.assertTrue(native_realism(review,plan,q)['positive_acceleration']['passed'])

    def test_nearly_duplicate_clock_knots_are_coalesced(self):
        a=stable_grid(np.r_[np.linspace(0,11.85,41),np.linspace(0,11.85,4001)])
        self.assertEqual(len(a),4001)
        self.assertGreater(np.diff(a).min(),.0029)

    def test_old_nearly_flat_profile_fails_meaningful_acceleration(self):
        self.assertFalse(assess_positive_acceleration(np.full(100,6.39e-5),.01)['passed'])
        self.assertFalse(assess_positive_acceleration(np.zeros(100),.01)['passed'])

    def test_velocity_and_acceleration_agree_on_a_positive_ramp(self):
        q=np.zeros((20,6));qd=q.copy();qdd=q.copy();qd[:,0]=np.linspace(.1,.2,20);qdd[:,0]=.02
        measured=tangential_acceleration(IdentityKin(),q,qd,qdd)
        self.assertTrue(assess_positive_acceleration(measured,.01)['passed'])
        np.testing.assert_allclose(measured,.02)

    def test_sideways_acceleration_cannot_be_counted_as_speed_increase(self):
        q=np.zeros((20,6));qd=q.copy();qdd=q.copy();qd[:,0]=.2;qdd[:,1]=2.
        self.assertFalse(assess_positive_acceleration(tangential_acceleration(IdentityKin(),q,qd,qdd),.01)['passed'])

    def test_single_raw_braking_sample_is_not_smoothed_away(self):
        a=np.full(100,.02);a[50]=-.001
        self.assertFalse(assess_positive_acceleration(a,.01)['passed'])

if __name__=='__main__':unittest.main()
