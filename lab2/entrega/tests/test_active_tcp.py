import unittest
import json
import tempfile
from pathlib import Path
import numpy as np
from lite6lab.core.kinematics import Kinematics, transform
from lite6lab.robot.active_tcp import POLICY, planning_tcp_cap, review_kinematics, validate_frame, validate_reduced_caps, review_binding


class ActiveTcpTests(unittest.TestCase):
    def config(self):
        return dict(T_flange_tcp=transform(p=[0, 0, .1]).tolist(),
                    active_tcp_policy=POLICY, tcp_speed_limit_m_s=.25,
                    joint_speed_limit_rad_s=.64)

    def test_unreviewed_frame_stays_blocked(self):
        c=self.config(); del c['active_tcp_policy']
        with self.assertRaises(ValueError): validate_frame(c)
        c=self.config(); c['T_flange_tcp'][0][3]=.01
        with self.assertRaises(ValueError): validate_frame(c)

    def test_global_speed_reserve(self):
        c=self.config(); self.assertAlmostEqual(planning_tcp_cap(c), .177424)
        rng=np.random.default_rng(42)
        nominal=Kinematics('mjcf'); active=review_kinematics(c)
        for _ in range(80):
            q=rng.uniform(-1,1,6); v=rng.uniform(-.64,.64,6)
            a=np.linalg.norm(active.jacobian(q)[:3]@v)
            n=np.linalg.norm(nominal.jacobian(q)[:3]@v)
            self.assertLessEqual(a,n+(.25-planning_tcp_cap(c))+1e-12)

    def test_jacobian_matches_finite_difference_at_100mm(self):
        kin=review_kinematics(self.config());q=np.array([.2,.3,.6,.1,-.4,.2])
        np.testing.assert_allclose(kin.jacobian(q),kin.finite_difference_jacobian(q),atol=1e-7)

    def test_legacy_cap_unchanged_and_impossible_budget_rejected(self):
        c=self.config();c['T_flange_tcp']=np.eye(4).tolist();del c['active_tcp_policy']
        self.assertEqual(planning_tcp_cap(c),.25)
        c=self.config();c['tcp_speed_limit_m_s']=.01
        with self.assertRaises(ValueError): planning_tcp_cap(c)

    def test_reduced_readback_must_match_reviewed_limits(self):
        c=self.config()
        r=[1,[],250.,.64577198]
        with self.assertRaises(RuntimeError):validate_reduced_caps(c,r)
        c['reviewed_controller_reduced_caps']=dict(tcp_m_s=.25,joint_rad_s=.64577198)
        validate_reduced_caps(c,r)
        for changed in ([0,[],250.,.64577198], [1,[],500.,.64577198], [1,[],250.,.7]):
            with self.assertRaises(RuntimeError):validate_reduced_caps(c,changed)
        c['joint_speed_limit_rad_s']=.7
        with self.assertRaises(RuntimeError):validate_reduced_caps(c,r)

    def test_old_review_cannot_authorize_new_tcp(self):
        from lite6lab.robot.continuous_swing import load_review
        c=self.config();c.update(payload_kg=.3,payload_cog_mm=[0,0,30],
            controller_world_offset_mm_rad=[0]*6,joint_acc_limit_rad_s2=1.,firmware_version='2.7.1')
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'review.json';path.write_text('{}')
            with self.assertRaisesRegex(ValueError,'must bind'):
                load_review(path,{},c)

    def test_single_raw_acceleration_spike_is_not_hidden_by_positions(self):
        from lite6lab.robot.continuous_swing import load_review
        c=self.config();c.update(payload_kg=.3,payload_cog_mm=[0,0,30],robot_serial='TEST',
            controller_world_offset_mm_rad=[0]*6,joint_acc_limit_rad_s2=1.,firmware_version='2.7.1')
        t=np.linspace(0,1,101);q=np.outer(t,np.full(6,.1));acc=np.zeros_like(q);acc[50,2]=1.01
        plan=dict(address_rad=q[0].tolist(),final_rad=q[-1].tolist(),command_sha256='same',target_swing_duration_s=2.)
        review=dict(source='UFACTORY_STUDIO_SIMULATION',command_sha256='same',robot_serial='TEST',
            firmware_version='2.7.1',active_tcp_binding=review_binding(c),t_s=t.tolist(),q_rad=q.tolist(),
            target_qd_rad_s=np.full_like(q,.1).tolist(),target_qdd_rad_s2=acc.tolist())
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'review.json';path.write_text(json.dumps(review))
            with self.assertRaisesRegex(ValueError,'Unfiltered native'):
                load_review(path,plan,c)
