"""Editable angles must drive the actual pose and reverse the rejected wrist direction."""
import copy
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.swing_tuning import load_profile, TunedSwing, tuning_metrics, validate_profile
from lite6lab.kinematics import Kinematics, rz


class SwingTuningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch('socket.socket', side_effect=AssertionError('Offline only')):
            cls.profile = load_profile()
            cls.plan = TunedSwing(cls.profile)

    def test_real_positive_wrist_rotation_and_upper_arm_behind_shoulder(self):
        m = tuning_metrics(self.plan)
        self.assertAlmostEqual(m['downswing_j6_turn_deg'], 90.)
        self.assertGreater(m['downswing_j6_velocity_min_deg_s'], 0.)
        self.assertGreater(m['finish_upper_arm_back_m'], .18)
        self.assertLess(m['max_base_after_ball_deg'], 50.)

    def test_editing_json_changes_joint_and_tool_pose_without_hidden_offsets(self):
        profile = copy.deepcopy(self.profile)
        ball = self.plan.phase_indices['passage']
        profile['poses'][ball]['joints_deg'][5] += 15.
        changed = TunedSwing(profile)
        np.testing.assert_allclose(np.rad2deg(changed.at(changed.times)),
            [p['joints_deg'] for p in profile['poses']], atol=1e-10)
        kin = Kinematics('mjcf')
        a, b = kin.fk(self.plan.points[ball]), kin.fk(changed.points[ball])
        np.testing.assert_allclose(b[:3, 3], a[:3, 3], atol=1e-12)
        np.testing.assert_allclose(b[:3, :3], a[:3, :3]@rz(np.deg2rad(15)), atol=1e-12)
        profile['poses'][-1]['joints_deg'][1] = -40.
        self.assertLess(tuning_metrics(TunedSwing(profile))['finish_upper_arm_back_m'],
            tuning_metrics(self.plan)['finish_upper_arm_back_m']-.05)

    def test_c2_interpolation_rest_and_duration_scaling(self):
        p = self.plan
        for derivative in [1, 2]:
            np.testing.assert_allclose(p.at([0, p.duration], derivative), 0, atol=1e-12)
        for t in p.times[1:-1]:
            for derivative in range(3):
                np.testing.assert_allclose(p.at(t-1e-7, derivative), p.at(t+1e-7, derivative), atol=1e-6)
        profile = copy.deepcopy(self.profile)
        profile['duration_s'] *= 1.2
        slower = TunedSwing(profile)
        t = np.linspace(0, p.duration, 41)
        for derivative in range(4):
            np.testing.assert_allclose(slower.at(t*1.2, derivative)*1.2**derivative,
                p.at(t, derivative), atol=1e-10)

    def test_invalid_profiles_are_rejected(self):
        for mutate in [lambda p: p.update(duration_s=float('nan')),
                       lambda p: p['poses'][2].update(percent=p['poses'][1]['percent']),
                       lambda p: p['poses'][0]['joints_deg'].__setitem__(0, 500),
                       lambda p: p['poses'][4].update(id='missing_top')]:
            profile = copy.deepcopy(self.profile)
            mutate(profile)
            with self.assertRaises(ValueError):
                validate_profile(profile)


if __name__ == '__main__':
    unittest.main()
