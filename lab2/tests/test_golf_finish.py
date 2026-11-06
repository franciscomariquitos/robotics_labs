"""Golf finish rotates the base and raises/folds the arm, retaining wrist direction."""
import copy
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.golf_finish import build_finish_variants, finish_metrics
from lite6lab.swing_tuning import load_profile, tuning_metrics, validate_profile


class GolfFinishTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch('socket.socket', side_effect=AssertionError('Offline only')):
            cls.input = load_profile()
            cls.original = copy.deepcopy(cls.input)
            cls.cases = build_finish_variants(cls.input)

    def test_three_distinct_finishes_retain_ball_pose_and_positive_wrist_sequence(self):
        old = self.cases[0]['plan']
        for case in self.cases[1:]:
            plan = case['plan']
            validate_profile(case['profile'])
            np.testing.assert_allclose(plan.points[:8], old.points[:8], atol=1e-12)
            np.testing.assert_allclose(plan.times[:8], old.times[:8], atol=1e-12)
            wrist = tuning_metrics(plan)
            self.assertTrue(wrist['wrist_direction_consistent'])
            self.assertAlmostEqual(wrist['downswing_j6_turn_deg'], 90.)
        self.assertEqual(len({round(finish_metrics(c['plan'])['base_finish_deg']) for c in self.cases[1:]}), 3)
        self.assertEqual(self.input, self.original)

    def test_raised_hands_and_backwards_tool_replace_horizontal_shoulder_only_finish(self):
        old = finish_metrics(self.cases[0]['plan'])
        self.assertFalse(old['raised_wrapped_finish'])
        for case in self.cases[1:]:
            m = finish_metrics(case['plan'])
            self.assertTrue(m['raised_wrapped_finish'])
            self.assertGreater(m['elbow_height_m'], old['elbow_height_m']+.15)
            self.assertGreater(m['base_finish_deg'], old['base_finish_deg']+90)
            self.assertGreater(m['gripper_behind_head_plane_m'], .10)
            self.assertGreater(m['visual_shaft_tip_behind_m'], .30)
            self.assertLess(abs(m['gripper_relative_head_height_m']), .02)

    def test_picked_finish_settles_without_joint_velocity_or_acceleration_jump(self):
        plan = self.cases[-1]['plan']
        for derivative in [1, 2]:
            np.testing.assert_allclose(plan.at([0, plan.duration], derivative), 0, atol=1e-12)
        for t in plan.times[1:-1]:
            for derivative in range(3):
                np.testing.assert_allclose(plan.at(t-1e-7, derivative), plan.at(t+1e-7, derivative), atol=1e-6)


if __name__ == '__main__':
    unittest.main()
