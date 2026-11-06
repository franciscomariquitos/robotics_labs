"""Explicit loading/release/rewrap phases and a folded, below-wrist finish."""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.golf_release import build_release_variants, release_metrics
from lite6lab.kinematics import Kinematics


class GolfReleaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch('socket.socket', side_effect=AssertionError('No network')):
            _, cls.variants = build_release_variants()

    def test_wrist_loads_releases_and_rewraps_instead_of_staying_fixed(self):
        plan = self.variants[1]['plan']
        wrist = np.rad2deg(plan.points[:, 5])
        self.assertGreater(wrist[4], wrist[0]+60)
        self.assertLess(wrist[9], wrist[4]-100)
        self.assertGreater(wrist[-1], wrist[9]+130)
        np.testing.assert_allclose(plan.at([0, plan.duration], 1), 0, atol=1e-12)

    def test_finish_is_behind_head_level_and_below_wrist_centre(self):
        old, new = [release_metrics(case['plan']) for case in self.variants[:2]]
        self.assertFalse(old['folded_finish'])
        self.assertTrue(new['folded_finish'])
        self.assertLess(new['finish_relative_head_height_m'], 0)

    def test_same_ball_region_position_with_a_deliberate_orientation_change(self):
        kin = Kinematics('mjcf')
        old, new = [case['plan'] for case in self.variants[:2]]
        np.testing.assert_allclose(kin.fk(new.points[8])[:3, 3], kin.fk(old.points[8])[:3, 3], atol=1e-8)
        self.assertGreater(np.linalg.norm(kin.fk(new.points[8])[:3, :3]-kin.fk(old.points[8])[:3, :3]), .1)

    def test_faster_study_preserves_geometry_and_has_separate_offline_limits(self):
        normal, faster = self.variants[1:]
        np.testing.assert_allclose(normal['plan'].points, faster['plan'].points)
        np.testing.assert_allclose(normal['plan'].times*.82, faster['plan'].times)
        self.assertGreater(faster['limits'].joint_speed, normal['limits'].joint_speed)


if __name__ == '__main__':
    unittest.main()
