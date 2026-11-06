"""Refinement preserves passage, continuous motion and explicit offline limits."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.golf_refinement import build_variants, specification
from lite6lab.fluidity_preview import PreviewLimits
from lite6lab.kinematics import Kinematics


class GolfRefinementTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch('socket.socket', side_effect=AssertionError('No network')):
            _, cls.variants = build_variants()

    def test_address_and_ball_passage_are_preserved(self):
        baseline = self.variants[0]['plan']
        for case in self.variants[1:]:
            plan = case['plan']
            np.testing.assert_allclose(plan.points[[0, 8]], baseline.points[[0, 8]], atol=1e-12)
            np.testing.assert_allclose(plan.at([0, plan.duration], 1), 0, atol=1e-12)
            self.assertFalse(specification(case)['hardware_ready'])

    def test_wrist_roll_is_reduced_and_finish_wraps_behind(self):
        old, new = [case['plan'] for case in self.variants[:2]]
        self.assertLess(abs(new.points[:, 3]).max(), abs(old.points[:, 3]).max()*.4)
        self.assertLess(abs(new.points[:, 5]).max(), abs(old.points[:, 5]).max()*.4)
        endpoint = Kinematics('mjcf').fk(new.points[-1])[:3, 3]
        forward = np.array([np.cos(.2), np.sin(.2), 0])
        self.assertLess(endpoint@forward, -.15)
        self.assertGreater(endpoint[2], .60)

    def test_speed_study_has_same_geometry_and_separate_limits(self):
        normal, faster = self.variants[1:]
        np.testing.assert_allclose(normal['plan'].points, faster['plan'].points)
        np.testing.assert_allclose(faster['plan'].times, normal['plan'].times*.8)
        self.assertEqual(normal['limits'], PreviewLimits())
        self.assertTrue(faster['physical_speed_limits_changed'])
        self.assertGreater(faster['limits'].joint_speed, normal['limits'].joint_speed)

    def test_explicit_limits_reject_nonfinite_or_nonpositive_values(self):
        for value in (0, -1, float('nan'), float('inf')):
            with self.subTest(value=value), self.assertRaises(ValueError):
                PreviewLimits(joint_speed=value)


if __name__ == '__main__':
    unittest.main()
