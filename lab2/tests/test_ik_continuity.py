"""Pose equivalence and refusal of unrelated IK discontinuities; no network."""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.ik_continuity import equivalent_solutions, continuous_solutions
from lite6lab.kinematics import Kinematics, LIMITS


class IKContinuityTests(unittest.TestCase):
    def test_alternating_wrist_branches_preserve_pose_on_both_models(self):
        original = np.deg2rad([[12+i, 14, 35, i, -35-i, -i] for i in range(6)])
        reported = original.copy()
        reported[::2, 3] += np.pi
        reported[::2, 4] *= -1
        reported[::2, 5] -= np.pi
        raw = reported.copy()
        for model in ('nominal', 'mjcf'):
            selected = continuous_solutions(reported, original[0], model=model)
            np.testing.assert_allclose(selected, original, atol=1e-12)
            kin = Kinematics(model)
            for source, destination in zip(reported, selected):
                np.testing.assert_allclose(kin.fk(source), kin.fk(destination), atol=1e-10)
        np.testing.assert_array_equal(reported, raw)

    def test_joint_wrap_at_180_degrees_is_continuous(self):
        source = np.deg2rad([[179, 14, 35, 0, -35, 0], [-179, 14, 35, 0, -35, 0]])
        selected = continuous_solutions(source, source[0])
        self.assertAlmostEqual(np.rad2deg(selected[1, 0]), 181.)
        self.assertTrue(np.all(selected >= LIMITS[:, 0]))
        self.assertTrue(np.all(selected <= LIMITS[:, 1]))

    def test_actual_pose_jump_is_rejected(self):
        source = np.deg2rad([[12, 14, 35, 0, -35, 0], [12, 44, 35, 0, -35, 0]])
        with self.assertRaisesRegex(ValueError, 'sample 1'):
            continuous_solutions(source, source[0])

    def test_alternate_shoulder_root_is_rebranched_without_changing_pose(self):
        source = np.deg2rad([
            [-31.78, 2.83, 55.19, -14.41, -41.12, -9.25],
            [146.16, -117.86, 56.86, 10.01, -91., 159.13],
        ])
        result = continuous_solutions(source, source[0])
        self.assertLess(np.max(abs(result[1]-result[0])), .15)
        kin = Kinematics('nominal')
        np.testing.assert_allclose(kin.fk(result[1]), kin.fk(source[1]), atol=2e-6)

    def test_unreachable_joint_limits_are_not_clipped(self):
        source = np.deg2rad([12, 200, 35, 0, -35, 0])
        with self.assertRaisesRegex(ValueError, 'joint limits'):
            equivalent_solutions(source)

    def test_invalid_inputs_are_rejected(self):
        initial = np.deg2rad([12, 14, 35, 0, -35, 0])
        for source in ([], [[0]*5], [[np.nan]*6]):
            with self.assertRaises(ValueError):
                continuous_solutions(source, initial)
        for limit in (0, -1, np.nan):
            with self.assertRaises(ValueError):
                continuous_solutions([initial], initial, max_step=limit)


if __name__ == '__main__':
    unittest.main()
