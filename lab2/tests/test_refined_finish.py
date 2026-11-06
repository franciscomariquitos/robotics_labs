"""The lateral finish variants must leave the accepted swing and wrist intact."""
import copy
import sys
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.finish_comparison import build_variants
from lite6lab.kinematics import Kinematics
from lite6lab.locked_finish import load_controls


class RefinedFinishTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch('socket.socket', side_effect=AssertionError('Offline only')):
            cls.controls = load_controls()
            cls.original_controls = copy.deepcopy(cls.controls)
            cls.cases = build_variants(cls.controls)
            cls.baseline = next(case['plan'] for case in cls.cases if case['name'] == 'old')
            cls.variants = [case for case in cls.cases if case['name'] != 'old']
            cls.kinematics = Kinematics('mjcf')

    def test_entire_accepted_motion_is_identical_up_to_the_cutoff(self):
        baseline = self.baseline
        times = np.unique(np.r_[np.linspace(0, baseline.anchor, 2001),
                                baseline.ball_time, baseline.brake_start,
                                baseline.wrist_stop, baseline.anchor])
        self.assertEqual(self.controls, self.original_controls)
        self.assertEqual(len(self.variants), 4)
        for case in self.variants:
            with self.subTest(variant=case['name']):
                plan = case['plan']
                self.assertEqual(plan.anchor, baseline.anchor)
                self.assertEqual(plan.duration, baseline.duration)
                for derivative in range(3):
                    np.testing.assert_allclose(plan.at(times, derivative),
                                               baseline.at(times, derivative),
                                               atol=1e-12, rtol=0)

    def test_only_j3_and_j4_change_and_four_other_joints_remain_held(self):
        baseline = self.baseline
        times = np.linspace(baseline.anchor, baseline.duration, 1001)
        held = [0, 1, 4, 5]
        for case in self.variants:
            with self.subTest(variant=case['name']):
                plan = case['plan']
                for derivative in range(3):
                    actual = plan.at(times, derivative)[:, held]
                    expected = (np.broadcast_to(baseline.at(baseline.anchor)[held], actual.shape)
                                if derivative == 0 else np.zeros_like(actual))
                    np.testing.assert_allclose(actual, expected, atol=1e-12, rtol=0)
                delta = plan.at(plan.duration)-baseline.at(baseline.duration)
                np.testing.assert_allclose(delta[held], 0, atol=1e-12, rtol=0)
                self.assertGreater(abs(delta[2]), np.deg2rad(5))
                self.assertGreater(abs(delta[3]), np.deg2rad(5))

    def test_cutoff_is_c2_and_each_finish_comes_to_rest(self):
        for case in self.variants:
            with self.subTest(variant=case['name']):
                plan = case['plan']
                for derivative in range(3):
                    np.testing.assert_allclose(plan.at(plan.anchor-1e-7, derivative),
                                               plan.at(plan.anchor+1e-7, derivative),
                                               atol=2e-6, rtol=0)
                for derivative in [1, 2]:
                    np.testing.assert_allclose(plan.at(plan.duration, derivative),
                                               0, atol=1e-12, rtol=0)
                    # This also checks the derivative implementation inside the new segment.
                    middle = (plan.anchor+plan.duration)/2
                    numerical = (plan.at(middle+1e-5, derivative-1)
                                 - plan.at(middle-1e-5, derivative-1))/2e-5
                    np.testing.assert_allclose(plan.at(middle, derivative),
                                               numerical, atol=1e-8, rtol=0)

    def test_positive_90_degree_downswing_wrist_turn_is_preserved(self):
        for case in self.variants:
            with self.subTest(variant=case['name']):
                plan = case['plan']
                top = plan.source.times[plan.phase_indices['top']]
                turn = np.rad2deg(plan.at(plan.ball_time)[5]-plan.at(top)[5])
                self.assertAlmostEqual(turn, 90., places=10)
                times = np.linspace(top, plan.ball_time, 501)
                self.assertGreaterEqual(plan.at(times, 1)[:, 5].min(), -1e-12)
                self.assertAlmostEqual(np.rad2deg(plan.at(plan.anchor)[5]
                                                 -plan.at(plan.ball_time)[5]),
                                       self.controls['post_wrist_turn_deg'], places=10)

    def test_final_tcp_is_less_rearward_and_moves_to_the_other_side(self):
        baseline = self.baseline
        base_angle = baseline.at(baseline.anchor)[0]
        forward = np.array([np.cos(base_angle), np.sin(base_angle), 0.])
        left = np.array([-np.sin(base_angle), np.cos(base_angle), 0.])
        old_position = self.kinematics.fk(baseline.at(baseline.duration))[:3, 3]
        old_rearward = -old_position @ forward
        old_lateral = old_position @ left
        for case in self.variants:
            with self.subTest(variant=case['name']):
                plan = case['plan']
                position = self.kinematics.fk(plan.at(plan.duration))[:3, 3]
                rearward = -position @ forward
                lateral = position @ left
                # The requested correction should be visible, not a numerical perturbation.
                self.assertLess(rearward, old_rearward-.04)
                self.assertGreater(lateral, old_lateral+.04)
                self.assertGreaterEqual(lateral, -1e-10)


if __name__ == '__main__':
    unittest.main()
