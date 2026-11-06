"""Task-space quarter-turn, preserved passage and smooth folding, offline only."""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.golf_clubface import build_clubface_variants, clubface_metrics
from lite6lab.golf_release import release_metrics
from lite6lab.kinematics import Kinematics, rz


class GolfClubfaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch('socket.socket', side_effect=AssertionError('Offline only')):
            _, cls.cases = build_clubface_variants()

    def test_exact_tool_quarter_turn_and_unchanged_tcp_through_downswing(self):
        kin = Kinematics('mjcf')
        for case in self.cases[1:]:
            plan = case['plan']
            for t in np.linspace(plan.top_time, plan.fold_time, 41):
                before = kin.fk(plan.source.at(t/plan.time_scale))
                after = kin.fk(plan.at(t))
                np.testing.assert_allclose(after[:3, 3], before[:3, 3], atol=1e-12)
                np.testing.assert_allclose(after[:3, :3], before[:3, :3]@rz(-np.pi/2), atol=1e-12)

    def test_address_unchanged_and_endpoint_at_rest(self):
        for case in self.cases[1:]:
            plan = case['plan']
            np.testing.assert_allclose(plan.at(0), plan.source.at(0), atol=1e-12)
            np.testing.assert_allclose(plan.at([0, plan.duration], 1), 0, atol=1e-12)

    def test_c2_boundaries_and_analytic_derivatives(self):
        plan = self.cases[1]['plan']
        for t in [plan.top_time, plan.fold_time]:
            for derivative in range(3):
                np.testing.assert_allclose(plan.at(t-1e-7, derivative),
                                           plan.at(t+1e-7, derivative), atol=1e-6)
        for t in [plan.top_time*.4, plan.fold_time+.4, plan.duration-.3]:
            for derivative in [1, 2]:
                finite = (plan.at(t+1e-5, derivative-1)-plan.at(t-1e-5, derivative-1))/2e-5
                np.testing.assert_allclose(plan.at(t, derivative), finite, atol=1e-8)

    def test_folded_finish_lowers_elbow_and_increases_bend(self):
        self.assertTrue(release_metrics(self.cases[1]['plan'])['folded_finish'])
        metrics = clubface_metrics(self.cases[1]['plan'])
        self.assertLess(metrics['finish_elbow_height_after_m'], metrics['finish_elbow_height_before_m']-.035)
        self.assertGreater(metrics['finish_elbow_bend_after_deg'], metrics['finish_elbow_bend_before_deg']+20)
        self.assertGreater(metrics['finish_behind_head_plane_m'], .15)
        self.assertAlmostEqual(metrics['finish_roll_offset_deg'], -90.)

    def test_speed_study_changes_time_without_changing_geometry(self):
        normal, fast = [case['plan'] for case in self.cases[1:]]
        for derivative in range(4):
            t = np.linspace(0, normal.duration, 37)
            np.testing.assert_allclose(fast.at(t*.82, derivative), normal.at(t, derivative)/.82**derivative, atol=1e-11)


if __name__ == '__main__':
    unittest.main()
