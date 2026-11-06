"""Progressive twist and reduced base motion are measured as task requirements."""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.golf_downswing import build_downswing_variants, downswing_metrics
from lite6lab.golf_release import release_metrics
from lite6lab.golf_refinement import motion_metrics
from lite6lab.kinematics import Kinematics, rz


class GolfDownswingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch('socket.socket', side_effect=AssertionError('Offline only')):
            _, cls.cases = build_downswing_variants()

    def test_additional_quarter_turn_is_made_during_descent(self):
        kin = Kinematics('mjcf')
        for case in self.cases[1:]:
            p = case['plan']
            np.testing.assert_allclose(p.roll_offset(np.linspace(0, p.top_time, 31)), 0, atol=1e-12)
            t = np.linspace(p.top_time, p.passage_time, 81)
            roll = p.roll_offset(t)
            self.assertTrue(np.all(np.diff(roll) < 0))
            self.assertAlmostEqual(np.rad2deg(roll[40]), -45.)
            self.assertAlmostEqual(np.rad2deg(roll[-1]), -90.)
            np.testing.assert_allclose(p.roll_offset([p.passage_time, p.duration]), -np.pi/2)
            # Tool orientation at the ball changes by another quarter-turn,
            # while its position and the photographed backswing poses stay put.
            old = kin.fk(p.previous.points[8])
            new = kin.fk(p.points[6])
            np.testing.assert_allclose(new[:3, 3], old[:3, 3], atol=1e-12)
            np.testing.assert_allclose(new[:3, :3], old[:3, :3]@rz(-np.pi/2), atol=1e-12)
            np.testing.assert_allclose(p.at(6*p.time_scale), p.previous.at(6), atol=1e-12)
            np.testing.assert_allclose(p.points[4], p.previous.points[4], atol=1e-12)

    def test_continuity_derivatives_and_rest_at_both_endpoints(self):
        p = self.cases[-1]['plan']
        for t in p.times[1:-1]:
            for derivative in range(3):
                np.testing.assert_allclose(p.at(t-1e-7, derivative), p.at(t+1e-7, derivative), atol=1e-6)
        for derivative in [1, 2]:
            np.testing.assert_allclose(p.at([0, p.duration], derivative), 0, atol=1e-12)
            for t in [.7, p.top_time+.7, p.passage_time+.7, p.duration-.7]:
                finite = (p.at(t+1e-5, derivative-1)-p.at(t-1e-5, derivative-1))/2e-5
                np.testing.assert_allclose(p.at(t, derivative), finite, atol=1e-8)

    def test_forearm_takes_over_finish_and_downswing_has_no_slow_shelf(self):
        p = self.cases[-1]['plan']
        m = downswing_metrics(p)
        self.assertLess(m['max_base_after_passage_deg'], 130.)
        self.assertGreater(m['previous_finish_base_deg']-m['finish_base_deg'], 80.)
        self.assertLess(m['after_passage_joint_travel_deg'][0], m['previous_after_passage_joint_travel_deg'][0]*.6)
        self.assertGreater(m['after_passage_joint_travel_deg'][3], m['previous_after_passage_joint_travel_deg'][3]+60.)
        self.assertLess(m['downswing_slow_tcp_fraction'], .01)
        self.assertTrue(release_metrics(p)['folded_finish'])
        self.assertAlmostEqual(motion_metrics(p)['passage_time_s'], p.passage_time)

    def test_retimed_study_keeps_the_same_geometry(self):
        a, b = [case['plan'] for case in self.cases[1:]]
        fraction = np.linspace(0, 1, 41)
        for derivative in range(4):
            np.testing.assert_allclose(a.at(fraction*a.duration, derivative)*a.duration**derivative,
                b.at(fraction*b.duration, derivative)*b.duration**derivative, atol=1e-8)


if __name__ == '__main__':
    unittest.main()
