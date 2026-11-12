import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from lite6lab.robot.continuous_swing import check_feedback_against_review, check_actual_geometry


class NativeFeedbackQuantityTests(unittest.TestCase):
    def setUp(self):
        self.points = np.array([[0.]*6, [1.,0,0,0,0,0]])
        self.value = dict(q_measured_rad=[.2,.003,0,0,0,0],
                          q_controller_target_rad=[.25,0,0,0,0,0],
                          joint_quantity='ACTUAL_JOINT_READ_IS_REAL_TRUE')

    def test_target_capture_uses_real_target_and_actual_geometry_separately(self):
        result = check_feedback_against_review(self.value,self.points,self.points,'UFACTORY_STUDIO_SIMULATION')
        self.assertEqual(result['native_comparison_quantity'],'q_controller_target_rad')
        self.assertAlmostEqual(result['native_reference_distance_rad'],0.)
        self.assertAlmostEqual(result['actual_reference_distance_rad'],.003)

    def test_actual_escape_is_rejected_even_if_target_matches(self):
        self.value['q_measured_rad'][1] = .011
        with self.assertRaisesRegex(RuntimeError,'reference tube'):
            check_feedback_against_review(self.value,self.points,self.points,'UFACTORY_STUDIO_SIMULATION')

    def test_changed_target_is_rejected_even_if_actual_matches(self):
        self.value['q_controller_target_rad'][1] = .003
        with self.assertRaisesRegex(RuntimeError,'q_controller_target_rad'):
            check_feedback_against_review(self.value,self.points,self.points,'UFACTORY_STUDIO_SIMULATION')

    def test_explicit_live_geometry_policy_reports_distance_without_rejecting(self):
        self.value['q_measured_rad'][1] = .0102
        result=check_feedback_against_review(self.value,self.points,self.points,'UFACTORY_STUDIO_SIMULATION',actual_path_diagnostic=True)
        self.assertFalse(result['actual_reference_tube_passed'])
        self.assertTrue(result['actual_reference_tube_diagnostic_only'])
        self.value['q_controller_target_rad'][1] = .003
        with self.assertRaisesRegex(RuntimeError,'q_controller_target_rad'):
            check_feedback_against_review(self.value,self.points,self.points,'UFACTORY_STUDIO_SIMULATION',actual_path_diagnostic=True)

    def test_physical_review_keeps_actual_to_actual_check(self):
        with self.assertRaisesRegex(RuntimeError,'q_measured_rad'):
            check_feedback_against_review(self.value,self.points,self.points,'PHYSICAL_CONTROLLER_FEEDBACK')

    def test_missing_physical_target_cannot_skip_guard(self):
        del self.value['q_controller_target_rad']
        with self.assertRaises(ValueError):
            check_feedback_against_review(self.value,self.points,self.points,'UFACTORY_STUDIO_SIMULATION')

    def test_actual_contacts_are_rejected_at_zero_extra_margin(self):
        q = np.array([0.,.2,.5,0.,-.6,0.])
        collision = SimpleNamespace(measure=lambda data:(.006,None,[]))
        scene = (None,None,collision)
        with patch('lite6lab.robot.continuous_swing.set_configuration'):
            self.assertEqual(check_actual_geometry(q,q,scene,0.),.006)
            collision.measure = lambda data:(.006,None,[('a','b')])
            with self.assertRaisesRegex(RuntimeError,'contact'):
                check_actual_geometry(q,q,scene,0.)
            collision.measure = lambda data:(-.001,None,[])
            with self.assertRaisesRegex(RuntimeError,'clearance'):
                check_actual_geometry(q,q,scene,0.)
