import unittest
from unittest.mock import patch
import numpy as np

from lite6lab.robot.selected_swing import native_realism
from tests.test_smooth_braking_backend import SmoothBrakingBackendTests
from tests.test_golf_backends import IdentityKin
from lite6lab.robot.continuous_swing import curve_distance_upper_bound


class ExperimentalBrakingTests(unittest.TestCase):
    def test_curved_geometry_uses_distance_instead_of_chord_phase(self):
        class Curve:
            times=np.array([0.,1.])
            duration=1.
            def at(self,t):
                t=np.asarray(t)
                return np.column_stack([t,t*t,np.zeros((len(t),4))])
        curve=Curve()
        on_curve=curve.at(np.array([.25,.75]))
        self.assertLess(curve_distance_upper_bound(curve,on_curve),1e-9)
        outside=on_curve.copy();outside[:,5]=.02
        self.assertGreater(curve_distance_upper_bound(curve,outside),.01)

    def test_explicit_trial_policy_retains_failed_braking_diagnostic(self):
        plan, review, q = SmoothBrakingBackendTests().fixture()
        with patch('lite6lab.core.kinematics.Kinematics', IdentityKin):
            with self.assertRaisesRegex(ValueError, 'decelerates'):
                native_realism(review, plan, q)
            result = native_realism(review, plan, q, downswing_deceleration_diagnostic=True)
        self.assertFalse(result['passed'])
        self.assertTrue(result['deceleration_diagnostic_only'])
        self.assertGreater(result['maximum_raw_downswing_drop_m_s'], 0)

    def test_accepting_braking_does_not_accept_standstill(self):
        plan, review, q = SmoothBrakingBackendTests().fixture()
        review['target_qd_rad_s'] = np.zeros_like(q).tolist()
        with patch('lite6lab.core.kinematics.Kinematics', IdentityKin):
            with self.assertRaisesRegex(ValueError, 'stands still'):
                native_realism(review, plan, q, downswing_deceleration_diagnostic=True)
