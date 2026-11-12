"""Reference metadata must not be confused with the native motion deadline."""
import unittest
from lite6lab.robot.continuous_swing import native_swing_budget


class NativeBudgetTests(unittest.TestCase):
    def test_motion_window_reserves_approach_and_completion(self):
        plan = dict(target_swing_duration_s=25., hard_execution_budget_s=45.,
                    approach_audit=dict(ideal_duration_s=3.))
        self.assertEqual(native_swing_budget(plan), 41.)
        self.assertEqual(plan['target_swing_duration_s'], 25.)
        plan['approach_audit']['ideal_duration_s'] = 10.
        self.assertEqual(native_swing_budget(plan), 34.)

    def test_invalid_total_or_approach_is_rejected(self):
        for approach in (-1., 45., float('nan')):
            with self.subTest(approach=approach), self.assertRaises(ValueError):
                native_swing_budget(dict(hard_execution_budget_s=45.,
                    approach_audit=dict(ideal_duration_s=approach)))

    def test_legacy_minimal_fixture_has_no_implied_budget_extension(self):
        self.assertEqual(native_swing_budget(dict(target_swing_duration_s=25.)), 26.)
