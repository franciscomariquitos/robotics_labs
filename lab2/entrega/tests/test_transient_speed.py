import unittest
import numpy as np

from lite6lab.robot.transient_speed import assess, virtual_policy


class TransientSpeedTests(unittest.TestCase):
    def samples(self):
        return np.arange(251)*.004, np.full(251, .4)

    def test_isolated_virtual_peak_is_reported_without_rejection(self):
        t, speed = self.samples()
        speed[100] = .69
        result = assess(t, speed, .5)
        self.assertTrue(result['passed'])
        self.assertEqual(result['raw_peak'], .69)
        self.assertEqual(result['over_limit_samples'], 1)
        self.assertFalse(result['filtered'])

    def test_sustained_excess_is_rejected(self):
        t, speed = self.samples()
        speed[100:110] = .6
        self.assertFalse(assess(t, speed, .5)['passed'])

    def test_repeated_short_peaks_are_rejected(self):
        t, speed = self.samples()
        speed[::10] = .6
        self.assertFalse(assess(t, speed, .5)['passed'])

    def test_exact_duration_boundary(self):
        t, speed = self.samples()
        speed[100:105] = .6
        self.assertTrue(assess(t, speed, .5)['passed'])
        speed[105] = .6
        self.assertFalse(assess(t, speed, .5)['passed'])

    def test_missing_or_invalid_samples_are_rejected(self):
        for t, speed in [([0], [.4]), ([0, 0], [.4, .5]),
                         ([0, .1], [.4, np.nan]), ([0, .1], [.4])]:
            with self.assertRaises(ValueError):
                assess(t, speed, .5)

    def test_policy_never_exempts_physical_feedback(self):
        config = dict(simulation_target_speed_policy='isolated_transients_diagnostic')
        self.assertTrue(virtual_policy(dict(source='UFACTORY_STUDIO_SIMULATION'), config))
        self.assertFalse(virtual_policy(dict(source='PHYSICAL_CONTROLLER_FEEDBACK'), config))
        self.assertFalse(virtual_policy(dict(source='UFACTORY_STUDIO_SIMULATION'), {}))
        with self.assertRaises(ValueError):
            virtual_policy({}, dict(simulation_target_speed_policy='ignore_all'))
