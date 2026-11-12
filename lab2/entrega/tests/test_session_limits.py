import math
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import numpy as np
from lite6lab.robot.session_limits import joint_acceptance_cap, command_joint_speed, clearance_margin
from lite6lab.robot.fast_swing import validate_fast_config, _audit_segment
from tests.test_fast_swing import fast_config


class SessionLimitsTests(unittest.TestCase):
    def test_manufacturer_acceptance_keeps_command_speed_separate(self):
        c = fast_config()
        c.update(joint_speed_acceptance_policy='manufacturer_180_deg_s',
                 joint_speed_limit_rad_s=math.pi, command_joint_speed_limit_rad_s=.64)
        validate_fast_config(c)
        self.assertEqual(command_joint_speed(c), .64)
        self.assertEqual(joint_acceptance_cap(c), math.pi)
        c['joint_speed_limit_rad_s'] = math.pi+.001
        with self.assertRaisesRegex(ValueError, 'joint_speed_limit'):
            validate_fast_config(c)

    def test_legacy_default_and_invalid_command_speed(self):
        c = fast_config()
        self.assertEqual(command_joint_speed(c), .65)
        self.assertEqual(joint_acceptance_cap(c), 1.)
        c.update(joint_speed_limit_rad_s=math.pi,
                 joint_speed_acceptance_policy='manufacturer_180_deg_s')
        with self.assertRaisesRegex(ValueError, 'commanded'):
            validate_fast_config(c)

    def test_margin_zero_still_rejects_contact_and_penetration(self):
        kin = SimpleNamespace(jacobian=lambda q: np.eye(6))
        q = np.array([0., .2, .5, 0., -.6, 0.])
        def audit(gap, contacts, margin):
            collision = SimpleNamespace(measure=lambda data: (gap, ('a','b'), contacts))
            with patch('lite6lab.simulation.simulation.set_configuration'):
                return _audit_segment(q, q+.001, None, None, collision, kin, .1, .1, .5, margin)
        self.assertEqual(audit(.006, [], 0.)['failures'], [])
        self.assertIn('clearance', audit(.006, [], .008)['failures'])
        self.assertIn('forbidden_contact', audit(.006, [('a','b')], 0.)['failures'])
        self.assertIn('clearance', audit(-.001, [], 0.)['failures'])
        for value in (-.001, float('nan'), float('inf')):
            with self.assertRaises(ValueError): clearance_margin(value)
