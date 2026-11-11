"""Lite6 500 mm/s cap, lower session caps and geometry-based velocity limits."""
import unittest
import numpy as np
import mujoco

from lite6lab.robot.fast_swing import validate_fast_config, _audit_segment
from lite6lab.simulation.simulation import make_model, CollisionAudit
from lite6lab.core.kinematics import Kinematics
from .test_fast_swing import fast_config


class TcpLimitTests(unittest.TestCase):
    def test_full_rated_tcp_speed_is_accepted_by_fast_profile(self):
        config = fast_config()
        config['tcp_speed_limit_m_s'] = .5
        self.assertIs(validate_fast_config(config), config)

    def test_above_rated_speed_is_rejected_and_lower_session_cap_is_retained(self):
        config = fast_config()
        config['tcp_speed_limit_m_s'] = .50001
        with self.assertRaisesRegex(ValueError, 'tcp_speed_limit_m_s'):
            validate_fast_config(config)
        config['tcp_speed_limit_m_s'] = .25
        self.assertEqual(validate_fast_config(config)['tcp_speed_limit_m_s'], .25)

    def test_real_jacobian_allows_segment_speed_above_old_tcp_cap(self):
        first = np.array([.9897994557, .2671027598, 1.0589304465, .9556218823, -.6499669357, 1.7493326409])
        last = np.array([1.0521974675, .2437247399, 1.1163146527, .9228713517, -.6621264388, 1.7941032848])
        model = make_model([.2940199734, .0596007992, .095])
        data = mujoco.MjData(model)
        collision, kin = CollisionAudit(model), Kinematics('mjcf')
        old = _audit_segment(first, last, model, data, collision, kin, .64, 1., .25)
        rated = _audit_segment(first, last, model, data, collision, kin, .64, 1., .5)
        self.assertEqual(rated['failures'], [])
        self.assertGreater(rated['tcp_speed_bound_m_s'], .25)
        self.assertLessEqual(rated['tcp_speed_bound_m_s'], .5)
        self.assertGreater(rated['speed_rad_s'], old['speed_rad_s'])
        self.assertLessEqual(rated['speed_rad_s'], .64)


if __name__ == '__main__':
    unittest.main()
