import unittest
import numpy as np
from lite6lab.robot.native_capture import confirm_drained_endpoint


class EndpointTests(unittest.TestCase):
    def arm(self, values):
        class ReadOnly:
            def get_servo_angle(self, **kwargs):
                self.kwargs=kwargs
                return 0, values
        return ReadOnly()

    def test_fresh_endpoint_read_uses_original_tolerance(self):
        arm=self.arm([.0009]*6)
        np.testing.assert_allclose(confirm_drained_endpoint(arm,np.zeros(6)),.0009)
        self.assertEqual(arm.kwargs,dict(is_radian=True))

    def test_fresh_read_outside_tolerance_still_aborts(self):
        with self.assertRaisesRegex(RuntimeError,'queue drained'):
            confirm_drained_endpoint(self.arm([.0011]*6),np.zeros(6))
