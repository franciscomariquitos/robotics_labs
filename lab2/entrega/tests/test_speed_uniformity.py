"""Visible ripple diagnostics preserve raw outliers and cannot qualify hardware."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from scripts.compare_speed_uniformity import summarize


class SpeedUniformityTests(unittest.TestCase):
    def capture(self, speed):
        t = np.arange(len(speed))*.004
        qd = np.zeros((len(t), 6))
        qd[:, 0] = speed
        acc = np.zeros_like(qd)
        acc[400, 0] = 100.
        return dict(source='UFACTORY_DOCKER_VIRTUAL_FEEDBACK', capture_complete=True,
                    command_sha256='synthetic-test-only', t_s=t.tolist(),
                    target_qd_rad_s=qd.tolist(), target_qdd_rad_s2=acc.tolist())

    def test_repeated_speed_cycles_differ_from_a_uniform_trace(self):
        t = np.arange(2501)*.004
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'capture.json'
            path.write_text(json.dumps(self.capture(.35+.15*np.sin(2*np.pi*t/.5))), encoding='utf-8')
            *_, ripple = summarize(path)
            self.assertGreaterEqual(ripple['visible_speed_peaks'], 16)
            path.write_text(json.dumps(self.capture(np.full(len(t), .35))), encoding='utf-8')
            *_, uniform = summarize(path)
            self.assertEqual(uniform['visible_speed_peaks'], 0)
            self.assertAlmostEqual(uniform['median_bin_joint_vector_speed_p90_over_p10'], 1.)

    def test_visual_binning_does_not_hide_raw_limit_violations(self):
        speed = np.full(2501, .35)
        speed[400] = 1.2
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'capture.json'
            path.write_text(json.dumps(self.capture(speed)), encoding='utf-8')
            *_, metrics = summarize(path)
        self.assertEqual(metrics['maximum_raw_target_joint_speed_rad_s'], 1.2)
        self.assertEqual(metrics['maximum_raw_target_joint_acceleration_rad_s2'], 100.)
        self.assertFalse(metrics['hardware_qualified'])


if __name__ == '__main__':
    unittest.main()
