"""Measured journal recovery keeps timing collisions visible and unqualified."""
import json
from pathlib import Path
import tempfile
import unittest

from lite6lab.analysis.native_capture import analyze_journal
from lite6lab.robot.continuous_swing import command_digest


class NativeCaptureAnalysisTests(unittest.TestCase):
    def test_normalized_progress_maps_to_reference_time_and_raw_rows_are_preserved(self):
        plan = dict(address_rad=[0.] * 6, ball_m=[.3, 0, .1],
                    target_swing_duration_s=10., startup_hold_s=12., preload_strategy='test',
                    commands=[dict(target_rad=[.01, 0, 0, 0, 0, 0], source_time_s=5.),
                              dict(target_rad=[.02, 0, 0, 0, 0, 0], source_time_s=10.)])
        plan['command_sha256'] = command_digest(plan)
        events = [dict(outcome='studio_native_feedback', swing_time_s=t,
                       q_measured_rad=[q, 0, 0, 0, 0, 0], queue_count=1, state=1)
                  for t, q in ((0., 0.), (0., .005), (.5, .01), (1., .02))]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'capture.jsonl'
            path.write_text(''.join(json.dumps(row)+'\n' for row in events))
            summary, recovered, rows = analyze_journal(path, plan)
            mismatch = dict(outcome='native_capture_plan', command_sha256='different-commands')
            path.write_text(json.dumps(mismatch)+'\n'+''.join(json.dumps(row)+'\n' for row in events))
            with self.assertRaisesRegex(ValueError, 'does not match'):
                analyze_journal(path, plan)
        self.assertAlmostEqual(rows[2]['reference_time_s'], 5.)
        self.assertAlmostEqual(summary['reference_time_reached_s'], 10.)
        self.assertEqual(len(rows), 4)
        self.assertEqual(summary['nonincreasing_timestamp_count'], 1)
        self.assertEqual(recovered['t_s'], [0., .5, 1.])
        self.assertEqual(recovered['q_rad'][0], [0.] * 6)
        self.assertFalse(summary['native_review_passed'])
        self.assertFalse(summary['command_hash_recorded_and_matches'])
        self.assertFalse(recovered['capture_complete'])


if __name__ == '__main__':
    unittest.main()
