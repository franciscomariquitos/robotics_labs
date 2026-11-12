"""Orchestration must stop on failure and never invoke physical execution."""
import importlib.util
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

SPEC = importlib.util.spec_from_file_location('studio_trial', Path(__file__).resolve().parents[2]/'research/tools/studio_trial.py')
trial = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(trial)


class StudioTrialTests(unittest.TestCase):
    def test_fluidity_trial_retains_sim_only_capture_and_uses_explicit_flag(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory)/'config.json'
            config.write_text('{}')
            run = Mock(side_effect=[SimpleNamespace(returncode=0), SimpleNamespace(returncode=7)])
            self.assertEqual(trial.run_trial(config, Path(directory)/'trial', run=run, fluidity=True), 7)
            command = run.call_args_list[1].args[0]
            self.assertIn('record-studio', command)
            self.assertIn('--diagnostic', command)
            self.assertIn('--diagnostic-fluidity', command)
            self.assertNotIn('--diagnostic-speed-scale', command)

    def test_failure_at_each_connected_stage_prevents_following_stages(self):
        for stage in (1, 2):
            with self.subTest(stage=stage), tempfile.TemporaryDirectory() as directory:
                config = Path(directory)/'config.json'
                config.write_text('{}')
                run = Mock(side_effect=[SimpleNamespace(returncode=0)]*(stage-1)+[SimpleNamespace(returncode=7)])
                self.assertEqual(trial.run_trial(config, Path(directory)/'trial', run=run), 7)
                self.assertEqual(run.call_count, stage)
                first = run.call_args_list[0].args[0]
                self.assertIn('--address', first)
                if stage == 2:
                    capture = run.call_args_list[1].args[0]
                    self.assertIn('record-studio', capture)
                    self.assertIn('--diagnostic', capture)
                    self.assertNotIn('run', capture)


if __name__ == '__main__':
    unittest.main()
