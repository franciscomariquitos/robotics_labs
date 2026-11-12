"""One operational selection, independent of command spelling or legacy names."""
import json
import unittest
from unittest.mock import patch

from lite6lab.cli.tasks import main
from lite6lab.paths import LAB
from lite6lab.robot.selected_swing import DEFAULT, DEFAULT_CONFIG


class SelectedWorkflowTests(unittest.TestCase):
    def test_registry_and_python_defaults_select_the_same_single_package(self):
        registry = json.loads((LAB / "config/workflow.json").read_bytes())
        self.assertEqual(list(registry), ["selected"])
        selected = registry["selected"]
        self.assertEqual((LAB / selected["trajectory"]).resolve(), DEFAULT.resolve())
        self.assertEqual((LAB / selected["config"]).resolve(), DEFAULT_CONFIG.resolve())
        self.assertEqual([p.name for p in (LAB / "trajectories").iterdir() if p.is_dir()], ["selected"])
        plan = json.loads((DEFAULT / "native-plan.json").read_bytes())
        self.assertEqual(selected["command_sha256"], plan["command_sha256"])

    def test_public_robot_actions_share_the_selected_executor(self):
        for command, expected in [(["plan"], ["plan"]),
                                  (["robot", "plan"], ["plan"]),
                                  (["robot", "record-studio"], ["record-sim"]),
                                  (["robot", "run"], ["run"])]:
            with self.subTest(command=command), patch(
                    "scripts.buffered_golf_session.main", return_value=7) as execute:
                self.assertEqual(main(command), 7)
                execute.assert_called_once_with(expected)


if __name__ == "__main__":
    unittest.main()
