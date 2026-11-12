r"""
Current-swing task interface, frame mapping and stale-data rejection.

Notas de leitura (PT)
Testes offline de academic. As fixtures usam identificadores sintéticos e os testes de segurança
verificam rejeições antes de qualquer operação real. Cada cenário documenta as asserções que
tornam uma regressão observável.
"""
import contextlib
import copy
import io
import json
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

from lite6lab.cli import main
from lite6lab.analysis.current_swing import selected_requests, verify_selected_record
from lite6lab.core.kinematics import Kinematics, transform
from lite6lab.robot.selected_swing import selected_reference


class AcademicTasksTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de academic. Usa modelos/objetos simulados e ficheiros temporários; estes
    resultados não são evidência de um ensaio físico.
    """
    @classmethod
    def setUpClass(cls):
        r"""
        Notas de leitura (PT)
        Prepara modelos, curvas e fixtures sintéticos para os ensaios deste módulo. Partilha
        apenas cálculos offline; não cria uma sessão real nem transforma fixtures em evidência
        de controlador.
        """
        with patch("socket.socket", side_effect=AssertionError("Offline tests")):
            cls.reference, cls.identity = selected_reference()
            cls.requests = selected_requests()
            cls.zero_tcp = selected_requests(active_tcp=np.eye(4))

    def record(self, requests):
        r"""
        Notas de leitura (PT)
        Auxiliar do cenário de teste record. Os argumentos/efeitos são locais à fixture; as
        asserções do teste que o chama especificam o resultado e as operações que devem ser
        recusadas.
        """
        return dict(requests=copy.deepcopy(requests),
                    configuration=dict(T_world_base=np.eye(4).tolist(),
                                       T_flange_tcp=requests["T_flange_tcp_active"]))

    def test_current_requests_cover_complete_selected_motion_and_knots(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: current requests cover complete selected motion and knots.

                Contrato assertGreaterEqual: len(times), 201.
                Contrato assert_array_equal: [times[0], times[-1]], [0, curve.duration].
                Contrato assertTrue: set(curve.times) <= set(times).
                Compara requests['reference']['reference_sha256'] com
        self.identity['reference_sha256'].
        """
        requests = self.requests
        curve = self.reference[1]
        times = np.array([s["t_s"] for s in requests["samples"]])
        self.assertGreaterEqual(len(times), 201)
        np.testing.assert_array_equal([times[0], times[-1]], [0, curve.duration])
        self.assertTrue(set(curve.times) <= set(times))
        self.assertEqual(requests["reference"]["reference_sha256"], self.identity["reference_sha256"])
        verify_selected_record(self.record(requests))

    def test_zero_active_tcp_preserves_the_same_model_tool_path(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: zero active tcp preserves the same model tool path.

                Contrato assert_array_equal: original['T_world_tool_model'],
        zero['T_world_tool_model'].
                Contrato assert_allclose: np.asarray(zero['T_world_tcp']) @ tool,
        original['T_world_tcp'].
                Compara numericamente np.asarray(zero['T_world_tcp']) @ tool,
        original['T_world_tcp'] com as tolerâncias explícitas do ensaio.
        """
        kin = Kinematics("mjcf")
        tool = transform(p=[0, 0, .0811])
        for original, zero in zip(self.requests["samples"], self.zero_tcp["samples"]):
            np.testing.assert_array_equal(original["T_world_tool_model"], zero["T_world_tool_model"])
            np.testing.assert_allclose(np.asarray(zero["T_world_tcp"]) @ tool,
                                       original["T_world_tcp"], atol=1e-14, rtol=0)
        verify_selected_record(self.record(self.zero_tcp))

    def test_old_or_relabelled_cartesian_requests_are_rejected(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: old or relabelled cartesian requests are rejected.

                Exige rejeição por ValueError.
        """
        for mutation in ("identity", "clock_identity", "pose", "tool", "coverage", "tcp"):
            record = self.record(self.requests)
            if mutation == "identity":
                record["requests"]["reference"]["reference_sha256"] = "historical_high_open"
            elif mutation == "clock_identity":
                record["requests"]["reference"]["trajectory_manifest_sha256"] = "same_geometry_different_time_law"
            elif mutation == "pose":
                record["requests"]["samples"][10]["T_world_tcp"][0][3] += .001
            elif mutation == "tool":
                record["requests"]["samples"][10]["T_world_tool_model"][0][3] += .001
            elif mutation == "coverage":
                record["requests"]["samples"] = record["requests"]["samples"][1:]
            else:
                record["configuration"]["T_flange_tcp"] = np.eye(4).tolist()
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                verify_selected_record(record)

    def test_task_defaults_are_offline_and_requests_are_not_sdk_results(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: task defaults are offline and requests are not sdk results.

                Compara main(['ik', '--output', str(target)]) com 0.
                Contrato assertNotIn: '"records"', target.read_text().
                Compara main(['robot']) com 0.
                Compara main(['fk', '--output', str(Path(directory) / 'fk.json')]) com 0.
        """
        with tempfile.TemporaryDirectory() as directory, patch("socket.socket", side_effect=AssertionError("No connection")), \
                contextlib.redirect_stdout(io.StringIO()):
            target = Path(directory) / "requests.json"
            self.assertEqual(main(["ik", "--output", str(target)]), 0)
            self.assertNotIn('"records"', target.read_text())
            self.assertEqual(main(["robot"]), 0)
            self.assertEqual(main(["fk", "--output", str(Path(directory) / "fk.json")]), 0)

    def test_ik_connect_needs_config_and_exclusive_output_before_acquisition(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: ik connect needs config and exclusive output before acquisition.

                Exige rejeição por SystemExit.
        """
        with patch("lite6lab.analysis.task4.acquire") as acquire, contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                main(["ik", "--connect"])
            acquire.assert_not_called()

    def test_current_zero_tcp_acquisition_uses_only_builtin_ik_queries(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: current zero tcp acquisition uses only builtin ik queries.

                Compara len(requested) com len(self.zero_tcp['samples']).
                Contrato assert_allclose: requested[0],
        sdk_pose(np.array(self.zero_tcp['samples'][0]['T_world_tcp'])).
                Compara numericamente requested[0],
        sdk_pose(np.array(self.zero_tcp['samples'][0]['T_world_tcp'])) com as tolerâncias
        explícitas do ensaio.
                Compara arm.calls com [('disconnect',)].
        """
        from lite6lab.analysis.task4 import acquire
        from lite6lab.robot.hardware import sdk_pose
        from .test_hardware_task4 import FakeArm, config
        configuration = config()
        configuration["T_flange_tcp"] = np.eye(4).tolist()
        arm = FakeArm(self.reference[1].at(0))
        arm.tcp_offset = [0.] * 6
        arm.get_position = lambda **kw: (0, sdk_pose(Kinematics().fk(arm.q, False)))
        requested = []
        def builtin_ik(pose, **kwargs):
            r"""
            Notas de leitura (PT)
            Auxiliar do cenário de teste builtin ik. Os argumentos/efeitos são locais à fixture;
            as asserções do teste que o chama especificam o resultado e as operações que devem
            ser recusadas.
            """
            requested.append(pose)
            self.assertTrue(kwargs["input_is_radian"] and kwargs["return_is_radian"])
            return 0, arm.q.tolist()  # synthetic protocol fixture, not exported evidence
        arm.get_inverse_kinematics = builtin_ik
        with patch("socket.socket", side_effect=AssertionError("No network")):
            record = acquire(self.zero_tcp, configuration, execute=True, factory=lambda _: arm)
        self.assertEqual(len(requested), len(self.zero_tcp["samples"]))
        np.testing.assert_allclose(requested[0], sdk_pose(np.array(self.zero_tcp["samples"][0]["T_world_tcp"])))
        self.assertEqual(arm.calls, [("disconnect",)])
        self.assertTrue(record["complete"])

    def test_public_robot_run_retains_all_motion_interlocks(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: public robot run retains all motion interlocks.

                Exige rejeição por SystemExit.
        """
        with patch("socket.socket", side_effect=AssertionError("No connection")), contextlib.redirect_stderr(io.StringIO()):
            for arguments in (["robot", "run"], ["robot", "run", "--connect"],
                              ["robot", "plan", "--execute"]):
                with self.subTest(arguments=arguments), self.assertRaises(SystemExit):
                    main(arguments)

    def test_execution_analysis_rejects_simulated_or_unidentified_logs(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: execution analysis rejects simulated or unidentified logs.

                Exige rejeição por ValueError, 'not physical evidence'.
        """
        from lite6lab.analysis.execution import analyze_execution
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "synthetic-only.jsonl"
            path.write_text(json.dumps(dict(test_mode="SIMULATED_CONTROLLER", outcome="started")) + "\n")
            with self.assertRaisesRegex(ValueError, "not physical evidence"):
                analyze_execution(path, Path(directory) / "output")

    def test_execution_comparison_separates_timing_geometry_and_sample_gaps(self):
        r"""
        Ephemeral synthetic protocol fixture; not actual physical evidence.

        Notas de leitura (PT)
        Regressão offline: execution comparison separates timing geometry and sample gaps.

                Contrato assertLess: result['maximum_time_aligned_joint_error_rad'], 1e-12.
                Contrato assertFalse: result['completed_event_present'].
                Contrato assertFalse: result['fluidity']['passed'].
                Compara result['fluidity']['maximum_sample_gap_s'] com 5.0.
        """
        from lite6lab.analysis.execution import analyze_execution
        from lite6lab.robot.continuous_swing import build_plan
        plan = build_plan(self.reference[1].at(0), reference=self.reference)
        plan.update(self.identity)
        curve = self.reference[1]
        rows = [dict(test_mode="HARDWARE_MOTION", outcome="continuous_plan", plan=plan)]
        for t in (0., 5., 10., 15., 20., 25.):
            rows.append(dict(test_mode="HARDWARE_MOTION", outcome="continuous_feedback", swing_time_s=t,
                             q_measured_rad=curve.at(t * curve.duration / 25).tolist(),
                             state=1, mode=0, error_code=0, warning_code=0, queue_count=1))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "SYNTHETIC_PROTOCOL_FIXTURE.jsonl"
            path.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
            result = analyze_execution(path, Path(directory) / "analysis")
            self.assertLess(result["maximum_time_aligned_joint_error_rad"], 1e-12)
            self.assertFalse(result["completed_event_present"])
            self.assertFalse(result["fluidity"]["passed"])
            self.assertEqual(result["fluidity"]["maximum_sample_gap_s"], 5.)


if __name__ == "__main__":
    unittest.main()
