r"""
Selected reference integrity and the complete mode-0 path, without sockets.

Notas de leitura (PT)
Testes offline da geometria do swing. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from lite6lab.swing import path_geometry
from lite6lab.robot import fast_swing
from .test_fast_swing import fast_config
from .test_lab_session import MotionArm
from .test_hardware_task4 import FakeClock
import golf
from lite6lab.cli import robot as robot_lab


class PathGeometryTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios da geometria. Usa modelos/objetos simulados e ficheiros temporários;
    estes resultados não são evidência de um ensaio físico.
    """
    @classmethod
    def setUpClass(cls):
        r"""
        Notas de leitura (PT)
        Prepara modelos, curvas e fixtures sintéticos para os ensaios deste módulo. Partilha
        apenas cálculos offline; não cria uma sessão real nem transforma fixtures em evidência
        de controlador.
        """
        with patch('socket.socket', side_effect=AssertionError('Offline only')):
            cls.reference, cls.metadata = path_geometry.load_geometry()
            cls.swing, cls.path = cls.reference
            cls.plan = fast_swing.build_plan(cls.path.at(0), reference=cls.reference, nodes=5)

    def test_geometry_curve_matches_the_recorded_dynamic_reference(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: geometric path matches the recorded dynamic reference.

                Contrato assertAlmostEqual: self.path.duration, 11.85.
                Contrato assertFalse: self.metadata['reference_hardware_qualified'].
                Compara self.metadata['source'] com 'APPROVED_SIMULATION_REFERENCE'.
                Contrato assert_allclose: self.path.at(data['t']), data['q_ref'].
        """
        with np.load(LAB.parent/'research/archive/geometric-construction/motion.npz') as data:
            np.testing.assert_allclose(self.path.at(data['t']), data['q_ref'], atol=1e-12)
        self.assertAlmostEqual(self.path.duration, 11.85)
        self.assertFalse(self.metadata['reference_hardware_qualified'])
        self.assertEqual(self.metadata['source'], 'APPROVED_SIMULATION_REFERENCE')

    def test_mode0_plan_uses_geometry_finish_and_checks_its_different_segments(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: mode0 plan uses path endpoint and checks its different segments.

                Contrato assertTrue: self.plan['passed'], self.plan['failures'].
                Contrato assert_allclose: self.plan['final_rad'],
        self.path.at(self.path.duration).
                Compara numericamente self.plan['final_rad'], self.path.at(self.path.duration)
        com as tolerâncias explícitas do ensaio.
                Contrato assertFalse: self.plan['baseline_time_law_preserved'].
        """
        self.assertTrue(self.plan['passed'], self.plan['failures'])
        np.testing.assert_allclose(self.plan['final_rad'], self.path.at(self.path.duration))
        self.assertFalse(self.plan['baseline_time_law_preserved'])
        self.assertAlmostEqual(self.plan['ideal_total_duration_s'], 25.)
        for row in self.plan['segments']:
            self.assertGreaterEqual(row['minimum_clearance_m'], .008)
            self.assertLessEqual(row['tcp_speed_bound_m_s'], .5)

    def test_edited_profile_is_rejected_before_connecting(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: edited profile is rejected before connecting.

                Exige rejeição por ValueError, 'Geometry parameters differ'.
        """
        with tempfile.TemporaryDirectory() as directory:
            changed = Path(directory)/'changed.json'
            config = json.loads(path_geometry.DEFAULT_PROFILE.read_text())
            config['duration_s'] = 12.
            changed.write_text(json.dumps(config))
            with patch.object(robot_lab.diag, 'connect_readonly') as connect, \
                 self.assertRaisesRegex(ValueError, 'Geometry parameters differ'):
                robot_lab.main(['swing-fast', '--trajectory', str(changed), '--connect',
                                '--ip', '192.0.2.1', '--output', str(Path(directory)/'log.jsonl')])
            connect.assert_not_called()

    def test_geometry_finish_has_an_audited_wrist_first_approach_within_budget(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: path endpoint has an audited wrist first approach within budget.

                Contrato assertTrue: plan['passed'], plan['failures'].
                Compara plan['approach_route'] com 'wrist_first'.
                Contrato assertLess: plan['direct_approach_audit']['minimum_clearance_m'],
        0.008.
                Compara len(approach) com 2.
        """
        plan = fast_swing.build_plan(self.path.at(self.path.duration), reference=self.reference,
            nodes=5, speed=.6457718014717102)
        self.assertTrue(plan['passed'], plan['failures'])
        self.assertEqual(plan['approach_route'], 'wrist_first')
        self.assertLess(plan['direct_approach_audit']['minimum_clearance_m'], .008)
        approach = [row for row in plan['segments'] if row['stage'] == 'approach']
        self.assertEqual(len(approach), 2)
        initial = self.path.at(self.path.duration)
        prepared = np.array(approach[0]['target_rad'])
        np.testing.assert_allclose(np.delete(prepared, 4), np.delete(initial, 4))
        self.assertGreaterEqual(plan['approach_audit']['minimum_clearance_m'], .008)
        self.assertLessEqual(plan['ideal_total_duration_s'], 29.+1e-9)
        # A wrist waypoint cannot hide an unsafe endpoint or relax a gate.
        self.assertTrue(all(not row['failures'] for row in approach))

    def test_changed_evidence_or_curve_code_fails_integrity(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: changed evidence or curve code fails integrity.

                Exige rejeição por ValueError, 'integrity check failed'.
        """
        manifest = json.loads(path_geometry.MANIFEST.read_text())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'manifest.json'
            for name in ('config/model_checksums.json', 'lite6lab/swing/swing_profile.py'):
                damaged = copy.deepcopy(manifest)
                damaged['files'][name] = '0'*64
                path.write_text(json.dumps(damaged))
                with self.subTest(name=name), patch.object(path_geometry, 'MANIFEST', path), \
                     self.assertRaisesRegex(ValueError, 'integrity check failed'):
                    path_geometry.load_geometry()

    def test_fake_controller_reaches_geometry_finish_and_records_reference_identity(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: fake controller reaches path endpoint and records reference
        identity.

                Contrato assertIs: build.call_args.kwargs['reference'], self.reference.
                Compara result['reference_sha256'] com self.metadata['reference_sha256'].
                Contrato assert_allclose: arm.q, self.path.at(self.path.duration).
                Compara numericamente arm.q, self.path.at(self.path.duration) com as tolerâncias
        explícitas do ensaio.
        """
        arm, clock, journal = MotionArm(), FakeClock(), Mock()
        journal.base = {}
        arm.q = self.path.at(0).copy()
        info = dict(robot_serial='TEST_ONLY', firmware_version='2.7.103')
        with patch('socket.socket', side_effect=AssertionError('Offline only')), \
             patch.object(fast_swing, 'build_plan', return_value=copy.deepcopy(self.plan)) as build, \
             patch.object(fast_swing, 'live_preflight', return_value=info), \
             contextlib.redirect_stdout(io.StringIO()):
            result = fast_swing.execute(arm, fast_config(), journal, reference=self.reference,
                reference_metadata=self.metadata, nodes=5, input_fn=lambda _: 'MOVE TEST_ONLY',
                clock=clock.now, sleep=clock.sleep)
        self.assertIs(build.call_args.kwargs['reference'], self.reference)
        self.assertEqual(result['reference_sha256'], self.metadata['reference_sha256'])
        np.testing.assert_allclose(arm.q, self.path.at(self.path.duration))
        self.assertNotIn(('stop', 4), arm.calls)

    def test_launcher_routes_only_the_geometry_reference_and_propagates_rejection(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: launcher routes only the geometric path and propagates rejection.

                Compara status com 1.
                Compara arguments[arguments.index('--trajectory') + 1] com
        str(path_geometry.DEFAULT_PROFILE).
                Contrato assertNotIn: '--connect', arguments.
                Contrato assertNotIn: '--execute', arguments.
        """
        with patch.object(robot_lab, 'main', return_value={'passed': False}) as run, \
             contextlib.redirect_stdout(io.StringIO()):
            # This regression covers the retained internal historical adapter.
            from lite6lab.cli.main import main as legacy_main
            status = legacy_main(['plan', '--start-deg', '0', '0', '0', '0', '0', '0'])
        self.assertEqual(status, 1)
        arguments = run.call_args.args[0]
        self.assertEqual(arguments[arguments.index('--trajectory')+1], str(path_geometry.DEFAULT_PROFILE))
        self.assertNotIn('--connect', arguments)
        self.assertNotIn('--execute', arguments)

    def test_run_needs_explicit_motion_flags_and_preview_cannot_connect(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: run needs explicit motion flags and preview cannot connect.

                Exige rejeição por SystemExit.
        """
        for arguments in (['run'], ['run', '--connect'], ['preview', '--connect'],
                          ['plan', '--execute'], ['check', '--enable'], ['plan', '--connect',
                           '--start-deg', '0', '0', '0', '0', '0', '0']):
            with self.subTest(arguments=arguments), patch.object(robot_lab, 'main') as run, \
                 contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                golf.main(arguments)
            run.assert_not_called()


if __name__ == '__main__':
    unittest.main()
