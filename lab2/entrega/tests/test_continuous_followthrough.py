r"""
The photographed cutoff must become a moving crossing, not a stop/restart.

Notas de leitura (PT)
Testes offline de continuous followthrough. As fixtures usam identificadores sintéticos e os
testes de segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta
as asserções que tornam uma regressão observável.
"""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from lite6lab.swing.locked_finish import LockedFinish
from lite6lab.swing.passage_smoothing import SmoothedPassage
from lite6lab.swing.continuous_followthrough import ContinuousFollowThrough
from lite6lab.swing.swing_clock import RetimedSwing


class ContinuousFollowThroughTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de continuous followthrough. Usa modelos/objetos simulados e ficheiros
    temporários; estes resultados não são evidência de um ensaio físico.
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
            config = json.loads((LAB/'tests/fixtures/swing_open_fast.json').read_text())
            cls.old = SmoothedPassage(LockedFinish(config['base_controls']))
            cls.path = ContinuousFollowThrough(cls.old)
            cls.plan = RetimedSwing(cls.path, 19., 9.1, cls.path.ball_time,
                followthrough_core=[18.5, 23.], followthrough_blend_s=2.)

    def test_ball_and_downswing_remain_exact(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: ball and downswing remain exact.

                Contrato assertAlmostEqual: np.rad2deg(p.at(p.ball_time)[5] - p.at(top)[5]),
        90.0.
                Contrato assert_allclose: p.at(t, d), self.old.at(t, d).
                Compara numericamente p.at(t, d), self.old.at(t, d) com as tolerâncias
        explícitas do ensaio.
        """
        p = self.path
        t = np.linspace(0, p.ball_time, 1001)
        for d in range(3):
            np.testing.assert_allclose(p.at(t, d), self.old.at(t, d), atol=1e-12)
        top = p.times[p.phase_indices['top']]
        self.assertAlmostEqual(np.rad2deg(p.at(p.ball_time)[5]-p.at(top)[5]), 90.)

    def test_old_cutoff_is_crossed_with_all_six_joints_moving(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: old cutoff is crossed with all six joints moving.

                Contrato assertTrue: np.all(abs(speed) > 0.001), np.rad2deg(speed).
                Contrato assertGreaterEqual: p.at(t, 1)[:, 0].min(), -1e-10.
                Contrato assertLessEqual: p.at(t, 1)[:, 1].max(), 1e-10.
                Contrato assertGreater: p.at(t, 1)[:, 2].min(), 0.0.
        """
        p = self.path
        speed = p.at(p.old_cutoff_s, 1)
        self.assertTrue(np.all(abs(speed) > .001), np.rad2deg(speed))
        t = np.linspace(p.start_s+.01, p.duration-.05, 1001)
        self.assertGreaterEqual(p.at(t, 1)[:, 0].min(), -1e-10)
        self.assertLessEqual(p.at(t, 1)[:, 1].max(), 1e-10)
        self.assertGreater(p.at(t, 1)[:, 2].min(), 0.)
        self.assertGreater(p.at(t, 1)[:, 5].min(), 0.)
        self.assertGreater(np.rad2deg(p.at(p.duration)[0]-self.old.at(p.old_cutoff_s)[0]), 17.9)

    def test_joint_segments_and_clock_are_c2_and_end_together_at_rest(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: joint segments and clock are c2 and end together at rest.

                Contrato assert_allclose: p.at(p.duration, d), 0.0.
                Compara numericamente p.at(p.duration, d), 0.0 com as tolerâncias explícitas do
        ensaio.
                Contrato assert_allclose: p.at(time - 1e-07, d), p.at(time + 1e-07, d).
                Compara numericamente p.at(time - 1e-07, d), p.at(time + 1e-07, d) com as
        tolerâncias explícitas do ensaio.
        """
        p = self.path
        for time in [p.ball_time, p.start_s, p.roll_bridge_s]:
            for d in range(3):
                np.testing.assert_allclose(p.at(time-1e-7, d), p.at(time+1e-7, d), atol=1e-6)
        for d in [1, 2]:
            np.testing.assert_allclose(p.at(p.duration, d), 0., atol=1e-12)
        for time in [16.1, 18.3, 21.5, 24.2]:
            for d in [1, 2, 3]:
                numerical = (p.at(time+1e-5, d-1)-p.at(time-1e-5, d-1))/2e-5
                np.testing.assert_allclose(p.at(time, d), numerical, atol=1e-7, rtol=1e-6)

    def test_upswing_has_uniform_coordinated_cadence_without_changing_geometry(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: upswing has uniform coordinated cadence without changing geometry.

                Contrato assertLess: pace.std() / pace.mean(), 0.002.
                Contrato assert_allclose: p.at(p.path_time_to_time(s)), self.path.at(s).
                Compara numericamente p.at(p.path_time_to_time(s)), self.path.at(s) com as
        tolerâncias explícitas do ensaio.
                Contrato assert_allclose: p.at(p.duration, d), 0.0.
        """
        p = self.plan
        t = np.linspace(*p.followthrough_time, 1001)
        pace = np.linalg.norm(p.at(t, 1)*p.joint_weights, axis=1)
        self.assertLess(pace.std()/pace.mean(), .002)
        s = np.linspace(0, self.path.duration, 1001)
        np.testing.assert_allclose(p.at(p.path_time_to_time(s)), self.path.at(s), atol=1e-8)
        for source_time in [16.5, 18.5, 23., 25.]:
            time = p.path_time_to_time(source_time)
            for d in range(3):
                np.testing.assert_allclose(p.at(time-1e-8, d), p.at(time+1e-8, d), atol=1e-5)
        for d in [1, 2]:
            np.testing.assert_allclose(p.at(p.duration, d), 0., atol=1e-12)

    def test_invalid_finish_and_overlapping_clock_regions_fail_closed(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid finish and overlapping clock regions fail closed.

                Exige rejeição por ValueError.
        """
        for kwargs in [dict(finish_deg=[208, -55]), dict(base_delta_deg=np.nan),
                       dict(shoulder_delta_deg=500), dict(start_s=14.),
                       dict(roll_bridge_speed_deg_s=0), dict(elbow_arc_deg=np.nan),
                       dict(shoulder_arc_deg=np.inf)]:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                ContinuousFollowThrough(self.old, **kwargs)
        for core, blend in [([15., 23.], 1.5), ([17.05, 25.], 1.5), ([18., np.nan], 1.5),
                            ([17.05, 23.], 0.)]:
            with self.subTest(core=core), self.assertRaises(ValueError):
                RetimedSwing(self.path, 19., 9.1, self.path.ball_time,
                             followthrough_core=core, followthrough_blend_s=blend)

    def test_forearm_arc_keeps_entry_and_exit_c2_without_a_rest_waypoint(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: forearm arc keeps entry and exit c2 without a rest waypoint.

                Contrato assertGreater: np.linalg.norm(arc.at(mid, 1)), 0.1.
                Contrato assertGreater: arc.at(mid)[2] - plain.at(mid)[2], np.deg2rad(25.0).
                Contrato assert_allclose: arc.at(arc.start_s - 1e-08, d), arc.at(arc.start_s +
        1e-08, d).
                Compara numericamente arc.at(arc.start_s - 1e-08, d), arc.at(arc.start_s +
        1e-08, d) com as tolerâncias explícitas do ensaio.
        """
        arc = ContinuousFollowThrough(self.old, elbow_arc_deg=30., shoulder_arc_deg=15.)
        plain = self.path
        for time in [arc.start_s, arc.duration]:
            for d in range(3):
                np.testing.assert_allclose(arc.at(time, d), plain.at(time, d), atol=1e-10)
        for d in range(3):
            np.testing.assert_allclose(arc.at(arc.start_s-1e-8, d),
                                       arc.at(arc.start_s+1e-8, d), atol=1e-6)
        mid = (arc.start_s+arc.duration)/2
        self.assertGreater(np.linalg.norm(arc.at(mid, 1)), .1)
        self.assertGreater(arc.at(mid)[2]-plain.at(mid)[2], np.deg2rad(25.))
        for t in np.linspace(arc.start_s+.2, arc.duration-.2, 7):
            for d in [1, 2, 3]:
                numeric = (arc.at(t+1e-5, d-1)-arc.at(t-1e-5, d-1))/2e-5
                np.testing.assert_allclose(arc.at(t, d), numeric, atol=1e-7, rtol=1e-6)


if __name__ == '__main__':
    unittest.main()
