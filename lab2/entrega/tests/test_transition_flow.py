r"""
Regression: faster motion must not recreate the post-ball speed valley.

Notas de leitura (PT)
Testes offline de transition flow. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from lite6lab.swing.swing_profile import build
from lite6lab.swing.coordinated_roll import CoordinatedRoll
from lite6lab.swing.curved_finish import CurvedFinish
from lite6lab.core.kinematics import Kinematics
from .swing_fixtures import legacy_curved_config


class TransitionFlowTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de transition flow. Usa modelos/objetos simulados e ficheiros temporários;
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
            cls.plan = build(legacy_curved_config())
            cls.kin = Kinematics('mjcf')

    def test_faster_reference_has_no_tcp_speed_dip_across_ball_and_upswing(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: faster reference has no tcp speed dip across ball and upswing.

                Contrato assertIsInstance: p, CoordinatedRoll.
                Contrato assertLessEqual: p.duration, 16.0.
                Contrato assertGreater: speed.min(), 0.2.
                Contrato assertLess: speed.std() / speed.mean(), 0.001.
        """
        p = self.plan
        self.assertIsInstance(p, CoordinatedRoll)
        self.assertLessEqual(p.duration, 16.)
        t = np.linspace(*p.core_time, 1501)
        speed = np.array([np.linalg.norm(self.kin.jacobian(q)[:3]@v)
            for q, v in zip(p.at(t), p.at(t, 1))])
        self.assertGreater(speed.min(), .20)
        self.assertLess(speed.std()/speed.mean(), .001)
        self.assertGreater(speed.min()/speed.max(), .999)
        self.assertGreater(p.ball_time, t[0])
        self.assertLess(p.ball_time, t[-1])

    def test_roll_preserves_tcp_positions_and_approved_key_poses(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: roll preserves tcp positions and approved key poses.

                Contrato assert_array_equal: p.at(t)[:, :5], p.path.at(t)[:, :5].
                Contrato assertAlmostEqual: np.rad2deg(p.at(p.ball_time)[5] - p.at(p.top)[5]),
        90.0.
                Contrato assertGreater: roll_speed.min(), 0.0.
                Contrato assert_allclose: self.kin.fk(q)[:3, 3], self.kin.fk(original)[:3, 3].
        """
        p = self.plan
        t = np.linspace(0, p.duration, 301)
        np.testing.assert_array_equal(p.at(t)[:, :5], p.path.at(t)[:, :5])
        for q, original in zip(p.at(t), p.path.at(t)):
            np.testing.assert_allclose(self.kin.fk(q)[:3, 3],
                self.kin.fk(original)[:3, 3], atol=1e-12)
        for time in [0., p.top, p.ball_time, p.duration]:
            np.testing.assert_allclose(p.at(time), p.path.at(time), atol=1e-12)
        self.assertAlmostEqual(np.rad2deg(p.at(p.ball_time)[5]-p.at(p.top)[5]), 90.)
        roll_speed = p.at(np.linspace(p.top, p.duration-.01, 1001), 1)[:, 5]
        self.assertGreater(roll_speed.min(), 0.)

    def test_short_bridge_keeps_key_poses_and_limits_geometric_changes(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: short bridge keeps key poses and limits geometric changes.

                Contrato assertLess: np.rad2deg(delta[:, :3].max()), 6.0.
                Contrato assert_array_equal: delta[:, 3:], 0.0.
                Contrato assert_allclose: self.plan.at(self.plan.duration), clock.path.target.
                Compara numericamente self.plan.at(self.plan.duration), clock.path.target com as
        tolerâncias explícitas do ensaio.
        """
        clock = self.plan.path
        bridge = clock.path
        if isinstance(bridge, CurvedFinish):
            bridge = bridge.path
        original = bridge.path
        s = np.linspace(bridge.start_s, bridge.end_s, 1001)
        delta = abs(bridge.at(s)-original.at(s))
        self.assertLess(np.rad2deg(delta[:, :3].max()), 6.)
        np.testing.assert_array_equal(delta[:, 3:], 0.)
        for phase in ['top', 'passage']:
            time = original.times[original.phase_indices[phase]]
            np.testing.assert_allclose(bridge.at(time), original.at(time), atol=1e-12)
        np.testing.assert_allclose(self.plan.at(self.plan.duration), clock.path.target, atol=1e-12)
        for d in range(3):
            outside = np.r_[np.linspace(0, bridge.start_s, 101),
                            np.linspace(bridge.end_s, bridge.duration, 101)]
            np.testing.assert_array_equal(bridge.at(outside, d), original.at(outside, d))

    def test_joins_are_c2_and_derivatives_are_consistent(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: joins are c2 and derivatives are consistent.

                Contrato assert_allclose: p.at(p.duration, d), 0.0.
                Compara numericamente p.at(p.duration, d), 0.0 com as tolerâncias explícitas do
        ensaio.
                Contrato assert_allclose: p.at(time - 1e-08, d), p.at(time + 1e-08, d).
                Compara numericamente p.at(time - 1e-08, d), p.at(time + 1e-08, d) com as
        tolerâncias explícitas do ensaio.
        """
        p = self.plan
        clock = p.path
        bridge = clock.path.path if isinstance(clock.path, CurvedFinish) else clock.path
        joins = [p.top, p.ball_time, p.anchor,
                 *clock.path_time_to_time([bridge.start_s, bridge.end_s]), *p.core_time]
        if isinstance(clock.path, CurvedFinish):
            joins.extend(clock.path_time_to_time([clock.path.start_s, clock.path.peak_s]))
        for time in joins:
            for d in range(3):
                np.testing.assert_allclose(p.at(time-1e-8, d), p.at(time+1e-8, d), atol=2e-5)
        for time in np.linspace(p.top+.1, p.duration-.1, 11):
            for d in [1, 2, 3]:
                numerical = (p.at(time+1e-6, d-1)-p.at(time-1e-6, d-1))/2e-6
                np.testing.assert_allclose(p.at(time, d), numerical, atol=3e-4, rtol=1e-4)
        for d in [1, 2]:
            np.testing.assert_allclose(p.at(p.duration, d), 0., atol=1e-12)

    def test_invalid_rolls_fail_without_sdk_or_hardware(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid rolls fail without sdk or hardware.

                Exige rejeição por ValueError.
        """
        p = self.plan
        for speed in [0., -1., np.nan, np.inf, 1000.]:
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                CoordinatedRoll(p.path, passage_speed_deg_s=speed)
        with self.assertRaises(ValueError):
            p.at(np.nan)
        with self.assertRaises(ValueError):
            p.at(1., 4)

    def test_final_j3_return_has_lateral_flow_and_overlapping_axes(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: final j3 return has lateral flow and overlapping axes.

                Contrato assertIsInstance: tail, CurvedFinish.
                Contrato assertAlmostEqual: np.rad2deg(p.at(peak)[2]), 200.0.
                Contrato assertAlmostEqual: np.rad2deg(p.at(p.duration)[2]), 192.0.
                Contrato assertGreater: speed.min(), 0.025.
        """
        p = self.plan
        tail = p.path.path
        self.assertIsInstance(tail, CurvedFinish)
        peak = float(p.path.path_time_to_time(tail.peak_s))
        self.assertAlmostEqual(np.rad2deg(p.at(peak)[2]), 200.)
        self.assertAlmostEqual(np.rad2deg(p.at(p.duration)[2]), 192.)
        velocity = p.at(peak, 1)
        for j, sign in [(0, 1), (1, -1), (3, -1), (4, -1), (5, 1)]:
            self.assertGreater(velocity[j]*sign, 0.)
        times = np.linspace(peak-.2, peak+.2, 301)
        speed = np.array([np.linalg.norm(self.kin.jacobian(q)[:3]@v)
            for q, v in zip(p.at(times), p.at(times, 1))])
        # Avoid the near-stationary cusp of the first straight return trial.
        self.assertGreater(speed.min(), .025)


if __name__ == '__main__':
    unittest.main()
