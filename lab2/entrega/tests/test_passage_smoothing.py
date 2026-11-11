r"""
Position smoothing must preserve the ball, wrist and accepted outer swing.

Notas de leitura (PT)
Testes offline de passage smoothing. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.core.kinematics import Kinematics
from lite6lab.swing.locked_finish import load_controls, LockedFinish
from lite6lab.swing.passage_smoothing import SmoothedPassage


class PassageSmoothingTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de passage smoothing. Usa modelos/objetos simulados e ficheiros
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
            controls = load_controls()
            controls.update(end_j3_deg=185., end_j4_deg=-35.)
            cls.original = LockedFinish(controls)
            cls.plan = SmoothedPassage(cls.original)
            cls.kinematics = Kinematics('mjcf')

    def test_outer_motion_and_all_wrist_derivatives_are_exactly_preserved(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: outer motion and all wrist derivatives are exactly preserved.

                Compara p.phase_indices com p.path.phase_indices.
                Contrato assert_array_equal: p.times, p.path.times.
                Contrato assert_array_equal: p.at(outside, derivative), p.path.at(outside,
        derivative).
                Contrato assert_array_equal: p.at(entire, derivative)[:, 3:], p.path.at(entire,
        derivative)[:, 3:].
        """
        p = self.plan
        outside = np.r_[np.linspace(0., p.start_s, 301, endpoint=False),
                         np.linspace(p.end_s+1e-6, p.duration, 301)]
        entire = np.linspace(0., p.duration, 2001)
        for derivative in range(4):
            np.testing.assert_array_equal(p.at(outside, derivative),
                                          p.path.at(outside, derivative))
            np.testing.assert_array_equal(p.at(entire, derivative)[:, 3:],
                                          p.path.at(entire, derivative)[:, 3:])
        self.assertEqual(p.phase_indices, p.path.phase_indices)
        np.testing.assert_array_equal(p.times, p.path.times)
        for name in ['anchor', 'brake_start', 'ball_time', 'wrist_stop', 'duration']:
            self.assertEqual(getattr(p, name), getattr(p.path, name))

    def test_window_boundaries_match_position_velocity_and_acceleration(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: window boundaries match position velocity and acceleration.

                Contrato assert_allclose: p.at([0.0, p.duration], derivative), 0.0.
                Compara numericamente p.at([0.0, p.duration], derivative), 0.0 com as
        tolerâncias explícitas do ensaio.
                Contrato assert_allclose: p.at(t, derivative), p.path.at(t, derivative).
                Compara numericamente p.at(t, derivative), p.path.at(t, derivative) com as
        tolerâncias explícitas do ensaio.
        """
        p = self.plan
        for t in [p.start_s, p.end_s]:
            for derivative in range(3):
                np.testing.assert_allclose(p.at(t, derivative), p.path.at(t, derivative),
                                           atol=1e-11, rtol=0)
                np.testing.assert_allclose(p.at(t-1e-7, derivative),
                                           p.at(t+1e-7, derivative), atol=2e-6, rtol=0)
        for derivative in [1, 2]:
            np.testing.assert_allclose(p.at([0., p.duration], derivative),
                                       0., atol=1e-11, rtol=0)

    def test_ball_position_and_positive_90_degree_wrist_turn_remain_exact(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: ball position and positive 90 degree wrist turn remain exact.

                Contrato assert_allclose: p.at(ball), p.path.at(ball).
                Compara numericamente p.at(ball), p.path.at(ball) com as tolerâncias explícitas
        do ensaio.
                Contrato assert_allclose: self.kinematics.fk(p.at(ball))[:3, 3], target.
                Compara numericamente self.kinematics.fk(p.at(ball))[:3, 3], target com as
        tolerâncias explícitas do ensaio.
        """
        p = self.plan
        ball = p.ball_time
        np.testing.assert_allclose(p.at(ball), p.path.at(ball), atol=1e-12, rtol=0)
        target = self.kinematics.fk(p.path.at(ball))[:3, 3]
        np.testing.assert_allclose(self.kinematics.fk(p.at(ball))[:3, 3], target,
                                   atol=1e-11, rtol=0)
        top = p.times[p.phase_indices['top']]
        self.assertAlmostEqual(np.rad2deg(p.at(ball)[5]-p.at(top)[5]), 90., places=10)
        np.testing.assert_allclose(self.kinematics.jacobian(p.at(ball))[:3]@p.at(ball, 1),
                                   p.ball_velocity, atol=1e-10, rtol=0)

    def test_dense_ik_curve_tracks_cartesian_target_without_large_arm_changes(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: dense ik curve tracks cartesian target without large arm changes.

                Contrato assert_allclose: actual, p.cartesian(times).
                Compara numericamente actual, p.cartesian(times) com as tolerâncias explícitas
        do ensaio.
                Contrato assertLess: p.max_ik_error_m, 1e-09.
                Contrato assertGreater: p.minimum_position_jacobian_singular_value, 0.1.
        """
        p = self.plan
        times = np.linspace(p.start_s, p.end_s, 1001)
        q = p.at(times)
        actual = np.array([self.kinematics.fk(qi)[:3, 3] for qi in q])
        np.testing.assert_allclose(actual, p.cartesian(times), atol=2e-8, rtol=0)
        self.assertLess(p.max_ik_error_m, 1e-9)
        self.assertGreater(p.minimum_position_jacobian_singular_value, .1)
        self.assertLess(np.rad2deg(abs(q-p.path.at(times))[:, :3]).max(), 10.)
        self.assertGreater(np.rad2deg(abs(q-p.path.at(times))[:, :3]).max(), 1.)

    def test_analytic_derivatives_agree_with_finite_differences(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: analytic derivatives agree with finite differences.

                Contrato assert_allclose: p.at(t, derivative), numerical.
                Compara numericamente p.at(t, derivative), numerical com as tolerâncias
        explícitas do ensaio.
        """
        p = self.plan
        for t in [9.37, 11.11, p.ball_time-.17, p.ball_time+.31, 16.63]:
            for derivative in [1, 2, 3]:
                # Subtracting second derivatives on 10 ms Bezier intervals loses
                # precision for a much smaller step; 0.1 ms stays within the interval.
                h = 1e-4
                numerical = (p.at(t+h, derivative-1)-p.at(t-h, derivative-1))/(2*h)
                np.testing.assert_allclose(p.at(t, derivative), numerical,
                                           atol=2e-6, rtol=2e-5)

    def test_invalid_windows_or_ball_derivatives_are_rejected(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid windows or ball derivatives are rejected.

                Exige rejeição por ValueError.
        """
        for kwargs in [dict(start_s=-1.), dict(start_s=self.original.ball_time),
                       dict(end_s=self.original.ball_time), dict(end_s=30.),
                       dict(ball_velocity=(0., 0., 0.)),
                       dict(ball_velocity=(0., np.nan, 0.)),
                       dict(ball_velocity=(0., 1.)),
                       dict(ball_acceleration=(0., np.inf, 0.))]:
            with self.subTest(params=kwargs), self.assertRaises(ValueError):
                SmoothedPassage(self.original, **kwargs)
        with self.assertRaises(ValueError):
            self.plan.at(np.nan)
        with self.assertRaises(ValueError):
            self.plan.at(1., 4)


if __name__ == '__main__':
    unittest.main()
