r"""
Offline trajectory endpoints and continuity; sockets are forbidden.

Notas de leitura (PT)
Testes offline de fluidity preview. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.simulation.fluidity_preview import build_comparison, Continuous, simulate


class FluidityPreviewTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de fluidity preview. Usa modelos/objetos simulados e ficheiros
    temporários; estes resultados não são evidência de um ensaio físico.
    """
    def test_same_points_duration_and_endpoints_without_network(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: same points duration and endpoints without network.

                Contrato assert_allclose: stopped.points, continuous.points.
                Compara numericamente stopped.points, continuous.points com as tolerâncias
        explícitas do ensaio.
                Compara stopped.duration com continuous.duration.
                Contrato assert_allclose: curve.at(curve.times), curve.points.
        """
        with patch('socket.socket', side_effect=AssertionError('No robot connection')):
            _, stopped, continuous = build_comparison()
            np.testing.assert_allclose(stopped.points, continuous.points)
            self.assertEqual(stopped.duration, continuous.duration)
            for curve in (stopped, continuous):
                np.testing.assert_allclose(curve.at(curve.times), curve.points, atol=1e-12)
                np.testing.assert_allclose(curve.at([0, curve.duration], 1), 0, atol=1e-12)

    def test_continuous_curve_has_no_all_joint_rest_at_interior_points(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: continuous curve has no all joint rest at interior points.

                Contrato assert_allclose: stopped.at(stopped.times[1:-1], 1), 0.
                Compara numericamente stopped.at(stopped.times[1:-1], 1), 0 com as tolerâncias
        explícitas do ensaio.
                Contrato assertTrue: np.all(np.max(abs(continuous.at(continuous.times[1:-1],
        1)), axis=1) > 0.0001).
                Contrato assert_allclose: continuous.at(t - 1e-07, derivative), continuous.at(t
        + 1e-07, derivative).
        """
        _, stopped, continuous = build_comparison()
        np.testing.assert_allclose(stopped.at(stopped.times[1:-1], 1), 0, atol=1e-12)
        self.assertTrue(np.all(np.max(abs(continuous.at(continuous.times[1:-1], 1)), axis=1) > 1e-4))
        for derivative in (0, 1, 2):
            for t in continuous.times[1:-1]:
                np.testing.assert_allclose(continuous.at(t-1e-7, derivative),
                                           continuous.at(t+1e-7, derivative), atol=1e-6)

    def test_duration_must_be_finite_and_within_requested_window(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: duration must be finite and within requested window.

                Exige rejeição por ValueError.
        """
        for duration in (0, 19, 31, float('nan')):
            with self.subTest(duration=duration), self.assertRaises(ValueError):
                build_comparison(duration)

    def test_stationary_initialization_is_gravity_compensated(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: stationary initialization is gravity compensated.

                Contrato assertTrue: metrics['passed'], metrics.
                Contrato assertLess: metrics['max_joint_acceleration_rad_s2'], 0.01.
        """
        swing, stopped, _ = build_comparison()
        stationary = Continuous([0., .02], np.array([stopped.points[0], stopped.points[0]]))
        with patch('socket.socket', side_effect=AssertionError('No robot connection')):
            metrics, _ = simulate(stationary, swing.ball)
        self.assertTrue(metrics['passed'], metrics)
        self.assertLess(metrics['max_joint_acceleration_rad_s2'], .01)

    def test_float_duration_does_not_create_a_near_duplicate_endpoint(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: float duration does not create a near duplicate endpoint.

                Contrato assertTrue: metrics['passed'], metrics.
                Contrato assertGreater: np.diff(arrays['t']).min(), 0.0009.
                Contrato assertAlmostEqual: arrays['t'][-1], duration.
        """
        swing, stopped, _ = build_comparison()
        for duration in (.020000000000000004, .021):
            stationary = Continuous([0., duration], np.array([stopped.points[0], stopped.points[0]]))
            metrics, arrays = simulate(stationary, swing.ball)
            self.assertTrue(metrics['passed'], metrics)
            self.assertGreater(np.diff(arrays['t']).min(), .0009)
            self.assertAlmostEqual(arrays['t'][-1], duration)


if __name__ == '__main__':
    unittest.main()
