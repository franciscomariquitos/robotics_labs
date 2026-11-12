r"""
Preserve the accepted swing while opening its elbow and wrist offline.

Notas de leitura (PT)
Testes offline de open finish. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from lite6lab.swing.locked_finish import LockedFinish, load_controls
from lite6lab.swing.open_finish import OpenFinish, finish_geometry


class OpenFinishTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de open finish. Usa modelos/objetos simulados e ficheiros temporários;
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
            cls.baseline = LockedFinish(load_controls(LAB/'tests/fixtures/swing_finish_refined.json'))
            cls.plan = OpenFinish(cls.baseline, [208, -55, -55, 130], .55)

    def test_accepted_motion_is_exact_before_the_cutoff(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: accepted motion is exact before the cutoff.

                Contrato assert_allclose: p.at(times, derivative), self.baseline.at(times,
        derivative).
                Compara numericamente p.at(times, derivative), self.baseline.at(times,
        derivative) com as tolerâncias explícitas do ensaio.
                Contrato assert_allclose: p.at(p.anchor - 0.01, derivative),
        self.baseline.at(p.anchor - 0.01, derivative).
                Compara numericamente p.at(p.anchor - 0.01, derivative),
        self.baseline.at(p.anchor - 0.01, derivative) com as tolerâncias explícitas do ensaio.
        """
        p = self.plan
        times = np.r_[np.linspace(0, p.anchor, 1001),
                      np.nextafter(p.anchor, -np.inf)]
        for derivative in range(3):
            np.testing.assert_allclose(p.at(times, derivative),
                self.baseline.at(times, derivative), atol=1e-12, rtol=0)
            np.testing.assert_allclose(p.at(p.anchor-.01, derivative),
                self.baseline.at(p.anchor-.01, derivative), atol=1e-12, rtol=0)

    def test_base_and_shoulder_stay_fixed_while_wrist_opens(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: base and shoulder stay fixed while wrist opens.

                Contrato assert_allclose: q[:, :2], np.broadcast_to(p.at(p.anchor)[:2], q[:,
        :2].shape).
                Compara numericamente q[:, :2], np.broadcast_to(p.at(p.anchor)[:2], q[:,
        :2].shape) com as tolerâncias explícitas do ensaio.
                Contrato assert_allclose: np.rad2deg(q[-1, 2:]), [208, -55, -55, 130].
                Compara numericamente np.rad2deg(q[-1, 2:]), [208, -55, -55, 130] com as
        tolerâncias explícitas do ensaio.
        """
        p = self.plan
        times = np.linspace(p.anchor, p.duration, 1001)
        q = p.at(times)
        np.testing.assert_allclose(q[:, :2],
            np.broadcast_to(p.at(p.anchor)[:2], q[:, :2].shape), atol=1e-12)
        for derivative in (1, 2):
            np.testing.assert_allclose(p.at(times, derivative)[:, :2], 0, atol=1e-12)
        np.testing.assert_allclose(np.rad2deg(q[-1, 2:]),
                                   [208, -55, -55, 130], atol=1e-12)
        wrist_changes = np.rad2deg(q[-1, 4:]-q[0, 4:])
        self.assertAlmostEqual(wrist_changes[0], -20, delta=.05)
        self.assertAlmostEqual(wrist_changes[1], 35, places=10)

    def test_roll_finishes_before_the_bend_and_does_not_continue(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: roll finishes before the bend and does not continue.

                Contrato assertLess: p.roll_stop, p.duration.
                Contrato assertGreater: abs(p.at(p.roll_stop)[4] - p.at(p.duration)[4]),
        np.deg2rad(3).
                Contrato assertLess: p.at(p.roll_stop, 1)[4], 0.
                Contrato assert_allclose: p.at(times)[:, 5], np.deg2rad(130).
        """
        p = self.plan
        self.assertLess(p.roll_stop, p.duration)
        self.assertGreater(abs(p.at(p.roll_stop)[4]-p.at(p.duration)[4]),
                           np.deg2rad(3))
        self.assertLess(p.at(p.roll_stop, 1)[4], 0)
        times = np.linspace(p.roll_stop, p.duration, 501)
        np.testing.assert_allclose(p.at(times)[:, 5], np.deg2rad(130), atol=1e-12)
        for derivative in (1, 2):
            np.testing.assert_allclose(p.at(times, derivative)[:, 5], 0, atol=1e-12)
        roll_times = np.linspace(p.anchor, p.roll_stop, 501)
        self.assertGreaterEqual(p.at(roll_times, 1)[:, 5].min(), -1e-12)

    def test_authorized_small_shoulder_compensation_opens_space_without_base_turn(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: authorized small shoulder compensation opens space without base turn.

                Contrato assert_allclose: p.at(times)[:, 0], self.baseline.at(p.anchor)[0].
                Compara numericamente p.at(times)[:, 0], self.baseline.at(p.anchor)[0] com as
        tolerâncias explícitas do ensaio.
                Contrato assertAlmostEqual: shoulder[-1], -5.0.
                Contrato assertTrue: np.all(np.diff(shoulder) <= 1e-10).
        """
        p = OpenFinish(self.baseline, [208, -55, -55, 130], .55, -5.)
        times = np.linspace(p.anchor, p.duration, 501)
        np.testing.assert_allclose(p.at(times)[:, 0], self.baseline.at(p.anchor)[0], atol=1e-12)
        shoulder = np.rad2deg(p.at(times)[:, 1]-p.at(p.anchor)[1])
        self.assertAlmostEqual(shoulder[-1], -5., places=10)
        self.assertTrue(np.all(np.diff(shoulder) <= 1e-10))
        self.assertGreater(finish_geometry(p)['head_distance_m'],
                           finish_geometry(self.plan)['head_distance_m']+.02)
        for derivative in range(3):
            np.testing.assert_allclose(p.at(p.anchor-1e-7, derivative),
                                       p.at(p.anchor+1e-7, derivative), atol=1e-6)

    def test_cutoff_and_roll_stop_are_c2_and_the_finish_is_at_rest(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: cutoff and roll stop are c2 and the finish is at rest.

                Contrato assert_allclose: p.at([0, p.duration], derivative), 0.
                Compara numericamente p.at([0, p.duration], derivative), 0 com as tolerâncias
        explícitas do ensaio.
                Contrato assert_allclose: p.at(time - 1e-07, derivative), p.at(time + 1e-07,
        derivative).
                Compara numericamente p.at(time - 1e-07, derivative), p.at(time + 1e-07,
        derivative) com as tolerâncias explícitas do ensaio.
        """
        p = self.plan
        for time in (p.anchor, p.roll_stop):
            for derivative in range(3):
                np.testing.assert_allclose(p.at(time-1e-7, derivative),
                    p.at(time+1e-7, derivative), atol=1e-6, rtol=0)
        for derivative in (1, 2):
            np.testing.assert_allclose(p.at([0, p.duration], derivative), 0, atol=1e-12)
        for time in (p.anchor+.3, (p.anchor+p.roll_stop)/2,
                     (p.roll_stop+p.duration)/2):
            for derivative in (1, 2):
                finite_difference = (p.at(time+1e-5, derivative-1)
                                     -p.at(time-1e-5, derivative-1))/2e-5
                np.testing.assert_allclose(p.at(time, derivative), finite_difference,
                                           atol=1e-8, rtol=0)

    def test_finish_moves_outward_and_removes_the_parallel_alignment(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: finish moves outward and removes the parallel alignment.

                Contrato assertGreater: after['head_distance_m'], before['head_distance_m'] +
        0.025.
                Contrato assertAlmostEqual: before['upper_forearm_nonparallel_deg'], 5.
                Contrato assertGreaterEqual: after['upper_forearm_nonparallel_deg'], 25.
                Contrato assertGreater: after['wrist_bend_deg'] - before['wrist_bend_deg'], 19.
        """
        before, after = finish_geometry(self.baseline), finish_geometry(self.plan)
        self.assertGreater(after['head_distance_m'], before['head_distance_m']+.025)
        self.assertAlmostEqual(before['upper_forearm_nonparallel_deg'], 5, delta=.01)
        self.assertGreaterEqual(after['upper_forearm_nonparallel_deg'], 25)
        self.assertGreater(after['wrist_bend_deg']-before['wrist_bend_deg'], 19)
        self.assertLess(np.rad2deg(np.arcsin(abs(after['tool_z'][2]))), 15)
        self.assertGreater(after['tool_outward_cosine'], .8)

    def test_invalid_angles_and_nonfinite_parameters_are_rejected(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid angles and nonfinite parameters are rejected.

                Exige rejeição por ValueError.
        """
        for angles in ([208, -55, -55], [208, -55, -55, 130, 0],
                       [np.nan, -55, -55, 130], [208, -55, -55, np.inf],
                       [500, -55, -55, 130], [208, -55, -125, 130]):
            with self.subTest(angles=angles), self.assertRaises(ValueError):
                OpenFinish(self.baseline, angles)
        for fraction in (np.nan, np.inf, 0, .249, 1.001):
            with self.subTest(fraction=fraction), self.assertRaises(ValueError):
                OpenFinish(self.baseline, [208, -55, -55, 130], fraction)
        for compensation in (np.nan, np.inf, 500):
            with self.subTest(compensation=compensation), self.assertRaises(ValueError):
                OpenFinish(self.baseline, [208, -55, -55, 130], .55, compensation)


if __name__ == '__main__':
    unittest.main()
