r"""
A forward J3 return must overlap the other axes, without another joint stop.

Notas de leitura (PT)
Testes offline de curved finish. As fixtures usam identificadores sintéticos e os testes de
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
from lite6lab.swing.curved_finish import CurvedFinish
from lite6lab.core.kinematics import Kinematics
from lite6lab.swing.swing_clock import RetimedSwing
from .swing_fixtures import legacy_curved_config


class CurvedFinishTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de curved finish. Usa modelos/objetos simulados e ficheiros temporários;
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
            config = legacy_curved_config()
            config.pop('curved_finish', None)
            cls.original = build(config).path.path
            cls.path = CurvedFinish(cls.original)
            cls.clock = RetimedSwing(cls.path, config['duration_s'], **config['clock'])

    def test_only_late_finish_changes_and_ball_pose_is_exact(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: only late finish changes and ball pose is exact.

                Contrato assert_array_equal: p.at(t, d), self.original.at(t, d).
                Compara now com old.
                Contrato assert_array_equal: p.at(now), self.original.at(old).
        """
        p = self.path
        t = np.linspace(0, p.start_s-1e-5, 1001)
        for d in range(4):
            np.testing.assert_array_equal(p.at(t, d), self.original.at(t, d))
        for phase in ['top', 'passage', 'exit']:
            now, old = p.times[p.phase_indices[phase]], self.original.times[self.original.phase_indices[phase]]
            self.assertEqual(now, old)
            np.testing.assert_array_equal(p.at(now), self.original.at(old))

    def test_j3_turns_forward_while_the_other_axes_keep_moving(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: j3 turns forward while the other axes keep moving.

                Contrato assertLessEqual: np.rad2deg(q[:, 2].max()), 200.0 + 1e-06.
                Contrato assertLess: q[:, 2].max(), self.original.at(p.duration)[2].
                Contrato assertAlmostEqual: np.rad2deg(p.at(p.peak_s)[2] - p.at(p.duration)[2]),
        8.0.
                Contrato assertAlmostEqual: p.at(p.peak_s, 1)[2], 0.0.
        """
        p = self.path
        q = p.at(np.linspace(p.start_s, p.duration, 2001))
        self.assertLessEqual(np.rad2deg(q[:, 2].max()), 200.+1e-6)
        self.assertLess(q[:, 2].max(), self.original.at(p.duration)[2])
        self.assertAlmostEqual(np.rad2deg(p.at(p.peak_s)[2]-p.at(p.duration)[2]), 8.)
        self.assertAlmostEqual(p.at(p.peak_s, 1)[2], 0.)
        self.assertLess(p.at(p.peak_s, 2)[2], 0.)
        v = p.at(np.linspace(p.peak_s+.01, p.duration-.05, 501), 1)
        for j, sign in [(0, 1), (1, -1), (2, -1), (3, -1), (4, -1), (5, 1)]:
            self.assertGreater((v[:, j]*sign).min(), 0.)
        kin = Kinematics('mjcf')
        # The geometric parameter is not elapsed time. Test the moving TCP in
        # real seconds after applying the same path clock as the preview.
        time = self.clock.path_time_to_time(p.peak_s)
        velocity = p.at(p.peak_s, 1)*self.clock.source_time(time, 1)
        tcp_speed = np.linalg.norm(kin.jacobian(p.at(p.peak_s))[:3]@velocity)
        self.assertGreater(tcp_speed, .02)

    def test_terminal_posture_is_shorter_without_straightening_the_arm(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: terminal posture is shorter without straightening the arm.

                Contrato assertAlmostEqual: final[2], 192.0.
                Contrato assertAlmostEqual: original[2] - final[2], 16.0.
                Contrato assertGreater: final[2] - 180.0, 10.0.
                Contrato assertLess: final[0], original[0].
        """
        p = self.path
        final = np.rad2deg(p.at(p.duration))
        original = np.rad2deg(self.original.at(p.duration))
        self.assertAlmostEqual(final[2], 192.)
        self.assertAlmostEqual(original[2]-final[2], 16.)
        self.assertGreater(final[2]-180., 10.)
        self.assertLess(final[0], original[0])
        self.assertGreater(final[3], original[3])
        np.testing.assert_allclose(final[[0, 1, 3, 4, 5]]-original[[0, 1, 3, 4, 5]],
                                   [-2., 1., 6., .5, 0.], atol=1e-12)

    def test_joins_are_c2_and_derivatives_match_finite_differences(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: joins are c2 and derivatives match finite differences.

                Contrato assert_allclose: p.at(p.duration, d), 0.0.
                Compara numericamente p.at(p.duration, d), 0.0 com as tolerâncias explícitas do
        ensaio.
                Contrato assert_allclose: p.at(time - 1e-08, d), p.at(time + 1e-08, d).
                Compara numericamente p.at(time - 1e-08, d), p.at(time + 1e-08, d) com as
        tolerâncias explícitas do ensaio.
        """
        p = self.path
        for time in [p.start_s, p.peak_s, p.duration]:
            for d in range(3):
                np.testing.assert_allclose(p.at(time-1e-8, d), p.at(time+1e-8, d), atol=1e-7)
        for time in [22.2, 23., 24.1, 24.3, 25.2]:
            for d in [1, 2, 3]:
                numerical = (p.at(time+1e-5, d-1)-p.at(time-1e-5, d-1))/2e-5
                np.testing.assert_allclose(p.at(time, d), numerical, atol=1e-8, rtol=1e-6)
        for d in [1, 2]:
            np.testing.assert_allclose(p.at(p.duration, d), 0., atol=1e-12)

    def test_invalid_curves_fail_closed(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid curves fail closed.

                Exige rejeição por ValueError.
        """
        for options in [dict(start_s=12.), dict(peak_s=27.), dict(return_deg=0.),
                        dict(peak_deg=100.), dict(peak_deg=np.nan),
                        dict(peak_acceleration_deg_s2=0.), dict(other_delta_deg=[0, 0]),
                        dict(other_delta_deg=[0, 0, 1, 0, 0, 0]), dict(return_deg=300.)]:
            with self.subTest(options=options), self.assertRaises(ValueError):
                CurvedFinish(self.original, **options)
        with self.assertRaises(ValueError):
            self.path.at(np.nan)
        with self.assertRaises(ValueError):
            self.path.at(24., 4)


if __name__ == '__main__':
    unittest.main()
