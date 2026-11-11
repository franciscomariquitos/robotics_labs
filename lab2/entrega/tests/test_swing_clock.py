r"""
Arc-length timing changes pace while preserving the authored golf path.

Notas de leitura (PT)
Testes offline de swing clock. As fixtures usam identificadores sintéticos e os testes de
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
from lite6lab.swing.locked_finish import LockedFinish, load_controls
from lite6lab.swing.swing_clock import RetimedSwing


class SwingClockTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de swing clock. Usa modelos/objetos simulados e ficheiros temporários;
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
            controls = load_controls()
            controls.update(end_j3_deg=185., end_j4_deg=-35.)
            cls.path = LockedFinish(controls)
            cls.plan = RetimedSwing(cls.path, 18., 9., cls.path.ball_time)
            cls.settling = RetimedSwing(cls.path, 18., 9., cls.path.ball_time,
                                       settling_pace=[20.5, .14, 1.5])

    def test_settling_allocates_more_time_to_late_motion_without_changing_poses(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: settling allocates more time to late motion without changing poses.

                Contrato assertGreater: p.duration - p.path_time_to_time(22.0), old.duration -
        old.path_time_to_time(22.0).
                Contrato assert_allclose: p.at(p.path_time_to_time(s)), p.path.at(s).
                Compara numericamente p.at(p.path_time_to_time(s)), p.path.at(s) com as
        tolerâncias explícitas do ensaio.
                Contrato assert_allclose: p.source_time(t - 1e-08, d), p.source_time(t + 1e-08,
        d).
        """
        old, p = self.plan, self.settling
        self.assertGreater(p.duration-p.path_time_to_time(22.),
                           old.duration-old.path_time_to_time(22.))
        s = np.linspace(0, p.path.duration, 1001)
        np.testing.assert_allclose(p.at(p.path_time_to_time(s)), p.path.at(s), atol=1e-8)
        for source in [20.5, 22.]:
            t = p.path_time_to_time(source)
            for d in range(3):
                np.testing.assert_allclose(p.source_time(t-1e-8, d),
                                           p.source_time(t+1e-8, d), atol=5e-6)
        for settings in [[12., .14, 1.], [20., 0., 1.], [20., .14, 0.],
                         [25., .14, 2.], [20., np.nan, 1.], [20., .14]]:
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                RetimedSwing(self.path, 18., 9., self.path.ball_time, settling_pace=settings)

    def test_the_same_path_and_phase_poses_are_traversed_30_percent_faster(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: the same path and phase poses are traversed 30 percent faster.

                Contrato assertGreater: 1.0 - p.duration / p.path.duration, 0.3.
                Contrato assertTrue: np.all(np.diff(new_times) > 0).
                Contrato assert_allclose: p.source_time(new_times), source_times.
                Compara numericamente p.source_time(new_times), source_times com as tolerâncias
        explícitas do ensaio.
        """
        p = self.plan
        self.assertGreater(1.-p.duration/p.path.duration, .30)
        source_times = np.unique(np.r_[np.linspace(0., p.path.duration, 2001),
                                       p.path.times, p.path.anchor])
        new_times = p.path_time_to_time(source_times)
        self.assertTrue(np.all(np.diff(new_times) > 0))
        np.testing.assert_allclose(p.source_time(new_times), source_times,
                                   atol=1e-7, rtol=0)
        np.testing.assert_allclose(p.at(new_times), p.path.at(source_times),
                                   atol=1e-8, rtol=0)
        np.testing.assert_allclose(p.points, p.path.points, atol=1e-10, rtol=0)
        self.assertEqual(p.phase_indices, p.path.phase_indices)
        self.assertAlmostEqual(p.source_time(p.anchor), p.path.anchor, places=10)

    def test_core_tcp_speed_is_constant_and_the_wrist_turn_stays_positive_90(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: core tcp speed is constant and the wrist turn stays positive 90.

                Contrato assertLess: np.std(speed) / np.mean(speed), 0.002.
                Contrato assert_allclose: speed, p.expected_core_tcp_speed.
                Compara numericamente speed, p.expected_core_tcp_speed com as tolerâncias
        explícitas do ensaio.
                Contrato assertAlmostEqual: np.rad2deg(p.at(ball)[5] - p.at(top)[5]), 90.0.
        """
        p = self.plan
        times = np.linspace(*p.core_time, 501)
        q, v = p.at(times), p.at(times, 1)
        kin = Kinematics('mjcf')
        speed = np.array([np.linalg.norm(kin.jacobian(qi)[:3]@vi)
                          for qi, vi in zip(q, v)])
        self.assertLess(np.std(speed)/np.mean(speed), 2e-3)
        np.testing.assert_allclose(speed, p.expected_core_tcp_speed,
                                   atol=5e-5, rtol=2e-3)
        top, ball = [p.times[p.phase_indices[key]] for key in ['top', 'passage']]
        self.assertAlmostEqual(np.rad2deg(p.at(ball)[5]-p.at(top)[5]), 90., places=9)
        self.assertGreaterEqual(p.at(np.linspace(top, ball, 501), 1)[:, 5].min(), -1e-10)

    def test_clock_and_joint_derivatives_agree_with_finite_differences(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: clock and joint derivatives agree with finite differences.

                Contrato assert_allclose: p.at(t, derivative), expected.
                Compara numericamente p.at(t, derivative), expected com as tolerâncias
        explícitas do ensaio.
                Contrato assert_allclose: p.source_time(t, derivative), clock_expected.
                Compara numericamente p.source_time(t, derivative), clock_expected com as
        tolerâncias explícitas do ensaio.
        """
        p = self.plan
        times = [.23*p.duration, np.mean(p.core_time), .89*p.duration]
        for t in times:
            for derivative in [1, 2, 3]:
                with self.subTest(time=t, derivative=derivative):
                    h = 1e-6
                    expected = (p.at(t+h, derivative-1)-p.at(t-h, derivative-1))/(2*h)
                    np.testing.assert_allclose(p.at(t, derivative), expected,
                                               atol=2e-4, rtol=2e-5)
                    clock_expected = (p.source_time(t+h, derivative-1)
                                      -p.source_time(t-h, derivative-1))/(2*h)
                    np.testing.assert_allclose(p.source_time(t, derivative),
                                               clock_expected, atol=2e-4, rtol=2e-5)

    def test_blends_are_c2_endpoint_rest_and_locked_joints_are_preserved(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: blends are c2 endpoint rest and locked joints are preserved.

                Contrato assert_allclose: p.at(held_times)[:, held], expected.
                Compara numericamente p.at(held_times)[:, held], expected com as tolerâncias
        explícitas do ensaio.
                Contrato assert_allclose: p.at([0.0, p.duration], derivative), 0.0.
                Compara numericamente p.at([0.0, p.duration], derivative), 0.0 com as
        tolerâncias explícitas do ensaio.
        """
        p = self.plan
        boundaries = [p.core_start_s-p.blend_s, p.core_start_s,
                      p.core_end_s, p.core_end_s+p.blend_s,
                      p.path.anchor, p.path.brake_start, p.path.wrist_stop]
        for source_time in boundaries:
            t = p.path_time_to_time(source_time)
            for derivative in range(3):
                np.testing.assert_allclose(p.at(t-1e-8, derivative),
                                           p.at(t+1e-8, derivative),
                                           atol=5e-6, rtol=0)
                np.testing.assert_allclose(p.source_time(t-1e-8, derivative),
                                           p.source_time(t+1e-8, derivative),
                                           atol=5e-6, rtol=0)
        for derivative in [1, 2]:
            np.testing.assert_allclose(p.at([0., p.duration], derivative),
                                       0., atol=1e-10, rtol=0)
            np.testing.assert_allclose(p.at([-.1, p.duration+.1], derivative),
                                       0., atol=1e-10, rtol=0)
        held_times = np.linspace(p.anchor, p.duration, 401)
        held = [0, 1, 4, 5]
        expected = np.broadcast_to(p.at(p.anchor)[held], (len(held_times), len(held)))
        np.testing.assert_allclose(p.at(held_times)[:, held], expected, atol=1e-12, rtol=0)
        for derivative in [1, 2]:
            np.testing.assert_allclose(p.at(held_times, derivative)[:, held],
                                       0., atol=1e-12, rtol=0)

    def test_invalid_clocks_fail_before_a_motion_is_produced(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid clocks fail before a motion is produced.

                Exige rejeição por ValueError.
        """
        for kwargs in [dict(duration=0), dict(duration=np.nan),
                       dict(core_start_s=14.9), dict(core_start_s=.2),
                       dict(core_end_s=26.), dict(blend_s=0),
                       dict(outside_pace=0), dict(outside_pace=np.inf)]:
            params = dict(duration=18., core_start_s=9., core_end_s=self.path.ball_time)
            params.update(kwargs)
            with self.subTest(params=kwargs), self.assertRaises(ValueError):
                RetimedSwing(self.path, **params)
        for derivative in [-1, 4]:
            with self.assertRaises(ValueError):
                self.plan.at(1., derivative)
        with self.assertRaises(ValueError):
            self.plan.source_time(np.nan)

    def test_a_stationary_core_is_rejected_instead_of_dividing_by_zero(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: a stationary core is rejected instead of dividing by zero.

                Exige rejeição por ValueError, 'positive'.
        """
        class Stationary:
            r"""
            Notas de leitura (PT)
            Objeto de teste Stationary: implementa apenas o protocolo necessário à regressão. As
            respostas e o relógio são sintéticos; nenhum método comunica com hardware real.
            """
            duration = 3.
            times = np.array([0., 1., 2., 3.])
            phase_indices = dict(top=1, passage=2, exit=3)

            def at(self, times, derivative=0):
                r"""
                Notas de leitura (PT)
                Auxiliar do cenário de teste at. Os argumentos/efeitos são locais à fixture; as
                asserções do teste que o chama especificam o resultado e as operações que devem
                ser recusadas.
                """
                shape = np.asarray(times).shape+(6,)
                return np.zeros(shape)

        with self.assertRaisesRegex(ValueError, 'positive'):
            RetimedSwing(Stationary(), 2., 1., 2., blend_s=.2)


if __name__ == '__main__':
    unittest.main()
