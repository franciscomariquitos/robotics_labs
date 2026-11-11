r"""
Correct only the approved upswing timing, preserving every spatial pose.

Notas de leitura (PT)
Testes offline de upswing timing. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
from pathlib import Path
import sys
import json
import unittest
from unittest.mock import patch
import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from lite6lab.core.kinematics import Kinematics
from lite6lab.swing.upswing_timing import UpswingTiming
from lite6lab.swing.locked_finish import LockedFinish
from lite6lab.swing.passage_smoothing import SmoothedPassage
from lite6lab.swing.continuous_followthrough import ContinuousFollowThrough
from lite6lab.swing.swing_clock import RetimedSwing


class UpswingTimingTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de upswing timing. Usa modelos/objetos simulados e ficheiros temporários;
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
            # Exercise the original 19s clock independently of newer presets.
            config = json.loads((LAB/'tests/fixtures/swing_open_fast.json').read_text())
            raw = ContinuousFollowThrough(SmoothedPassage(LockedFinish(config['base_controls'])))
            cls.original = RetimedSwing(raw, 19., 9.1, raw.ball_time,
                followthrough_core=[18.5, 23.], followthrough_blend_s=2.)
            cls.plan = UpswingTiming(cls.original, 13.8, 16.8, 1.3, 1.8)
            cls.kin = Kinematics('mjcf')

    def test_downswing_and_terminal_timing_are_unchanged(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: downswing and terminal timing are unchanged.

                Compara p.duration com 19.0.
                Contrato assert_array_equal: p.at(p.duration), self.original.at(p.duration).
                Contrato assert_array_equal: p.at(times, derivative), self.original.at(times,
        derivative).
                Contrato assert_allclose: p.at(p.duration, derivative), 0.0.
        """
        p = self.plan
        times = np.r_[np.linspace(0., p.start, 501), np.linspace(p.end, p.duration, 101)]
        for derivative in range(3):
            np.testing.assert_array_equal(p.at(times, derivative), self.original.at(times, derivative))
        self.assertEqual(p.duration, 19.)
        np.testing.assert_array_equal(p.at(p.duration), self.original.at(p.duration))
        for derivative in [1, 2]:
            np.testing.assert_allclose(p.at(p.duration, derivative), 0., atol=1e-12)

    def test_all_approved_joint_poses_and_their_order_are_preserved(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: all approved joint poses and their order are preserved.

                Contrato assertTrue: np.all(np.diff(new_times) > 0).
                Contrato assert_allclose: p.original_time(new_times), old_times.
                Compara numericamente p.original_time(new_times), old_times com as tolerâncias
        explícitas do ensaio.
                Contrato assert_allclose: p.at(new_times), self.original.at(old_times).
        """
        p = self.plan
        old_times = np.unique(np.r_[np.linspace(0, p.duration, 2001), self.original.times])
        new_times = p.original_time_to_time(old_times)
        self.assertTrue(np.all(np.diff(new_times) > 0))
        np.testing.assert_allclose(p.original_time(new_times), old_times, atol=1e-8)
        np.testing.assert_allclose(p.at(new_times), self.original.at(old_times), atol=1e-8)
        np.testing.assert_allclose(p.points, self.original.points, atol=1e-9)

    def test_tcp_speed_fade_is_removed_from_the_middle_of_the_upswing(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: tcp speed fade is removed from the middle of the upswing.

                Contrato assertGreater: (before.max() - before.min()) / before.max(), 0.2.
                Contrato assertLess: after.std() / after.mean(), 0.002.
                Contrato assert_allclose: after, p.target_tcp_speed.
                Compara numericamente after, p.target_tcp_speed com as tolerâncias explícitas do
        ensaio.
        """
        def speeds(plan, times):
            r"""
            Notas de leitura (PT)
            Auxiliar do cenário de teste speeds. Os argumentos/efeitos são locais à fixture; as
            asserções do teste que o chama especificam o resultado e as operações que devem ser
            recusadas.
            """
            return np.array([np.linalg.norm(self.kin.jacobian(q)[:3]@v)
                for q, v in zip(plan.at(times), plan.at(times, 1))])
        p = self.plan
        before = speeds(self.original, np.linspace(*p.original_core, 501))
        after = speeds(p, np.linspace(*p.core_time, 501))
        self.assertGreater((before.max()-before.min())/before.max(), .20)
        self.assertLess(after.std()/after.mean(), .002)
        np.testing.assert_allclose(after, p.target_tcp_speed, rtol=1e-4, atol=1e-6)

    def test_local_joins_are_c2_and_derivatives_match_finite_differences(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: local joins are c2 and derivatives match finite differences.

                Contrato assert_allclose: p.at(time - 1e-08, derivative), p.at(time + 1e-08,
        derivative).
                Compara numericamente p.at(time - 1e-08, derivative), p.at(time + 1e-08,
        derivative) com as tolerâncias explícitas do ensaio.
                Contrato assert_allclose: p.at(time, derivative), numerical.
                Compara numericamente p.at(time, derivative), numerical com as tolerâncias
        explícitas do ensaio.
        """
        p = self.plan
        for time in [p.start, p.end, *p.core_time]:
            for derivative in range(3):
                np.testing.assert_allclose(p.at(time-1e-8, derivative),
                                           p.at(time+1e-8, derivative), atol=1e-5)
        for time in [12.9, 14.3, 16.1, 17.8, 18.8]:
            for derivative in [1, 2, 3]:
                h = 1e-6
                numerical = (p.at(time+h, derivative-1)-p.at(time-h, derivative-1))/(2*h)
                np.testing.assert_allclose(p.at(time, derivative), numerical, atol=2e-4, rtol=2e-5)

    def test_invalid_windows_and_times_are_rejected(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid windows and times are rejected.

                Exige rejeição por ValueError.
        """
        for options in [dict(core_start_s=np.nan), dict(core_end_s=np.inf),
                        dict(entry_blend_s=0), dict(exit_blend_s=-1),
                        dict(core_end_s=18.), dict(core_start_s=10.)]:
            args = dict(core_start_s=13.8, core_end_s=16.8, entry_blend_s=1.3, exit_blend_s=1.8)
            args.update(options)
            with self.subTest(options=options), self.assertRaises(ValueError):
                UpswingTiming(self.original, **args)
        with self.assertRaises(ValueError):
            self.plan.original_time(np.nan)
        with self.assertRaises(ValueError):
            self.plan.at(15., 4)


if __name__ == '__main__':
    unittest.main()
