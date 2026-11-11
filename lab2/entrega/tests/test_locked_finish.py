r"""
The photographed cutoff must hold four joints exactly and preserve C2 motion.

Notas de leitura (PT)
Testes offline de locked finish. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import copy
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lite6lab.swing.locked_finish import load_controls, LockedFinish, lock_metrics, validate_controls


class LockedFinishTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de locked finish. Usa modelos/objetos simulados e ficheiros temporários;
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
            cls.controls = load_controls()
            cls.plan = LockedFinish(cls.controls)

    def test_base_shoulder_and_wrist_are_constant_after_photo(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: base shoulder and wrist are constant after photo.

                Contrato assert_allclose: p.at(p.anchor)[:4], p.source.at(p.anchor)[:4].
                Compara numericamente p.at(p.anchor)[:4], p.source.at(p.anchor)[:4] com as
        tolerâncias explícitas do ensaio.
                Contrato assert_allclose: actual, expected.
                Compara numericamente actual, expected com as tolerâncias explícitas do ensaio.
        """
        p = self.plan
        t = np.linspace(p.anchor, p.duration, 1001)
        for derivative in range(3):
            actual = p.at(t, derivative)[:, [0, 1, 4, 5]]
            expected = np.broadcast_to(p.at(p.anchor)[[0, 1, 4, 5]], actual.shape) if derivative == 0 else np.zeros_like(actual)
            np.testing.assert_allclose(actual, expected, atol=1e-12)
        np.testing.assert_allclose(p.at(p.anchor)[:4], p.source.at(p.anchor)[:4], atol=1e-12)

    def test_j3_folds_back_j4_turns_left_and_wrist_roll_is_reduced(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: j3 folds back j4 turns left and wrist roll is reduced.

                Contrato assertGreater: m['j3_turn_after_anchor_deg'], 100.0.
                Contrato assertLess: m['j4_turn_after_anchor_deg'], -50.0.
                Contrato assertGreaterEqual: m['j3_min_velocity_deg_s'], -1e-10.
                Contrato assertLessEqual: m['j4_max_velocity_deg_s'], 1e-10.
        """
        p = self.plan
        m = lock_metrics(p)
        self.assertGreater(m['j3_turn_after_anchor_deg'], 100.)
        self.assertLess(m['j4_turn_after_anchor_deg'], -50.)
        self.assertGreaterEqual(m['j3_min_velocity_deg_s'], -1e-10)
        self.assertLessEqual(m['j4_max_velocity_deg_s'], 1e-10)
        self.assertLess(m['new_wrist_turn_after_ball_deg'], m['previous_wrist_turn_after_ball_deg']*.2)
        self.assertGreaterEqual(m['minimum_wrist_velocity_until_stop_deg_s'], -1e-10)
        # The +90-degree downswing and everything before the ball stay exact.
        t = np.linspace(0, p.ball_time, 1001)
        np.testing.assert_allclose(p.at(t), p.source.at(t), atol=1e-12)

    def test_piecewise_segments_match_position_velocity_and_acceleration(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: piecewise segments match position velocity and acceleration.

                Contrato assert_allclose: p.at([0, p.duration], derivative), 0.
                Compara numericamente p.at([0, p.duration], derivative), 0 com as tolerâncias
        explícitas do ensaio.
                Contrato assert_allclose: p.at(t - 1e-07, derivative), p.at(t + 1e-07,
        derivative).
                Compara numericamente p.at(t - 1e-07, derivative), p.at(t + 1e-07, derivative)
        com as tolerâncias explícitas do ensaio.
        """
        p = self.plan
        for t in [p.brake_start, p.anchor, p.ball_time, p.wrist_stop]:
            for derivative in range(3):
                np.testing.assert_allclose(p.at(t-1e-7, derivative), p.at(t+1e-7, derivative), atol=1e-6)
        for derivative in [1, 2]:
            np.testing.assert_allclose(p.at([0, p.duration], derivative), 0, atol=1e-12)
        for t in [p.brake_start+.2, p.anchor+.5, p.wrist_stop-.2]:
            for derivative in [1, 2]:
                fd = (p.at(t+1e-5, derivative-1)-p.at(t-1e-5, derivative-1))/2e-5
                np.testing.assert_allclose(p.at(t, derivative), fd, atol=1e-8)

    def test_simple_controls_only_change_their_intended_final_joint(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: simple controls only change their intended final joint.

                Contrato assert_allclose: q_delta, expected.
                Compara numericamente q_delta, expected com as tolerâncias explícitas do ensaio.
                Exige rejeição por ValueError.
        """
        for key, joint, delta in [('end_j3_deg', 2, 5), ('end_j4_deg', 3, -5)]:
            controls = copy.deepcopy(self.controls)
            controls[key] += delta
            changed = LockedFinish(controls)
            q_delta = np.rad2deg(changed.at(changed.duration)-self.plan.at(self.plan.duration))
            expected = np.zeros(6)
            expected[joint] = delta
            np.testing.assert_allclose(q_delta, expected, atol=1e-10)
        invalid = copy.deepcopy(self.controls)
        invalid['end_j3_deg'] = 500.
        with self.assertRaises(ValueError):
            validate_controls(invalid)


if __name__ == '__main__':
    unittest.main()
