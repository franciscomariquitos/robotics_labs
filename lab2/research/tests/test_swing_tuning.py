r"""
Editable angles must drive the actual pose and reverse the rejected wrist direction.

Notas de leitura (PT)
Testes offline de swing tuning. As fixtures usam identificadores sintéticos e os testes de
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
from lite6lab.swing.swing_tuning import load_profile, TunedSwing, tuning_metrics, validate_profile
from lite6lab.core.kinematics import Kinematics, rz


class SwingTuningTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de swing tuning. Usa modelos/objetos simulados e ficheiros temporários;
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
            cls.profile = load_profile()
            cls.plan = TunedSwing(cls.profile)

    def test_real_positive_wrist_rotation_and_upper_arm_behind_shoulder(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: real positive wrist rotation and upper arm behind shoulder.

                Contrato assertAlmostEqual: m['downswing_j6_turn_deg'], 90.0.
                Contrato assertGreater: m['downswing_j6_velocity_min_deg_s'], 0.0.
                Contrato assertGreater: m['finish_upper_arm_back_m'], 0.18.
                Contrato assertLess: m['max_base_after_ball_deg'], 50.0.
        """
        m = tuning_metrics(self.plan)
        self.assertAlmostEqual(m['downswing_j6_turn_deg'], 90.)
        self.assertGreater(m['downswing_j6_velocity_min_deg_s'], 0.)
        self.assertGreater(m['finish_upper_arm_back_m'], .18)
        self.assertLess(m['max_base_after_ball_deg'], 50.)

    def test_editing_json_changes_joint_and_tool_pose_without_hidden_offsets(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: editing json changes joint and tool pose without hidden offsets.

                Contrato assert_allclose: np.rad2deg(changed.at(changed.times)),
        [p['joints_deg'] for p in profile['poses']].
                Compara numericamente np.rad2deg(changed.at(changed.times)), [p['joints_deg']
        for p in profile['poses']] com as tolerâncias explícitas do ensaio.
                Contrato assert_allclose: b[:3, 3], a[:3, 3].
                Compara numericamente b[:3, 3], a[:3, 3] com as tolerâncias explícitas do
        ensaio.
        """
        profile = copy.deepcopy(self.profile)
        ball = self.plan.phase_indices['passage']
        profile['poses'][ball]['joints_deg'][5] += 15.
        changed = TunedSwing(profile)
        np.testing.assert_allclose(np.rad2deg(changed.at(changed.times)),
            [p['joints_deg'] for p in profile['poses']], atol=1e-10)
        kin = Kinematics('mjcf')
        a, b = kin.fk(self.plan.points[ball]), kin.fk(changed.points[ball])
        np.testing.assert_allclose(b[:3, 3], a[:3, 3], atol=1e-12)
        np.testing.assert_allclose(b[:3, :3], a[:3, :3]@rz(np.deg2rad(15)), atol=1e-12)
        profile['poses'][-1]['joints_deg'][1] = -40.
        self.assertLess(tuning_metrics(TunedSwing(profile))['finish_upper_arm_back_m'],
            tuning_metrics(self.plan)['finish_upper_arm_back_m']-.05)

    def test_c2_interpolation_rest_and_duration_scaling(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: c2 interpolation rest and duration scaling.

                Contrato assert_allclose: p.at([0, p.duration], derivative), 0.
                Compara numericamente p.at([0, p.duration], derivative), 0 com as tolerâncias
        explícitas do ensaio.
                Contrato assert_allclose: slower.at(t * 1.2, derivative) * 1.2 ** derivative,
        p.at(t, derivative).
                Compara numericamente slower.at(t * 1.2, derivative) * 1.2 ** derivative,
        p.at(t, derivative) com as tolerâncias explícitas do ensaio.
        """
        p = self.plan
        for derivative in [1, 2]:
            np.testing.assert_allclose(p.at([0, p.duration], derivative), 0, atol=1e-12)
        for t in p.times[1:-1]:
            for derivative in range(3):
                np.testing.assert_allclose(p.at(t-1e-7, derivative), p.at(t+1e-7, derivative), atol=1e-6)
        profile = copy.deepcopy(self.profile)
        profile['duration_s'] *= 1.2
        slower = TunedSwing(profile)
        t = np.linspace(0, p.duration, 41)
        for derivative in range(4):
            np.testing.assert_allclose(slower.at(t*1.2, derivative)*1.2**derivative,
                p.at(t, derivative), atol=1e-10)

    def test_invalid_profiles_are_rejected(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid profiles are rejected.

                Exige rejeição por ValueError.
        """
        for mutate in [lambda p: p.update(duration_s=float('nan')),
                       lambda p: p['poses'][2].update(percent=p['poses'][1]['percent']),
                       lambda p: p['poses'][0]['joints_deg'].__setitem__(0, 500),
                       lambda p: p['poses'][4].update(id='missing_top')]:
            profile = copy.deepcopy(self.profile)
            mutate(profile)
            with self.assertRaises(ValueError):
                validate_profile(profile)


if __name__ == '__main__':
    unittest.main()
