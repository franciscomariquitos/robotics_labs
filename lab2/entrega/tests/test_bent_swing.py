r"""
Live-preset regressions: bent upswing, higher top and a genuinely fast down phase.

Notas de leitura (PT)
Testes offline de bent swing. As fixtures usam identificadores sintéticos e os testes de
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
from lite6lab.swing.arm_shape import elbow_bend_deg
from lite6lab.swing.phase_clock import PhaseClock
from lite6lab.core.kinematics import Kinematics


class BentSwingTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de bent swing. Usa modelos/objetos simulados e ficheiros temporários;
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
            cls.config = json.loads((LAB/'tests/fixtures/swing_flow_left.json').read_text())
            cls.plan = build(cls.config)
            cls.kin = Kinematics('mjcf')

    def test_entire_upswing_remains_bent_not_just_the_last_pose(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: entire upswing remains bent not just the last pose.

                Contrato assertGreater: bend.min(), 55.0.
                Contrato assertGreater: bend[-1], 60.0.
                Contrato assertLess: p.at(times)[:, 2].max(), np.deg2rad(110.0).
        """
        p = self.plan
        times = np.linspace(p.times[p.phase_indices['exit']], p.duration, 1001)
        bend = np.array([elbow_bend_deg(q, self.kin) for q in p.at(times)])
        self.assertGreater(bend.min(), 55.)
        self.assertGreater(bend[-1], 60.)
        self.assertLess(p.at(times)[:, 2].max(), np.deg2rad(110.))

    def test_outward_elbow_and_hand_behind_head_are_geometric_not_camera_dependent(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: outward elbow and hand behind head are geometric not camera
        dependent.

                Contrato assertGreater: abs((end.origins[2] - head) @ side), 0.09.
                Contrato assertGreater: -(end.origins[4] - head) @ front, 0.04.
                Contrato assertGreater: -(end.tcp[:3, 3] - head) @ front, 0.15.
                Contrato assertGreater: min((elbow_bend_deg(qi, self.kin) for qi in q)), 45.0.
        """
        from lite6lab.analysis.evidence import load_final
        p = self.plan
        swing, _ = load_final()
        front = np.r_[swing.ball[:2], 0.]
        front /= np.linalg.norm(front)
        side = np.array([-front[1], front[0], 0.])
        head = np.array([0., 0., .55])
        end = self.kin.state(p.at(p.duration))
        self.assertGreater(abs((end.origins[2]-head)@side), .09)
        self.assertGreater(-(end.origins[4]-head)@front, .04)
        self.assertGreater(-(end.tcp[:3, 3]-head)@front, .15)
        times = np.linspace(0., p.duration, 1501)
        q = p.at(times)
        self.assertGreater(min(elbow_bend_deg(qi, self.kin) for qi in q), 45.)
        tail = q[times >= p.ball_time]
        z = np.array([self.kin.fk(qi)[2, 3] for qi in tail])
        self.assertGreater(z.max(), .615)
        self.assertGreater(z.max()-z[-1], .025)
        # The head is a drawing reference, not a human collision model.
        for qi in tail[::5]:
            s = self.kin.state(qi)
            points = [s.origins[2], s.origins[4], s.tcp[:3, 3]]
            for a, b in zip(points[:-1], points[1:]):
                d = b-a
                near = a+np.clip((head-a)@d/(d@d), 0, 1)*d
                self.assertGreater(np.linalg.norm(near-head), .08)

    def test_top_is_30mm_higher_and_ball_pose_and_roll_are_preserved(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: top is 30mm higher and ball pose and roll are preserved.

                Contrato assert_allclose: new_xyz - old_xyz, [0.0, 0.0, 0.03].
                Compara numericamente new_xyz - old_xyz, [0.0, 0.0, 0.03] com as tolerâncias
        explícitas do ensaio.
                Contrato assert_allclose: p.at(p.ball_time), original_ball.
                Compara numericamente p.at(p.ball_time), original_ball com as tolerâncias
        explícitas do ensaio.
        """
        p = self.plan
        original_top = np.deg2rad([-75., -5., 94., -45., -44., -15.])
        new_top = p.at(p.top)
        old_xyz, new_xyz = [self.kin.fk(q)[:3, 3] for q in [original_top, new_top]]
        np.testing.assert_allclose(new_xyz-old_xyz, [0., 0., .03], atol=1e-9)
        original_ball = np.deg2rad([18.122445186567365, 13.885902924357923,
                                   29.762609340898873, 25., -35., 75.])
        np.testing.assert_allclose(p.at(p.ball_time), original_ball, atol=1e-10)
        self.assertAlmostEqual(np.rad2deg(p.at(p.ball_time)[5]-new_top[5]), 90.)
        self.assertGreater(p.at(np.linspace(p.top, p.ball_time, 501), 1)[:, 5].min(), 0.)

    def test_downswing_is_faster_than_backswing_and_continues_through_the_ball(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: downswing is faster than backswing and continues through the ball.

                Contrato assertIsInstance: p.path, PhaseClock.
                Contrato assertLessEqual: p.duration, 12.0.
                Contrato assertLess: down, 2.9.
                Contrato assertLess: down / p.top, 0.7.
        """
        p = self.plan
        self.assertIsInstance(p.path, PhaseClock)
        self.assertLessEqual(p.duration, 12.)
        down = p.ball_time-p.top
        self.assertLess(down, 2.9)
        self.assertLess(down/p.top, .7)
        times = np.linspace(p.ball_time-.15, p.ball_time+.15, 301)
        joint_pace = np.linalg.norm(p.at(times, 1), axis=1)
        self.assertGreater(joint_pace.min(), .3)
        tcp_speed = [np.linalg.norm(self.kin.jacobian(q)[:3]@v)
                     for q, v in zip(p.at(times), p.at(times, 1))]
        self.assertGreater(min(tcp_speed), .15)

    def test_clock_preserves_geometry_and_has_consistent_c2_derivatives(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: clock preserves geometry and has consistent c2 derivatives.

                Contrato assertTrue: np.all(np.diff(t) > 0).
                Contrato assert_allclose: clock.source_time(t), s.
                Compara numericamente clock.source_time(t), s com as tolerâncias explícitas do
        ensaio.
                Contrato assert_allclose: clock.at(t), clock.path.at(s).
        """
        clock = self.plan.path
        s = np.linspace(0, clock.path.duration, 1001)
        t = clock.path_time_to_time(s)
        self.assertTrue(np.all(np.diff(t) > 0))
        np.testing.assert_allclose(clock.source_time(t), s, atol=1e-7)
        np.testing.assert_allclose(clock.at(t), clock.path.at(s), atol=1e-8)
        for source in [6., 8.035714285714286, 9.8, 13., 14.67857142857143, 16.5, 23.5]:
            time = float(clock.path_time_to_time(source))
            for d in range(3):
                np.testing.assert_allclose(clock.at(time-1e-8, d), clock.at(time+1e-8, d), atol=2e-5)
        for time in np.linspace(1., clock.duration-1., 11):
            for d in [1, 2, 3]:
                numeric = (clock.at(time+1e-6, d-1)-clock.at(time-1e-6, d-1))/2e-6
                np.testing.assert_allclose(clock.at(time, d), numeric, atol=4e-4, rtol=1e-4)
        for d in [1, 2]:
            np.testing.assert_allclose(clock.at([0., clock.duration], d), 0., atol=1e-10)

    def test_bend_measure_detects_the_straight_configuration_and_invalid_clocks_fail(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: bend measure detects the straight configuration and invalid clocks
        fail.

                Contrato assertLess: elbow_bend_deg(q, self.kin), 0.001.
                Contrato assertGreater: elbow_bend_deg(q, self.kin), 60.0.
                Exige rejeição por ValueError.
        """
        q = np.deg2rad([105., -10., 159.08174885, 60., -54., 130.])
        self.assertLess(elbow_bend_deg(q, self.kin), .001)
        q[2] = np.deg2rad(95.)
        self.assertGreater(elbow_bend_deg(q, self.kin), 60.)
        p = self.plan.path
        for knots in [[[0., 1.], [26., 0.]], [[0., 1.], [2., -1.], [26., 1.]],
                      [[0., 1.], [2., 1.], [2., 1.], [26., 1.]],
                      [[0., 1.], [2., np.nan], [26., 1.]]]:
            with self.subTest(knots=knots), self.assertRaises(ValueError):
                PhaseClock(p.path, p.duration, knots)


if __name__ == '__main__':
    unittest.main()
