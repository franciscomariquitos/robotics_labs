r"""
Offline position-only smoothing around the ball with the wrist preserved.

A Cartesian quintic passes through the same ball point and joins the original
position, velocity and acceleration at both window ends. Only J1--J3 are solved;
J4--J6 and the entire joint path outside the window remain exactly authored.
This is a geometric candidate, requiring separate reference/dynamic audits.

Notas de leitura (PT)
Suavização cartesiana local na passagem pela bola. Resolve apenas J1-J3; preserva J4-J6 e toda a
curva fora da janela. O Jacobiano e a sua derivada transportam as condições cartesianas para PVA
articular, com rejeição de singularidades e limites.
"""
import numpy as np
from scipy.interpolate import BPoly

from ..core.kinematics import Kinematics, LIMITS


class SmoothedPassage:
    r"""
    Notas de leitura (PT)
    Interpola uma passagem cartesiana quíntica e resolve J1-J3 mantendo o pulso autorado. Inclui
    fronteiras/bola na grelha e rejeita singularidades, mudanças excessivas ou limites violados.
    """
    def __init__(self, path, start_s=9., ball_velocity=(-.006, .09, 0.),
                 ball_acceleration=(0., 0., .035), end_s=None):
        r"""
        Notas de leitura (PT)
        Inicializa SmoothedPassage.

                Interpola uma passagem cartesiana quíntica e resolve J1-J3 mantendo o pulso
        autorado. Inclui fronteiras/bola na grelha e rejeita singularidades, mudanças excessivas
        ou limites violados.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        end_s = path.brake_start if end_s is None else end_s
        start, end, ball = float(start_s), float(end_s), float(path.ball_time)
        velocity = np.asarray(ball_velocity, dtype=float)
        acceleration = np.asarray(ball_acceleration, dtype=float)
        if (not np.isfinite([start, end, ball, path.duration]).all()
                or not 0 <= start < ball < end <= path.duration
                or velocity.shape != (3,) or acceleration.shape != (3,)
                or not np.isfinite(velocity).all() or not np.isfinite(acceleration).all()
                or np.linalg.norm(velocity) < 1e-8):
            raise ValueError('Invalid smoothing window or ball derivatives')
        self.path = path
        self.duration = float(path.duration)
        self.start_s, self.end_s = start, end
        self.ball_velocity, self.ball_acceleration = velocity.copy(), acceleration.copy()
        self.phase_indices = path.phase_indices.copy()
        for name in ['anchor', 'brake_start', 'ball_time', 'wrist_stop']:
            if hasattr(path, name):
                setattr(self, name, float(getattr(path, name)))
        kin = Kinematics('mjcf')

        def jacobian_rate(q, qd):
            # Directional derivative along the complete joint motion, including wrist.
            r"""
            Notas de leitura (PT)
            Aproxima a derivada direcional do Jacobiano ao longo de qdot por diferença central.
            O termo Jdot qdot é necessário em pddot = J qddot + Jdot qdot.
            """
            h = 1e-4
            return (kin.jacobian(q+h*qd)[:3]-kin.jacobian(q-h*qd)[:3])/(2*h)

        def cartesian_pva(t):
            r"""
            Notas de leitura (PT)
            Obtém posição, velocidade e aceleração cartesianas coerentes com a curva articular.
            Inclui o efeito do Jacobiano variável, preservando as condições PVA na junção da
            janela.
            """
            q, qd, qdd = [path.at(t, d) for d in range(3)]
            jac = kin.jacobian(q)[:3]
            return [kin.fk(q)[:3, 3], jac@qd,
                    jac@qdd+jacobian_rate(q, qd)@qd]

        ball_position = kin.fk(path.at(ball))[:3, 3]
        self.cartesian = BPoly.from_derivatives([start, ball, end],
            [cartesian_pva(start), [ball_position, velocity, acceleration],
             cartesian_pva(end)])
        knots = np.asarray(path.times)
        knots = knots[(knots >= start) & (knots <= end)]
        grid = np.unique(np.r_[np.linspace(start, end,
                                           int(np.ceil((end-start)/.01))+1), knots, ball])
        grid = grid[np.r_[True, np.diff(grid) > 1e-10]]
        original = path.at(grid)
        conditions, errors, singular_values = [], [], []
        seed = path.at(start)[:3].copy()
        solved = []
        for i, t in enumerate(grid):
            q = original[i].copy()
            q[:3] = seed
            target = self.cartesian(t)
            for _ in range(15):
                error = target-kin.fk(q)[:3, 3]
                if np.linalg.norm(error) < 1e-11:
                    break
                jac = kin.jacobian(q)[:3, :3]
                if np.linalg.svd(jac, compute_uv=False)[-1] < .02:
                    raise ValueError('Position IK approaches a singular branch')
                q[:3] += np.clip(np.linalg.solve(jac, error), -.2, .2)
            error_norm = np.linalg.norm(target-kin.fk(q)[:3, 3])
            if error_norm > 1e-9:
                raise ValueError('Cartesian passage is not reachable on this IK branch')
            if t in (start, ball, end):
                # These positions were authored and are exact constraints, not fit targets.
                q[:3] = original[i, :3]
            if np.any(q < LIMITS[:, 0]+np.deg2rad(5)) or np.any(q > LIMITS[:, 1]-np.deg2rad(5)):
                raise ValueError('Smoothed passage exceeds the joint margin')
            jac = kin.jacobian(q)[:3]
            singular_values.append(np.linalg.svd(jac[:, :3], compute_uv=False)[-1])
            qd, qdd = path.at(t, 1).copy(), path.at(t, 2).copy()
            qd[:3] = np.linalg.solve(jac[:, :3],
                                     self.cartesian(t, nu=1)-jac[:, 3:]@qd[3:])
            qdd[:3] = np.linalg.solve(jac[:, :3],
                self.cartesian(t, nu=2)-jac[:, 3:]@qdd[3:]-jacobian_rate(q, qd)@qd)
            if t in (start, end):
                qd[:3], qdd[:3] = path.at(t, 1)[:3], path.at(t, 2)[:3]
            conditions.append([q[:3].copy(), qd[:3].copy(), qdd[:3].copy()])
            solved.append(q.copy())
            errors.append(float(error_norm))
            seed = q[:3].copy()
        solved = np.array(solved)
        self.max_joint_change_deg = np.rad2deg(abs(solved-original).max(axis=0))
        if self.max_joint_change_deg[:3].max() > 10.:
            raise ValueError('Smoothed passage changes an authored arm joint by over 10 degrees')
        self.max_ik_error_m = max(errors)
        self.minimum_position_jacobian_singular_value = float(min(singular_values))
        self.smoothing_knots = grid
        self.curve = BPoly.from_derivatives(grid, conditions)
        self.times = np.array(path.times, copy=True)
        self.points = self.at(self.times)

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia SmoothedPassage no instante t ou num array de tempos, em segundos.

                derivative=0 devolve juntas em radianos; 1, 2 e 3 devolvem velocidade,
        aceleração e jerk. Combina a parte herdada com a janela editada sem alterar as
        componentes/fases que esta camada deve preservar.
        """
        if derivative not in range(4):
            raise ValueError('Use derivatives 0..3')
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all():
            raise ValueError('Times must be finite')
        result = np.array(self.path.at(t, derivative), copy=True)
        inside = (t > self.start_s) & (t < self.end_s)
        result[..., :3] = np.where(inside[..., None],
                                    self.curve(t, nu=derivative), result[..., :3])
        return result
