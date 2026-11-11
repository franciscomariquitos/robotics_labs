r"""
Overlapping six-axis follow-through without the old photographed cutoff.

Notas de leitura (PT)
Follow-through contínuo: o braço continua através do antigo instante de corte, sem inserir uma
pose de repouso interior. As condições PVA nas fronteiras mantêm continuidade C2 e a posição
final termina em repouso.
"""
import numpy as np
from scipy.interpolate import BPoly
from ..core.kinematics import LIMITS


class ContinuousFollowThrough:
    r"""
    Carry the arm left through the old stop and settle every joint at the end.

        The ball pose and +90-degree downswing remain authored. J6 rolls continuously
        after the ball instead of stopping before the other five axes finish. Its
        intermediate knot has nonzero velocity; it is not a rest waypoint.

    Notas de leitura (PT)
    Remove uma pose de repouso interior e prolonga o movimento coordenado do braço. Mantém o
    estado na bola e as condições do extremo final.
    """
    def __init__(self, path, finish_deg=(208., -55., -55., 130.),
                 base_delta_deg=18., shoulder_delta_deg=-8., start_s=16.,
                 roll_bridge_deg=102., roll_bridge_speed_deg_s=4., elbow_arc_deg=0.,
                 shoulder_arc_deg=0.):
        r"""
        Notas de leitura (PT)
        Inicializa ContinuousFollowThrough.

                Remove uma pose de repouso interior e prolonga o movimento coordenado do braço.
        Mantém o estado na bola e as condições do extremo final.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        self.path = path
        self.duration = float(path.duration)
        self.phase_indices = path.phase_indices.copy()
        self.start_s = float(path.times[self.phase_indices['exit']] if start_s is None else start_s)
        self.ball_time = float(path.ball_time)
        self.roll_bridge_s = float(path.brake_start)
        self.old_cutoff_s = float(path.anchor)
        self.anchor = self.start_s
        values = np.r_[finish_deg, base_delta_deg, shoulder_delta_deg, self.start_s,
                       roll_bridge_deg, roll_bridge_speed_deg_s, elbow_arc_deg,
                       shoulder_arc_deg]
        if (np.asarray(finish_deg).shape != (4,) or not np.isfinite(values).all()
                or not self.ball_time < self.start_s < self.roll_bridge_s < self.duration
                or roll_bridge_speed_deg_s <= 0):
            raise ValueError('Invalid continuous finish or timing')
        target = path.at(self.old_cutoff_s).copy()
        target[0] += np.deg2rad(base_delta_deg)
        target[1] += np.deg2rad(shoulder_delta_deg)
        target[2:] = np.deg2rad(finish_deg)
        if np.any(target < LIMITS[:, 0]+np.deg2rad(5)) or np.any(target > LIMITS[:, 1]-np.deg2rad(5)):
            raise ValueError('Finish outside joint margin')
        self.target = target
        # A common Bernstein phase keeps the five links moving together.
        # Higher degree leaves room to retain entry acceleration without the
        # quintic overshoot that previously stopped/reversed the base early.
        span, degree = self.duration-self.start_s, 9
        p, v, a = [path.at(self.start_s, d)[:5] for d in range(3)]
        coefficients = np.empty((degree+1, 5))
        coefficients[0] = p
        coefficients[1] = p+span*v/degree
        coefficients[2] = p+2*span*v/degree+span**2*a/(degree*(degree-1))
        for index in range(3, degree-2):
            fraction = (index-2)/(degree-4)
            coefficients[index] = coefficients[2]+fraction*(target[:5]-coefficients[2])
        coefficients[-3:] = target[:5]
        # Lift the forearm during the wrap, then fold it back at the finish.
        # Only interior Bernstein coefficients change: entry/exit position,
        # velocity and acceleration remain exact. The normalization makes
        # elbow_arc_deg the maximum added J3 angle (at half source time).
        # This is a moving arc, not an extra rest waypoint.
        coefficients[3:-3, 2] += np.deg2rad(elbow_arc_deg) / (420. / 512.)
        coefficients[3:-3, 1] += np.deg2rad(shoulder_arc_deg) / (420. / 512.)
        self.arm = BPoly(coefficients[:, None, :], [self.start_s, self.duration])
        self.roll = BPoly.from_derivatives([self.ball_time, self.roll_bridge_s, self.duration],
            [[path.at(self.ball_time, d)[5] for d in range(3)],
             [np.deg2rad(roll_bridge_deg), np.deg2rad(roll_bridge_speed_deg_s), 0.],
             [target[5], 0., 0.]])
        self.times = np.array(path.times, copy=True)
        self.points = self.at(self.times)

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia ContinuousFollowThrough no instante t ou num array de tempos, em segundos.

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
        result[..., :5] = np.where((t >= self.start_s)[..., None],
            self.arm(np.clip(t, self.start_s, self.duration), nu=derivative), result[..., :5])
        result[..., 5] = np.where(t >= self.ball_time,
            self.roll(np.clip(t, self.ball_time, self.duration), nu=derivative), result[..., 5])
        if derivative:
            result = np.where((t >= self.duration)[..., None], 0., result)
        return result
