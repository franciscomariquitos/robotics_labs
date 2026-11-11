r"""
Open the elbow and wrist in an offline finish, with a separately timed roll.

Notas de leitura (PT)
Abertura geométrica do final com ajustamentos explícitos de juntas. Preserva a parte aceite
antes do corte e sincroniza o fim do pulso com o dobrar do braço. Mudanças de forma exigem uma
nova auditoria de colisões.
"""
import numpy as np
from scipy.interpolate import BPoly
from ..core.kinematics import Kinematics, LIMITS
from .golf_release import HEAD_REFERENCE


class OpenFinish:
    r"""
    Retain the accepted passage; open J3/J4/J5 while J6 completes its roll.

        J1 stays fixed after the photographed cutoff. J2 stays fixed unless an
        explicit shoulder compensation is supplied. No physical controller is used.

    Notas de leitura (PT)
    Abre o espaço do final por alterações articulares explícitas e limitadas. A parte anterior
    ao corte é herdada da fonte, sem ajustes escondidos.
    """
    def __init__(self, path, finish_deg, roll_fraction=.55, shoulder_delta_deg=0.):
        r"""
        Notas de leitura (PT)
        Inicializa OpenFinish.

                Abre o espaço do final por alterações articulares explícitas e limitadas. A
        parte anterior ao corte é herdada da fonte, sem ajustes escondidos.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        final = np.asarray(finish_deg, dtype=float)
        if final.shape != (4,) or not np.isfinite(final).all():
            raise ValueError('Finish must contain finite J3/J4/J5/J6 angles')
        if not np.isfinite([roll_fraction, shoulder_delta_deg]).all() or not .25 <= roll_fraction <= 1:
            raise ValueError('Invalid finish timing or compensation')
        self.path = path
        self.duration, self.anchor = path.duration, path.anchor
        self.phase_indices = path.phase_indices.copy()
        for key in ['brake_start', 'ball_time', 'wrist_stop']:
            setattr(self, key, getattr(path, key))
        self.roll_stop = self.anchor+roll_fraction*(self.duration-self.anchor)
        target = path.at(self.anchor).copy()
        target[1] += np.deg2rad(shoulder_delta_deg)
        target[2:] = np.deg2rad(final)
        if np.any(target < LIMITS[:, 0]+np.deg2rad(5)) or np.any(target > LIMITS[:, 1]-np.deg2rad(5)):
            raise ValueError('Finish outside joint margin')
        self.segments = {}
        for joint in range(1, 6):
            end = self.roll_stop if joint == 5 else self.duration
            self.segments[joint] = BPoly.from_derivatives([self.anchor, end],
                [[path.at(self.anchor, d)[joint] for d in range(3)], [target[joint], 0., 0.]])
        self.target = target
        self.times = np.r_[path.times[:-1], self.roll_stop, self.duration]
        # Preserve phase indices: the extra roll-stop knot is after the cutoff.
        self.times = np.unique(self.times)
        self.points = self.at(self.times)

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia OpenFinish no instante t ou num array de tempos, em segundos.

                derivative=0 devolve juntas em radianos; 1, 2 e 3 devolvem velocidade,
        aceleração e jerk. Combina a parte herdada com a janela editada sem alterar as
        componentes/fases que esta camada deve preservar.
        """
        if derivative not in range(4):
            raise ValueError('Use derivatives 0..3')
        t = np.asarray(t)
        result = np.array(self.path.at(t, derivative), copy=True)
        for joint, curve in self.segments.items():
            end = self.roll_stop if joint == 5 else self.duration
            value = curve(np.clip(t, self.anchor, end), nu=derivative)
            if derivative:
                value = np.where(t >= end, 0., value)
            result[..., joint] = np.where(t >= self.anchor, value, result[..., joint])
        return result


def finish_geometry(plan):
    r"""
    Notas de leitura (PT)
    Mede a geometria do final relativamente à base/bola e referências de desenho. Usa posições
    espaciais, evitando confundir enquadramento de câmara com alteração real da postura.
    """
    q = plan.at(plan.duration)
    kin = Kinematics('mjcf')
    state = kin.state(q)
    tcp = state.tcp[:3, 3]
    axis = state.tcp[:3, 2]
    offset = tcp-HEAD_REFERENCE
    upper = state.origins[2]-state.origins[0]
    forearm = state.axes[3]
    angle = np.rad2deg(np.arccos(np.clip(abs(upper@forearm)/np.linalg.norm(upper), 0., 1.)))
    bend = np.rad2deg(np.arccos(np.clip(forearm@axis, -1., 1.)))
    return dict(tcp_m=tcp.tolist(), tool_z=axis.tolist(), head_distance_m=float(np.linalg.norm(offset)),
        tool_outward_cosine=float(axis@offset/np.linalg.norm(offset)),
        upper_forearm_nonparallel_deg=float(angle), wrist_bend_deg=float(bend),
        finish_joints_deg=np.rad2deg(q).tolist(),
        scope='Virtual head and segment directions are geometric references, not a human body model.')
