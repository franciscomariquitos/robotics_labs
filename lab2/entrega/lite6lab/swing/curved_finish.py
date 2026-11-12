r"""
A shorter late follow-through with an overlapping forward J3 compensation.

This is an offline geometric edit. The early swing is inherited exactly; all
new poses, the clock and the simulated response need their own motion audits.

Notas de leitura (PT)
Curvatura local do final para encurtar a postura e coordenar a inversão de J3 com as restantes
juntas. A parte anterior ao intervalo de edição mantém-se; os polinómios unem posição,
velocidade e aceleração.
"""
import numpy as np
from scipy.interpolate import BPoly
from ..core.kinematics import LIMITS


class CurvedFinish:
    r"""
    Turn J3 smoothly while the other arm axes continue towards the finish.

        The peak is a moving-acceleration reversal of J3, not a rest waypoint for
        the robot. Other axes inherit entry PVA and end at the shorter target.

    Notas de leitura (PT)
    Edita apenas a fase final com curvas articulares suaves. Coordena a inversão do cotovelo com
    os outros eixos e preserva a trajetória anterior à janela.
    """

    def __init__(self, path, start_s=22., peak_s=24.2, peak_deg=200.,
                 return_deg=8., peak_acceleration_deg_s2=-16.,
                 other_delta_deg=(-2., 1., 0., 6., .5, 0.)):
        r"""
        Notas de leitura (PT)
        Inicializa CurvedFinish.

                Edita apenas a fase final com curvas articulares suaves. Coordena a inversão do
        cotovelo com os outros eixos e preserva a trajetória anterior à janela.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        self.path = path
        self.duration = float(path.duration)
        self.start_s, self.peak_s = float(start_s), float(peak_s)
        delta = np.asarray(other_delta_deg, dtype=float)
        values = np.r_[self.start_s, self.peak_s, peak_deg, return_deg,
                       peak_acceleration_deg_s2, delta]
        if (delta.shape != (6,) or not np.isfinite(values).all()
                or not path.ball_time < self.start_s < self.peak_s < self.duration
                or return_deg <= 0 or peak_acceleration_deg_s2 >= 0 or delta[2] != 0):
            raise ValueError('Invalid late finish window, forward return or joint offsets')
        p, v, a = [path.at(self.start_s, d) for d in range(3)]
        if peak_deg <= np.rad2deg(p[2]) or v[2] <= 0:
            raise ValueError('J3 must approach the peak from below with positive speed')
        self.target = path.at(self.duration)+np.deg2rad(delta)
        self.target[2] = np.deg2rad(peak_deg-return_deg)
        self.arm = BPoly.from_derivatives([self.start_s, self.duration],
            [[p, v, a], [self.target, np.zeros(6), np.zeros(6)]])
        self.elbow = BPoly.from_derivatives([self.start_s, self.peak_s, self.duration],
            [[p[2], v[2], a[2]],
             [np.deg2rad(peak_deg), 0., np.deg2rad(peak_acceleration_deg_s2)],
             [self.target[2], 0., 0.]])
        self.phase_indices = path.phase_indices.copy()
        self.times = np.unique(np.r_[path.times, self.start_s, self.peak_s])
        # Extra late knots must not change the indices of top/ball/exit.
        self.phase_indices = {key: int(np.argmin(abs(self.times-path.times[index])))
                              for key, index in self.phase_indices.items()}
        for name in ['anchor', 'ball_time', 'brake_start', 'wrist_stop']:
            if hasattr(path, name):
                setattr(self, name, getattr(path, name))
        probe = np.linspace(self.start_s, self.duration, 2001)
        q = self.at(probe)
        if (np.any(q < LIMITS[:, 0]+np.deg2rad(5))
                or np.any(q > LIMITS[:, 1]-np.deg2rad(5))):
            raise ValueError('Curved finish exceeds joint margin')
        up = np.linspace(self.start_s, self.peak_s, 1001)
        down = np.linspace(self.peak_s, self.duration, 1001)
        if (self.elbow(up, nu=1).min() < -1e-9
                or self.elbow(down, nu=1).max() > 1e-9):
            raise ValueError('J3 must make exactly one smooth forward reversal')
        self.points = self.at(self.times)

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia CurvedFinish no instante t ou num array de tempos, em segundos.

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
        clipped = np.clip(t, self.start_s, self.duration)
        late = np.array(self.arm(clipped, nu=derivative), copy=True)
        late[..., 2] = self.elbow(clipped, nu=derivative)
        result = np.where((t >= self.start_s)[..., None], late, result)
        if derivative:
            result = np.where((t >= self.duration)[..., None], 0., result)
        return result
