r"""
Local C2 timing correction; the approved joint-space path is unchanged.

Notas de leitura (PT)
Correção local da cadência depois da bola. A densidade mistura identidade e velocidade TCP
normalizada, preservando a duração da janela e do swing. Fora da janela o relógio é exatamente a
identidade.
"""
import numpy as np
from scipy.interpolate import BPoly, CubicSpline
from ..core.kinematics import Kinematics


class UpswingTiming:
    r"""
    Remove a mid-upswing TCP speed fade without retiming the downswing.

        Time density is 1 outside a local window and TCP speed / target speed in
        its core. The target is the weighted mean speed, so the window's duration
        and the complete swing duration remain exactly unchanged. Smooth blends
        preserve identity velocity/acceleration at both joins.

    Notas de leitura (PT)
    Corrige localmente a cadência depois da bola, mantendo a duração da janela e o tempo fora
    dela. Evita uma quebra de velocidade sem replanear a geometria.
    """
    def __init__(self, path, core_start_s=13.8, core_end_s=16.8,
                 entry_blend_s=1.3, exit_blend_s=1.8):
        r"""
        Notas de leitura (PT)
        Inicializa UpswingTiming.

                Corrige localmente a cadência depois da bola, mantendo a duração da janela e o
        tempo fora dela. Evita uma quebra de velocidade sem replanear a geometria.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        values = np.asarray([core_start_s, core_end_s, entry_blend_s, exit_blend_s], dtype=float)
        if (not np.isfinite(values).all() or min(entry_blend_s, exit_blend_s) <= 0
                or not 0 < core_start_s-entry_blend_s < core_start_s < core_end_s
                       < core_end_s+exit_blend_s < path.duration):
            raise ValueError('Invalid local upswing timing window')
        self.path, self.duration = path, path.duration
        self.phase_indices = path.phase_indices.copy()
        self.start = float(core_start_s-entry_blend_s)
        self.end = float(core_end_s+exit_blend_s)
        if self.start < path.times[path.phase_indices['passage']]:
            raise ValueError('Local correction must start after the ball')
        self.original_core = (float(core_start_s), float(core_end_s))
        def smooth(u):
            r"""
            Notas de leitura (PT)
            Peso quíntico suave limitado a [0,1]. Serve para entrar/sair gradualmente da
            correção temporal mantendo condições de fronteira.
            """
            u = np.clip(u, 0., 1.)
            return u**3*(10.+u*(-15.+6.*u))
        grid = np.unique(np.r_[np.linspace(self.start, self.end,
            int(np.ceil((self.end-self.start)/.003))+1), core_start_s, core_end_s])
        grid = grid[np.r_[True, np.diff(grid) > 1e-10]]
        q, qd = path.at(grid), path.at(grid, 1)
        kin = Kinematics('mjcf')
        speed = np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a, b in zip(q, qd)])
        weight = (smooth((grid-self.start)/entry_blend_s)
                  * (1.-smooth((grid-core_end_s)/exit_blend_s)))
        w = CubicSpline(grid, weight).antiderivative()
        weighted = CubicSpline(grid, weight*speed).antiderivative()
        self.target_tcp_speed = float((weighted(self.end)-weighted(self.start))
                                      /(w(self.end)-w(self.start)))
        if not np.isfinite(self.target_tcp_speed) or self.target_tcp_speed <= 1e-8:
            raise ValueError('Upswing core must have positive TCP motion')
        density = 1.-weight+weight*speed/self.target_tcp_speed
        if not np.isfinite(density).all() or density.min() <= 1e-8:
            raise ValueError('Local clock must remain strictly increasing')
        curve = CubicSpline(grid, density, bc_type=((1, 0.), (1, 0.)))
        integral = curve.antiderivative()
        new_times = self.start+integral(grid)-integral(self.start)
        if abs(new_times[-1]-self.end) > 1e-7 or np.any(np.diff(new_times) <= 0):
            raise ValueError('Local clock did not preserve the timing window')
        new_times[0], new_times[-1] = self.start, self.end
        rate = 1./density
        acceleration = -curve(grid, 1)/density**3
        rate[[0, -1]], acceleration[[0, -1]] = 1., 0.
        self.inverse = BPoly.from_derivatives(new_times,
            [[s, v, a] for s, v, a in zip(grid, rate, acceleration)])
        self.forward = BPoly.from_derivatives(grid,
            [[t, v, a] for t, v, a in zip(new_times, density, curve(grid, 1))])
        probes = np.r_[new_times, (new_times[:-1]+new_times[1:])/2]
        if self.inverse(probes, nu=1).min() <= 0:
            raise ValueError('Inverse local clock is not monotonic')
        self.core_time = tuple(float(self.original_time_to_time(t)) for t in self.original_core)
        self.times = self.original_time_to_time(path.times)
        self.points = self.at(self.times)
        self.anchor = float(self.original_time_to_time(path.anchor))

    def original_time_to_time(self, t):
        r"""
        Notas de leitura (PT)
        Mapeia o tempo anterior para o corrigido apenas dentro da janela de upswing. No exterior
        devolve exatamente a identidade temporal.
        """
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all():
            raise ValueError('Times must be finite')
        return np.where((t > self.start) & (t < self.end),
                        self.forward(np.clip(t, self.start, self.end)), t)

    def original_time(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia a mudança inversa local e as derivadas. Fora da janela usa identidade: derivada 1
        igual a um, derivadas superiores iguais a zero.
        """
        if derivative not in range(4):
            raise ValueError('Use derivatives 0..3')
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all():
            raise ValueError('Times must be finite')
        identity = t if derivative == 0 else np.ones_like(t) if derivative == 1 else np.zeros_like(t)
        return np.where((t > self.start) & (t < self.end),
                        self.inverse(np.clip(t, self.start, self.end), nu=derivative), identity)

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia UpswingTiming com a regra da cadeia.

                Ordem 0: q(s). Ordem 1: q_s·s_t. Ordem 2: q_ss·s_t² + q_s·s_tt. Ordem 3:
        q_sss·s_t³ + 3q_ss·s_t·s_tt + q_s·s_ttt. Os fatores são essenciais para validar
        velocidade/aceleração depois da mudança de tempo.
        """
        s = self.original_time(t)
        if derivative == 0:
            return self.path.at(s)
        v = self.original_time(t, 1)[..., None]
        if derivative == 1:
            return self.path.at(s, 1)*v
        a = self.original_time(t, 2)[..., None]
        if derivative == 2:
            return self.path.at(s, 2)*v*v+self.path.at(s, 1)*a
        if derivative == 3:
            j = self.original_time(t, 3)[..., None]
            return self.path.at(s, 3)*v**3+3*self.path.at(s, 2)*v*a+self.path.at(s, 1)*j
        raise ValueError('Use derivatives 0..3')
