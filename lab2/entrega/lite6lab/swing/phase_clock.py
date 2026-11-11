r"""
C2 phase timing: measured backswing, fast downswing, coordinated finish.

Unlike Cartesian arc-length pacing, this clock does not rush a joint merely
because the TCP moves little. Density values are positive relative time
weights; the requested total duration normalizes the complete motion.

Notas de leitura (PT)
Relógio por fases: uma densidade positiva define a cadência de backswing, downswing e final. A
integração é normalizada para a duração total e a inversa tem de permanecer monótona. Não altera
a sequência de poses.
"""
import numpy as np
from scipy.interpolate import CubicSpline
from .swing_clock import RetimedSwing


class PhaseClock(RetimedSwing):
    r"""
    Keep the authored joint path and distribute time by swing phase.

    Notas de leitura (PT)
    Especializa o relógio com pesos positivos por fase. Normaliza a integral para a duração
    pedida e verifica monotonia também entre nós.
    """

    def __init__(self, path, duration, density_knots, source_core=(9.8, 18.)):
        r"""
        Notas de leitura (PT)
        Inicializa PhaseClock.

                Especializa o relógio com pesos positivos por fase. Normaliza a integral para a
        duração pedida e verifica monotonia também entre nós.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        knots = np.asarray(density_knots, dtype=float)
        core = np.asarray(source_core, dtype=float)
        if (not np.isfinite(duration) or duration <= 0 or knots.ndim != 2
                or knots.shape[1] != 2 or len(knots) < 3 or not np.isfinite(knots).all()
                or knots[0, 0] != 0 or knots[-1, 0] != path.duration
                or np.any(np.diff(knots[:, 0]) <= 0) or knots[:, 1].min() <= 0
                or core.shape != (2,) or not np.isfinite(core).all()
                or not 0 < core[0] < core[1] < path.duration):
            raise ValueError('Ordered finite phase knots with positive time density required')
        self.path, self.duration = path, float(duration)
        self.phase_indices = path.phase_indices.copy()
        self.core_start_s, self.core_end_s = map(float, core)
        density = CubicSpline(knots[:, 0], knots[:, 1], bc_type=((1, 0.), (1, 0.)))
        grid = np.unique(np.r_[np.linspace(0, path.duration,
            int(np.ceil(path.duration/.005))+1), knots[:, 0], path.times])
        grid = grid[np.r_[True, np.diff(grid) > 1e-10]]
        if density(np.unique(np.r_[grid, (grid[:-1]+grid[1:])/2])).min() <= 1e-8:
            raise ValueError('Interpolated phase density must remain positive')
        integral = density.antiderivative()
        times = integral(grid)-integral(0.)
        times *= self.duration/times[-1]
        times[0], times[-1] = 0., self.duration
        if np.any(np.diff(times) <= 0):
            raise ValueError('Phase clock must remain increasing')
        self._forward = CubicSpline(grid, times)
        self._inverse = CubicSpline(times, grid)
        if self._inverse(np.unique(np.r_[times, (times[:-1]+times[1:])/2]), 1).min() <= 0:
            raise ValueError('Inverse phase clock must remain increasing')
        self.core_time = tuple(float(self.path_time_to_time(s)) for s in core)
        self.times = self.path_time_to_time(path.times)
        if hasattr(path, 'anchor'):
            self.anchor = float(self.path_time_to_time(path.anchor))
        self.points = self.at(self.times)
