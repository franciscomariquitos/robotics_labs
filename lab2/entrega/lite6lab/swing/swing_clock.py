r"""
Offline C2 time change that preserves an authored six-joint path exactly.

The positive time density is TCP arc length in the downswing core, with smooth
blends to an explicit outside pace. Normalizing the clock sets the duration;
it does not guarantee velocity, acceleration, jerk or dynamic feasibility.
Those checks must be run on the retimed reference and model separately.

Notas de leitura (PT)
Mudança de tempo que preserva a geometria articular. Integra uma densidade temporal positiva e
constrói o relógio inverso C2; aplica a regra da cadeia às derivadas. O relógio distribui tempo,
mas não certifica limites de velocidade/aceleração.
"""
import numpy as np
from scipy.interpolate import CubicSpline

from ..core.kinematics import Kinematics


def _smoothstep(u):
    r"""
    Notas de leitura (PT)
    Aplica a transição quíntica C2 ao argumento limitado a [0,1]. As derivadas nulas nas
    fronteiras permitem misturar densidades sem um salto abrupto de velocidade/aceleração.
    """
    u = np.clip(u, 0., 1.)
    return u**3*(10.+u*(-15.+6.*u))


class RetimedSwing:
    r"""
    Traverse ``path`` with almost constant TCP speed in a chosen core.

        ``outside_pace`` has metres-per-source-second-like units, just as the TCP
        speed used for the core density. It is a relative clock weight, not a joint
        velocity or a requested physical TCP speed. Endpoint rest is inherited from
        the path; the clock itself remains strictly increasing even at its ends.

    Notas de leitura (PT)
    Mapeia tempo por densidade positiva, com relógio direto/inverso C2. A geometria articular é
    herdada; a regra da cadeia garante derivadas temporais coerentes.
    """

    def __init__(self, path, duration, core_start_s, core_end_s,
                 blend_s=.65, outside_pace=.10, followthrough_core=None,
                 joint_weights=(.15, .20, .20, .10, .07, .04),
                 followthrough_blend_s=None, settling_pace=None):
        r"""
        Notas de leitura (PT)
        Inicializa RetimedSwing.

                Mapeia tempo por densidade positiva, com relógio direto/inverso C2. A geometria
        articular é herdada; a regra da cadeia garante derivadas temporais coerentes.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        values = np.asarray([duration, core_start_s, core_end_s, blend_s,
                             outside_pace, path.duration], dtype=float)
        if not np.isfinite(values).all():
            raise ValueError('Clock parameters must be finite')
        duration, start, end, blend, pace, source_duration = values
        if (duration <= 0 or source_duration <= 0 or blend <= 0 or pace <= 0
                or not 0 < start < end < source_duration
                or start-blend < 0 or end+blend > source_duration):
            raise ValueError('Invalid duration, core, blend or outside pace')
        self.path = path
        self.duration = float(duration)
        self.core_start_s, self.core_end_s = float(start), float(end)
        self.blend_s, self.outside_pace = float(blend), float(pace)
        self.phase_indices = path.phase_indices.copy()
        self.followthrough_core = followthrough_core
        self.joint_weights = np.asarray(joint_weights, dtype=float)
        if self.joint_weights.shape != (6,) or not np.isfinite(self.joint_weights).all() or min(self.joint_weights) <= 0:
            raise ValueError('Six positive finite joint arc weights required')
        if followthrough_core is not None:
            followthrough = np.asarray(followthrough_core, dtype=float)
            up_blend = blend if followthrough_blend_s is None else float(followthrough_blend_s)
            if (followthrough.shape != (2,) or not np.isfinite(followthrough).all()
                    or not np.isfinite(up_blend) or up_blend <= 0
                    or not end+blend+up_blend <= followthrough[0] < followthrough[1] < source_duration
                    or followthrough[1]+up_blend > source_duration):
                raise ValueError('Follow-through core must follow the downswing blends')
        if settling_pace is not None:
            settling = np.asarray(settling_pace, dtype=float)
            if (settling.shape != (3,) or not np.isfinite(settling).all()
                    or settling[1] <= 0 or settling[2] <= 0
                    or not end <= settling[0] < settling[0]+settling[2] <= source_duration
                    or (followthrough_core is not None and settling[0] < followthrough[1])):
                raise ValueError('Settling pace requires [start, positive density, positive blend] after the core')

        knots = [0., source_duration, start-blend, start, end, end+blend]
        if followthrough_core is not None:
            a, b = followthrough
            knots.extend([a-up_blend, a, b, b+up_blend])
        if settling_pace is not None:
            knots.extend([settling[0], settling[0]+settling[2]])
        knots.extend(np.asarray(path.times, dtype=float).tolist())
        for name in ['anchor', 'brake_start', 'ball_time', 'wrist_stop']:
            if hasattr(path, name):
                knots.append(float(getattr(path, name)))
        if hasattr(path, 'source') and hasattr(path.source, 'times'):
            knots.extend(np.asarray(path.source.times, dtype=float).tolist())
        if not np.isfinite(knots).all() or min(knots) < 0 or max(knots) > source_duration:
            raise ValueError('Path knots must lie inside the source duration')
        grid = np.unique(np.r_[np.linspace(0., source_duration,
                                           int(np.ceil(source_duration/.005))+1), knots])
        # An authored decimal knot and the uniform grid can differ by one ulp.
        # Keeping that microscopic interval makes the cubic inverse ill-conditioned.
        grid = grid[np.r_[True, np.diff(grid) > 1e-10]]
        q, velocity = path.at(grid), path.at(grid, 1)
        kin = Kinematics('mjcf')
        speed = np.array([np.linalg.norm(kin.jacobian(qi)[:3]@vi)
                          for qi, vi in zip(q, velocity)])
        weight = (_smoothstep((grid-(start-blend))/blend)
                  * (1.-_smoothstep((grid-end)/blend)))
        density = pace*(1.-weight)+speed*weight
        if followthrough_core is not None:
            a, b = followthrough
            joint_weight = _smoothstep((grid-(a-up_blend))/up_blend)*(1.-_smoothstep((grid-b)/up_blend))
            # A coordinated arm swing can have a low TCP speed while several
            # links are visibly rotating. Use articulated arc length here so
            # timing does not accelerate violently through a tool-path cusp.
            joint_speed = np.linalg.norm(velocity*self.joint_weights, axis=1)
            density = density*(1.-joint_weight)+joint_speed*joint_weight
        if settling_pace is not None:
            # A counter-rotating elbow needs time to reverse while the wrist
            # continues moving. Allocate that time explicitly; a small TCP
            # displacement alone is not a reason to rush the late arm phase.
            a, late_pace, late_blend = settling
            late_weight = _smoothstep((grid-a)/late_blend)
            density = density*(1.-late_weight)+late_pace*late_weight
        if not np.isfinite(density).all() or density.min() <= 1e-9:
            raise ValueError('Core TCP speed must remain positive; exclude the reversal')
        # A C2 density spline and its integral give an accurately normalized
        # forward clock. The inverse is C2 too; PCHIP would only guarantee C1.
        # Integrar densidade positiva cria um relógio monótono e invertível.
        density_curve = CubicSpline(grid, density)
        probes = np.unique(np.r_[grid, (grid[:-1]+grid[1:])/2])
        if density_curve(probes).min() <= 1e-9:
            raise ValueError('Interpolated time density must remain positive')
        integral = density_curve.antiderivative()
        raw_times = integral(grid)-integral(0.)
        total = float(raw_times[-1])
        if not np.isfinite(total) or total <= 0 or np.any(np.diff(raw_times) <= 0):
            raise ValueError('The arc-length clock is not strictly increasing')
        clock_times = raw_times*(duration/total)
        clock_times[0], clock_times[-1] = 0., duration
        self._forward = CubicSpline(grid, clock_times)
        self._inverse = CubicSpline(clock_times, grid)
        inverse_probes = np.unique(np.r_[clock_times,
                                         (clock_times[:-1]+clock_times[1:])/2])
        if self._inverse(inverse_probes, 1).min() <= 0:
            raise ValueError('Interpolated inverse clock must remain increasing')
        self.expected_core_tcp_speed = total/duration
        self.core_time = (float(self.path_time_to_time(start)),
                          float(self.path_time_to_time(end)))
        if followthrough_core is not None:
            self.followthrough_time = tuple(float(self.path_time_to_time(s)) for s in followthrough)
        self.times = self.path_time_to_time(path.times)
        self.points = self.at(self.times)
        if hasattr(path, 'anchor'):
            self.anchor = float(self.path_time_to_time(path.anchor))

    def path_time_to_time(self, s):
        r"""
        Notas de leitura (PT)
        Mapeia tempo do caminho original para tempo de execução do relógio. Limita a avaliação
        ao domínio conhecido e conserva a sequência das poses.
        """
        s = np.asarray(s, dtype=float)
        if not np.isfinite(s).all():
            raise ValueError('Path times must be finite')
        return self._forward(np.clip(s, 0., self.path.duration))

    def source_time(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia o relógio inverso e as suas derivadas até ordem três. Fora do domínio, as
        derivadas são anuladas para representar os extremos mantidos.
        """
        if derivative not in range(4):
            raise ValueError('Use derivatives 0..3')
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all():
            raise ValueError('Clock times must be finite')
        value = self._inverse(np.clip(t, 0., self.duration), derivative)
        if derivative:
            value = np.where((t < 0) | (t > self.duration), 0., value)
        return value

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia RetimedSwing com a regra da cadeia.

                Ordem 0: q(s). Ordem 1: q_s·s_t. Ordem 2: q_ss·s_t² + q_s·s_tt. Ordem 3:
        q_sss·s_t³ + 3q_ss·s_t·s_tt + q_s·s_ttt. Os fatores são essenciais para validar
        velocidade/aceleração depois da mudança de tempo.
        """
        if derivative not in range(4):
            raise ValueError('Use derivatives 0..3')
        s = self.source_time(t)
        if derivative == 0:
            return self.path.at(s)
        first = self.source_time(t, 1)[..., None]
        path_first = self.path.at(s, 1)
        if derivative == 1:
            return path_first*first
        second = self.source_time(t, 2)[..., None]
        path_second = self.path.at(s, 2)
        if derivative == 2:
            return path_second*first**2+path_first*second
        third = self.source_time(t, 3)[..., None]
        # Terceira derivada: os termos mistos não podem ser descartados.
        return (self.path.at(s, 3)*first**3
                + 3.*path_second*first*second+path_first*third)
