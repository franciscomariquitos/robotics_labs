r"""
Redistribute tool roll in execution time without changing TCP positions.

J6 rotates about the tool axis in this model. Its angle does not move the TCP,
but does affect tool orientation and collisions, which need a new audit.

Notas de leitura (PT)
Redistribuição da rotação de J6 depois de aplicar o relógio global. Mantém os ângulos no topo,
bola e final e evita concentrar a rotação do pulso numa fase de pouca translação. A orientação e
as colisões continuam a necessitar de auditoria.
"""
import numpy as np
from scipy.interpolate import BPoly


class CoordinatedRoll:
    r"""
    Keep the top/ball/final angles and join them with continuous PVA.

        Construct this *after* the path clock: accelerating a low-translation part
        of the path must not concentrate the whole wrist release into that part.
        The incoming top velocity/acceleration are preserved. The ball is a moving
        crossing and only the terminal pose is at rest.

    Notas de leitura (PT)
    Aplica uma curva de J6 no tempo já escolhido para a execução. Mantém os ângulos de
    topo/bola/final e rejeita reversão não prevista do pulso.
    """

    def __init__(self, path, passage_speed_deg_s=15.):
        r"""
        Notas de leitura (PT)
        Inicializa CoordinatedRoll.

                Aplica uma curva de J6 no tempo já escolhido para a execução. Mantém os ângulos
        de topo/bola/final e rejeita reversão não prevista do pulso.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        self.path = path
        self.duration = float(path.duration)
        self.phase_indices = path.phase_indices.copy()
        self.times = np.array(path.times, copy=True)
        self.top = float(self.times[self.phase_indices['top']])
        self.ball_time = float(self.times[self.phase_indices['passage']])
        speed = float(np.deg2rad(passage_speed_deg_s))
        if (not np.isfinite(speed) or speed <= 0
                or not 0 < self.top < self.ball_time < self.duration):
            raise ValueError('Positive finite roll speed and ordered phases required')
        self.roll = BPoly.from_derivatives([self.top, self.ball_time, self.duration],
            [[path.at(self.top, d)[5] for d in range(3)],
             [path.at(self.ball_time)[5], speed, 0.],
             [path.at(self.duration)[5], 0., 0.]])
        # A reversal/overshoot here would reintroduce a wrist stop. A smooth
        # reversal before the top is inherited, not suppressed.
        probe = np.linspace(self.top, self.duration, 4001)
        if self.roll(probe, nu=1).min() < -1e-9:
            raise ValueError('Roll timing reverses before reaching the finish')
        for name in ['anchor', 'core_time', 'expected_core_tcp_speed']:
            if hasattr(path, name):
                setattr(self, name, getattr(path, name))
        self.points = self.at(self.times)

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia CoordinatedRoll no instante t ou num array de tempos, em segundos.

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
        result[..., 5] = np.where(t >= self.top,
            self.roll(np.clip(t, self.top, self.duration), nu=derivative), result[..., 5])
        if derivative:
            result = np.where((t >= self.duration)[..., None], 0., result)
        return result
