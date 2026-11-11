r"""
Joint-space finish: stop J1/J2 at the photographed instant, fold with J3/J4.

The seed is embedded so later edits in another editor cannot silently change
the reference pose. No SDK, inverse kinematics or hardware commands are used.

Notas de leitura (PT)
Final articular por segmentos polinomiais com posição, velocidade e aceleração prescritas nas
junções. Controla o travamento da base/ombro e o dobrar de cotovelo/antebraço. Não aplica IK ou
comandos de hardware.
"""
import copy
import json
from pathlib import Path
import numpy as np
from scipy.interpolate import BPoly
from .swing_tuning import TunedSwing, validate_profile
from ..core.kinematics import LIMITS
from ..paths import LAB

DEFAULT_CONTROLS = LAB/'config/swing_finish_controls.json'


def load_controls(path=DEFAULT_CONTROLS):
    r"""
    Notas de leitura (PT)
    Lê controlos de forma do JSON e valida-os antes de construir o final. Valores de edição em
    graus são convertidos explicitamente no construtor.
    """
    controls = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    validate_controls(controls)
    return controls


def validate_controls(c):
    r"""
    Notas de leitura (PT)
    Rejeita tempos, amplitudes e limites não finitos ou incompatíveis com o final. Verifica a
    ordem das fases e a margem articular antes de criar polinómios.
    """
    validate_profile(c['source_profile'])
    values = [c[k] for k in ('anchor_s', 'brake_s', 'duration_s', 'end_j3_deg',
                             'end_j4_deg', 'post_wrist_turn_deg')]
    if not np.isfinite(values).all():
        raise ValueError('Os ajustes devem ser numeros finitos')
    if not 0 < c['brake_s'] < c['anchor_s'] < c['duration_s'] <= 60:
        raise ValueError('Tempos invalidos para travagem e final')
    if c['anchor_s'] > c['source_profile']['duration_s']:
        raise ValueError('A imagem tem de estar dentro do movimento de referencia')
    for index, key in [(2, 'end_j3_deg'), (3, 'end_j4_deg')]:
        lo, hi = np.rad2deg(LIMITS[index])+np.array([5, -5])
        if not lo <= c[key] <= hi:
            raise ValueError(f'{key} fora do limite articular com margem')
    if not 10 <= c['post_wrist_turn_deg'] <= 40:
        raise ValueError('Rotacao da garra depois da bola: entre 10 e 40 graus')


def save_controls(path, controls):
    r"""
    Notas de leitura (PT)
    Valida o conteúdo e escreve primeiro um temporário, substituindo depois o ficheiro de
    edição. Esta função é para configurações autoradas, não para sobrescrever evidência
    experimental.
    """
    validate_controls(controls)
    path = Path(path)
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(controls, indent=2, ensure_ascii=False)+'\n', encoding='utf-8')
    temporary.replace(path)


def segment(start, end, first, last):
    r"""
    Notas de leitura (PT)
    Cria um segmento BPoly a partir de condições de posição/velocidade/aceleração nos dois
    extremos. Os tempos usam segundos e os valores de junta/derivadas usam radianos e potências
    de segundo.
    """
    return BPoly.from_derivatives([start, end], [first, last])


class LockedFinish:
    r"""
    Notas de leitura (PT)
    Constrói travagem e final por segmentos de Hermite/BPoly, preservando PVA nas junções. O
    controlo explícito das juntas evita uma nova inversão cartesiana nesta camada.
    """
    phase_indices = dict(top=4, passage=6, exit=7)

    def __init__(self, controls):
        r"""
        Notas de leitura (PT)
        Inicializa LockedFinish.

                Constrói travagem e final por segmentos de Hermite/BPoly, preservando PVA nas
        junções. O controlo explícito das juntas evita uma nova inversão cartesiana nesta
        camada.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        validate_controls(controls)
        self.controls = copy.deepcopy(controls)
        self.source = TunedSwing(controls['source_profile'])
        self.phase_indices = self.source.phase_indices.copy()
        self.anchor = float(controls['anchor_s'])
        self.brake_start = self.anchor-float(controls['brake_s'])
        self.duration = float(controls['duration_s'])
        self.anchor_q = self.source.at(self.anchor)
        self.brakes = {}
        for joint in [0, 1, 3, 4]:
            self.brakes[joint] = segment(self.brake_start, self.anchor,
                [self.source.at(self.brake_start, d)[joint] for d in range(3)],
                [self.anchor_q[joint], 0., 0.])
        self.elbow = segment(self.anchor, self.duration,
            [self.source.at(self.anchor, d)[2] for d in range(3)],
            [np.deg2rad(controls['end_j3_deg']), 0., 0.])
        self.forearm = segment(self.anchor, self.duration,
            [self.anchor_q[3], 0., 0.], [np.deg2rad(controls['end_j4_deg']), 0., 0.])
        self.ball_time = float(self.source.times[self.phase_indices['passage']])
        initial = [self.source.at(self.ball_time, d)[5] for d in range(3)]
        if initial[1] <= 0:
            raise ValueError('O pulso de referencia tem de rodar no sentido positivo na bola')
        turn = np.deg2rad(controls['post_wrist_turn_deg'])
        self.wrist_stop = self.ball_time+2*turn/initial[1]
        if self.wrist_stop > self.anchor:
            raise ValueError('A rotacao do pulso pedida so terminaria depois da imagem')
        self.wrist_end = initial[0]+turn
        self.wrist = segment(self.ball_time, self.wrist_stop, initial, [self.wrist_end, 0., 0.])
        self.times = np.r_[self.source.times[:8], self.anchor,
                           (self.anchor+self.duration)/2, self.duration]
        if self.brake_start < self.times[7]:
            raise ValueError('A travagem deve comecar depois da pose de saida')
        self.points = self.at(self.times)

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia LockedFinish no instante t ou num array de tempos, em segundos.

                derivative=0 devolve juntas em radianos; 1, 2 e 3 devolvem velocidade,
        aceleração e jerk. Combina a parte herdada com a janela editada sem alterar as
        componentes/fases que esta camada deve preservar.
        """
        t = np.asarray(t)
        # Source evaluation after the anchor is overwritten for every joint.
        result = np.array(self.source.at(np.minimum(t, self.anchor), derivative), copy=True)
        for joint, brake in self.brakes.items():
            result[..., joint] = np.where(t >= self.brake_start, brake(t, nu=derivative), result[..., joint])
            if joint != 3:
                held = self.anchor_q[joint] if derivative == 0 else 0.
                result[..., joint] = np.where(t >= self.anchor, held, result[..., joint])
        result[..., 2] = np.where(t >= self.anchor, self.elbow(t, nu=derivative), result[..., 2])
        result[..., 3] = np.where(t >= self.anchor, self.forearm(t, nu=derivative), result[..., 3])
        result[..., 5] = np.where(t >= self.ball_time, self.wrist(t, nu=derivative), result[..., 5])
        held_wrist = self.wrist_end if derivative == 0 else 0.
        result[..., 5] = np.where(t >= self.wrist_stop, held_wrist, result[..., 5])
        return result


def lock_metrics(plan):
    r"""
    Notas de leitura (PT)
    Quantifica o que fica travado e o movimento final de J3/J4/J6. São métricas
    geométricas/articulares de simulação, sem qualificação de IK físico ou hardware.
    """
    t = np.linspace(plan.anchor, plan.duration, 1501)
    q, v = plan.at(t), plan.at(t, 1)
    old = plan.source.at(np.linspace(plan.anchor, plan.source.duration, 1501))
    wrist_t = np.linspace(plan.ball_time, plan.wrist_stop, 401)
    return dict(anchor_s=plan.anchor, brake_start_s=plan.brake_start,
        held_joints=['J1', 'J2', 'J5', 'J6'],
        held_joint_range_deg=np.rad2deg(np.ptp(q[:, [0, 1, 4, 5]], axis=0)).tolist(),
        held_joint_max_speed_deg_s=float(np.rad2deg(abs(v[:, [0, 1, 4, 5]]).max())),
        anchor_joints_deg=np.rad2deg(plan.at(plan.anchor)).tolist(),
        finish_joints_deg=np.rad2deg(q[-1]).tolist(),
        j3_turn_after_anchor_deg=float(np.rad2deg(q[-1, 2]-q[0, 2])),
        j4_turn_after_anchor_deg=float(np.rad2deg(q[-1, 3]-q[0, 3])),
        j3_min_velocity_deg_s=float(np.rad2deg(v[:, 2].min())),
        j4_max_velocity_deg_s=float(np.rad2deg(v[:, 3].max())),
        new_wrist_turn_after_ball_deg=plan.controls['post_wrist_turn_deg'],
        previous_wrist_turn_after_ball_deg=float(np.rad2deg(plan.source.points[-1, 5]-plan.source.points[plan.phase_indices['passage'], 5])),
        wrist_stop_s=plan.wrist_stop,
        minimum_wrist_velocity_until_stop_deg_s=float(np.rad2deg(plan.at(wrist_t, 1)[:, 5].min())),
        previous_post_anchor_travel_deg=np.rad2deg(abs(np.diff(old, axis=0)).sum(axis=0)).tolist(),
        scope='Joint-space simulation only; no IK solve, Cartesian singularity inversion, or hardware qualification.')
