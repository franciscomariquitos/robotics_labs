r"""
User-authored offline joint poses. No SDK imports or hardware commands.

Notas de leitura (PT)
Poses editadas pelo utilizador e interpolação contínua no espaço articular. O JSON usa graus
para edição e é convertido para radianos no cálculo. Parâmetros, fases e derivadas são validados
antes de produzir uma curva offline.
"""
import copy
import json
from pathlib import Path
import numpy as np
from scipy.interpolate import BPoly
from ..simulation.fluidity_preview import Continuous
from ..core.kinematics import Kinematics, LIMITS
from ..paths import LAB

DEFAULT_PROFILE = LAB/'config/swing_tuning.json'


def load_profile(path=DEFAULT_PROFILE):
    r"""
    Notas de leitura (PT)
    Lê o perfil articular editável e valida duração, fases e dimensões. Não carrega
    automaticamente uma configuração local de hardware.
    """
    profile = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    validate_profile(profile)
    return profile


def validate_profile(profile):
    r"""
    Notas de leitura (PT)
    Confirma que as poses/tempos e os ajustes do perfil são finitos e coerentes. Rejeita os
    parâmetros inválidos antes de gerar interpolações.
    """
    duration = float(profile['duration_s'])
    poses = profile['poses']
    fractions = np.array([p['percent'] for p in poses], dtype=float)
    points = np.array([p['joints_deg'] for p in poses], dtype=float)
    ids = [p['id'] for p in poses]
    if not np.isfinite(duration) or not 5 <= duration <= 120:
        raise ValueError('duration_s deve estar entre 5 e 120 segundos')
    if len(poses) < 5 or len(set(ids)) != len(ids) or not {'top', 'ball', 'exit'} <= set(ids):
        raise ValueError('Poses precisam de IDs unicos e de top, ball e exit')
    if points.shape != (len(poses), 6) or not np.isfinite(points).all():
        raise ValueError('Cada pose precisa de seis angulos finitos em graus')
    if (not np.isfinite(fractions).all() or fractions[0] != 0 or fractions[-1] != 100
        or np.any(np.diff(fractions) <= 0)):
        raise ValueError('percent deve crescer estritamente de 0 a 100')
    if not ids.index('top') < ids.index('ball') < ids.index('exit'):
        raise ValueError('A ordem deve ser top, ball, exit')
    q = np.deg2rad(points)
    if np.any(q < LIMITS[:, 0]+np.deg2rad(5)) or np.any(q > LIMITS[:, 1]-np.deg2rad(5)):
        raise ValueError('Angulo fora do limite articular com margem de 5 graus')


def save_profile(path, profile):
    r"""
    Notas de leitura (PT)
    Guarda um perfil autorado depois de validação, usando escrita temporária. Alterar este
    perfil não aprova automaticamente a nova curva ou uma execução física.
    """
    validate_profile(profile)
    path = Path(path)
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(profile, indent=2, ensure_ascii=False)+'\n', encoding='utf-8')
    temporary.replace(path)


class TunedSwing:
    r"""
    Actual joint angles at every editable pose, with C2 interpolation.

        J6 has no hidden offset: raising its value makes positive joint rotation.
        Start and finish have both zero velocity and zero acceleration.

    Notas de leitura (PT)
    Interpola poses autoradas com continuidade PVA e nós de fase conhecidos. Serve de fonte
    geométrica para as camadas subsequentes da seleção.
    """
    def __init__(self, profile):
        r"""
        Notas de leitura (PT)
        Inicializa TunedSwing.

                Interpola poses autoradas com continuidade PVA e nós de fase conhecidos. Serve
        de fonte geométrica para as camadas subsequentes da seleção.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        validate_profile(profile)
        self.profile = copy.deepcopy(profile)
        self.duration = float(profile['duration_s'])
        self.times = np.array([p['percent'] for p in profile['poses']])*self.duration/100
        self.points = np.deg2rad([p['joints_deg'] for p in profile['poses']])
        ids = [p['id'] for p in profile['poses']]
        self.phase_indices = dict(top=ids.index('top'), passage=ids.index('ball'), exit=ids.index('exit'))
        self.curve = Continuous(self.times, self.points)
        zero = np.zeros(6)
        self.start = BPoly.from_derivatives(self.times[:2],
            [[self.points[0], zero, zero],
             [self.points[1], self.curve.at(self.times[1], 1), self.curve.at(self.times[1], 2)]])
        self.settle = BPoly.from_derivatives(self.times[-2:],
            [[self.points[-2], self.curve.at(self.times[-2], 1), self.curve.at(self.times[-2], 2)],
             [self.points[-1], zero, zero]])

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia TunedSwing no instante t ou num array de tempos, em segundos.

                derivative=0 devolve juntas em radianos; 1, 2 e 3 devolvem velocidade,
        aceleração e jerk. Combina a parte herdada com a janela editada sem alterar as
        componentes/fases que esta camada deve preservar.
        """
        t = np.asarray(t)
        result = self.curve.at(t, derivative)
        result = np.where((t <= self.times[1])[..., None], self.start(t, nu=derivative), result)
        return np.where((t >= self.times[-2])[..., None], self.settle(t, nu=derivative), result)


def tuning_metrics(plan):
    r"""
    Notas de leitura (PT)
    Resume forma, movimento articular e orientação resultantes da afinação. Mantém a
    proveniência offline e não usa resultados visuais como prova de folgas reais.
    """
    kin = Kinematics('mjcf')
    top = plan.phase_indices['top']
    ball = plan.phase_indices['passage']
    times = np.linspace(plan.times[top], plan.times[ball], 801)
    speed = plan.at(times, 1)[:, 5]
    turn = plan.points[ball, 5]-plan.points[top, 5]
    state = kin.state(plan.points[-1])
    forward = np.array([np.cos(.2), np.sin(.2), 0.])
    upper = state.origins[2]-state.origins[0]
    post = plan.at(np.linspace(plan.times[ball], plan.duration, 1001))
    return dict(downswing_j6_turn_deg=float(np.rad2deg(turn)),
        downswing_j6_velocity_min_deg_s=float(np.rad2deg(speed.min())),
        downswing_j6_velocity_max_deg_s=float(np.rad2deg(speed.max())),
        wrist_direction_consistent=bool(np.all(speed*np.sign(turn) >= -1e-8)),
        finish_upper_arm_back_m=float(-upper@forward),
        upper_arm_definition='Shoulder-to-elbow vector projected opposite the address direction; not TCP position.',
        finish_shoulder_j2_deg=float(np.rad2deg(plan.points[-1, 1])),
        finish_base_j1_deg=float(np.rad2deg(plan.points[-1, 0])),
        max_base_after_ball_deg=float(np.rad2deg(post[:, 0].max())),
        finish_tcp_m=state.tcp[:3, 3].tolist(),
        scope='Offline geometry and finite samples; no hardware qualification.')
