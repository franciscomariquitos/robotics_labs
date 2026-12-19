"""Estima a inclinação a partir de leituras já calibradas da IMU.

O tempo está em segundos, a aceleração em m/s² e a velocidade angular
em rad/s. Uma IMU nivelada em repouso mede aproximadamente [0, 0, +g].
As rotações internas levam vetores da IMU para o referencial de navegação.
As estimativas de roll e pitch estão em radianos. A gravidade deixa o
yaw absoluto indeterminado.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.signal import butter, sosfilt, sosfilt_zi, sosfiltfilt
from scipy.spatial.transform import Rotation

from src.imu import (
    ACCEL_ALERT_MG, G, GYRO_ALERT_DPS, calibrated_acceleration, calibrated_imu, read_imu_csv, time_from_micros,
)

# Perfis da demonstração quase-estática da Task 3.
# O modo offline usa amostras futuras para cancelar a fase no interior do trecho.
INCLINOMETER_PROFILES = {
    "causal": dict(mode="causal", order=1, cutoff_hz=2),
    "offline": dict(mode="offline", order=1, cutoff_hz=2),
}


def lowpass_sos(fs_hz, cutoff_hz, *, order):
    if not np.isfinite(fs_hz) or not 0 < cutoff_hz < fs_hz / 2:
        raise ValueError("O corte deve estar entre zero e a frequência de Nyquist")
    return butter(order, cutoff_hz, fs=fs_hz, output="sos")


def filter_signal(t_s, samples, valid, cutoff_hz, *, order,
                  mode, padtype="odd", initial="steady"):
    """Filtra segmentos de um sinal multicanal e assinala as extremidades.

    No modo causal, cada segmento começa no equilíbrio para a primeira
    amostra. O modo offline usa extensão do sinal e duas passagens.
    """
    if mode not in ("causal", "offline") or initial not in ("steady", "zero"):
        raise ValueError("Modo ou condição inicial inválida")
    samples = np.asarray(samples, dtype=float)
    valid = np.asarray(valid, dtype=bool)
    if samples.ndim != 2 or valid.shape != (len(samples),) or np.shape(t_s) != valid.shape:
        raise ValueError("Esperados tempos, amostras e máscara com o mesmo comprimento")
    valid = valid & np.isfinite(samples).all(axis=1)
    dt = np.diff(t_s)
    if len(dt) == 0 or not np.all(np.isfinite(dt) & (dt > 0)):
        raise ValueError("O filtro requer pelo menos dois timestamps crescentes e finitos")
    period = np.median(dt)
    gaps = dt > 1.5 * period
    if np.any(np.abs(dt[~gaps] / period - 1.0) > 0.05):
        raise ValueError("Amostragem irregular: desvio superior a 5% fora das lacunas")

    # O desenho assume um passo regular dentro de cada trecho. A mediana
    # permite estimar esse passo sem deixar que uma falha longa domine o cálculo.
    sos = lowpass_sos(1.0 / period, cutoff_hz, order=order)
    pad_samples = 3 * (order + 1)
    out = np.full(samples.shape, np.nan)
    edges = np.zeros(len(out), dtype=bool)
    # Uma lacuna ou uma amostra inválida separa os trechos a filtrar.
    breaks = np.flatnonzero(np.r_[True, gaps | ~valid[:-1] | ~valid[1:], True])
    for start, stop in zip(breaks[:-1], breaks[1:]):
        if not valid[start] or (mode == "offline" and stop - start <= pad_samples):
            continue
        segment = samples[start:stop]
        if mode == "causal":
            if initial == "steady":
                # Cada canal começa no equilíbrio correspondente ao seu primeiro valor.
                # Assim, uma leitura constante à entrada não cria um degrau no arranque.
                zi = sosfilt_zi(sos)[:, :, None] * segment[0]
                out[start:stop], _ = sosfilt(sos, segment, axis=0, zi=zi)
            else:
                out[start:stop] = sosfilt(sos, segment, axis=0)
        else:
            out[start:stop] = sosfiltfilt(sos, segment, axis=0, padlen=pad_samples, padtype=padtype)
            edges[max(start, stop - pad_samples):stop] = True
        edges[start:min(stop, start + pad_samples)] = True
    return out, edges


def inclinometer(acc_mps2: np.ndarray, tolerance_g: float | None = None
                ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Devolve roll, pitch e a máscara de validade a partir do acelerómetro."""
    a = np.asarray(acc_mps2, dtype=float)
    if a.ndim != 2 or a.shape[1] != 3:
        raise ValueError("acc_mps2 must be (N,3)")
    norm = np.linalg.norm(a, axis=1)
    # Um vetor nulo deixa a direção da gravidade indefinida.
    valid = np.all(np.isfinite(a), axis=1) & (norm > 0.0)
    if tolerance_g is not None:
        if tolerance_g < 0:
            raise ValueError("tolerance_g must be nonnegative")
        # Com tolerância 0,15, aceitamos entre 0,85 g e 1,15 g. Uma
        # translação pode alterar a direção mesmo com a norma dentro da faixa.
        valid &= (np.abs(norm / G - 1.0) <= tolerance_g)
    # Com +Z em repouso, atan2 recupera o quadrante de roll. Para pitch,
    # compara-se -ax com o comprimento da projeção no plano YZ.
    roll = np.arctan2(a[:, 1], a[:, 2])
    pitch = np.arctan2(-a[:, 0], np.hypot(a[:, 1], a[:, 2]))
    roll = np.where(valid, roll, np.nan)
    pitch = np.where(valid, pitch, np.nan)
    return roll, pitch, valid


def integrate_gyro(t_s: np.ndarray, gyro_rad_s: np.ndarray,
                   init_roll_pitch_rad: tuple[float, float],
                   valid: np.ndarray | None = None,
                   max_dt: float = 0.05) -> np.ndarray:
    """Propaga a atitude só com o giroscópio e devolve ângulos Euler XYZ.

    O chamador fornece roll e pitch iniciais. O yaw começa em zero por
    convenção e qualquer bias residual acumula erro ao longo do tempo.
    """
    t = np.asarray(t_s, dtype=float)
    w = np.asarray(gyro_rad_s, dtype=float)
    if t.ndim != 1 or w.shape != (t.size, 3) or t.size < 2:
        raise ValueError("t_s must be N>=2 and gyro N-by-3")
    if not np.all(np.diff(t) > 0):
        raise ValueError("t_s must be strictly increasing")
    if valid is None:
        valid = np.all(np.isfinite(w), axis=1)
    else:
        valid = np.asarray(valid, dtype=bool) & np.all(np.isfinite(w), axis=1)
    if not np.all(valid):
        bad = int(np.flatnonzero(~valid)[0])
        raise ValueError(f"Giroscopio invalido na amostra {bad}; nao e possivel integrar sem dados")
    # No SciPy, "xyz" usa eixos extrínsecos e equivale a Rz(yaw) Ry(pitch) Rx(roll).
    q = Rotation.from_euler("xyz", [*init_roll_pitch_rad, 0.0])
    out = np.zeros((t.size, 3))
    out[0] = q.as_euler("xyz")
    for k in range(1, t.size):
        dt = t[k] - t[k - 1]
        # Numa lacuna longa, os extremos dizem pouco sobre a rotação intermédia.
        if dt > max_dt:
            raise ValueError(
                f"Intervalo de {dt*1000:.1f} ms na amostra {k} "
                f"(limite configurado: {max_dt*1000:.1f} ms)"
            )
        # Aproximamos a taxa angular pela média dos extremos do intervalo.
        # O incremento multiplica à direita porque o gyro mede nos eixos da IMU.
        q = q * Rotation.from_rotvec(0.5 * (w[k - 1] + w[k]) * dt)
        out[k] = q.as_euler("xyz")
    return out


def _sample_intervals(t, a, w):
    t = np.asarray(t, dtype=float)
    if t.ndim != 1 or t.size < 2 or not np.isfinite(t).all():
        raise ValueError("Expected at least two finite timestamps")
    dt = np.diff(t)
    # Margem de arredondamento para intervalos de exatamente 50 ms.
    if np.any((dt <= 0) | (dt > 0.05 + 1e-12)):
        raise ValueError("Filter requires increasing timestamps with no gap above 50 ms")
    for samples in (a, w):
        if samples.shape != (t.size, 3) or not np.isfinite(samples).all():
            raise ValueError("Expected three finite sensor values per timestamp")
    return dt


def _skew(v):
    """Matriz antissimétrica tal que _skew(v) @ u = v × u."""
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def _normalize_covariance(vector, covariance):
    """Propaga a covariância da medição para a sua direção unitária."""
    length = np.linalg.norm(vector, axis=-1, keepdims=True)
    unit = vector / length
    jac = (np.eye(3) - unit[..., :, None] * unit[..., None, :]) / length[..., None]
    return jac @ covariance @ jac.swapaxes(-1, -2)


@dataclass(frozen=True)
class Settings:
    """Parâmetros do modelo e limiares usados pelos estimadores."""

    accel_model_std: float = .10  # Incerteza adicional à da calibração, em m/s²
    bias_rw_deg: float = .015     # Passeio aleatório do bias, em (°/s)/√s
    bias_prior_deg: float = .6    # Incerteza inicial do bias, em °/s
    tilt_prior_deg: float = 3.
    norm_scale_g: float = .05
    innovation_scale: float = .20  # m/s^2
    rest_seconds: float = .5
    rest_rate_deg: float = 2.
    rest_acc_std: float = .08
    rest_gyro_std_deg: float = .30
    rest_norm_g: float = .025
    gyro_clip_std_deg: float = 100.
    acc_clip_inflation: float = 1000.


ESKF_SETTINGS = Settings(innovation_scale=.10)


def validate(t, a, w):
    """Valida as medições em SI e obtém os intervalos de integração."""
    t = np.asarray(t, dtype=float)
    a = np.asarray(a, dtype=float)
    w = np.asarray(w, dtype=float)
    dt = _sample_intervals(t, a, w)
    if np.linalg.norm(a[0]) <= 0:
        raise ValueError("The initial acceleration must define a direction")
    return t, dt, a, w


def rest_mask(t, a, w, s=Settings(), *, saturated=None):
    """Assinala repouso provável com uma janela que termina na amostra atual.

    Procura taxas baixas, força próxima de 1 g, pouca dispersão nos dois
    sensores e leituras afastadas da saturação. Um movimento lento
    ou uma translação sustentada podem parecer repouso a este detetor.
    """
    saturated = np.zeros(len(t), bool) if saturated is None else saturated
    rest = np.zeros(len(t), bool)
    norm_error = np.abs(np.linalg.norm(a, axis=1) / G - 1)
    eligible = ((np.linalg.norm(w, axis=1) < np.deg2rad(s.rest_rate_deg))
                & (norm_error < s.rest_norm_g) & ~saturated)
    starts = np.searchsorted(t, t - s.rest_seconds)
    for k, start in enumerate(starts):
        # Exigimos uma janela quase completa e todos os seus pontos válidos.
        # O detetor só utiliza as amostras recebidas até ao instante k.
        if t[k] - t[start] < 0.9 * s.rest_seconds:
            continue
        window = slice(start, k + 1)
        rest[k] = (eligible[window].all()
                   and np.std(a[window], axis=0).max() < s.rest_acc_std
                   and np.std(w[window], axis=0).max() < np.deg2rad(s.rest_gyro_std_deg))
    return rest


def adaptive_scale(a, innovation, s=Settings()):
    """Aumenta a incerteza quando a norma ou a direção discordam da previsão."""
    norm_error = np.linalg.norm(a) / G - 1
    return 1 + (norm_error / s.norm_scale_g)**2 + (np.linalg.norm(innovation) / s.innovation_scale)**2


def initial(a):
    """Usa a primeira amostra do acelerómetro para definir roll e pitch."""
    roll, pitch, _ = inclinometer(a[:1])
    return Rotation.from_euler("xyz", [roll[0], pitch[0], 0.0])


def euler(qs):
    """Extrai roll e pitch em radianos dos quaternions corpo → local."""
    return Rotation.from_quat(qs).as_euler('xyz')[:,:2]


def _right_jacobian(phi):
    """Jacobiano à direita de SO(3), com Exp(phi+d) ≈ Exp(phi) Exp(Jr d)."""
    cross = _skew(phi)
    angle = np.linalg.norm(phi)
    # As séries evitam cancelamento nas diferenças de seno e cosseno perto de zero.
    if angle < 1e-4:
        c1 = 0.5 - angle**2 / 24
        c2 = 1 / 6 - angle**2 / 120
    else:
        c1 = (1 - np.cos(angle)) / angle**2
        c2 = (angle - np.sin(angle)) / angle**3
    return np.eye(3) - c1 * cross + c2 * (cross @ cross)


def _gyro_step(omega, dt, gyro_cov, bias_rw_var, clipping_var):
    """Calcula a rotação, a transição do erro e o ruído de um intervalo."""
    phi = omega * dt
    delta = Rotation.from_rotvec(phi)
    jac = _right_jacobian(phi)
    # O erro angular acompanha a rotação inversa do incremento. Um erro
    # positivo no bias reduz a taxa disponível para rodar a atitude.
    transition = np.eye(6)
    transition[:3, :3] = delta.as_matrix().T
    transition[:3, 3:] = -dt * jac
    eye = np.eye(3)
    process = np.zeros((6, 6))
    # O ruído da taxa acumula ao longo do passo (dt²). O passeio aleatório
    # do bias afeta também a atitude e cria covariância cruzada.
    process[:3, :3] = (jac @ (gyro_cov + eye * clipping_var) @ jac.T * dt**2
                       + eye * bias_rw_var * dt**3 / 3)
    process[:3, 3:] = process[3:, :3] = -eye * bias_rw_var * dt**2 / 2
    process[3:, 3:] = eye * bias_rw_var * dt
    return delta, transition, process


def _injection_jacobian(dim, dx):
    """Transporta o erro angular depois da correção, mantendo o bias aditivo."""
    jac = np.eye(dim)
    jac[:3, :3] = _right_jacobian(dx[:3])
    return jac


def _measurement_update(P, H, residual, noise, *, allow_bias=True):
    """Calcula a correção e devolve a covariância na nova tangente."""
    # S = H P Hᵀ + R é a covariância da inovação. Resolver o sistema
    # linear evita calcular explicitamente a inversa de S.
    cross_cov = P @ H.T
    gain = np.linalg.solve(H @ cross_cov + noise, cross_cov.T).T
    if not allow_bias:
        # A medição pode corrigir a atitude sem ensinar um novo bias ao filtro.
        gain[3:6] = 0.
    dx = gain @ residual
    identity_minus_kh = np.eye(len(P)) - gain @ H
    # A forma de Joseph continua válida quando bloqueamos parte do ganho.
    joseph = identity_minus_kh @ P @ identity_minus_kh.T + gain @ noise @ gain.T
    # Ao incorporar a correção no quaternion, muda o ponto em torno do qual
    # expressamos o erro. A covariância tem de acompanhar essa mudança.
    reset = _injection_jacobian(len(P), dx)
    covariance = reset @ joseph @ reset.T
    return dx, (covariance + covariance.T) / 2


class ESKF6Step:
    """Estado e atualização de uma amostra do ESKF6 Adaptive/Rest."""

    def __init__(self, attitude, cal, settings=ESKF_SETTINGS):
        # Estado nominal: orientação em SO(3) e bias residual em rad/s.
        # A covariância descreve os seis erros locais [δθ, δb].
        self.q, self.bias, self.settings = attitude, np.zeros(3), settings
        self.cov = np.diag([np.deg2rad(settings.tilt_prior_deg)**2] * 3
                           + [np.deg2rad(settings.bias_prior_deg)**2] * 3)
        self.accel_cov = (np.asarray(cal['accelerometer_noise_cov_SI_m2_s4'])
                          + np.eye(3) * settings.accel_model_std**2)
        self.gyro_cov = np.asarray(cal['gyroscope_noise_cov_SI_rad2_s2'])

    def step(self, h, force, rate, mean_rate, *, rest, sat_acc, sat_gyro):
        s = self.settings
        # Predição giroscópica no intervalo h. A incerteza adicional de
        # clipping reduz a confiança nas leituras próximas do limite.
        omega = mean_rate - self.bias
        clip_var = np.deg2rad(s.gyro_clip_std_deg)**2 if sat_gyro else 0.
        delta, transition, process = _gyro_step(
            omega, h, self.gyro_cov, np.deg2rad(s.bias_rw_deg)**2, clip_var)
        self.q = self.q * delta
        self.cov = transition @ self.cov @ transition.T + process

        # A gravidade prevista está na IMU. O erro angular multiplica
        # à direita, o que dá o Jacobiano S(pred) para a medição.
        pred = self.q.inv().apply([0., 0., G])
        residual = force - pred
        H = np.zeros((3, 6))
        H[:, :3] = _skew(pred)
        scale = adaptive_scale(force, residual, s)
        if sat_acc:
            scale = max(scale, s.acc_clip_inflation)
        # A aceleração pode incluir translação. Só a medição de taxa nula
        # durante repouso provável atualiza diretamente o bias.
        dx, self.cov = _measurement_update(self.cov, H, residual, self.accel_cov * scale, allow_bias=False)
        self.q = self.q * Rotation.from_rotvec(dx[:3])
        # Em repouso, a taxa verdadeira é aproximadamente zero. Por isso, a
        # inovação compara a taxa medida diretamente com o bias residual previsto.
        if rest:
            H = np.zeros((3, 6))
            H[:, 3:6] = np.eye(3)
            noise = self.gyro_cov + np.eye(3) * np.deg2rad(.10)**2
            dx, self.cov = _measurement_update(self.cov, H, rate - self.bias, noise)
            self.q = self.q * Rotation.from_rotvec(dx[:3])
            self.bias += dx[3:6]
        return scale


def eskf(t, a, w, cal, *, s=ESKF_SETTINGS, sat_acc=None, sat_gyro=None,
         diagnostics=False, initial_force=None):
    """ESKF6 Adaptive/Rest com erro angular local e bias residual."""
    t, dt, a, w = validate(t, a, w)
    n = len(t)
    sat_acc = np.zeros(n, bool) if sat_acc is None else np.asarray(sat_acc, bool)
    sat_gyro = np.zeros(n, bool) if sat_gyro is None else np.asarray(sat_gyro, bool)
    rest = rest_mask(t, a, w, s, saturated=sat_acc | sat_gyro)
    if initial_force is not None:
        initial_force = np.asarray(initial_force, dtype=float)
        if initial_force.shape != (3,) or not np.isfinite(initial_force).all() or not np.any(initial_force):
            raise ValueError("A força inicial deve ser um vetor finito não nulo")
    # O chamador pode fornecer a média de um repouso inicial confirmado.
    # O estado e as medições seguintes mantêm o mesmo relógio e parâmetros.
    engine = ESKF6Step(initial(a if initial_force is None else initial_force[None, :]), cal, s)
    qs = np.empty((n, 4))
    biases = np.zeros((n, 3))
    scales = np.ones(n)
    qs[0] = engine.q.as_quat()
    minimum = np.linalg.eigvalsh(engine.cov)[0]
    if diagnostics:
        angle_cov = np.empty((n, 3, 3))
        angle_cov[0] = engine.cov[:3, :3]
    for k, h in enumerate(dt, 1):
        # Conservamos uma estimativa por timestamp. A média das taxas dos
        # extremos aproxima a rotação do intervalo; a força é a do instante k.
        scales[k] = engine.step(h, a[k], w[k], (w[k-1] + w[k]) * 0.5,
                                rest=rest[k], sat_acc=sat_acc[k], sat_gyro=sat_gyro[k-1] or sat_gyro[k])
        qs[k] = engine.q.as_quat()
        biases[k] = engine.bias
        minimum = min(minimum, np.linalg.eigvalsh(engine.cov)[0])
        if diagnostics:
            angle_cov[k] = engine.cov[:3, :3]
    result = dict(angles=euler(qs), quat=qs, bias=biases, rest=rest, scale=scales,
                  min_eigenvalue=float(minimum))
    if diagnostics:
        unit = Rotation.from_quat(qs).inv().apply([0., 0., 1.])
        jac = np.stack([_skew(v) for v in unit])
        # A vertical só tem duas direções de erro independentes. Esta matriz
        # 3×3 descreve a incerteza dessas duas direções nos eixos da IMU.
        result['direction_cov'] = jac @ angle_cov @ jac.swapaxes(1, 2)
    return result


def _tangent_basis(unit):
    """Constrói dois vetores ortonormais perpendiculares à vertical estimada."""
    # O eixo menos alinhado dá um produto vetorial bem condicionado.
    axis = np.eye(3)[np.argmin(np.abs(unit))]
    first = np.cross(unit, axis)
    first /= np.linalg.norm(first)
    return np.column_stack((first, np.cross(unit, first)))


def _ci_gravity(gyro_unit, covariance, acceleration, accel_cov, weight, *, out_cov=None):
    """Funde duas direções numa tangente comum à esfera unitária."""
    length = np.linalg.norm(acceleration)
    if length == 0 or weight == 1:
        if out_cov is not None:
            jac = _skew(gyro_unit)
            out_cov[:] = jac @ covariance[:3, :3] @ jac.T
        return gyro_unit
    acc_unit = acceleration / length
    if weight == 0:
        if out_cov is not None:
            out_cov[:] = _normalize_covariance(acceleration, accel_cov)
        return acc_unit
    basis = _tangent_basis(gyro_unit)
    cosine = np.clip(gyro_unit @ acc_unit, -1., 1.)
    tangent = acc_unit - cosine * gyro_unit
    sine = np.linalg.norm(tangent)
    angle = np.arctan2(sine, cosine)
    if sine < 1e-8 and cosine < 0:
        # Em direções opostas faltaria escolher um único arco de correção.
        return _ci_gravity(gyro_unit, covariance, acceleration, accel_cov, 1., out_cov=out_cov)
    # Mapa logarítmico da esfera, com o limite em torno de separação nula.
    # O vetor tangente tem comprimento igual ao ângulo entre as direções.
    factor = angle / sine if sine >= 1e-5 else 1 + angle**2 / 6
    derivative = (angle * cosine - sine) / sine**3 if sine >= 1e-5 else -1/3
    innovation = basis.T @ (factor * tangent)
    # Os Jacobianos levam as duas covariâncias ao mesmo plano de dimensão dois.
    normalized = (np.eye(3) - np.outer(acc_unit, acc_unit)) / length
    acc_jac = basis.T @ (factor * np.eye(3) + derivative * np.outer(tangent, gyro_unit)) @ normalized
    gyro_jac = basis.T @ _skew(gyro_unit)
    pa = acc_jac @ accel_cov @ acc_jac.T
    pg = gyro_jac @ covariance[:3, :3] @ gyro_jac.T
    eye = np.eye(2)
    # CI combina informação (inversas das covariâncias). O peso define
    # a contribuição do gyro quando a correlação entre estimativas é desconhecida.
    ia = (1 - weight) * np.linalg.solve(pa, eye)
    ig = weight * np.linalg.solve(pg, eye)
    correction = basis @ np.linalg.solve(ig + ia, ia @ innovation)
    distance = np.linalg.norm(correction)
    # O mapa exponencial devolve a direção corrigida à esfera.
    sinc = np.sinc(distance / np.pi)
    direction = np.cos(distance) * gyro_unit + sinc * correction
    if out_cov is not None:
        # Derivada do mapa exponencial para levar P_CI à direção fundida.
        coefficient = (np.cos(distance) - sinc) / distance**2 if distance > 1e-5 else -1/3
        jac = (sinc * np.eye(3) + coefficient * np.outer(correction, correction)
               - sinc * np.outer(gyro_unit, correction)) @ basis
        out_cov[:] = jac @ np.linalg.solve(ig + ia, jac.T)
    return direction


def covariance_intersection(t, a, w, cal, *, weight=0.5, s=Settings(),
                            sat_acc=None, sat_gyro=None, diagnostics=False):
    """Aplica CI ao inclinómetro instantâneo e à propagação pelo giroscópio."""
    t, dt, a, w = validate(t, a, w)
    if not 0 <= weight <= 1:
        raise ValueError("CI gyro weight must be in [0, 1]")
    gyro_cov = np.asarray(cal['gyroscope_noise_cov_SI_rad2_s2'])
    accel_cov = np.asarray(cal['accelerometer_noise_cov_SI_m2_s4']) + np.eye(3) * s.accel_model_std**2
    bias_rw_var = np.deg2rad(s.bias_rw_deg)**2
    sat_acc = np.zeros(len(t), bool) if sat_acc is None else sat_acc
    sat_gyro = np.zeros(len(t), bool) if sat_gyro is None else sat_gyro
    q = initial(a)
    # A propagação começa com a inclinação da primeira amostra. Depois
    # evolui só com o gyro, e a fusão combina as estimativas apenas à saída.
    P = np.diag([np.deg2rad(s.tilt_prior_deg)**2] * 3 + [np.deg2rad(s.bias_prior_deg)**2] * 3)
    directions = np.empty_like(a)
    directions[0] = a[0] / np.linalg.norm(a[0])
    direction_cov = np.empty((len(t), 3, 3)) if diagnostics else None
    if diagnostics:
        direction_cov[0] = _normalize_covariance(a[0], accel_cov)
    for k, h in enumerate(dt, 1):
        clipping = np.deg2rad(s.gyro_clip_std_deg)**2 if sat_gyro[k-1] or sat_gyro[k] else 0.
        delta, transition, process = _gyro_step((w[k-1] + w[k]) / 2, h, gyro_cov, bias_rw_var, clipping)
        q = q * delta
        P = transition @ P @ transition.T + process
        direction = q.inv().apply([0., 0., 1.])
        # Desvios da norma de 1 g e clipping aumentam a covariância do
        # acelerómetro. A direção fundida não realimenta o ramo giroscópico.
        norm_error = np.linalg.norm(a[k]) / G - 1
        scale = 1 + (norm_error / s.norm_scale_g)**2
        if sat_acc[k]:
            scale = max(scale, s.acc_clip_inflation)
        cov = direction_cov[k] if diagnostics else None
        directions[k] = _ci_gravity(direction, P, a[k], accel_cov * scale, weight, out_cov=cov)
    result = dict(angles=np.column_stack(inclinometer(directions)[:2]))
    if diagnostics:
        result["direction_cov"] = direction_cov
    return result


FUSION_METHODS = {
    "ci": "Covariance Intersection",
    "eskf6_rest": "ESKF6 Adaptive/Rest",
}
DEFAULT_CI_WEIGHT = 0.8


def run_fusion(name, record, cal, *, ci_weight=DEFAULT_CI_WEIGHT, diagnostics=False, initial_force=None):
    """Executa CI ou ESKF sobre os sensores já calibrados."""
    t, a, w = (record[key] for key in ("t", "acc", "gyro"))
    sat_acc, sat_gyro = (record[key] for key in ("sat_acc", "sat_gyro"))
    if name == "eskf6_rest":
        return eskf(t, a, w, cal, sat_acc=sat_acc, sat_gyro=sat_gyro, diagnostics=diagnostics,
                    initial_force=initial_force)
    if name == "ci":
        if initial_force is not None:
            raise ValueError("A opção de força inicial aplica-se ao ESKF")
        return covariance_intersection(t, a, w, cal, weight=ci_weight,
                                       sat_acc=sat_acc, sat_gyro=sat_gyro, diagnostics=diagnostics)
    raise ValueError(f"Método de fusão desconhecido: {name}")


def read_task3_record(csv_file, calibration, model="diagonal"):
    """Lê a força específica e sinaliza problemas sem excluir valores suspeitos."""
    raw = read_imu_csv(csv_file)
    t, _ = time_from_micros(raw[:, 0])
    acc = calibrated_acceleration(raw[:, 1:4], calibration, model)
    _, _, valid = inclinometer(acc)
    # Uma falha de aquisição com seis zeros é detetada antes do bias.
    valid &= ~np.all(raw[:, 1:7] == 0, axis=1)
    near_limit = valid & np.any(np.abs(raw[:, 1:4]) >= ACCEL_ALERT_MG, axis=1)
    norm_flag = valid & (np.abs(np.linalg.norm(acc, axis=1) / G - 1.0) > 0.15)
    return t, acc, valid, near_limit, norm_flag


def tilt_degrees(acc, valid):
    """Reutiliza as fórmulas do inclinómetro e mantém a referência à gravidade."""
    roll, pitch, _ = inclinometer(acc)
    return np.where(valid[:, None], np.rad2deg(np.column_stack((roll, pitch))), np.nan)


def read_fusion_record(csv_file, calibration):
    """Prepara as entradas comuns à CI e ao ESKF a partir de um CSV."""
    return fusion_record(read_imu_csv(csv_file), calibration, csv_file)


def fusion_record(raw, calibration, csv_file):
    """Prepara medições em SI, inclinação direta e alertas de gama."""
    if not np.isfinite(raw).all() or np.any(np.all(raw[:, 1:] == 0, axis=1)):
        raise ValueError(f"{csv_file}: fusão requer amostras finitas e sem falhas de aquisição")
    t, gaps = time_from_micros(raw[:, 0])
    if gaps.any():
        raise ValueError(f"{csv_file}: fusão requer intervalos até 50 ms")
    acc, gyro = calibrated_imu(raw, calibration)
    roll, pitch, valid = inclinometer(acc)
    if not valid.all():
        raise ValueError(f"{csv_file}: fusão requer leituras do acelerómetro com direção definida")
    # Os limites são verificados nas unidades do Arduino, antes de a
    # calibração deslocar os valores brutos de saturação.
    return dict(t=t, acc=acc, gyro=gyro, tilt=np.column_stack((roll, pitch)),
                sat_acc=np.any(np.abs(raw[:, 1:4]) >= ACCEL_ALERT_MG, axis=1),
                sat_gyro=np.any(np.abs(raw[:, 4:7]) >= GYRO_ALERT_DPS, axis=1))
