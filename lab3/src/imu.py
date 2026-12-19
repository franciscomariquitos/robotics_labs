"""Medições brutas, unidades, relógio e calibração da IMU."""

import math
import numpy as np

G = 9.80665
ACCEL_ALERT_MG = 1980.0
GYRO_ALERT_DPS = 248.0
MAX_MATRIX_CONDITION = 1000.0

FACES = [
    ("01_ax_plus.csv", 0, +1),
    ("02_ax_minus.csv", 0, -1),
    ("03_ay_plus.csv", 1, +1),
    ("04_ay_minus.csv", 1, -1),
    ("05_az_plus.csv", 2, +1),
    ("06_az_minus.csv", 2, -1),
]


def read_static(path):
    """Lê uma gravação estática e devolve acelerómetro e giroscópio.

    Espera sete colunas:
        t_us, ax_mg, ay_mg, az_mg, gx_dps, gy_dps, gz_dps

    Devolve dois arrays de forma (N, 3):
        acelerações em mg e velocidades angulares em graus/s.

    Exclui 10% das amostras em cada extremo da gravação para reduzir
    a influência do manuseamento inicial/final. Isso não garante, por
    si só, que os 80% centrais estejam realmente em repouso.
    """
    try:
        arr = read_imu_csv(path, require_finite=True)
    except (OSError, ValueError) as e:
        # Reescreve erros de ficheiro/formato com indicação do caminho.
        raise ValueError(f"Erro ao ler {path}: {e}") from e

    if len(arr) < 100:
        raise ValueError(f"{path}: esperado >=100 amostras e 7 colunas numericas")

    # Por exemplo, com N=3000, cut=300:
    # usam-se arr[300:-300], ou seja, as 2400 amostras centrais.
    cut = max(1, int(0.1 * len(arr)))

    # Colunas 1:4 = ax, ay, az em mg.
    # Colunas 4:7 = gx, gy, gz em deg/s.
    # A coluna 0 (timestamp) não entra diretamente nesta calibração.
    return arr[cut:-cut, 1:4].astype(float), arr[cut:-cut, 4:7].astype(float)


def fit_diagonal(mean_pos, mean_neg):
    """Estima os três ganhos e biases a partir das médias das faces."""
    pos, neg = np.diag(mean_pos), np.diag(mean_neg)
    bias_mg = 0.5 * (pos + neg)
    gain = (pos - neg) / 2000.0
    if not np.all((gain > 0.7) & (gain < 1.3)):
        raise ValueError(f"Ganhos implausiveis {gain}; verificar sinais, posicoes e firmware")
    return gain, bias_mg


def calibrate(data_dir):
    """Estima os parâmetros e devolve os diagnósticos das seis faces."""
    # A gravação inicial com a IMU parada fornece uma aproximação
    # da velocidade angular verdadeira zero, útil para estimar bias e ruído.
    _, gyro0 = read_static(data_dir / "00_static_z_up.csv")

    # Dicionário: para cada (eixo, sinal) guarda o vetor médio [ax, ay, az].
    # Exemplo: meas[(0,+1)] = média das acelerações na posição +X.
    meas = {}

    # Aqui acumularemos variações de aceleração em torno da média de
    # cada posição; servem para estimar a covariância do ruído.
    acc_noises = []

    # Lê individualmente as seis experiências de calibração.
    for filename, axis, sign in FACES:
        aa, gg = read_static(data_dir / filename)

        # Calcula a média de cada eixo para esta posição estática.
        meas[(axis, sign)] = aa.mean(axis=0)

        # Remove a média da experiência para obter flutuações residuais.
        # keepdims=True mantém a forma (1,3), facilitando a subtração
        # por broadcasting de todos os registos (N,3).
        acc_noises.append(aa - aa.mean(axis=0, keepdims=True))

    # gg (leituras do giroscópio das seis faces) não é utilizado neste
    # método: o seu bias é estimado só com 00_static_z_up.csv.

    # Constrói duas matrizes de dimensão (3,3):
    # linhas = posição principal X/Y/Z; colunas = acelerações medidas X/Y/Z.
    # A diagonal contém a medida do eixo que foi alinhado com a vertical.
    mean_pos = np.stack([meas[(i, +1)] for i in range(3)])
    mean_neg = np.stack([meas[(i, -1)] for i in range(3)])

    # MODELO ESCALAR EM CADA EIXO:
    #     a_medido = ganho * a_ideal + bias + ruído
    # Como nas posições +/- o valor ideal no eixo principal é +/-1000 mg:
    #     a_plus  ≈ +1000*ganho + bias
    #     a_minus ≈ -1000*ganho + bias
    # Somando:     bias  = (a_plus + a_minus)/2
    # Subtraindo:  ganho = (a_plus - a_minus)/2000
    # np.diag seleciona os três elementos correspondentes a X, Y e Z.
    gain, bias_mg = fit_diagonal(mean_pos, mean_neg)

    # Em repouso, a velocidade angular verdadeira é aproximadamente zero.
    # A média das leituras constitui a estimativa do bias do giroscópio.
    gyro_bias_dps = gyro0.mean(axis=0)

    # Matriz de covariância amostral 3x3 do ruído do giroscópio em (deg/s)^2.
    # rowvar=False: cada coluna é uma variável (gx, gy, gz).
    # ddof=1: usa o divisor N-1 (estimador amostral).
    gyro_cov_dps2 = np.cov(gyro0, rowvar=False, ddof=1)

    # Junta as flutuações em torno da média de cada uma das seis faces.
    # Deste modo, não misturamos o efeito de mudar a direção da gravidade
    # com o ruído dentro de cada gravação estática.
    accel_resid_mg = np.vstack(acc_noises)

    # Covariância amostral do ruído do acelerómetro, inicialmente em mg².
    accel_cov_mg2 = np.cov(accel_resid_mg, rowvar=False, ddof=1)

    # Cada eixo do acelerómetro é corrigido por:
    #     a_SI = (a_mg - bias_mg) * G / (1000 * gain)
    # A representa os fatores de conversão e correção dos três eixos.
    A = np.diag(G / (1000.0 * gain))

    # Transformação da covariância sob uma transformação linear y = A*x:
    #     Cov(y) = A * Cov(x) * A^T
    # Unidade final: (m/s²)^2 = m²/s^4.
    accel_cov_SI = A @ accel_cov_mg2 @ A.T

    # Converte a covariância do giroscópio de (deg/s)^2 para (rad/s)^2.
    # A variância exige o QUADRADO do fator pi/180.
    gyro_cov_SI = gyro_cov_dps2 * (np.pi/180.0)**2

    # Mede o resíduo nas próprias faces usadas no ajuste.
    face_checks = []
    for filename, axis, sign in FACES:
        corrected = (meas[(axis, sign)] - bias_mg) / gain
        target = np.zeros(3)
        target[axis] = sign * 1000.0
        face_checks.append((filename, corrected, np.linalg.norm(corrected - target)))

    # Prepara os parâmetros para as Tasks 3–5.
    # O ganho do giroscópio permanece o valor nominal da biblioteca,
    # pois não existe referência angular independente nesta calibração.
    results = {
        "description": "Lab3 six-face static calibration: a_mg = gain * a_ideal_mg + bias_mg",
        "accelerometer_bias_mg": bias_mg.tolist(),
        "accelerometer_gain": gain.tolist(),
        "accelerometer_noise_cov_SI_m2_s4": accel_cov_SI.tolist(),
        "gyroscope_bias_dps": gyro_bias_dps.tolist(),
        "gyroscope_noise_cov_SI_rad2_s2": gyro_cov_SI.tolist(),
        "gyroscope_scale_calibrated": False,
        "notes": "Gyro gain remains nominal; no independent angle reference in static tests. Results require static six-face positioning and negligible temperature drift.",
        "files": ["00_static_z_up.csv"] + [x[0] for x in FACES],
    }

    return results, gyro0.std(axis=0, ddof=1), face_checks


def calibrated_imu(raw: np.ndarray, calibration: dict) -> tuple[np.ndarray, np.ndarray]:
    """Convert [t_us,ax_mg,...,gz_dps] to calibrated [m/s²] and [rad/s].

    Calibrações sem ganhos do giroscópio usam a escala nominal.
    """
    # Garante um array numerico, independentemente de a entrada ser lista
    # ou ndarray. Uma linha contem [tempo, ax, ay, az, gx, gy, gz].
    z = np.asarray(raw, dtype=float)
    if z.ndim != 2 or z.shape[1] != 7:
        raise ValueError("CSV data must have seven columns")
    return calibrated_acceleration(z[:, 1:4], calibration), calibrated_gyro(z[:, 4:7], calibration)


def calibrated_gyro(gyro_dps, calibration):
    """Retira o bias e corrige o ganho em °/s antes da conversão para rad/s."""
    bias = np.asarray(calibration["gyroscope_bias_dps"], dtype=float)
    if bias.shape != (3,) or not np.isfinite(bias).all():
        raise ValueError("Bias do giroscópio inválido")
    gain = np.asarray(calibration.get("gyroscope_gain", [1., 1., 1.]), dtype=float)
    if gain.shape != (3,) or not np.all(np.isfinite(gain) & (gain > 0)):
        raise ValueError("Ganhos do giroscópio inválidos")
    return np.deg2rad((gyro_dps - bias) / gain)


def checked_accelerometer_matrix(matrix):
    """Verifica se a matriz permite uma correção numericamente estável."""
    matrix = np.asarray(matrix, dtype=float)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError("A matriz do acelerómetro deve ser 3×3 e finita")
    condition = np.linalg.cond(matrix)
    if not np.isfinite(condition) or condition > MAX_MATRIX_CONDITION:
        raise ValueError(f"Matriz do acelerómetro mal condicionada: {condition:.3g}")
    return matrix, condition


def calibrated_acceleration(acc_mg, calibration, model="diagonal"):
    """Corrige o acelerómetro e converte de mg para m/s²."""
    bias = np.asarray(calibration["accelerometer_bias_mg"], dtype=float)
    if bias.shape != (3,) or not np.isfinite(bias).all():
        raise ValueError("Bias do acelerómetro inválido")
    centered = np.asarray(acc_mg, dtype=float) - bias
    if model == "diagonal":
        gain = np.asarray(calibration["accelerometer_gain"], dtype=float)
        if gain.shape != (3,) or not np.all(np.isfinite(gain) & (gain > 0)):
            raise ValueError("Ganhos do acelerómetro inválidos")
        corrected = centered / gain
    elif model == "full":
        matrix, _ = checked_accelerometer_matrix(calibration["accelerometer_matrix"])
        # Resolve S f = z - b para todas as amostras. A matriz completa
        # permite acoplamento entre eixos no estudo experimental.
        corrected = np.linalg.solve(matrix, centered.T).T
    else:
        raise ValueError(f"Modelo de acelerómetro desconhecido: {model}")
    return corrected * (G / 1000.0)


def micros_intervals(t_us):
    """Calcula os intervalos do contador uint32 e corrige o rollover."""
    us = np.asarray(t_us, dtype=np.int64)
    du = np.diff(us)
    return np.where(du < 0, du + 2**32, du)


def time_from_micros(t_us: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Unwrap micros() counter (uint32), and return times and gap mask."""
    # Corrige um eventual overflow do contador (modulo 2^32).
    # Uma reinicializacao do Arduino nao e um overflow legitimo;
    # o controlo seguinte rejeita intervalos demasiado grandes.
    du = micros_intervals(t_us)
    if np.any(du <= 0) or np.any(du > 1_000_000):
        raise ValueError("Repeated timestamps, MCU reset, or gap >1 s")
    # Devolve t relativo em segundos e uma mascara de gaps > 50 ms.
    # Esta máscara permite tratar as lacunas na filtragem. A fusão rejeita
    # intervalos acima de 50 ms, onde a rotação intermédia é desconhecida.
    return np.r_[0.0, np.cumsum(du, dtype=float) * 1e-6], du > 50_000


def read_imu_csv(csv_file, *, require_finite=False):
    """Lê o formato de sete colunas guardado pela aquisição série."""
    raw = np.loadtxt(csv_file, delimiter=",", skiprows=1, ndmin=2)
    # Alguns diagnósticos precisam de manter a linha e marcar canais
    # inválidos mais tarde. O timestamp tem de ser válido em qualquer modo.
    fields = raw if require_finite else raw[:, :1]
    if raw.shape[1] != len(COLUMNS) or len(raw) < 2 or not np.isfinite(fields).all():
        raise ValueError(f"{csv_file}: esperado CSV de sete colunas e timestamps válidos")
    return raw


def read_gyro_record(csv_file, calibration):
    """Prepara os timestamps, taxas calibradas e alertas para a Task 4."""
    raw = read_imu_csv(csv_file)
    t, _ = time_from_micros(raw[:, 0])
    rates = raw[:, 4:7]
    return dict(t=t, gyro=calibrated_gyro(rates, calibration),
                sat_gyro=np.any(np.abs(rates) >= GYRO_ALERT_DPS, axis=1))


COLUMNS = [
    "t_us",
    "ax_mg", "ay_mg", "az_mg",
    "gx_dps", "gy_dps", "gz_dps"
]


def parse_record(line):
    """Converte a linha do Arduino numa amostra com timestamp em microssegundos."""
    if not line or line.startswith("#"):
        return None

    fields = line.split(",")
    if len(fields) != len(COLUMNS):
        return None

    try:
        t_us = int(fields[0])
        values = [float(field) for field in fields[1:]]
    except ValueError:
        return None

    if any(not math.isfinite(value) for value in values):
        return None
    return [t_us, *values]


def intervals(mask):
    """Devolve os intervalos contíguos verdadeiros no formato [início, fim)."""
    return np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)


def static_blocks(t, accel, gyro):
    """Janela de um segundo, com limites fixos em unidades brutas."""
    # Trabalhamos em mg e °/s. A mediana do giroscópio dá uma referência
    # aproximada para a taxa nula sem depender do bias de outra sessão.
    center = np.median(gyro, axis=0)
    edges = np.searchsorted(t, np.arange(np.floor(t[-1]) + 1))
    stable = np.zeros(len(t), dtype=bool)
    for begin, end in zip(edges[:-1], edges[1:]):
        # Um bloco completo tem cerca de 100 amostras. O critério exige
        # duração suficiente e baixa variação nos eixos dos dois sensores.
        a, w = accel[begin:end], gyro[begin:end]
        if (len(w) >= 80 and np.std(a, axis=0).max() < 8
                and np.linalg.norm(w - center, axis=1).max() < 1.5
                and np.std(w, axis=0).max() < .35):
            stable[begin:end] = True
    return stable
