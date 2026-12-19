"""Trajetória da origem do acelerómetro no referencial local, com Z para cima."""

import numpy as np
from scipy.spatial.transform import Rotation
from src.attitude import fusion_record, run_fusion
from src.imu import G, intervals, read_imu_csv, static_blocks


def world_acceleration(force_body, quat):
    """Roda a força específica calibrada (m/s², quaternion xyzw) e retira g."""
    force = np.asarray(force_body, dtype=float)
    quat = np.asarray(quat, dtype=float)
    if force.ndim != 2 or force.shape[1] != 3 or quat.shape != (len(force), 4):
        raise ValueError("É necessária uma força 3D e um quaternion por amostra")
    if not np.isfinite(force).all() or not np.isfinite(quat).all():
        raise ValueError("Força específica e orientação devem ser finitas")
    # O quaternion do ESKF leva os eixos do sensor para os eixos locais.
    # Em repouso, a força rodada aponta para cima com norma G. Ao subtrair
    # essa componente, obtemos aceleração de translação nula.
    return Rotation.from_quat(quat).apply(force) - [0, 0, G]


def integrate_trajectory(t, acceleration, initial_velocity, *, zero_velocity=None, offline=False):
    """Integra no tempo real da IMU. A origem de posição é a primeira amostra.

    O chamador fornece v0 em m/s e decide que instantes justificam v=0.
    O reset atua no instante indicado e conserva a posição acumulada.
    Com offline=True, o erro de velocidade é distribuído entre duas paragens.
    """
    t = np.asarray(t, dtype=float)
    a = np.asarray(acceleration, dtype=float)
    v0 = np.asarray(initial_velocity, dtype=float)
    if t.ndim != 1 or not t.size or a.shape != (len(t), 3) or v0.shape != (3,):
        raise ValueError("Verificar dimensões de t, aceleração e velocidade inicial")
    # Cada trapézio tem a duração medida pelo Arduino entre as suas amostras.
    dt = np.diff(t)
    if not (np.isfinite(t).all() and np.isfinite(a).all() and np.isfinite(v0).all() and (dt > 0).all()):
        raise ValueError("São necessárias amostras finitas com tempo estritamente crescente")
    stops = np.zeros(len(t), bool) if zero_velocity is None else np.asarray(zero_velocity)
    if stops.shape != t.shape or stops.dtype != bool:
        raise ValueError("A máscara de velocidade nula deve ter um booleano por amostra")

    velocity = np.empty_like(a)
    velocity[0] = 0 if stops[0] else v0
    delta_v = (a[:-1] + a[1:]) * (dt[:, None] / 2)
    # Primeiro prevemos a velocidade com a aceleração média do intervalo.
    # Onde há uma paragem confirmada, o próximo intervalo parte de zero.
    for k, increment in enumerate(delta_v, 1):
        velocity[k] = 0 if stops[k] else velocity[k - 1] + increment

    if offline:
        # Cada par de amostras de repouso separadas por movimento delimita
        # um segmento. A última amostra de cada pausa inicia o segmento seguinte.
        anchors = np.flatnonzero(stops)
        for i, j in zip(anchors[:-1], anchors[1:]):
            if j == i + 1:
                continue
            # A velocidade em j já foi posta a zero. Recuperamos a previsão
            # anterior ao reset com o último incremento da aceleração.
            residual = velocity[j-1] + delta_v[j-1]
            fraction = (t[i+1:j] - t[i]) / (t[j] - t[i])
            velocity[i+1:j] -= fraction[:, None] * residual

    # O trapézio de posição usa as velocidades já corrigidas. Uma paragem
    # limita o drift seguinte, mas o deslocamento acumulado fica na trajetória.
    position = np.zeros_like(a)
    position[1:] = np.cumsum((velocity[:-1] + velocity[1:]) * (dt[:, None] / 2), axis=0)
    return velocity, position


def recorded_stops(name, t, a, w):
    """Associa blocos estáveis aos repousos previstos para cada tipo de ensaio."""
    candidates = static_blocks(t, a, w)
    runs = [(i, j) for i, j in intervals(candidates) if t[j-1]-t[i] >= 1.9]
    accepted = []
    for i, j in runs:
        # Uma janela inercial estável é apenas uma candidata. As paragens
        # aceites dependem do protocolo conhecido de cada gravação.
        if i == 0:
            accepted.append((i, j, "initial protocol stop"))
        elif t[-1]-t[j-1] <= 2:
            accepted.append((i, j, "final protocol stop"))
        elif name.startswith(("21_", "24_letter_r_03", "24_letter_r_04")):
            accepted.append((i, j, "intermediate protocol stop"))
    if name.startswith("21_"):
        # No ensaio de ida e volta o protocolo inclui uma pausa intermédia.
        # Se houver várias candidatas, conservamos a mais longa.
        middle = [r for r in accepted if r[2].startswith("intermediate")]
        if middle:
            longest = max(middle, key=lambda r: r[1]-r[0])
            accepted = [r for r in accepted if r == longest or not r[2].startswith("intermediate")]
    stops = np.zeros_like(candidates)
    for i, j, _ in accepted:
        stops[i:j] = True
    return candidates, stops, accepted


def recorded_inputs(file, cal):
    """Prepara um ensaio do cubo com a informação de pausas e arranque."""
    raw = read_imu_csv(file)
    record = fusion_record(raw,cal,file)
    t = record["t"]
    candidates, stops, accepted = recorded_stops(file.name,t,raw[:,1:4],raw[:,4:7])
    # A média inicial representa a vertical apenas quando toda a janela
    # está dentro de uma paragem aceite pelo protocolo.
    beginning = t-t[0] < 2.
    mean_force = record["acc"][beginning].mean(axis=0) if stops[beginning].all() else None
    return record,candidates,stops,accepted,beginning,mean_force


def recorded_trajectory(record, cal, stops, force, methods="ABC"):
    """Reconstrói os métodos pedidos a partir de uma única estimativa de atitude."""
    estimate = run_fusion("eskf6_rest",record,cal,initial_force=force)
    a = world_acceleration(record["acc"],estimate["quat"])
    # Os três percursos partilham a mesma atitude e aceleração. A integração é
    # livre em A, usa paragens em B e reparte o resíduo entre paragens em C.
    paths = {method:integrate_trajectory(record["t"],a,np.zeros(3),zero_velocity=None if method=="A" else stops,
                                         offline=method=="C") for method in methods}
    return estimate,a,paths
