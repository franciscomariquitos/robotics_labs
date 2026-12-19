"""Calibração do cubo e validação experimental dos sensores."""

import csv
import json

import numpy as np
from scipy.integrate import trapezoid

from src.imu import G, FACES, fit_diagonal, intervals, read_static, static_blocks
from validation.sensors.evaluate_misalignment import HOLDOUT_EXPERIMENTS, evaluate, fit_full
from src.attitude import read_task3_record
from src.imu import calibrated_acceleration, read_imu_csv, time_from_micros
from validation.common import ROOT, rms, save_csv, save_json

DATA = ROOT / "data/new"
OLD = ROOT / "data/raw"
OUT = ROOT / "results/cube_calibration"
PARAMETERS = ROOT / "data/processed"


def load(path):
    """Lê a gravação nas unidades brutas, com o relógio relativo em segundos."""
    raw = read_imu_csv(path, require_finite=True)
    t, _ = time_from_micros(raw[:, 0])
    return t, raw[:, 1:4], raw[:, 4:7]


def audit(records):
    """Regista a frequência medida, as pausas, as falhas e os limites de gama."""
    rows = []
    for name, (t, a, w) in records.items():
        dt = np.diff(t)
        rest = intervals(static_blocks(t, a, w))
        rows.append(dict(file=name, samples=len(t), duration_s=t[-1], median_hz=1/np.median(dt),
                         max_gap_ms=1000*dt.max(), gaps_over_15ms=int((dt > .015).sum()),
                         zero_records=int((~np.any(np.c_[a, w], axis=1)).sum()),
                         acc_alerts=int(np.any(abs(a) >= 1980, axis=1).sum()),
                         gyro_alerts=int(np.any(abs(w) >= 248, axis=1).sum()),
                         static_intervals_s="; ".join(f"{t[i]:.2f}-{t[j-1]:.2f}" for i, j in rest),
                         mean_ax_mg=a[:, 0].mean(), mean_ay_mg=a[:, 1].mean(), mean_az_mg=a[:, 2].mean()))
    save_csv(OUT / "quality.csv", rows)


def acceleration_fit(records, original):
    """Ajusta os dois modelos de aceleração a partir das seis faces do cubo."""
    names = [f"14_cube_acc_{'xyz'[axis]}_{'plus' if sign > 0 else 'minus'}.csv"
             for _, axis, sign in FACES]
    target = np.stack([1000*sign*np.eye(3)[axis] for _, axis, sign in FACES])
    # O recorte central de 80% reduz a influência do manuseamento no
    # início e no fim de cada aquisição estacionária.
    central = {name: records[name][1][len(records[name][1])//10:-int(len(records[name][1])*.1)]
               for name in names}
    measured = np.stack([central[name].mean(axis=0) for name in names])
    gain, bias = fit_diagonal(measured[::2], measured[1::2])
    # Retiramos a média de cada face e aplicamos a correção de ganho e
    # a conversão para SI. A covariância mede as flutuações dentro das faces.
    noise = np.vstack([(a-a.mean(axis=0))/gain*(G/1000) for a in central.values()])
    diagonal = dict(accelerometer_gain=gain.tolist(), accelerometer_bias_mg=bias.tolist(),
                    accelerometer_noise_cov_SI_m2_s4=np.cov(noise, rowvar=False).tolist())
    matrix, full_bias, checks = fit_full(target, measured)
    full = dict(accelerometer_matrix=matrix.tolist(), accelerometer_bias_mg=full_bias.tolist(),
                checks=checks)
    rows = []
    old_measured = np.stack([read_static(OLD / f)[0].mean(axis=0) for f, _, _ in FACES])
    for session, values in (("original", old_measured), ("cube", measured)):
        # A mesma referência nominal de seis vetores permite comparar os
        # resíduos dos modelos, dentro e fora da sua sessão de ajuste.
        for label, cal, model in (("original", original, "diagonal"), ("cube", diagonal, "diagonal"),
                                  ("cube_full", full, "full")):
            residuals = 1000/G*calibrated_acceleration(values, cal, model) - target
            for name, residual in zip(names, residuals):
                rows.append(dict(session=session, model=label, face=name,
                                 **dict(zip(("rx_mg", "ry_mg", "rz_mg"), residual)),
                                 norm_mg=np.linalg.norm(residual)))
    save_csv(OUT / "face_residuals.csv", rows)

    return diagonal, full


def rotation_segments(t, omega, direction, threshold):
    """Agrupa atividade do mesmo sinal. Uma pausa até 3 s pode dividir um passo."""
    active = np.flatnonzero(direction * omega >= threshold)
    groups = np.split(active, np.flatnonzero(np.diff(t[active]) > 3.)+1)
    segments = []
    for group in groups:
        if len(group) < 2:
            continue
        i, j = group[0], group[-1]
        if direction * trapezoid(omega[i:j+1], t[i:j+1]) < 30:
            continue
        # A margem temporal inclui as caudas da rotação abaixo do limiar,
        # evitando perder parte do ângulo nos transientes de arranque/paragem.
        earlier, later = np.searchsorted(t, [t[i]-.3, t[j]+.3])
        segments.append((earlier, min(len(t), later+1)))
    if len(segments) != 4:
        raise ValueError(f"Esperados quatro quartos de volta, obtidos {segments}")
    return segments


def gyro_fit(records):
    """Estima o bias da sessão e os ganhos experimentais das seis voltas."""
    rotation_files = [name for name in records if "_cube_gyro_" in name]
    biases, noise, sessions, rows = [], [], {}, []
    for name in rotation_files:
        t, a, w = records[name]
        runs = [(i, j) for i, j in intervals(static_blocks(t, a, w)) if t[j-1]-t[i] >= 1.9]
        local = []
        for i, j in runs:
            b = w[i:j].mean(axis=0)
            local.append(b)
            noise.append(w[i:j]-b)
            biases.append(dict(file=name, start_s=t[i], end_s=t[j-1],
                               bias_x_dps=b[0], bias_y_dps=b[1], bias_z_dps=b[2]))
        if not local:
            raise ValueError(f"{name}: sem intervalos estáticos para estimar o bias")
        # Primeiro damos igual peso às pausas dentro de cada gravação.
        sessions[name] = np.mean(local, axis=0)
    # Ponderação igual para cada uma das seis gravações, para equilibrar os sentidos.
    bias = np.mean(list(sessions.values()), axis=0)
    for name in rotation_files:
        t, _, w = records[name]
        axis = "xyz".index(name.split("_")[3].split(".")[0])
        clockwise = "_anti_horario" not in name
        # O sinal da taxa depende da face que ficou voltada para cima.
        # Esta convenção foi fixada no protocolo das rotações do cubo.
        direction = (1 if clockwise else -1) * (1 if axis == 0 else -1)
        threshold = 4.
        parts = rotation_segments(t, w[:,axis]-bias[axis], direction, threshold)
        for kind, step, (i,j), angle in [
            *[("step", n, part, 90*direction) for n, part in enumerate(parts, 1)],
            ("sum_of_steps", 0, (parts[0][0], parts[-1][1]), 360*direction),
        ]:
            windows = parts if kind == "sum_of_steps" else [(i,j)]
            # Integramos as taxas corrigidas em °/s no relógio da IMU.
            # A soma dos quatro passos usa a referência de ±360°.
            integral = sum(trapezoid(w[k:l]-bias, t[k:l], axis=0) for k,l in windows)
            rows.append(dict(file=name, axis="xyz"[axis], direction="CW" if clockwise else "CCW",
                             threshold_dps=threshold, bias="session", kind=kind, step=step,
                             start_s=t[i], end_s=t[j-1], reference_deg=angle,
                             integral_x_deg=integral[0], integral_y_deg=integral[1],
                             integral_z_deg=integral[2], gain=integral[axis]/angle))
    chosen = [r for r in rows if r["kind"] == "sum_of_steps"]
    gain = np.array([np.mean([r["gain"] for r in chosen if r["axis"] == axis]) for axis in "xyz"])
    save_csv(OUT / "gyro_integrals.csv", rows)
    save_csv(OUT / "gyro_bias.csv", biases)
    return bias, gain, np.cov(np.vstack(noise), rowvar=False)


def gravity_validation(original, cube, records, full):
    """Avalia os modelos sobre os mesmos intervalos de repouso."""
    gravity = []
    paths = {key: OLD / name for key, name in HOLDOUT_EXPERIMENTS.items()}
    paths.update({name: DATA / name for name in records if name.startswith(("20_", "21_", "22_", "23_", "24_", "test_imu"))})
    for key, path in paths.items():
        t, a, w = records[key] if key in records else load(path)
        stable = (t >= 13) & (t <= 16) if key in ("E7", "E8", "E9", "E10") else static_blocks(t, a, w)
        # A máscara é obtida antes de corrigir os sensores e reutilizada
        # por todos os modelos. O erro da norma é expresso em mg.
        if stable.any():
            for label, cal, model in (("original", original, "diagonal"),
                                      ("cube", cube, "diagonal"), ("cube_full", full, "full")):
                norm = 1000*(np.linalg.norm(calibrated_acceleration(a[stable], cal, model), axis=1)/G-1)
                gravity.append(dict(file=key, model=label, samples=int(stable.sum()),
                                    mean_mg=norm.mean(), rms_mg=rms(norm)))
    save_csv(OUT / "gravity_holdout.csv", gravity)


def rows(path):
    """Lê uma tabela produzida pelo estudo de calibração do cubo."""
    with (OUT/path).open(newline="",encoding="utf8") as source:
        return list(csv.DictReader(source))


def independent_accelerometer_errors(original, cube):
    """Devolve os RMS da norma em mg por gravação para os cinco modelos."""
    data_dir = ROOT / "data"
    measured = np.stack([read_static(data_dir / "raw" / name)[0].mean(axis=0) for name, _, _ in FACES])
    target = np.stack([1000.0 * sign * np.eye(3)[axis] for _, axis, sign in FACES])
    matrix, bias, _ = fit_full(target, measured)
    original_full = {"accelerometer_matrix": matrix, "accelerometer_bias_mg": bias}
    fit_diagnostics = json.loads((OUT / "fit_diagnostics.json").read_text(encoding="utf-8"))
    models = ((original, "diagonal"), (original_full, "full"),
              (cube, "diagonal"), (fit_diagnostics["cube_full"], "full"))

    # Conservamos o conjunto publicado e a seleção de repouso é feita uma
    # única vez nas leituras brutas, para comparar os mesmos dados.
    errors = {}
    for row in rows("gravity_holdout.csv"):
        name = row["file"]
        if row["model"] != "original" or name in HOLDOUT_EXPERIMENTS:
            continue
        t, a, w = load(data_dir / "new" / name)
        stationary = a[static_blocks(t, a, w)]
        if len(stationary) != int(row["samples"]):
            raise ValueError(f"{name}: stationary sample count differs from the published holdout")
        raw_error = rms(np.linalg.norm(stationary, axis=1) - 1000)
        calibrated_errors = [
            rms(1000 * (np.linalg.norm(calibrated_acceleration(stationary, cal, model), axis=1) / G - 1))
            for cal, model in models
        ]
        errors[name] = (raw_error, *calibrated_errors)
    return errors


def accelerometer_validation(original):
    """Obtém as normas emparelhadas de E0 e os resíduos das seis faces."""
    e0 = ROOT / "data/raw" / HOLDOUT_EXPERIMENTS["E0"]
    t, calibrated, valid, _, _ = read_task3_record(e0, original)
    raw_mg = read_imu_csv(e0)[:, 1:4]
    cut = int(.1 * len(t))
    window = slice(cut, len(t) - cut)
    norms = np.column_stack((np.linalg.norm(raw_mg[window], axis=1) / 1000,
                             np.linalg.norm(calibrated[window], axis=1) / G))
    norms[~valid[window]] = np.nan  # Use the same samples for both curves.

    # Cada sessão fornece as suas próprias faces de ajuste. A tabela do
    # cubo inclui também avaliações cruzadas, que ficam fora deste painel.
    _, misalignment = evaluate(OLD, original)
    original_fit = misalignment["face_residual_rms_mg"]
    faces = rows("face_residuals.csv")
    cube_fit = [np.sqrt(np.mean([float(r["norm_mg"])**2 for r in faces
                                if r["session"] == "cube" and r["model"] == model]))
                for model in ("cube", "cube_full")]
    fit = [original_fit["diagonal"], original_fit["full"], *cube_fit]

    return t[window] - t[cut], norms, fit


def gyroscope_residual_rms(original, cube):
    """Calcula o RMS por eixo das médias residuais das pausas estacionárias."""
    by_recording = {}
    for row in rows("gyro_bias.csv"):
        by_recording.setdefault(row["file"], []).append([float(row[f"bias_{axis}_dps"]) for axis in "xyz"])
    measured = np.vstack(list(by_recording.values()))
    # Repetimos a média hierárquica do ajuste do cubo. Para cada gravação
    # excluída calculamos o bias nas outras cinco e avaliamos as suas pausas.
    recording_means = {name: np.mean(intervals, axis=0) for name, intervals in by_recording.items()}
    held_out = np.vstack([
        intervals - np.mean([bias for name, bias in recording_means.items() if name != held], axis=0)
        for held, intervals in by_recording.items()
    ])
    residuals = [measured, measured - original["gyroscope_bias_dps"],
                 measured - cube["gyroscope_bias_dps"], held_out]
    return np.sqrt(np.mean(np.square(residuals), axis=1)), len(measured), len(by_recording)


def report_metrics(original, cube):
    """Exporta as métricas experimentais utilizadas nas figuras de calibração."""
    _, norms, fit = accelerometer_validation(original)
    errors = independent_accelerometer_errors(original, cube)
    bias_rms, count, recordings = gyroscope_residual_rms(original, cube)
    models = ("raw", "original_diagonal", "original_full", "cube_diagonal", "cube_full")
    # O erro da norma é calculado em mg, com as mesmas amostras e o
    # mesmo peso por gravação usados na comparação do relatório.
    save_json(OUT / "report_metrics.json", {
        "E0": {"mean_norm_g": np.nanmean(norms, axis=0).tolist(),
               "rms_norm_error_mg": (1000 * np.sqrt(np.nanmean((norms - 1)**2, axis=0))).tolist()},
        "fit_models": list(models[1:]), "fit_vector_rms_mg": fit,
        "holdout_models": list(models),
        "holdout_recordings": len(errors),
        "holdout_per_recording_rms_mg": errors,
        "holdout_mean_rms_mg": np.mean(list(errors.values()), axis=0).tolist(),
        "gyro_models": ["raw", "original_bias", "cube_bias", "cube_held_out"],
        "gyro_stationary_intervals": count, "gyro_recordings": recordings,
        "gyro_axis_rms_dps": bias_rms.tolist(),
        "gyro_vector_rms_dps": np.linalg.norm(bias_rms, axis=1).tolist(),
    })


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    original = json.loads((PARAMETERS / "calibration.json").read_text())
    records = {path.name: load(path) for path in sorted(DATA.glob("*.csv")) if path.name != "test.csv"}
    audit(records)
    diagonal, full = acceleration_fit(records, original)
    bias, gain, session_noise = gyro_fit(records)
    c = original | diagonal | dict(gyroscope_bias_dps=bias.tolist())
    # Conservamos os ganhos nominais e a covariância giroscópica original.
    # Os ganhos estimados pelas voltas são resultados experimentais.
    c = c | dict(gyroscope_gain=[1., 1., 1.], gyroscope_scale_calibrated=False,
                 description="Cube six-face accelerometer and session gyro bias; nominal gyro gains",
                 files=[name for name in records if "_cube_" in name])
    c.pop("notes", None)
    save_json(PARAMETERS / "calibration_cube.json", c)
    transform = np.diag(np.pi/(180*gain))
    save_json(OUT / "fit_diagnostics.json", dict(cube_full=full, gyro_experimental_gain=gain.tolist(),
              gyro_measured_noise_corrected_SI=(transform@session_noise@transform.T).tolist()))
    gravity_validation(original, c, records, full)
    report_metrics(original, c)


if __name__ == "__main__":
    main()
