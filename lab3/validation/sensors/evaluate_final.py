"""Regenera a avaliacao final da filtragem e fusao do Lab 3."""

import argparse
from dataclasses import asdict
import json
from itertools import product
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from src.imu import G, calibrated_gyro, read_gyro_record, read_imu_csv, time_from_micros
from src.attitude import INCLINOMETER_PROFILES, read_fusion_record, read_task3_record, tilt_degrees
from src.attitude import DEFAULT_CI_WEIGHT, ESKF_SETTINGS, FUSION_METHODS, integrate_gyro, run_fusion
from validation.sensors.analyze_filtering import COLORS, filtered, marks, plot_signals, response
from validation.sensors.evaluate_misalignment import evaluate, plot_comparison
from validation.offline.evaluate_trajectory import evaluate_recorded
import matplotlib.pyplot as plt
from validation.common import ROOT, rms, save_csv, save_figure, save_json

INCLINATION_TRIALS = {"E7": "Roll positive", "E8": "Roll negative",
                      "E9": "Pitch positive", "E10": "Pitch negative"}
GESTURE_TRIALS = {"E11": "waving", "E12": "punching"}
RECORDS = ("E0", *INCLINATION_TRIALS, *GESTURE_TRIALS)
# Cinco experiências de avaliação independentes, com as sementes fixadas
# no estudo original. A mesma realização é entregue à CI e ao ESKF.
HOLDOUT_CASES = ("bias_drift", "near_rest_translation", "reversing_force",
                 "aggressive_recovery", "translated_start")
HOLDOUT_SEEDS = (1009, 2027, 3911)


def measure(t, rotation, rate, translation, bias, rng, cal, recovery_start):
    """Simula as medições usando o modelo físico e os limites reais da IMU."""
    n = len(t)
    acc = rotation.inv().apply(translation + [0, 0, G])
    acc += rng.multivariate_normal(np.zeros(3), cal["accelerometer_noise_cov_SI_m2_s4"], n)
    gyro = rate + bias + rng.multivariate_normal(np.zeros(3), cal["gyroscope_noise_cov_SI_rad2_s2"], n)
    acc_bias = np.asarray(cal["accelerometer_bias_mg"])
    gain = np.asarray(cal["accelerometer_gain"])
    gyro_bias = np.asarray(cal["gyroscope_bias_dps"])
    raw_acc = acc / G * 1000 * gain + acc_bias
    raw_gyro = np.rad2deg(gyro) * cal.get("gyroscope_gain", 1.) + gyro_bias
    # A saturação ocorre nas unidades do sensor, antes de retirar bias e
    # ganho. Conservamos também as referências físicas para avaliar o erro.
    return dict(
        t=t, acc=(np.clip(raw_acc, -2000, 2000) - acc_bias) / gain * G / 1000,
        gyro=calibrated_gyro(np.clip(raw_gyro, -250, 250), cal),
        sat_acc=np.any(np.abs(raw_acc) >= 1980, axis=1),
        sat_gyro=np.any(np.abs(raw_gyro) >= 248, axis=1),
        truth=rotation.as_euler("xyz")[:, :2], euler_truth=rotation.as_euler("xyz"),
        bias=bias, recovery_start=recovery_start,
        true_rest=(np.linalg.norm(rate, axis=1) < 1e-6) & (np.linalg.norm(translation, axis=1) < 1e-6),
    )


def independent_case(case, seed, cal):
    """Gera uma trajetória e perturbações com orientação verdadeira conhecida."""
    rng = np.random.default_rng(seed)
    t = np.arange(1801) / 100.
    rates = np.zeros((len(t), 3))
    force = np.zeros_like(rates)
    start = Rotation.from_euler("xyz", [-24, 16, 35], degrees=True)
    bias = np.deg2rad(np.column_stack((
        -.35 + .75 * np.tanh((t - 7) / 2), .20 + .40 * np.sin(t / 4), -.18 + .06 * t,
    )))
    recovery = 12.
    if case == "bias_drift":
        # Rotação com bias variável, seguida de repouso.
        moving = t < 12
        u = t[moving]
        rates[moving] = np.column_stack((.40 * np.cos(u * .8), .22 * np.sin(u * 1.7),
                                         .33 * np.cos(u * 1.4)))
    elif case == "near_rest_translation":
        # A força translacional imita uma inclinação com norma próxima de
        # 1 g, situação difícil para um detetor baseado apenas na norma.
        start = Rotation.identity()
        moving = (t >= 3) & (t < 11)
        rates[moving, 2] = np.deg2rad(.95)
        angle = np.deg2rad(8)
        force[moving] = G * np.array([np.sin(angle), 0, np.cos(angle) - 1])
        recovery = 11.
    elif case == "reversing_force":
        # A aceleração externa muda de sentido a meio da rotação.
        rates[:, 1] = .2 * np.sin(2 * np.pi * (t - 2) / 10) * ((t >= 2) & (t < 12))
        force[(t >= 4) & (t < 8)] = [-2.1, .4, -.15]
        force[(t >= 8) & (t < 12)] = [1.7, -.5, -.20]
    elif case == "aggressive_recovery":
        # Impulsos de rotação e aceleração que podem exceder as gamas físicas.
        for center, axis, direction in ((3.7, 0, 1), (6.2, 2, -1), (10.1, 1, 1)):
            pulse = np.exp(-((t - center) / .085)**2)
            rates[:, axis] += direction * 7.2 * pulse
            force[:, (axis + 1) % 3] += 27 * pulse
            force[:, axis] -= 15 * np.exp(-((t - center - .10) / .10)**2)
        recovery = 10.65
    elif case == "translated_start":
        # A inicialização recebe uma força que já inclui aceleração externa.
        force[t < 3] = [2.1, -2.4, -.25]
        rates[:, 0] = .28 * np.sin(np.pi * (t - 3) / 5) * ((t >= 3) & (t < 8))
        recovery = 3.
    else:
        raise ValueError(case)

    # Construímos a orientação verdadeira a partir das taxas corporais
    # prescritas. O bias e o ruído só são introduzidos na medição.
    qs = np.empty((len(t), 4))
    q = start
    qs[0] = q.as_quat()
    for k, rate in enumerate((rates[1:] + rates[:-1]) / 2, start=1):
        q = q * Rotation.from_rotvec(rate * .01)
        qs[k] = q.as_quat()
    return measure(t, Rotation.from_quat(qs), rates, force, bias, rng, cal, recovery)


def gravity(angles):
    """Vertical unitária no corpo, para a convenção Z–Y–X de roll e pitch."""
    roll, pitch = np.asarray(angles).T
    return np.column_stack((-np.sin(pitch), np.sin(roll) * np.cos(pitch),
                            np.cos(roll) * np.cos(pitch)))


def angle_error(angles, truth):
    """Separação geodésica em graus entre as duas direções da vertical."""
    u, v = gravity(angles), gravity(truth)
    return np.rad2deg(np.arctan2(np.linalg.norm(np.cross(u, v), axis=1), np.sum(u * v, axis=1)))


def wrapped_deg(values):
    """Converte diferenças angulares para o intervalo [-180°, 180°]."""
    return np.rad2deg(np.arctan2(np.sin(values), np.cos(values)))


def real_window(key, t):
    """Janelas experimentais fixadas para calcular as métricas de dispersão."""
    if key == "E0":
        return (t >= t[-1] * .15) & (t <= t[-1] * .85)
    if key in INCLINATION_TRIALS:
        return (t >= 13) & (t <= 16)
    return t >= t[-1] - 3


def recovery_time(t, error, start):
    """Seconds to the first 0.5 s interval below 1 degree after the disturbance."""
    if start is None:
        return None
    run_start = None
    for index in np.flatnonzero(t >= start):
        if error[index] >= 1:
            run_start = None
        elif run_start is None:
            run_start = index
        elif t[index] - t[run_start] >= .5:
            return float(t[run_start] - start)
    return None


def evaluate_method(name, data, cal, *, diagnostics=False, **options):
    """Executa um método e verifica a validade numérica das suas estimativas."""
    start = perf_counter()
    result = run_fusion(name, data, cal, diagnostics=diagnostics, **options)
    elapsed = (perf_counter() - start) * 1000 / len(data["t"])
    if result["angles"].shape != (len(data["t"]), 2) or not np.isfinite(result["angles"]).all():
        raise ValueError(f"{name} returned invalid angles")
    if "min_eigenvalue" in result and not result["min_eigenvalue"] > 0:
        raise ValueError(f"{name} returned non-positive covariance")
    return result, elapsed


def bias_stats(result, data=None):
    """Máxima norma do bias residual e RMSE quando existe bias de referência."""
    bias = result.get("bias")
    if bias is None:
        return None, None
    maximum = float(np.linalg.norm(np.rad2deg(bias), axis=1).max())
    error = None if data is None else rms(np.linalg.norm(
        np.rad2deg(bias - data["bias"][:, :bias.shape[1]]), axis=1))
    return maximum, error


def real_metrics(key, name, data, result, elapsed):
    """Resume a dispersão e o acordo angular em registos sem referência contínua."""
    mask = real_window(key, data["t"])
    angles = result["angles"][mask]
    center = np.median(angles, axis=0)
    disp = np.std(wrapped_deg(angles - center), axis=0, ddof=1)
    # A referência é a mediana do inclinómetro na mesma janela. O RMSE
    # relativo a esta direção mede concordância entre estimativas.
    ref = np.broadcast_to(np.median(data["tilt"][mask], axis=0), angles.shape)
    max_bias, _ = bias_stats(result)
    span = np.ptp(np.percentile(wrapped_deg(result["angles"] - center), [5, 95], axis=0), axis=0)
    return dict(experiment=key, method=name,
                roll_median_deg=float(np.rad2deg(center[0])), pitch_median_deg=float(np.rad2deg(center[1])),
                roll_std_deg=float(disp[0]), pitch_std_deg=float(disp[1]),
                roll_span_p90_deg=float(span[0]), pitch_span_p90_deg=float(span[1]),
                window_disagreement_deg=rms(angle_error(angles, ref)), max_bias_deg_s=max_bias,
                near_acc=int(data["sat_acc"].sum()), near_gyro=int(data["sat_gyro"].sum()),
                rest_count=int(result["rest"].sum()) if "rest" in result else None,
                min_cov_eigenvalue=result.get("min_eigenvalue"),
                ms_per_sample=elapsed)


def synthetic_metrics(case, seed, name, data, result, elapsed):
    """Mede o erro em relação à verdade simulada, recuperação e consistência."""
    t, truth = data["t"], data["truth"]
    errors = angle_error(result["angles"], truth)
    roll, pitch = wrapped_deg(result["angles"] - truth).T
    max_bias, bias_error = bias_stats(result, data)
    start = data["recovery_start"]
    rest = result.get("rest")
    actual_rest = data["true_rest"]
    predicted, target = gravity(result["angles"]), gravity(truth)
    # Derivada da direção no sensor, uma medida de dinâmica da inclinação.
    rate = np.rad2deg(np.gradient(target, t, axis=0))
    error_rate = np.rad2deg(np.gradient(predicted, t, axis=0)) - rate
    moving = np.linalg.norm(rate, axis=1) > 1
    dynamic_rmse = rms(np.linalg.norm(error_rate[moving], axis=1)) if moving.any() else None
    clean = ~(data["sat_acc"] | data["sat_gyro"])
    bias = result.get("bias")
    bias_error_series = np.linalg.norm(np.rad2deg(bias - data["bias"]), axis=1) if bias is not None else None
    tail = t >= t[-1] - 3
    last_motion = np.flatnonzero(~actual_rest)
    first_final_rest = last_motion[-1] + 1 if last_motion.size else 0
    bias_delay = None
    if bias is not None and first_final_rest < len(t):
        bias_delay = recovery_time(t, bias_error_series / .2, t[first_final_rest])
    nees = direction_nees(predicted, target, result.get("direction_cov"))
    # O quantil de 95% da distribuição chi-quadrado com dois graus de
    # liberdade é 5,99146. A vertical tem apenas dois erros independentes.
    return dict(
        case=case, seed=seed, method=name,
        tilt_rmse_deg=rms(errors), roll_rmse_deg=rms(roll), pitch_rmse_deg=rms(pitch),
        p95_deg=float(np.percentile(errors, 95)), max_deg=float(errors.max()),
        final_3s_rmse_deg=rms(errors[tail]), dynamic_rate_rmse_deg_s=dynamic_rmse,
        near_limit_rmse_deg=rms(errors[~clean]) if (~clean).any() else None,
        recovery_s=recovery_time(t, errors, start), recovery_applicable=start is not None,
        bias_rmse_deg_s=bias_error, max_bias_deg_s=max_bias,
        final_3s_bias_rmse_deg_s=rms(bias_error_series[tail]) if bias is not None else None,
        bias_convergence_s=bias_delay,
        bias_convergence_applicable=bool(bias is not None and first_final_rest < len(t)),
        mean_tilt_nees=float(np.mean(nees)) if nees is not None else None,
        tilt_coverage_95=float(np.mean(nees <= 5.991464547)) if nees is not None else None,
        false_rest_samples=int(np.count_nonzero(rest & ~actual_rest)) if rest is not None else None,
        true_rest_detected=int(np.count_nonzero(rest & actual_rest)) if rest is not None else None,
        actual_rest_samples=int(actual_rest.sum()),
        near_acc=int(data["sat_acc"].sum()), near_gyro=int(data["sat_gyro"].sum()),
        min_cov_eigenvalue=result.get("min_eigenvalue"),
        ms_per_sample=elapsed,
    )


def direction_nees(unit, truth, covariance):
    """Erro de Log na tangente estimada, normalizado pela covariância 2D."""
    if covariance is None:
        return None
    axis = np.eye(3)[np.argmin(np.abs(unit), axis=1)]
    first = np.cross(unit, axis)
    first /= np.linalg.norm(first, axis=1, keepdims=True)
    basis = np.stack((first, np.cross(unit, first)), axis=2)
    # A covariância 3D da direção é singular no sentido radial. Projetamos
    # tanto a covariância como o erro angular na sua tangente de dimensão 2.
    projected = basis.swapaxes(1, 2) @ covariance @ basis
    if not np.all(np.linalg.eigvalsh(projected)[:, 0] > 0):
        raise ValueError("Non-positive covariance in the tilt tangent")
    tangent = (basis.swapaxes(1, 2) @ truth[:, :, None])[:, :, 0]
    sine = np.linalg.norm(tangent, axis=1)
    angle = np.arctan2(sine, np.sum(unit * truth, axis=1))
    if np.any((sine < 1e-10) & (angle > np.pi / 2)):
        raise ValueError("Undefined tilt residual at antipodal directions")
    residual = tangent / np.sinc(angle[:, None] / np.pi)
    solved = np.linalg.solve(projected, residual[:, :, None])[:, :, 0]
    return np.sum(residual * solved, axis=1)


def summarize(rows, cases):
    """Agrega as realizações com igual peso por cenário e por semente."""
    summary = {}
    for method in FUSION_METHODS:
        selected = [row for row in rows if row["method"] == method]
        per_case = {case: float(np.mean([row["tilt_rmse_deg"] for row in selected if row["case"] == case]))
                    for case in cases}
        times = [row["recovery_s"] for row in selected if row["recovery_s"] is not None]
        summary[method] = dict(
            by_case=per_case, mean_case_rmse_deg=float(np.mean(list(per_case.values()))),
            worst_case_mean_deg=max(per_case.values()), mean_p95_deg=float(np.mean([x["p95_deg"] for x in selected])),
            max_error_deg=max(x["max_deg"] for x in selected),
            mean_final_3s_deg=float(np.mean([x["final_3s_rmse_deg"] for x in selected])),
            recovered=len(times), recovery_applicable=sum(row["recovery_applicable"] for row in selected),
            median_recovery_s=float(np.median(times)) if times else None,
            median_ms_per_sample=float(np.median([row["ms_per_sample"] for row in selected])),
        )
        for field in ("bias_rmse_deg_s", "final_3s_bias_rmse_deg_s", "near_limit_rmse_deg",
                      "mean_tilt_nees", "tilt_coverage_95", "dynamic_rate_rmse_deg_s"):
            values = [row[field] for row in selected if row[field] is not None]
            summary[method][field] = float(np.mean(values)) if values else None
        summary[method]["bias_convergence"] = [
            sum(row["bias_convergence_s"] is not None for row in selected),
            sum(row["bias_convergence_applicable"] for row in selected),
        ]
    return summary


def plot_eskf(data, result, folder, *, key):
    """Mostra o bias estimado, a confiança no acelerómetro e o repouso detetado."""
    t = data["t"]
    fig, axs = plt.subplots(2, 2, figsize=(8.7, 4.9), sharex=True, layout="constrained")
    axes = axs.ravel()
    bias = np.rad2deg(result["bias"])
    peak = max(.02, np.max(np.abs(bias))*1.10)
    for ax, axis, values in zip(axes, "XYZ", bias.T):
        ax.plot(t, values, color=COLORS["eskf6_rest"])
        ax.set(ylabel=f"Bias {axis} [deg/s]", ylim=(-peak, peak))
    axes[-1].semilogy(t, result["scale"], color="#256f84", label="Accel covariance multiplier")
    axes[-1].fill_between(t, 0, 1, where=result["rest"], transform=axes[-1].get_xaxis_transform(),
                         color="#6aa290", alpha=.28, label="Detected rest")
    fig.legend(*axes[-1].get_legend_handles_labels(), loc="outside lower center", ncol=2,
               frameon=False, fontsize=8)
    axes[-1].set_ylabel("Multiplier [1]")
    for ax in axs[-1]:
        ax.set_xlabel("Time [s]")
    for ax in axes:
        ax.grid(alpha=.2)
    fig.suptitle(f"ESKF6 Adaptive/Rest · {key}", fontsize=11)
    save_figure(fig, folder / "eskf_bias_confidence")


def plot_matrix(matrix, rows, cols, title, path, *, decimals=2):
    """Exporta a comparação por cenário com escala de cor comum e valores."""
    size = max(7, len(cols) * 1.6), max(3.3, len(rows) * .52 + 1.8)
    fig, ax = plt.subplots(figsize=size, layout="constrained")
    extent = max(np.max(matrix), .01)
    ax.pcolormesh(np.arange(len(cols)+1)-.5, np.arange(len(rows)+1)-.5,
                  matrix, cmap="YlGnBu", vmin=0., vmax=extent)
    ax.invert_yaxis()
    ax.set(xticks=range(len(cols)), xticklabels=cols, yticks=range(len(rows)), yticklabels=rows,
           title=title)
    ax.tick_params(axis="x", labelrotation=20)
    for i, row in enumerate(matrix):
        for j, value in enumerate(row):
            ax.text(j, i, f"{value:.{decimals}f}", ha="center", va="center",
                    color="white" if value > .65 * extent else "#172a37")
    save_figure(fig, path)


TASK_DIRS = {2: "task2_calibration", 3: "task3_inclinometer", 4: "task4_gyroscope",
             5: "task5_fusion", 6: "task6_gestures"}
WEIGHTS = (.2, .5, .8)
ANGLE_LABELS = ("Roll [deg]", "Pitch [deg]", "Relative yaw [deg]")


def shared_angle_limits(trials):
    """Escolhe limites comuns de cada ângulo para comparar as experiências."""
    angles = np.rad2deg(np.concatenate([angles for columns in trials for _, angles, _ in columns]))
    lo, hi = angles.min(axis=0), angles.max(axis=0)
    margin = np.maximum(.05 * (hi-lo), .01)
    return list(zip(lo-margin, hi+margin))


def panels(record, columns, path, *, truth=None, rest=None, sensors=("sat_acc", "sat_gyro"),
           norm=False, title=None, limits=None):
    """Uma coluna por estimativa. Cada linha partilha a escala vertical."""
    count = columns[0][1].shape[1]
    fig, axs = plt.subplots(count + int(norm), len(columns), figsize=(3.45*len(columns)+1.1, 1.85*(count+int(norm))+1.1),
                            sharex=True, sharey="row", squeeze=False, layout="constrained")
    if norm:
        # A norma pertence à mesma aquisição. Aparece uma vez, com largura total.
        grid = axs[-1, 0].get_subplotspec().get_gridspec()
        for ax in axs[-1]:
            ax.remove()
        norm_ax = fig.add_subplot(grid[-1, :], sharex=axs[0, 0])
        norm_ax.plot(record["t"], np.linalg.norm(record["acc"], axis=1)/G, color=COLORS["raw"])
        norm_ax.axhline(1., color="#858b92", ls="--", lw=.7)
        marks(norm_ax, record, rest, sensors=sensors)
        norm_ax.set(ylabel="Specific force [g]", xlabel="Time [s]")
        norm_ax.grid(alpha=.2)
    for col, (label, angles, color) in enumerate(columns):
        axs[0, col].set_title(label, fontsize=10)
        for row, axis_label in enumerate(ANGLE_LABELS[:count]):
            ax = axs[row, col]
            ax.plot(record["t"], np.rad2deg(angles[:, row]), color=color, lw=.85)
            if truth is not None:
                ax.plot(record["t"], np.rad2deg(truth[:, row]), "--", color=COLORS["truth"], lw=.9,
                        label="True orientation")
            marks(ax, record, rest, sensors=sensors)
            if col == 0:
                ax.set_ylabel(axis_label)
                if limits is not None:
                    ax.set_ylim(limits[row])
            ax.grid(alpha=.2)
        if not norm:
            axs[count-1, col].set_xlabel("Time [s]")
    if title:
        fig.suptitle(title, fontsize=11)
    handles, labels = axs[0, 0].get_legend_handles_labels()
    if labels:
        fig.legend(handles, labels, ncol=min(4, len(labels)), loc="outside lower center",
                   frameon=False, fontsize=8)
    save_figure(fig, path)


def experiment_path(key):
    """Converte o identificador E0–E12 no respetivo CSV original."""
    path, = (ROOT / "data/raw").glob(f"{int(key[1:]):02d}_*.csv")
    return path


def task2(cal, real, folder):
    """Reproduz a validação de calibração e a auditoria do relógio da IMU."""
    folder.mkdir(parents=True, exist_ok=True)
    _, report = evaluate(ROOT / "data/raw", cal)
    save_json(folder / "misalignment.json", report)
    plot_comparison(report, folder / "figures/misalignment")
    faces = list(report["face_residuals"]["diagonal"].values())
    target = np.array([f["target_mg"] for f in faces])
    residual = np.array([f["residual_vector_mg"] for f in faces])
    # Recuperamos o vetor médio bruto pelo modelo diagonal para comparar
    # o resíduo antes e depois da correção, nas mesmas seis faces.
    raw = (target + residual)*cal["accelerometer_gain"] + cal["accelerometer_bias_mg"]
    fig, ax = plt.subplots(figsize=(6, 3.1), layout="constrained")
    x = np.arange(6)
    ax.bar(x-.17, np.linalg.norm(raw-target, axis=1), .34, label="Raw", color=COLORS["raw"])
    ax.bar(x+.17, np.linalg.norm(residual, axis=1), .34, label="Diagonal calibration", color=COLORS["causal"])
    ax.set(xticks=x, xticklabels=["+X","−X","+Y","−Y","+Z","−Z"], xlabel="Static face",
           ylabel="Force residual [mg]")
    ax.legend(frameon=False, fontsize=8)
    save_figure(fig, folder / "figures/diagonal_calibration")
    timings = []
    for path in sorted((ROOT / "data/raw").glob("*.csv")):
        raw = read_imu_csv(path)
        t, _ = time_from_micros(raw[:, 0])
        dt = np.diff(t)
        period = np.median(dt)
        gaps = dt > 1.5*period
        valid = np.isfinite(raw[:, 1:]).all(axis=1) & ~np.all(raw[:, 1:] == 0, axis=1)
        timings.append(dict(record=path.stem, samples=len(t), median_fs_hz=float(1/period),
                            min_dt_ms=float(dt.min()*1000), max_dt_ms=float(dt.max()*1000),
                            gaps=int(gaps.sum()), invalid_rows=int((~valid).sum()),
                            irregular_outside_gaps=int((~gaps & (abs(dt/period-1) > .05)).sum())))
        if path.name.startswith("12_"):
            record = dict(t=t, acc=raw[:, 1:4], gyro=np.deg2rad(raw[:, 4:7]), valid=valid,
                          sat_acc=real["E12"]["sat_acc"], sat_gyro=real["E12"]["sat_gyro"])
            plot_signals(record, folder/"figures/raw_punching", calibrated=False)
    save_csv(folder / "acquisition_timing.csv", timings)


def task3(cal, folder):
    """Avalia os filtros quase-estáticos de 2 Hz e a entrada direta."""
    from src.tasks import plot_task3

    folder.mkdir(parents=True, exist_ok=True)
    profiles = {"raw": None} | {f"adopted_{mode}": config for mode, config in INCLINOMETER_PROFILES.items()}
    angles, dispersion, responses = [], [], []
    for experiment in ("E0", *INCLINATION_TRIALS):
        csv_file = experiment_path(experiment)
        input_record = read_task3_record(csv_file, cal)
        t, acc, valid = input_record[:3]
        record = dict(t=t, acc=acc, valid=valid)
        cut = len(t) // 10
        stationary = np.zeros(len(t), dtype=bool)
        if experiment == "E0":
            # Usamos os 80% centrais de E0, como na avaliação de calibração.
            stationary[cut:len(t)-cut] = True
        else:
            stationary = real_window(experiment, t)
        window = (t[stationary][0], t[stationary][-1])
        samples = {name: acc if config is None else filtered(record, "acc", config)[0]
                   for name, config in profiles.items()}
        # A comparação usa apenas as amostras válidas nos três perfis.
        paired = valid & np.logical_and.reduce([np.isfinite(x).all(axis=1) for x in samples.values()])
        rest = stationary & paired
        if experiment != "E0":
            curves = [(config, samples[f"adopted_{mode}"]) for mode, config in INCLINOMETER_PROFILES.items()]
            plot_task3(csv_file, input_record, folder / "figures" / f"{experiment}_inclinometer.png",
                       curves, stationary=(13., 16.))
        for name, values in samples.items():
            if experiment == "E0":
                sigma = values[rest].std(axis=0, ddof=1)
                dispersion.append(dict(profile=name, samples=int(rest.sum()), start_s=window[0], end_s=window[1],
                                       std_x_mps2=sigma[0], std_y_mps2=sigma[1], std_z_mps2=sigma[2],
                                       std_rss_mps2=np.linalg.norm(sigma)))
                continue
            degrees = tilt_degrees(values, paired)
            for axis, label in enumerate(("roll", "pitch")):
                # A mediana e P95-P5 representam todo o ensaio. A dispersão
                # estacionária é calculada apenas na janela entre 13 e 16 s.
                whole, settled = degrees[paired, axis], degrees[rest, axis]
                angles.append(dict(experiment=experiment, profile=name, axis=label,
                                   primary=(axis == int(experiment in ("E9", "E10"))),
                                   samples=len(whole), stationary_samples=len(settled),
                                   stationary_start_s=window[0], stationary_end_s=window[1],
                                   median_deg=np.median(whole), span_p90_deg=np.ptp(np.percentile(whole, [5, 95])),
                                   stationary_std_deg=settled.std(ddof=1)))
        if experiment == "E0":
            fs = 1 / np.median(np.diff(t))
            for name, config in profiles.items():
                if config is None:
                    continue
                f, gain, _, delay = response(fs, config)
                # O corte efetivo é o cruzamento de 1/√2 na resposta em
                # amplitude, que inclui as duas passagens no offline.
                cutoff = np.interp(1 / np.sqrt(2), gain[::-1], f[::-1])
                for hz in (2, 4, 10, 20):
                    responses.append(dict(profile=name, **config, fs_hz=fs, frequency_hz=hz,
                                          gain=np.interp(hz, f, gain), group_delay_ms=np.interp(hz, f, delay),
                                          effective_cutoff_hz=cutoff))
    save_csv(folder / "inclinometer.csv", angles)
    save_csv(folder / "e0_dispersion.csv", dispersion)
    save_csv(folder / "response.csv", responses)


def task4(cal, folder):
    """Integra as taxas calibradas, mantendo a identidade como atitude inicial."""
    folder.mkdir(parents=True, exist_ok=True)
    drift = []
    records = {key: read_gyro_record(experiment_path(key), cal) for key in ("E0", *INCLINATION_TRIALS)}
    trials = {key: [("Unfiltered", integrate_gyro(record["t"], record["gyro"], (0., 0.)), COLORS["raw"])]
              for key, record in records.items()}
    limits = shared_angle_limits(trials[key] for key in INCLINATION_TRIALS)
    for key, record in records.items():
        columns = trials[key]
        attitude = columns[0][1]
        for i, axis in enumerate(("roll", "pitch", "yaw_relative")):
            # Unwrap evita saltos artificiais de 360° no cálculo da excursão.
            # Em E0, o declive linear quantifica a deriva em graus por minuto.
            degrees = np.rad2deg(np.unwrap(attitude[:, i]))
            drift.append(dict(experiment=key, mode="raw", axis=axis,
                              slope_deg_per_min=float(np.polyfit(record["t"], degrees, 1)[0]*60) if key == "E0" else None,
                              span_deg=float(np.ptp(degrees))))
        title = "Rest" if key == "E0" else INCLINATION_TRIALS[key]
        panels(record, columns, folder / "figures" / f"{key}_gyro", sensors=("sat_gyro",),
               title=f"{key} · {title} trial · identity at start", limits=None if key == "E0" else limits)
    save_csv(folder / "gyro_real.csv", drift)

    # As seis orientações de calibração dão uma referência estacionária adicional.
    # A integração começa na primeira amostra e a amplitude usa os 80% centrais.
    stationary = []
    for i in range(1, 7):
        key = f"E{i}"
        record = read_gyro_record(experiment_path(key), cal)
        attitude = np.rad2deg(np.unwrap(integrate_gyro(record["t"], record["gyro"], (0., 0.)), axis=0))
        cut = len(attitude)//10
        for axis, values in zip(("roll", "pitch", "yaw_relative"), attitude[cut:len(attitude)-cut].T):
            stationary.append(dict(experiment=key, axis=axis, samples=len(values), span_deg=float(np.ptp(values))))
    save_csv(folder / "gyro_stationary.csv", stationary)


def plot_fusion_trials(real, estimates, cal, figures):
    """Compara CI/ESKF e a escolha do peso CI sem alterar a escala gráfica."""
    trials = {key: [(FUSION_METHODS[m], estimates[key][m][0]["angles"], COLORS[m]) for m in FUSION_METHODS]
              for key in INCLINATION_TRIALS}
    limits = shared_angle_limits(trials.values())
    for key, title in INCLINATION_TRIALS.items():
        panels(real[key], trials[key], figures / f"{key}_fusion",
               norm=True, title=f"{key} · {title} trial", limits=limits)
    e7 = real["E7"]
    weights_e7 = [(f"CI · gyro weight {w:g}", estimates["E7"]["ci"][0]["angles"] if w == DEFAULT_CI_WEIGHT
                   else evaluate_method("ci", e7, cal, ci_weight=w)[0]["angles"], COLORS["ci"]) for w in WEIGHTS]
    panels(e7, weights_e7, figures / "ci_weights", title="E7 · Roll positive trial")


def task5(real, cal, folder, gestures):
    """Avalia a fusão em registos físicos e nos cinco cenários independentes."""
    folder.mkdir(parents=True, exist_ok=True)
    real_rows, weights, rows = [], [], []
    estimates = {key: methods.copy() for key, methods in gestures.items()}
    for key, record in real.items():
        methods = estimates.setdefault(key, {})
        for method in FUSION_METHODS:
            if method not in methods:
                methods[method] = evaluate_method(method, record, cal)
            result, elapsed = methods[method]
            real_rows.append(real_metrics(key, method, record, result, elapsed))
    plot_fusion_trials(real, estimates, cal, folder / "figures")
    plot_eskf(real["E0"], estimates["E0"]["eskf6_rest"][0], folder / "figures", key="E0 rest")

    for case, seed in product(HOLDOUT_CASES, HOLDOUT_SEEDS):
        # As medições e a orientação verdadeira são geradas uma vez por
        # semente. Cada estimador recebe exatamente a mesma entrada.
        data = independent_case(case, seed, cal)
        example_case = case == "reversing_force" and seed == HOLDOUT_SEEDS[0]
        if example_case:
            example, cover = data, []
        for method in FUSION_METHODS:
            result, elapsed = evaluate_method(method, data, cal, diagnostics=True)
            row = synthetic_metrics(case, seed, method, data, result, elapsed)
            rows.append(row)
            if method == "ci":
                # Os pesos adicionais servem para avaliar sensibilidade.
                # O peso operacional mantém-se aquele fixado no relatório.
                for weight in WEIGHTS:
                    error = row["tilt_rmse_deg"] if weight == DEFAULT_CI_WEIGHT else rms(angle_error(
                        evaluate_method("ci", data, cal, ci_weight=weight)[0]["angles"], data["truth"]))
                    weights.append(dict(case=case, seed=seed, weight=weight, tilt_rmse_deg=error))
            if example_case:
                cover.append((method, result))
    panels(example, [(FUSION_METHODS[m], out["angles"], COLORS[m]) for m, out in cover],
           folder / "figures/fusion_synthetic", truth=example["truth"])
    plot_uncertainty(example, cover, folder / "figures/coverage")
    summary = summarize(rows, HOLDOUT_CASES)
    plot_matrix(np.array([list(summary[m]["by_case"].values()) for m in FUSION_METHODS]),
                [FUSION_METHODS[m] for m in FUSION_METHODS], [c.replace("_"," ") for c in HOLDOUT_CASES],
                "Independent validation · tilt RMSE [deg]", folder / "figures/synthetic_errors")
    save_csv(folder / "real.csv", real_rows)
    save_csv(folder / "synthetic.csv", rows)
    save_csv(folder / "ci_weight_metrics.csv", weights)
    save_json(folder / "summary.json", {"holdout": summary, "ci_weight": DEFAULT_CI_WEIGHT,
                                       "eskf_settings": asdict(ESKF_SETTINGS)})


def plot_uncertainty(data, results, path):
    """Mostra o NEES de inclinação e a maior incerteza angular estimada."""
    fig, axs = plt.subplots(2, 2, figsize=(8.7, 5.1), sharex=True, sharey="row", layout="constrained")
    t = data["t"]
    truth = gravity(data["truth"])
    for i, (method, result) in enumerate(results):
        cov = result["direction_cov"]
        nees = direction_nees(gravity(result["angles"]), truth, cov)
        axs[0, i].semilogy(t, np.maximum(nees, 1e-8), color=COLORS[method])
        axs[0, i].axhline(5.991464547, ls="--", lw=.8, color=COLORS["truth"], label="Nominal 95% threshold")
        axs[0, i].set_title(f"{FUSION_METHODS[method]} · {100*np.mean(nees <= 5.991464547):.1f}% inside")
        sigma = np.sqrt(np.linalg.eigvalsh(cov)[:, -1])
        axs[1, i].plot(t, np.rad2deg(sigma), color=COLORS[method])
        axs[1, i].set_xlabel("Time [s]")
    axs[0, 0].set_ylabel("Tilt NEES [1]")
    axs[1, 0].set_ylabel("Largest tilt std [deg]")
    fig.legend(*axs[0, 0].get_legend_handles_labels(), loc="outside upper center", frameon=False, fontsize=8)
    for ax in axs.flat:
        ax.grid(alpha=.2)
    save_figure(fig, path)


def task6(real, folder, gestures):
    """Reutiliza a fusão dos gestos para comparar ângulos e alertas de gama."""
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    for key, label in GESTURE_TRIALS.items():
        record = real[key]
        methods = gestures[key]
        rest = methods["eskf6_rest"][0]["rest"]
        plot_signals(record, folder / "figures" / f"{label}_sensors", rest=rest)
        panels(record, [(FUSION_METHODS[m], methods[m][0]["angles"], COLORS[m]) for m in reversed(FUSION_METHODS)],
               folder / "figures" / f"{label}_attitude", rest=rest)
        for method in reversed(FUSION_METHODS):
            result, elapsed = methods[method]
            rows.append(dict(gesture=label, **real_metrics(key, method, record, result, elapsed)))
    save_csv(folder / "gestures.csv", rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subset = parser.add_mutually_exclusive_group()
    subset.add_argument("--task", choices=("2","3","4","5","6"), help="Regenera apenas a tarefa indicada")
    subset.add_argument("--trajectory-only", action="store_true", help="Regenera apenas a extensão de trajetória da Task 6")
    parser.add_argument("--calibration", type=Path, default=ROOT / "data/processed/calibration.json")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "results")
    args = parser.parse_args()
    cal = json.loads(args.calibration.read_bytes())
    tasks = {int(args.task)} if args.task else set(TASK_DIRS)
    folders = {n: args.output_dir/name for n,name in TASK_DIRS.items()}
    if args.trajectory_only:
        evaluate_recorded(ROOT, folders[6] / "trajectory" / "final")
        return
    records = RECORDS if tasks & {2, 5, 6} else ()
    real = {key: read_fusion_record(experiment_path(key), cal) for key in records}
    if 2 in tasks:
        print("Task 2 · Calibration validation", flush=True)
        task2(cal, real, folders[2])
    # As Tasks 5 e 6 partilham a fusão dos gestos da sessão original.
    # A reconstrução das gravações do cubo tem a sua própria calibração.
    gestures = {key: {m:evaluate_method(m, real[key], cal) for m in FUSION_METHODS}
                for key in GESTURE_TRIALS} if tasks & {5,6} else {}
    if 3 in tasks:
        task3(cal, folders[3] / "adopted")
    if 4 in tasks:
        task4(cal, folders[4])
    if 5 in tasks:
        task5(real, cal, folders[5], gestures)
    if 6 in tasks:
        task6(real, folders[6], gestures)
        evaluate_recorded(ROOT, folders[6] / "trajectory" / "final")


if __name__ == "__main__":
    main()
