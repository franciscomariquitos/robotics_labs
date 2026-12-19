"""Reproduce the Task 3 experimental spectral study without changing active profiles."""

import argparse
import json
from itertools import product
from pathlib import Path

import numpy as np
from scipy.integrate import cumulative_trapezoid, trapezoid
from scipy.signal import welch

from src.imu import (ACCEL_ALERT_MG, GYRO_ALERT_DPS, calibrated_imu, intervals,
                     micros_intervals, read_imu_csv, static_blocks)
from validation.common import ROOT, save_csv, save_json
from validation.sensors.analyze_filtering import CUTOFFS, MODES, ORDERS, config_label, filtered, response


OUT = ROOT / "results/task3_spectral_filtering"
SENSORS = ("acc", "gyro")
N = 128
OVERLAP = N // 2
FS = 100.
# As PSD de todas as gravações são comparadas nesta grelha nominal de
# 0,78125 Hz entre bins, embora cada uma use a sua frequência medida.
FREQ = np.fft.rfftfreq(N, 1 / FS)
RAW = dict(mode="raw", order=0, cutoff_hz=0)
PROFILES = [RAW, *(dict(mode=m, order=n, cutoff_hz=f) for m, n, f in product(MODES, ORDERS, CUTOFFS))]
SPECTRAL_OBJECTIVES = ("noise_retention", "motion_distortion")
SENSOR_LABELS = {"acc": ("Accelerometer", r"$\mathrm{m/s^2}$"), "gyro": ("Gyroscope", r"$\mathrm{rad/s}$")}


def key(profile):
    """Identificador estável de uma configuração da grelha."""
    return "raw" if profile["mode"] == "raw" else f"{profile['mode']}_{profile['order']}_{profile['cutoff_hz']}"


def real_inputs(calibrations):
    """Lê os ensaios, associando a calibração, a categoria e as máscaras."""
    for session, folder in (("original", "raw"), ("cube", "new")):
        for path in sorted((ROOT / "data" / folder).glob("*.csv")):
            if path.name == "test.csv":
                continue  # Aquisição falhada, sem amostras utilizáveis.
            raw = read_imu_csv(path)
            dt = micros_intervals(raw[:, 0]) / 1e6
            t = np.r_[0., np.cumsum(dt)]
            valid = np.isfinite(raw[:, 1:]).all(axis=1) & np.any(raw[:, 1:] != 0, axis=1)
            acc, gyro = calibrated_imu(raw, calibrations[session])
            index = path.name.split("_")[0]
            category = ("stationary" if index in ("test", "00", "01", "02", "03", "04", "05", "06", "14")
                        else "inclinometer" if index in ("07", "08", "09", "10")
                        else "wave" if index in ("11", "22") else "punch" if index in ("12", "23")
                        else "rotation" if index in ("15", "16", "17")
                        else "translation" if index in ("20", "21") else "letter")
            stationary = (np.ones(len(t), bool) if category == "stationary"
                          else static_blocks(t, raw[:, 1:4], raw[:, 4:7]))
            # O último bloco incompleto não foi classificado por static_blocks.
            classified = np.ones(len(t), bool) if category == "stationary" else t < np.floor(t[-1])
            yield path.name, session, category, t, dt, valid, classified, stationary, (
                (acc, np.any(np.abs(raw[:, 1:4]) >= ACCEL_ALERT_MG, axis=1)),
                (gyro, np.any(np.abs(raw[:, 4:7]) >= GYRO_ALERT_DPS, axis=1)))


def runs(mask, breaks):
    """Separa trechos contíguos nas amostras rejeitadas e lacunas temporais."""
    for start, stop in intervals(mask):
        bounds = np.r_[start, np.flatnonzero(breaks[start:stop-1]) + start + 1, stop]
        yield from zip(bounds[:-1], bounds[1:])


def spectrum(samples, segments, fs):
    """Estima as três PSD de Welch sem atravessar fronteiras dos trechos."""
    total = np.zeros((len(FREQ), 3))
    count = 0
    for start, stop in segments:
        if stop - start < N:
            continue
        f, density = welch(samples[start:stop], fs=fs, axis=0, window="hann",
                           nperseg=N, noverlap=OVERLAP, detrend="constant")
        # Dentro da gravação, ponderamos pelo número de janelas de Welch.
        # Um trecho curto contribui com menos janelas do que um trecho longo.
        windows = 1 + (stop-start-N) // (N-OVERLAP)
        total += windows * np.stack([np.interp(FREQ, f, axis) for axis in density.T], axis=1)
        count += windows
    return (total / count if count else None), count


def powers(psd):
    """Fração acumulada de potência por integração trapezoidal da PSD."""
    cumulative = cumulative_trapezoid(psd, FREQ, initial=0)
    return cumulative / cumulative[-1] if cumulative[-1] > 0 else np.zeros_like(cumulative)


def spectrum_metrics(psd):
    """Extrai a potência total, os quantis espectrais e o pico fora de DC."""
    cumulative = powers(psd)
    return {f"f{p}_hz": float(np.interp(p/100, cumulative, FREQ)) if cumulative[-1] else None
            for p in (90, 95, 99)} | {
        "dominant_hz": float(FREQ[1 + np.argmax(psd[1:])]) if cumulative[-1] else None,
        "power": float(trapezoid(psd, FREQ)),
    }


def experimental(calibrations, folder):
    """Caracteriza separadamente os trechos estáticos, dinâmicos e saturados."""
    audit, summaries, spectral_rows = [], [], []
    spectra, stationary_samples = {}, []
    for name, session, category, t, dt, valid, classified, stationary, channels in real_inputs(calibrations):
        positive = dt[dt > 0]
        period = np.median(positive)
        # A janela de Welch pressupõe espaçamento temporal regular.
        # As irregularidades interrompem os segmentos do espectro.
        breaks = np.abs(dt/period-1) > .05
        for sensor, (samples, clipped) in zip(SENSORS, channels):
            clean = valid & classified & ~clipped
            for state, mask in (("stationary", clean & stationary), ("dynamic", clean & ~stationary),
                                ("clipping", valid & clipped)):
                segments = list(runs(mask, breaks))
                psd, count = spectrum(samples, segments, 1/period)
                audit.append(dict(file=name, session=session, category=category, sensor=sensor, state=state,
                                  fs_hz=1/period, df_hz=1/(period*N), max_dt_ms=1000*dt.max(),
                                  gaps=int(np.sum(dt > 1.5*period)), irregular_edges=int(breaks.sum()),
                                  invalid_samples=int((~valid).sum()), unclassified_samples=int((~classified).sum()),
                                  samples=int(mask.sum()), windows=count,
                                  short_run_samples=sum(j-i for i, j in segments if j-i < N)))
                if psd is not None:
                    spectra[name, session, category, sensor, state] = psd
                if state == "stationary" and category == "stationary" and count:
                    stationary_samples.append((name, sensor, [(t[i:j], samples[i:j]) for i, j in segments if j-i >= N]))

    # Usamos os registos dedicados ao repouso para estimar um espectro de
    # ruído por sensor e sessão, com o mesmo peso para cada gravação.
    noise = {(session, sensor): np.mean([psd for (_, run, cat, s, state), psd in spectra.items()
                                         if run == session and cat == "stationary" and s == sensor
                                         and state == "stationary"], axis=0)
             for session, sensor in product(calibrations, SENSORS)}
    for (name, session, category, sensor, state), psd in list(spectra.items()):
        if state == "dynamic":
            # O excesso positivo aproxima a potência adicional da dinâmica.
            # Pode conter vibração ou translação além da rotação pretendida.
            spectra[name, session, category, sensor, "excess"] = np.maximum(
                psd.sum(axis=1) - noise[session, sensor].sum(axis=1), 0)[:, None]

    for (name, session, category, sensor, state), psd in spectra.items():
        combined = psd.sum(axis=1)
        info = dict(file=name, session=session, category=category, sensor=sensor, state=state)
        metrics = spectrum_metrics(combined)
        noise_power = noise[session, sensor].sum(axis=1)
        overlap = None
        if state == "dynamic" and metrics["power"] > 0:
            # A sobreposição compara a forma dos espectros normalizados,
            # tornando a medida independente da potência total de cada um.
            overlap = trapezoid(np.minimum(combined/metrics["power"], noise_power/trapezoid(noise_power, FREQ)), FREQ)
        summaries.append(dict(**info, **metrics, below_4=float(np.interp(4, FREQ, powers(combined))),
                              above_20=float(1-np.interp(20, FREQ, powers(combined))), overlap=overlap))
        spectral_rows.extend(dict(**info, hz=f, x=axes[0] if len(axes) == 3 else None,
                                  y=axes[1] if len(axes) == 3 else None,
                                  z=axes[2] if len(axes) == 3 else None, combined=value, cumulative=cum)
                             for f, axes, value, cum in zip(FREQ, psd, combined, powers(combined)))
    save_csv(folder / "acquisition.csv", audit)
    save_csv(folder / "bandwidth.csv", summaries)
    save_csv(folder / "psd.csv", spectral_rows)
    return spectra, noise, stationary_samples


def transfer(profile):
    """Resposta digital complexa e atraso em ms na grelha espectral."""
    if profile["mode"] == "raw":
        return np.ones(len(FREQ), complex), np.zeros(len(FREQ))
    # Reutilizamos a resposta digital densa, incluindo a magnitude
    # ao quadrado para a passagem nos dois sentidos.
    f, amplitude, phase, delay = response(FS, profile)
    return np.interp(FREQ, f, amplitude)*np.exp(1j*np.interp(FREQ, f, phase)), np.interp(FREQ, f, delay)


def spectral_grid(spectra, noise, stationary, folder):
    """Avalia as métricas experimentais para todos os candidatos Butterworth."""
    metrics, plot_rows = [], []
    for sensor in SENSORS:
        stationary_models = np.stack([p.sum(axis=1) for (session, channel), p in noise.items() if channel == sensor])
        noise_density = stationary_models.mean(axis=0)
        dynamic = [(session, p.sum(axis=1)) for (_, session, _, channel, state), p in spectra.items()
                   if channel == sensor and state == "dynamic"]
        excess = np.stack([p[:, 0] for (_, _, _, channel, state), p in spectra.items()
                           if channel == sensor and state == "excess"])
        power = trapezoid(excess, FREQ, axis=1)
        # Normalizar cada excesso antes da média evita que os movimentos
        # mais intensos dominem a seleção do filtro.
        motion = (excess[power > 0]/power[power > 0, None]).mean(axis=0)
        # Sensibilidade à referência de ruído: repetimos a estimativa
        # usando a outra sessão, sem mudar os objetivos da seleção.
        alternate = np.stack([np.maximum(p-noise["cube" if s == "original" else "original", sensor].sum(axis=1), 0)
                              for s, p in dynamic])
        alt_power = trapezoid(alternate, FREQ, axis=1)
        alternate_motion = (alternate[alt_power > 0]/alt_power[alt_power > 0, None]).mean(axis=0)
        band = spectrum_metrics(motion)
        for label, psd in (("Stationary", noise_density), ("Dynamic", np.mean([p for _, p in dynamic], axis=0)),
                           ("Excess (equal recording weight)", motion)):
            bandwidth = spectrum_metrics(psd)
            plot_rows.extend(dict(sensor=sensor, trace=label, hz=f, psd=p, cumulative=c,
                                  **bandwidth) for f, p, c in zip(FREQ, psd, powers(psd)))
        for profile in PROFILES:
            h, delay = transfer(profile)
            # |H|² mede a retenção de potência. |H-1|² penaliza também
            # desfasamento, pelo que o causal pode ter maior distorção.
            retention = abs(h)**2
            distortion = abs(h-1)**2
            dispersion = []
            for _, channel, segments in stationary:
                if channel != sensor:
                    continue
                # Centramos cada trecho antes de calcular o RMS vetorial,
                # para que diferentes poses estáticas não contem como ruído.
                squares = []
                for t, values in segments:
                    out = values if profile == RAW else filtered(dict(t=t, **{sensor: values}), sensor, profile)[0]
                    squares.append(np.sum((out-out.mean(axis=0))**2, axis=1))
                dispersion.append(np.sqrt(np.concatenate(squares).mean()))
            r_noise = trapezoid(retention*noise_density, FREQ)/trapezoid(noise_density, FREQ)
            metrics.append(dict(sensor=sensor, design=key(profile), **profile,
                                motion_retention=float(trapezoid(retention*motion, FREQ)),
                                motion_distortion=float(trapezoid(distortion*motion, FREQ)),
                                alternate_motion_distortion=float(trapezoid(distortion*alternate_motion, FREQ)),
                                noise_retention=float(r_noise), noise_reduction=float(1-r_noise),
                                delay_weighted_ms=float(trapezoid(delay*motion, FREQ)),
                                **{f"delay_{p}_ms": float(np.interp(band[f"f{p}_hz"], FREQ, delay))
                                   for p in (90, 95, 99)}, stationary_dispersion=float(np.mean(dispersion))))
    save_csv(folder / "spectral_curves.csv", plot_rows)
    return metrics


def nondominated(points):
    """Marca pontos sem outro candidato que os domine nos dois objetivos."""
    points = np.asarray(points)
    dominates = (points[:, None] <= points).all(axis=2) & (points[:, None] < points).any(axis=2)
    return ~dominates.any(axis=0)


def select_experimental(grid):
    """Aplica Pareto e minimax aos objetivos espectrais, por sensor e modo."""
    for sensor, mode in product(SENSORS, MODES):
        candidates = [row for row in grid if row["sensor"] == sensor and row["mode"] in ("raw", mode)]
        values = np.array([[row[field] for field in SPECTRAL_OBJECTIVES] for row in candidates])
        lower, upper = values.min(axis=0), values.max(axis=0)
        spread = upper - lower
        # A normalização usa todos os candidatos, incluindo a entrada
        # direta. Um objetivo constante contribui zero para todos.
        scaled = (values - lower) / np.where(spread > 0, spread, 1)
        front = nondominated(values)
        scores = scaled.max(axis=1)
        # O menor pior objetivo normalizado define a escolha. Em caso de
        # empate, usamos a retenção normalizada e o nome do candidato.
        winner = min(np.flatnonzero(front), key=lambda i: (scores[i], scaled[i, 0], candidates[i]["design"]))
        ranges = {field: dict(min=float(low), max=float(high))
                  for field, low, high in zip(SPECTRAL_OBJECTIVES, lower, upper)}
        yield sensor, mode, ranges, [
            dict(row, comparison_mode=mode, noise_retention_normalized=float(coords[0]),
                 motion_distortion_normalized=float(coords[1]), minimax_score=float(score),
                 pareto=bool(member), selected=i == int(winner))
            for i, (row, coords, score, member) in enumerate(zip(candidates, scaled, scores, front))
        ]


def latex_selection_table(selected):
    """Formata as métricas dos candidatos escolhidos para a tabela do relatório."""
    lines = [r"\begin{table}[tb]", r"\centering", r"\small", r"\setlength{\tabcolsep}{4pt}",
             r"\caption{Butterworth profiles selected from experimental IMU spectra. "
             r"Cutoffs describe one pass, group delay is weighted by spectral excess, "
             r"and dispersion is stationary vector RMS.}",
             r"\label{tab:butterworth_experimental}", r"\begin{tabular}{@{}llrrrrrl@{}}", r"\toprule",
             r"Sensor & Mode & Order & Cutoff & Noise red. & Distortion & Delay & Dispersion \\",
             r"       &      &       & [Hz]   & [\%]       & [\%]       & [ms]  & \\", r"\midrule"]
    for row in selected:
        name, unit = SENSOR_LABELS[row["sensor"]]
        order, cutoff = ("--", "--") if row["mode"] == "raw" else (row["order"], f"{row['cutoff_hz']:g}")
        lines.append(f"{name} & {row['comparison_mode'].title()} & {order} & {cutoff} & "
                     f"{100*row['noise_reduction']:.2f} & {100*row['motion_distortion']:.2f} & "
                     f"{row['delay_weighted_ms']:.2f} & {row['stationary_dispersion']:.6f} {unit}" + r" \\")
    return "\n".join([*lines, r"\bottomrule", r"\end{tabular}", r"\end{table}", ""])


def run_experimental(calibrations, folder):
    # A seleção utiliza apenas a caracterização experimental dos dois sensores.
    spectra, noise, stationary = experimental(calibrations, folder)
    grid = spectral_grid(spectra, noise, stationary, folder)
    selected, sweep, groups = [], [], {}
    for sensor, mode, ranges, candidates in select_experimental(grid):
        winner = next(row for row in candidates if row["selected"])
        sweep.extend(candidates)
        selected.append(winner)
        groups.setdefault(sensor, {})[mode] = dict(candidate_count=len(candidates), objective_ranges=ranges,
                                                    profile=winner)
        label = "unfiltered" if winner["mode"] == "raw" else config_label(winner)
        print(f"{SENSOR_LABELS[sensor][0]} ({mode}): {label}")
    save_json(folder / "selection_experimental.json", dict(
        study="experimental-only", objectives=dict.fromkeys(SPECTRAL_OBJECTIVES, "minimize"),
        welch=dict(window="Hann", nperseg=N, overlap=OVERLAP, detrend="constant", summary_grid_hz=FS/N),
        grid=dict(orders=ORDERS, cutoffs_hz=CUTOFFS, modes=MODES, unfiltered=True),
        candidate_set="Unfiltered reference and every grid design for the sensor and mode",
        normalization="Min-max over all candidates; constant objectives map to zero",
        criterion="Minimize the maximum of the two normalized objectives on the Pareto front",
        tie_breaking=["lower normalized noise retention", "lexicographically smaller design identifier"],
        selection=groups))
    save_csv(folder / "selected_profiles_experimental.csv", selected)
    save_csv(folder / "tradeoffs_experimental.csv", sweep)
    (folder / "report_filter_selection_experimental.tex").write_text(latex_selection_table(selected), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=OUT)
    args = parser.parse_args()
    folder = args.output_dir
    folder.mkdir(parents=True, exist_ok=True)
    calibrations = {name: json.loads((ROOT / "data/processed" / filename).read_text(encoding="utf-8"))
                    for name, filename in (("original", "calibration.json"), ("cube", "calibration_cube.json"))}
    run_experimental(calibrations, folder)


if __name__ == "__main__":
    main()
