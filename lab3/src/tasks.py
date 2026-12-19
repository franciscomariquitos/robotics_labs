"""Lab 3: inclinómetro, propagação da atitude e fusão de acelerómetro e giroscópio.

O inclinómetro é a rota por defeito. A Task 4 integra as taxas a partir
da identidade. Os métodos de fusão usam os dois sensores calibrados.

Convention used throughout:
    IMU level at rest: calibrated specific force ~ [0, 0, +g].
    Body-to-navigation orientation is a scipy Rotation.
    Positive angular rates follow the sensor's right-hand rule.

Use from project root:
  python lab.py task 3 data/raw/07_roll_plus_30.csv \
    --calibration data/processed/calibration.json

Original raw CSVs are never modified. Requires numpy, scipy, matplotlib.
"""

# Entradas: CSV com 7 colunas e ficheiro JSON de calibracao.
# Saidas: figura PNG e resumo de diagnostico no terminal.

from __future__ import annotations

# As opções da linha de comandos determinam a tarefa, o CSV e a calibração.
import argparse
import json
from pathlib import Path

# Os cálculos de atitude estão em src.attitude. Aqui preparamos os dados
# para cada tarefa e apresentamos os resultados em figuras.
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from src.attitude import (DEFAULT_CI_WEIGHT, FUSION_METHODS,
                          INCLINOMETER_PROFILES, filter_signal, integrate_gyro, run_fusion)

from src.imu import G, read_gyro_record
from src.attitude import read_task3_record, tilt_degrees, read_fusion_record

def plot_task3(csv_file, record, output, filtered=(), *, stationary=None):
    """Compara a inclinação direta e filtrada, incluindo o diagnóstico de norma."""
    t, acc, valid, near_limit, norm_flag = record
    if stationary is None:
        fig, axes = plt.subplots(3, 1, figsize=(6.8, 4.5), sharex=True, layout="constrained")
        zooms = ()
    else:
        # A ampliação usa as mesmas estimativas do registo completo. O
        # filtro atua sobre a gravação antes de recortarmos a janela.
        fig = plt.figure(figsize=(7.2, 4.5), layout="constrained")
        grid = fig.add_gridspec(3, 2, width_ratios=(1.55, 1))
        roll = fig.add_subplot(grid[0, 0])
        axes = (roll, fig.add_subplot(grid[1, 0], sharex=roll), fig.add_subplot(grid[2, :]))
        roll_zoom = fig.add_subplot(grid[0, 1])
        zooms = (roll_zoom, fig.add_subplot(grid[1, 1], sharex=roll_zoom))
        inside = (t >= stationary[0]) & (t <= stationary[1])
        roll.set_title("Full recording", fontsize=10)
        roll_zoom.set_title("Evaluation interval", fontsize=10)
    curves = [(acc, "Calibrated, unfiltered", "#597283")]
    colors = {"causal": "#006d8f", "offline": "#a14000"}
    for config, samples in filtered:
        mode = config["mode"]
        label = f"{mode.title()} · N={config['order']}, {config['cutoff_hz']:g} Hz"
        curves.append((samples, label, colors[mode]))
    for samples, label, color in curves:
        # A inclinação é calculada a partir dos três eixos de força já
        # tratados. As amostras inválidas aparecem como lacunas na figura.
        angles = tilt_degrees(samples, valid)
        for index, ax in enumerate(axes[:2]):
            ax.plot(t, angles[:, index], color=color, linewidth=0.9, label=label)
        for index, ax in enumerate(zooms):
            ax.plot(t[inside], angles[inside, index], color=color, linewidth=0.9)
        sample_norm = np.where(valid, np.linalg.norm(samples, axis=1) / G, np.nan)
        axes[2].plot(t, sample_norm, color=color, linewidth=0.9)

    for ax, label in zip(axes[:2], ("Roll", "Pitch")):
        ax.set_ylabel(f"{label} [deg]")
    if zooms:
        for ax, label in zip(zooms, ("Roll", "Pitch")):
            ax.set(xlim=stationary, ylabel=f"{label} [deg]")
            ax.ticklabel_format(axis="y", useOffset=False)
            ax.grid(alpha=0.25)
        for column in (axes[:2], zooms):
            column[0].tick_params(labelbottom=False)
            column[1].set_xlabel("IMU time [s]")
        handles, labels = axes[0].get_legend_handles_labels()
        fig.legend(handles, labels, loc="outside lower center", ncol=3, fontsize=8, frameon=False)
    else:
        axes[0].legend(loc="lower center", bbox_to_anchor=(.5, 1.01), ncol=3, fontsize=8, frameon=False)

    ax = axes[2]
    # Os alertas vêm sempre da entrada original, pois a atenuação do
    # Butterworth poderia esconder um pico próximo da saturação.
    norm = np.where(valid, np.linalg.norm(acc, axis=1) / G, np.nan)
    ax.axhline(1.0, linestyle="--", color="gray", linewidth=0.8)
    if norm_flag.any():
        ax.scatter(t[norm_flag], norm[norm_flag], s=16, color="#6d3680", zorder=3,
                   label="Norm outside 0.85–1.15 g")
    if near_limit.any():
        ax.scatter(t[near_limit], norm[near_limit], s=20, marker="x", label="Near accelerometer limit")
    if (~valid).any():
        ax.plot(t[~valid], np.full(np.count_nonzero(~valid), 0.05), "|",
                color="#202020", transform=ax.get_xaxis_transform(), label="Invalid sample")
    if norm_flag.any() or near_limit.any() or (~valid).any():
        ax.legend(loc="best")
    ax.set(xlabel="IMU time [s]", ylabel="Specific-force norm [g]")

    experiment, _, title = csv_file.stem.partition("_")
    trial = title.split("_", 1)[0].capitalize()
    fig.suptitle(f"E{int(experiment)} · {trial} trial" if experiment.isdecimal()
                 else f"Gravity-referenced tilt: {csv_file.stem}")
    for ax in axes:
        if stationary is not None:
            ax.axvspan(*stationary, color="#7f9b85", alpha=.17, zorder=0)
        ax.grid(alpha=0.25)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=300)
    plt.close(fig)
    return output


def analyze(csv_file: Path, calibration_file: Path, out_dir: Path,
            *, filter_name: str,
            ci_weight=DEFAULT_CI_WEIGHT) -> Path:
    """Executa a fusão escolhida e apresenta o inclinómetro como comparação."""
    calibration = json.loads(calibration_file.read_text(encoding="utf-8"))
    record = read_fusion_record(csv_file, calibration)
    t, acc, tilt = record["t"], record["acc"], record["tilt"]
    angles = run_fusion(filter_name, record, calibration,
                        ci_weight=ci_weight)["angles"]

    saturations = record["sat_acc"] | record["sat_gyro"]
    if saturations.any():
        print(f"AVISO: {saturations.sum()} amostras perto da saturação podem afetar a estimativa.")

    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    label = FUSION_METHODS[filter_name]
    if filter_name == "ci":
        label += f" (gyro weight {ci_weight:g})"
    for index, (ax, axis_label) in enumerate(zip(axes, ("Roll", "Pitch"))):
        ax.plot(t, np.rad2deg(tilt[:, index]), label="Accelerometer", linewidth=0.8, alpha=0.65)
        ax.plot(t, np.rad2deg(angles[:, index]), label=label, linewidth=1.1)
        ax.set_ylabel(f"{axis_label} [deg]")
        ax.legend(loc="best")
    axes[2].plot(t, np.linalg.norm(acc, axis=1) / G, linewidth=0.8)
    axes[2].axhline(1.0, linestyle="--", color="gray", linewidth=1)
    axes[2].set(xlabel="IMU time [s]", ylabel="Specific-force norm [g]")
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.suptitle(f"Lab 3 · {csv_file.stem}")
    fig.tight_layout()
    out_dir.mkdir(parents=True, exist_ok=True)
    suffix = f"ci_{ci_weight:g}" if filter_name == "ci" else filter_name
    out = out_dir / f"compare_{csv_file.stem}_{suffix}.png"
    fig.savefig(out, dpi=160)
    plt.close(fig)
    print(f"{label} | {csv_file.name} | N={len(t)} | {out}")
    return out


def plot_gyro(csv_file, calibration, out_dir):
    """Mostra a atitude relativa à orientação inicial obtida por integração."""
    record = read_gyro_record(csv_file, calibration)
    t, rates, near_limit = (record[k] for k in ("t", "gyro", "sat_gyro"))
    angles = integrate_gyro(t, rates, (0., 0.))
    fig, axes = plt.subplots(3, 1, figsize=(8, 6), sharex=True, layout="constrained")
    for ax, name, values in zip(axes, ("Roll", "Pitch", "Relative yaw"), angles.T):
        ax.plot(t, np.rad2deg(values))
        if near_limit.any():
            ax.plot(t[near_limit], np.full(near_limit.sum(), .05), "|", color="#9b414c",
                    transform=ax.get_xaxis_transform(), label="Gyro near limit")
        ax.set_ylabel(f"{name} [deg]")
        ax.grid(alpha=.25)
    axes[0].set_title("Gyroscope integration · identity at start")
    if near_limit.any():
        axes[0].legend()
    axes[-1].set_xlabel("Time [s]")
    out_dir.mkdir(parents=True, exist_ok=True)
    output = out_dir / f"gyro_{csv_file.stem}.png"
    fig.savefig(output, dpi=160)
    plt.close(fig)
    return output


def main() -> None:
    p = argparse.ArgumentParser(description="IMU attitude by task (default: accelerometer-only Task 3)")
    p.add_argument("csv", type=Path)
    p.add_argument("--calibration", type=Path, default=Path("data/processed/calibration.json"))
    p.add_argument("--output-dir", type=Path)
    p.add_argument("--task", type=int, choices=(3, 4, 5, 6), default=3)
    # Na Task 3, none desliga o Butterworth usado por defeito.
    # Nas Tasks 5 e 6, esta opção escolhe o estimador de fusão.
    p.add_argument("--filter", choices=("none", *FUSION_METHODS))
    p.add_argument("--ci-weight", type=float)
    args = p.parse_args()
    # Cada tarefa tem um caminho próprio. A Task 4 integra as taxas
    # diretamente e a Task 5/6 pode selecionar um método de fusão.
    allowed = {3: ("none",), 4: (), 5: FUSION_METHODS, 6: FUSION_METHODS}
    if args.filter is not None and args.filter not in allowed[args.task]:
        p.error("--filter is incompatible with the selected task")
    if args.ci_weight is not None and args.filter != "ci" and not (args.task == 6 and args.filter is None):
        p.error("--ci-weight requires CI")
    folders = {3: "task3_inclinometer", 4: "task4_gyroscope", 5: "task5_fusion", 6: "task6_gestures"}
    out = args.output_dir or Path("results") / folders[args.task] / "diagnostics"
    try:
        if args.task == 3:
            calibration = json.loads(args.calibration.read_text(encoding="utf-8"))
            record = read_task3_record(args.csv, calibration)
            curves = []
            if args.filter != "none":
                for config in INCLINOMETER_PROFILES.values():
                    samples, _ = filter_signal(*record[:3], **config)
                    if np.isfinite(samples).any():
                        curves.append((config, samples))
                if not curves:
                    print("Sem segmentos longos o suficiente para filtrar.")
            suffix = "adopted" if curves else "unfiltered"
            print(plot_task3(args.csv, record, out / f"task3_{args.csv.stem}_{suffix}.png", curves))
        elif args.task == 4:
            calibration = json.loads(args.calibration.read_text(encoding="utf-8"))
            print(plot_gyro(args.csv, calibration, out))
        else:
            methods = (args.filter,) if args.filter else ("eskf6_rest", "ci") if args.task == 6 else ("eskf6_rest",)
            weight = DEFAULT_CI_WEIGHT if args.ci_weight is None else args.ci_weight
            for method in methods:
                analyze(args.csv, args.calibration, out, filter_name=method, ci_weight=weight)
    except (OSError, ValueError, KeyError) as err:
        p.error(str(err))


if __name__ == "__main__":
    main()
