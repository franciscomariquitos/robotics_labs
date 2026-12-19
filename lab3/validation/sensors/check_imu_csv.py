"""Verifica uma aquisição IMU e guarda gráficos de qualidade.

python lab.py evaluate core check data/raw/00_static_z_up.csv --static
"""
from pathlib import Path
import argparse

import matplotlib
matplotlib.use("Agg")
import numpy as np

from validation.sensors.analyze_filtering import plot_signals
from src.imu import COLUMNS, micros_intervals, read_imu_csv


def main():
    """Verifica a qualidade temporal e as leituras físicas de um CSV."""
    parser = argparse.ArgumentParser(description="Quality check de dados IMU do Lab 3")
    parser.add_argument("csv", type=Path, help="CSV gravado por lab.py acquire")
    parser.add_argument("--static", action="store_true", help="Ensaio com IMU totalmente imovel")
    parser.add_argument("--fs", type=float, default=100.0, help="Frequencia nominal em Hz")
    parser.add_argument("--output-dir", type=Path, default=Path("results/task2_calibration/diagnostics"))
    args = parser.parse_args()

    try:
        raw = read_imu_csv(args.csv, require_finite=True)
    except (OSError, ValueError) as exc:
        parser.error(f"CSV inválido ({', '.join(COLUMNS)}): {exc}")
    dt_us = micros_intervals(raw[:, 0])
    if (dt_us <= 0).any() or (dt_us > 10_000_000).any():
        print("AVISO: timestamps repetidos, reinicio do Arduino ou lacuna >10 s.")
    t = np.r_[0, np.cumsum(dt_us, dtype=np.float64)] * 1e-6
    dt = dt_us * 1e-6
    valid_dt = dt[(dt > 0) & (dt < 10)]
    if len(valid_dt) == 0:
        parser.error("Sem intervalos temporais positivos e razoaveis")
    # A mediana estima a cadência típica com menor influência de uma
    # eventual quebra da aquisição. O máximo e as falhas são indicados à parte.
    fs_est = 1.0 / np.median(valid_dt)
    probable_gaps = int(np.sum(dt > (1.5 / args.fs)))
    accel_g = raw[:, 1:4] / 1000.0
    gyro = raw[:, 4:7]
    norm_a = np.linalg.norm(accel_g, axis=1)
    sat_acc = np.any(np.abs(accel_g) >= 1.98, axis=1)
    sat_gyro = np.any(np.abs(gyro) >= 248.0, axis=1)

    print(f"\nFicheiro: {args.csv}")
    print(f"Amostras: {len(raw)} | duracao IMU: {t[-1]:.2f} s")
    print(f"fs mediana: {fs_est:.2f} Hz (alvo: {args.fs:g} Hz)")
    print(f"dt mediana: {np.median(valid_dt)*1000:.2f} ms | dt max: {np.max(dt)*1000:.2f} ms")
    print(f"Intervalos > 1.5*T_nominal (possiveis falhas): {probable_gaps}")
    print(f"|a|: media {norm_a.mean():.4f} g | desvio-padrao {norm_a.std(ddof=1):.4f} g")
    print(f"Amostras perto de saturacao: acc {sat_acc.sum()} | gyro {sat_gyro.sum()}")
    if args.static:
        # Só interpretamos a taxa média como bias e a norma como próxima
        # de g quando o operador declara que a experiência foi estacionária.
        print("Acelerometro medio [g]:", np.round(accel_g.mean(axis=0), 5))
        print("Giroscopio medio [deg/s]:", np.round(gyro.mean(axis=0), 5))
        print("Giroscopio std [deg/s]:", np.round(gyro.std(axis=0, ddof=1), 5))
        if not 0.85 <= norm_a.mean() <= 1.15:
            print("AVISO: |a| em repouso fora de 0.85 a 1.15 g. Verificar escala e sensor.")
        if np.any(np.abs(gyro.mean(axis=0)) > 2.0):
            print("AVISO: velocidade angular media elevada para ensaio em repouso.")
    if not 0.9*args.fs <= fs_est <= 1.1*args.fs:
        print("AVISO: fs mediana afasta-se mais de 10% do valor nominal.")

    record = dict(t=t, acc=raw[:, 1:4], gyro=np.deg2rad(gyro), sat_acc=sat_acc, sat_gyro=sat_gyro,
                  valid=~np.all(raw[:, 1:] == 0, axis=1))
    output = args.output_dir / f"qc_{args.csv.stem}"
    plot_signals(record, output, calibrated=False)
    print(f"Graficos: {output}.png\n")


if __name__ == "__main__":
    main()
