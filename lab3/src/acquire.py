"""Grava em CSV as leituras da IMU recebidas pela porta série do Arduino."""

import argparse
import csv
import math
from pathlib import Path
import statistics
import time

from src.imu import COLUMNS, parse_record


def main():
    """Abre a porta série e grava as amostras válidas no formato do Lab 3."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="Ex.: COM3 no Windows ou /dev/ttyACM0 no Linux")
    parser.add_argument("--duration", type=float, default=30, help="Segundos. Usa 0 para terminar com Ctrl+C.")
    parser.add_argument("--output", type=Path, default=Path("data/static_z_up.csv"))
    args = parser.parse_args()

    import serial

    path = args.output
    path.parent.mkdir(parents=True, exist_ok=True)
    timestamps = []
    accel_norms_g = []
    n_invalid = 0
    print(f"Opening {args.port} at 115200 baud...")
    try:
        with serial.Serial(args.port, baudrate=115200, timeout=0.5) as ser:
            # Abrir a porta pode reiniciar o Uno. Espera pelo firmware e esvazia o buffer.
            time.sleep(2)
            ser.reset_input_buffer()
            # Só abre o CSV após abrir a porta série. O modo de escrita substitui
            # um ficheiro que já exista no caminho escolhido.
            with path.open("w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file)
                writer.writerow(COLUMNS)
                # O relógio do computador limita a gravação. Os timestamps do Uno
                # são guardados no CSV e usados para medir a cadência das amostras.
                start = time.monotonic()
                try:
                    while args.duration <= 0 or time.monotonic() - start < args.duration:
                        line = ser.readline().decode("ascii", errors="replace").strip()
                        if not line or line.startswith("#"):
                            continue
                        row = parse_record(line)
                        if row is None:
                            n_invalid += 1
                            continue
                        writer.writerow(row)
                        timestamps.append(row[0])
                        accel_norms_g.append(math.sqrt(sum(x * x for x in row[1:4])) / 1000)
                        if len(timestamps) % 100 == 0:
                            print(f"{len(timestamps)} samples recorded", end="\r", flush=True)
                except KeyboardInterrupt:
                    # Ao sair do bloco, o ficheiro fecha e descarrega as amostras pendentes.
                    print("\nStopped by user.")
    except serial.SerialException as error:
        parser.error(f"Could not open/read {args.port}: {error}")

    print(f"\nSaved {len(timestamps)} valid samples to {path} ({n_invalid} invalid lines)")
    if len(timestamps) >= 2:
        dt_s = [(b - a) * 1e-6 for a, b in zip(timestamps, timestamps[1:]) if b > a]
        if dt_s:
            print(f"Median sampling rate: {1.0 / statistics.median(dt_s):.1f} Hz")
            print(f"Maximum sampling gap: {max(dt_s) * 1000:.1f} ms")
        print(f"Average |accelerometer|: {statistics.mean(accel_norms_g):.3f} g")
    if not timestamps:
        print("No samples: check board firmware, COM port, baud rate and Serial Monitor.")


if __name__ == "__main__":
    main()
