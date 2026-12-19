"""Command line for six-face calibration."""

import argparse
import json
from pathlib import Path

import numpy as np
from src.imu import calibrate


def main():
    """Calcula a calibração original e guarda ou verifica os parâmetros."""
    parser = argparse.ArgumentParser(description="Calibracao estatica de IMU de 6 eixos")

    # Pasta onde se encontram as gravações originais.
    parser.add_argument("--data-dir", type=Path, default=Path("data/raw"))

    # Destino dos parâmetros para serem reutilizados pelas Tasks 3–5.
    parser.add_argument("--output", type=Path, default=Path("data/processed/calibration.json"))
    parser.add_argument("--verify", action="store_true",
                        help="Compara com o JSON indicado em --output, sem o regravar")
    args = parser.parse_args()

    try:
        results, gyro_std, faces = calibrate(args.data_dir)
    except ValueError as err:
        parser.error(str(err))

    print("\nCALIBRACAO ESTATICA (valores experimentais)")
    for i, axis in enumerate("xyz"):
        bias = results["accelerometer_bias_mg"][i]
        gain = results["accelerometer_gain"][i]
        gyro_bias = results["gyroscope_bias_dps"][i]
        print(f"  Acel {axis}: bias={bias:+.3f} mg, ganho={gain:.6f}")
        print(f"  Gyro  {axis}: bias={gyro_bias:+.4f} deg/s")
    print("  Gyro std [deg/s]:", np.round(gyro_std, 5))
    print("\nControlo das 6 faces (vetores medidos, mg):")
    for filename, corrected, err in faces:
        print(f"  {filename:20s} corrigido={np.round(corrected, 1)} mg; erro={err:.1f} mg")
        if err > 250:
            print("    AVISO: grande diferenca; conferir orientacao e fixacao da IMU")

    # A verificação repete o cálculo e compara os parâmetros guardados.
    # As tolerâncias destinam-se aos valores numéricos em ponto flutuante.
    if args.verify:
        try:
            saved = json.loads(args.output.read_text(encoding="utf-8"))
            for key, value in results.items():
                other = saved[key]
                same = (
                    np.shape(other) == np.shape(value)
                    and np.allclose(other, value, rtol=1e-10, atol=1e-12)
                ) if key.endswith(("_mg", "_gain", "_dps", "_m2_s4", "_rad2_s2")) else other == value
                if not same:
                    raise ValueError(f"Divergencia na chave {key}")
        except (OSError, ValueError, TypeError, KeyError) as err:
            parser.error(f"{args.output}: {err}")
        print(f"Verificado: {args.output}")
        return

    # Cria a pasta de destino, se ainda não existir.
    args.output.parent.mkdir(parents=True, exist_ok=True)

    # Escreve JSON com indentação para leitura humana e por outros programas.
    args.output.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nGuardado em {args.output}")


# Permite executar este módulo isoladamente ou através de lab.py.
if __name__ == "__main__":
    main()
