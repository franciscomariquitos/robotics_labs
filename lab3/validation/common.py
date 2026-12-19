"""Shared table, figure and metric helpers for evaluation."""

import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

def save_figure(fig, target):
    """Guarda um diagnóstico PNG e liberta os recursos da figura."""
    target = Path(target)
    target.parent.mkdir(parents=True, exist_ok=True)
    fig.align_ylabels()
    fig.savefig(target.with_suffix(".png"), dpi=170)
    plt.close(fig)


def save_csv(path, rows):
    """Mantém a sequência dos campos definida pela primeira linha da tabela."""
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def save_json(path, report):
    """Serializa os parâmetros e métricas em JSON legível e com valores finitos."""
    path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def rms(x):
    """Raiz da média dos quadrados, nas mesmas unidades da entrada."""
    return float(np.sqrt(np.mean(np.square(x))))


def experimental_metrics(name, method, t, path, reference_distance, record):
    """Resume uma trajetória e usa referências finais quando estão disponíveis."""
    v, p = path
    distance = np.linalg.norm(p[-1])
    # Nos ensaios de retorno, a origem é a referência do ponto final.
    # Nos restantes, uma distância conhecida só permite avaliar a norma.
    closure = reference_distance == 0.
    return dict(file=name, method=method, duration_s=t[-1]-t[0],
                x_m=p[-1,0], y_m=p[-1,1], z_m=p[-1,2], displacement_m=distance,
                accumulated_distance_m=np.linalg.norm(np.diff(p, axis=0), axis=1).sum(),
                reference_norm_m=reference_distance,
                norm_error_m=None if reference_distance is None else abs(distance-reference_distance),
                closure_error_m=distance if closure else None,
                vector_error_x_m=p[-1,0] if closure else None,
                vector_error_y_m=p[-1,1] if closure else None,
                vector_error_z_m=p[-1,2] if closure else None,
                final_speed_m_s=np.linalg.norm(v[-1]), z_span_m=np.ptp(p[:,2]),
                acc_alerts=int(record["sat_acc"].sum()), gyro_alerts=int(record["sat_gyro"].sum()))


