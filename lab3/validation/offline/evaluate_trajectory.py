"""Reconstrução experimental A, B e C da Task 6, com a calibração do cubo."""

import json

import numpy as np

from src.imu import intervals
from src.trajectory import recorded_inputs, recorded_trajectory
from validation.common import experimental_metrics, save_csv


def evaluate_recorded(root, folder):
    """Avalia todos os movimentos registados, com as mesmas pausas para B e C."""
    cal = json.loads((root / "data/processed/calibration_cube.json").read_text())
    if not np.all(np.asarray(cal.get("gyroscope_gain", 1.)) == 1):
        raise ValueError("A reconstrução requer os ganhos nominais da calibração do cubo")
    folder.mkdir(parents=True, exist_ok=True)
    metrics, pauses, segments, initialization = [], [], [], []
    for file in sorted((root / "data/new").glob("2[0-4]_*.csv")):
        name = file.name
        record, candidates, stops, accepted, beginning, mean_force = recorded_inputs(file, cal)
        t = record["t"]
        reasons = {(i, j): reason for i, j, reason in accepted}
        for i, j in intervals(candidates):
            pauses.append(dict(file=name, start_s=t[i], end_s=t[j-1],
                               decision=reasons.get((i, j), "candidate; velocity uncertain")))

        # A referência experimental é a norma do deslocamento final. Os
        # ensaios de retorno têm referência zero. Os outros gestos ficam sem
        # referência métrica porque não medimos a sua posição continuamente.
        reference_distance = .30 if name.startswith("20_") else None
        if name.startswith("21_") or name in ("23_punch_01.csv", "23_punch_02.csv"):
            reference_distance = 0.
        estimate, a, paths = recorded_trajectory(record, cal, stops, mean_force)
        for method, path in paths.items():
            row = experimental_metrics(name, method, t, path, reference_distance, record)
            metrics.append(row)
            initialization.append(dict(**row, initialization="initial_mean" if mean_force is not None else "fallback",
                                       initial_samples=int(beginning.sum()) if mean_force is not None else 1,
                                       initial_roll_deg=np.rad2deg(estimate["angles"][0, 0]),
                                       initial_pitch_deg=np.rad2deg(estimate["angles"][0, 1])))

        # A última velocidade prevista antes de cada reset é o resíduo que
        # o método C distribui pelo segmento. Conservamos este diagnóstico.
        for (_, end, _), (begin, _, _) in zip(accepted[:-1], accepted[1:]):
            i, j = end-1, begin
            residual = paths["B"][0][j-1] + (a[j-1]+a[j])*(t[j]-t[j-1])/2
            segments.append(dict(file=name, start_s=t[i], end_s=t[j], duration_s=t[j]-t[i],
                                 vx_residual_m_s=residual[0], vy_residual_m_s=residual[1],
                                 vz_residual_m_s=residual[2], speed_residual_m_s=np.linalg.norm(residual),
                                 acc_alerts=int(record["sat_acc"][i:j+1].sum()),
                                 gyro_alerts=int(record["sat_gyro"][i:j+1].sum())))
    save_csv(folder / "experiments.csv", metrics)
    save_csv(folder / "pauses.csv", pauses)
    save_csv(folder / "segments.csv", segments)
    save_csv(folder / "initialization.csv", initialization)
