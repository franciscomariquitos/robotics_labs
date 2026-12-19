"""Compara a calibração diagonal com o ajuste matricial experimental."""

import numpy as np

from src.imu import FACES, read_static
from src.imu import G, MAX_MATRIX_CONDITION, calibrated_acceleration, checked_accelerometer_matrix
from src.attitude import read_task3_record, tilt_degrees
import matplotlib.pyplot as plt
from validation.common import save_figure

HOLDOUT_EXPERIMENTS = {
    "E0": "00_static_z_up.csv",
    "E7": "07_roll_plus_30.csv",
    "E8": "08_roll_minus_30.csv",
    "E9": "09_pitch_plus_30.csv",
    "E10": "10_pitch_minus_30.csv",
}


def fit_full(target_mg, measured_mg):
    """Ajusta as três respostas à aceleração de referência e a uma constante."""
    # Normaliza os preditores para que a coluna do bias tenha escala comparável.
    design = np.column_stack((target_mg / 1000.0, np.ones(len(target_mg))))
    coefficients, _, rank, design_singular = np.linalg.lstsq(design, measured_mg, rcond=None)
    if rank < 4:
        raise ValueError("As orientações de referência não identificam os parâmetros")
    matrix, condition = checked_accelerometer_matrix(coefficients[:3].T / 1000.0)
    singular = np.linalg.svd(matrix, compute_uv=False)
    determinant = float(np.linalg.det(matrix))
    # Usa a faixa de plausibilidade de ganho do modelo diagonal também para
    # os ganhos principais e valores singulares. Exige orientação preservada.
    gains = np.r_[np.diag(matrix), singular]
    if determinant <= 0 or not np.all((gains > 0.7) & (gains < 1.3)):
        raise ValueError("Matriz fisicamente implausível para estas orientações e escala")
    checks = {
        "design_rank": int(rank),
        "normalized_design_condition_2": float(design_singular[0] / design_singular[-1]),
        "matrix_condition_2": float(condition),
        "matrix_condition_2_limit": MAX_MATRIX_CONDITION,
        "determinant": determinant,
        "singular_values": singular.tolist(),
        "max_absolute_off_diagonal": float(np.max(np.abs(matrix - np.diag(np.diag(matrix))))),
        "plausible_gain_interval_open": [0.7, 1.3],
    }
    return matrix, coefficients[3], checks


def angle_difference_deg(values, reference):
    """Diferença angular com respeito à periodicidade das coordenadas."""
    return (values - reference + 180.0) % 360.0 - 180.0


def evaluate(data_dir, diagonal):
    """Compara o ajuste e a resposta dos dois modelos em registos separados."""
    measured = np.stack([read_static(data_dir / name)[0].mean(axis=0) for name, _, _ in FACES])
    target = np.stack([1000.0 * sign * np.eye(3)[axis] for _, axis, sign in FACES])
    matrix, bias, checks = fit_full(target, measured)
    full = {
        "description": "Experimental only: measured_mg = matrix @ ideal_mg + bias_mg",
        "accelerometer_matrix": matrix.tolist(),
        "accelerometer_bias_mg": bias.tolist(),
        "files": [row[0] for row in FACES],
        "fit_window": "Central 80% of each manually positioned recording",
        "checks": checks,
    }

    face_details, face_rms = {}, {}
    # Nas seis faces conhecemos a entrada nominal. O resíduo vetorial
    # mede o ajuste à referência, incluindo os componentes transversais.
    for model, calibration in (("diagonal", diagonal), ("full", full)):
        corrected = calibrated_acceleration(measured, calibration, model) * (1000.0 / G)
        residual = corrected - target
        magnitudes = np.linalg.norm(residual, axis=1)
        face_details[model] = {
            name: {"target_mg": target[i].tolist(), "residual_vector_mg": residual[i].tolist(),
                   "residual_norm_mg": float(magnitudes[i])}
            for i, (name, _, _) in enumerate(FACES)
        }
        face_rms[model] = float(np.sqrt(np.mean(magnitudes ** 2)))

    holdout = {}
    # Nos ensaios fora das faces, a norma de 1 g e a inclinação estimada
    # dão diagnósticos complementares. As poses não são verdade angular.
    for key, filename in HOLDOUT_EXPERIMENTS.items():
        comparison, angles = {}, {}
        for model, calibration in (("diagonal", diagonal), ("full", full)):
            _, acc, valid, _, _ = read_task3_record(data_dir / filename, calibration, model)
            # Só o registo estático usa o recorte central pré-existente.
            cut = int(0.1 * len(acc)) if key == "E0" else 0
            window = slice(cut, len(acc) - cut)
            a, valid = acc[window], valid[window]
            estimate = tilt_degrees(a, valid)
            angles[model] = estimate
            norm_error_mg = 1000.0 * (np.linalg.norm(a[valid], axis=1) / G - 1.0)
            first = estimate[valid][0]
            comparison[model] = {
                "samples_used": int(valid.sum()),
                "invalid_samples": int((~valid).sum()),
                "norm_minus_1g_mean_mg": float(norm_error_mg.mean()),
                "norm_minus_1g_rms_mg": float(np.sqrt(np.mean(norm_error_mg ** 2))),
                "norm_std_mg": float(norm_error_mg.std(ddof=1)),
                "first_valid_roll_pitch_deg": first.tolist(),
                "median_roll_pitch_deg": np.nanmedian(estimate, axis=0).tolist(),
                "last_valid_roll_pitch_deg": estimate[valid][-1].tolist(),
            }
        delta = angle_difference_deg(angles["full"], angles["diagonal"])
        comparison["full_minus_diagonal_roll_pitch_rms_deg"] = np.sqrt(
            np.nanmean(delta ** 2, axis=0)).tolist()
        holdout[key] = {"file": filename, **comparison}

    report = {
        "notes": [
            "Fit residuals use the same six manually positioned faces as the calibration.",
            "E0 uses its central 80%; E7–E10 are evaluated over the full recordings.",
            "Force magnitude is a consistency check, not angular ground truth.",
            "Cross-axis sensor effects and manual positioning errors cannot be isolated.",
            "Roll and pitch are absolute; nominal filenames supply no angle reference.",
        ],
        "matrix_checks": checks,
        "face_residual_rms_mg": face_rms,
        "face_residuals": face_details,
        "holdout": holdout,
    }
    return full, report


def plot_comparison(report, path):
    """Distingue visualmente resíduos de ajuste e erros fora do ajuste."""
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    colors = {"diagonal": "#597283", "full": "#a14000"}
    for model, offset in (("diagonal", -0.19), ("full", 0.19)):
        faces = report["face_residuals"][model]
        values = [row["residual_norm_mg"] for row in faces.values()]
        axes[0].bar(np.arange(len(values)) + offset, values, width=0.38, color=colors[model],
                    label="Diagonal" if model == "diagonal" else "Full matrix (experimental)")
        holdout = report["holdout"]
        values = [row[model]["norm_minus_1g_rms_mg"] for row in holdout.values()]
        axes[1].bar(np.arange(len(values)) + offset, values, width=0.38, color=colors[model])
    axes[0].set(xticks=range(6), xticklabels=["+X", "−X", "+Y", "−Y", "+Z", "−Z"],
                ylabel="Vector residual [mg]", title="Six faces used for fitting")
    axes[1].set(xticks=range(len(holdout)), xticklabels=list(holdout),
                ylabel="RMS deviation from 1 g [mg]", title="Recordings outside the fit")
    axes[0].legend()
    for ax in axes:
        ax.set_axisbelow(True)
        ax.grid(axis="y", alpha=0.25)
    fig.tight_layout()
    save_figure(fig, path)
