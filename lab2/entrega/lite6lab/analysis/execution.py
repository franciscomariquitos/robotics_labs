r"""
Offline comparison of genuine current-swing feedback and its time reference.

Notas de leitura (PT)
Comparação offline de feedback da execução com a fila e referência atuais. Separa erro no tempo,
distância geométrica à trajetória e fluidez. Poses cartesianas reconstruídas das juntas são
resultados do modelo, não metrologia física independente.
"""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from ..core.kinematics import Kinematics, pose_error
from ..robot.continuous_swing import ScaledReference, assess_fluidity, command_digest, project_trace
from ..robot.selected_swing import selected_reference


def analyze_execution(path, output):
    r"""
    Notas de leitura (PT)
    Lê um diário de movimento e verifica a identidade/digest do plano. Compara juntas medidas no
    tempo, distância à fila e fluidez; conserva falhas e exporta JSON/CSV/gráfico sem se ligar
    ao robô.
    """
    raw = Path(path).read_bytes()
    rows = [json.loads(line) for line in raw.decode("utf-8-sig").splitlines() if line]
    modes = {r.get("test_mode") for r in rows}
    if not rows or modes not in ({"HARDWARE_MOTION"}, {"ASSIGNED_CONTROLLER"}):
        raise ValueError("Only a hardware-mode execution journal is accepted; simulation fixtures are not physical evidence")
    plans = [r["plan"] for r in rows if r.get("outcome") == "continuous_plan"]
    if len(plans) != 1:
        raise ValueError("Exactly one recorded continuous plan is required")
    plan = plans[0]
    (swing, curve), identity = selected_reference()
    if (plan.get("reference_sha256") != identity["reference_sha256"] or
            plan.get("golf_candidate_manifest_sha256") != identity["trajectory_manifest_sha256"] or
            command_digest(plan) != plan["command_sha256"]):
        raise ValueError("Log belongs to another reference or has an inconsistent command plan")
    samples = [r for r in rows if r.get("outcome") == "continuous_feedback"]
    if modes == {"ASSIGNED_CONTROLLER"} and any(
            r.get("joint_quantity") != "ACTUAL_JOINT_READ_IS_REAL_TRUE" for r in samples):
        raise ValueError("Assigned-controller targets alone are not physical evidence")
    if len(samples) < 3:
        raise ValueError("At least three genuine feedback samples are needed")
    t = np.array([r["swing_time_s"] for r in samples])
    q = np.array([r["q_measured_rad"] for r in samples])
    if np.any(np.diff(t) <= 0) or not np.isfinite(q).all():
        raise ValueError("Invalid measured timing or joints")
    reference = ScaledReference(curve, plan["target_swing_duration_s"])
    target = reference.at(np.clip(t, 0, reference.duration))
    kin = Kinematics("mjcf")
    errors = np.array([pose_error(kin.fk(actual), kin.fk(wanted)) for actual, wanted in zip(q, target)])
    points = np.array([plan["address_rad"], *[r["target_rad"] for r in plan["commands"]]])
    distance, progress = project_trace(q, points)
    fluidity = assess_fluidity(t, q)
    completed = any(r.get("outcome") == "completed_continuous_swing" for r in rows)
    result = dict(source="PHYSICAL_LOG_OFFLINE_COMPARISON", reference=identity,
                  input_sha256=hashlib.sha256(raw).hexdigest(), samples=len(samples),
                  completed_event_present=completed, measured_last_swing_time_s=float(t[-1]),
                  controller_target_duration_s=reference.duration, simulation_duration_s=curve.duration,
                  maximum_time_aligned_joint_error_rad=float(abs(q - target).max()),
                  maximum_reference_path_distance_rad=float(distance.max()),
                  maximum_model_reconstructed_position_error_m=float(np.linalg.norm(errors[:, :3], axis=1).max()),
                  maximum_model_reconstructed_orientation_error_rad=float(np.linalg.norm(errors[:, 3:], axis=1).max()),
                  fluidity=fluidity, faults=[r for r in rows if r.get("outcome") in ("failed", "STOP_FAILED_USE_PHYSICAL_ESTOP")],
                  scope="Received controller joints and host timing; Cartesian errors are model reconstructions, not independent physical metrology. Reference holds its final pose after the configured target duration.")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output / "comparison.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    with (output / "feedback.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["swing_time_s", "state", "mode", "error_code", "warning_code", "queue_count",
                         "q_rad", "q_reference_rad", "path_distance_rad", "path_progress"])
        for row, actual, wanted, d, progress_i in zip(samples, q, target, distance, progress):
            writer.writerow([row["swing_time_s"], row["state"], row["mode"], row["error_code"], row["warning_code"],
                             row["queue_count"], json.dumps(actual.tolist()), json.dumps(wanted.tolist()), d, progress_i])
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    ax[0].plot(t, np.rad2deg(q))
    ax[0].plot(t, np.rad2deg(target), "--", alpha=.5)
    ax[0].set_ylabel("Joints (deg); dashed reference")
    ax[1].plot(t, 1000 * np.linalg.norm(errors[:, :3], axis=1))
    ax[1].set_ylabel("Model tool position error (mm)")
    ax[1].set_xlabel("Host receive swing time (s)")
    fig.tight_layout()
    fig.savefig(output / "comparison.png", dpi=150)
    plt.close(fig)
    return {k: v for k, v in result.items() if k not in ("faults", "reference")}
