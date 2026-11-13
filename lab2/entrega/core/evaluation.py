"""Evaluate the selected Lite 6 swing and export evidence for Lab 2.

Generate Cartesian pose requests along the selected trajectory and acquire
read-only inverse-kinematics solutions from the UFACTORY controller (Task 4).
Reconstruct the returned poses with independent forward kinematics, quantify
position/orientation errors and identify discontinuities in joint solutions.
Also compare recorded physical swing feedback with the reference trajectory
(Task 3), and export numerical results and report figures. This module does
not issue robot motion commands. SI units unless otherwise specified.
"""

from core.kinematics import Kinematics, LAB, LIMITS, pose_error, transform, validate_transform
from core.trajectory import load, selected_reference
from robot.safety import (
    MOTION_KEYS,
    SOURCE_DOCKER,
    SOURCE_REAL,
    SOURCE_SIM,
    config_hash,
    connect_real,
    preflight,
    sdk_joints,
    sdk_pose,
    snapshot,
    utc_now,
    validate_config,
)
from datetime import datetime
from datetime import timezone
from importlib.metadata import version
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from pathlib import Path
import csv
import hashlib
import json
import matplotlib
import matplotlib.pyplot as plt
import numpy as np

# Save a new JSON without overwriting existing
def write_new(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")

def destination(label, suffix=".json"):
    # Use UTC timestamps to distinguish separate verification runs.
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S-%fZ")
    return LAB / "results/task4" / f"{label}-{stamp}{suffix}"

# Sample the full reference trajectory to generate controller IK targets.
def selected_requests(count=201, active_tcp=None):
    """Sample the CURRENT selected tool path; never read historical pose requests."""
    reference, identity = selected_reference()
    _, curve = reference
    if not isinstance(count, int) or not 101 <= count <= 10001:
        raise ValueError("Use 101..10001 uniformly distributed IK samples")
    # Retain phase knots in addition to uniformly distributed samples.
    times = np.unique(np.r_[np.linspace(0, curve.duration, count), curve.times])
    kin = Kinematics("mjcf")
    tool = transform(p=[0, 0, 0.0811])
    # Preserve the actual controller TCP, which may differ from the simulation tool.
    active = tool if active_tcp is None else validate_transform(active_tcp)
    return dict(
        schema_version=1,
        source="REFERENCE_POSES_ONLY",
        units="m,rad,s",
        frame="world",
        reference=identity,
        duration_s=curve.duration,
        T_flange_tcp_simulation=tool.tolist(),
        T_flange_tcp_active=active.tolist(),
        pose_model="Independent pinned-MJCF FK of the selected joint reference",
        samples=[
            dict(
                index=i,
                t_s=float(t),
                T_world_tcp=(kin.fk(curve.at(t), False) @ active).tolist(),
                T_world_tool_model=kin.fk(curve.at(t)).tolist(),
            )
            for i, t in enumerate(times)
        ],
    )

# Reject IK records inconsistent with the selected trajectory or TCP.
def verify_selected_record(record):
    """Reject stale requests or data relabelled as the current reference."""
    (swing, curve), identity = selected_reference()
    requests = record["requests"]
    # Match both trajectory hashes before interpreting recorded IK solutions.
    if any(
        (
            requests.get("reference", {}).get(key) != identity[key]
            for key in ("reference_sha256", "trajectory_manifest_sha256")
        )
    ):
        raise ValueError("IK record does not identify the CURRENT selected trajectory")
    samples = validate_requests(requests)
    t = np.array([s["t_s"] for s in samples])
    # Require full swing coverage and sufficiently dense time sampling.
    if (
        abs(t[0]) > 1e-10
        or abs(t[-1] - curve.duration) > 1e-10
        or np.diff(t).max() > curve.duration / 100 + 1e-10
    ):
        raise ValueError(
            "IK requests must cover the full current trajectory with at least 101 distributed poses"
        )
    kin = Kinematics("mjcf")
    active = validate_transform(requests["T_flange_tcp_active"])
    if not np.allclose(active, record["configuration"]["T_flange_tcp"], atol=1e-12, rtol=0):
        raise ValueError("IK request TCP differs from the measured acquisition configuration")
    # Recreate each requested pose from the selected reference itself.
    for row in samples:
        q = curve.at(row["t_s"])
        if not np.allclose(
            row["T_world_tcp"], kin.fk(q, False) @ active, atol=1e-12, rtol=0
        ) or not np.allclose(row["T_world_tool_model"], kin.fk(q), atol=1e-12, rtol=0):
            raise ValueError("IK target differs from the selected Cartesian pose")
    return identity

# Reconstruct the selected tool pose with independent nominal DH kinematics.
def export_current_analysis(record, output):
    """Retain the established DH analysis and also reconstruct the virtual tool."""
    identity = verify_selected_record(record)
    result = export_ik_analysis(record, output)
    analysis = analyze_ik(record)
    wanted = {
        s["index"]: np.asarray(s["T_world_tool_model"]) for s in record["requests"]["samples"]
    }
    base = np.asarray(record["configuration"]["T_world_base"])
    kin = Kinematics("nominal")
    tool = transform(p=[0, 0, 0.0811])
    # Evaluate the model tool site separately from the active controller TCP.
    errors = [
        pose_error(base @ kin.fk(r["q_rad"], False) @ tool, wanted[r["index"]])
        for r in analysis["rows"]
    ]
    tool_result = dict(
        reference=identity,
        source=record["source"],
        scope="Independent nominal-DH reconstruction of the selected 81.1 mm model tool site",
        requested=analysis["requested_count"],
        reconstructed=len(errors),
        failed=analysis["failed"],
        missing=analysis["missing_indices"],
        branch_jump_indices=analysis["branch_jump_indices"],
    )
    # Summarize translational and rotational reconstruction errors separately.
    if errors:
        errors = np.asarray(errors)
        tool_result.update(
            position_error_m=summary(np.linalg.norm(errors[:, :3], axis=1)),
            orientation_error_rad=summary(np.linalg.norm(errors[:, 3:], axis=1)),
        )
    write_new(Path(output) / "selected_tool_analysis.json", tool_result)
    return result

# Detect joint-branch jumps and export continuity plots.
def export_ik_continuity(record, output):
    """Show actual SDK branch selection, without unwrapping or reseeding it."""
    rows = [r for r in record["records"] if r.get("q_rad") is not None]
    t = np.array([r["t_s"] for r in rows])
    q = np.array([r["q_rad"] for r in rows])
    reference = np.array([r["q_reference_rad"] for r in rows])
    jumps = []
    # Distinguish genuine branch changes from equivalent 2π representations.
    for i, delta in enumerate(np.diff(q, axis=0), 1):
        if np.max(abs(delta)) > 0.3:
            wrapped = (delta + np.pi) % (2 * np.pi) - np.pi
            jumps.append(
                dict(
                    index=rows[i]["index"],
                    reference_t_s=float(t[i]),
                    delta_deg=np.rad2deg(delta).tolist(),
                    maximum_wrapped_delta_deg=float(np.rad2deg(abs(wrapped).max())),
                    periodic_wrap_only=bool(abs(wrapped).max() <= 0.3),
                )
            )
    result = dict(
        source=record["source"],
        jumps=jumps,
        hardware_qualified=False,
        options=record["ik_options"],
        interpretation="Independent IK queries need not choose a continuous joint branch. These answers are analysis evidence and are not used to command the swing.",
    )
    write_new(Path(output) / "continuity.json", result)
    # Overlay the six returned IK joint sequences on the selected reference.
    fig = Figure(figsize=(10, 8), layout="constrained")
    FigureCanvasAgg(fig)
    for j, ax in enumerate(fig.subplots(3, 2).flat):
        if rows:
            ax.plot(t, np.rad2deg(reference[:, j]), label="Selected reference")
            ax.plot(t, np.rad2deg(q[:, j]), ".", markersize=2, label="Docker IK")
        else:
            ax.text(0.5, 0.5, "No valid SDK IK solutions", ha="center", transform=ax.transAxes)
        ax.set(xlabel="Reference time (s)", ylabel=f"J{j + 1} (deg)")
    if rows:
        fig.axes[0].legend()
    fig.suptitle("Actual Docker IK: default branch selection; no motion")
    fig.savefig(Path(output) / "joints.png", dpi=160)
    return result

# Compare recorded physical joint feedback with the approved swing.
def analyze_execution(path, output):
    from robot.controller import ScaledReference
    from robot.controller import assess_fluidity
    from robot.controller import command_digest
    from robot.controller import project_trace

    raw = Path(path).read_bytes()
    rows = [json.loads(line) for line in raw.decode("utf-8-sig").splitlines() if line]
    modes = {r.get("test_mode") for r in rows}
    # Reject simulated data presented as physical measurements.
    if not rows or modes not in ({"HARDWARE_MOTION"}, {"ASSIGNED_CONTROLLER"}):
        raise ValueError(
            "Only a hardware-mode execution journal is accepted; simulation fixtures are not physical evidence"
        )
    # Recover the unique command plan associated with the execution journal.
    plans = [r["plan"] for r in rows if r.get("outcome") == "continuous_plan"]
    if len(plans) != 1:
        raise ValueError("Exactly one recorded continuous plan is required")
    plan = plans[0]
    (swing, curve), identity = selected_reference()
    # Verify the reference and the exact queue digest against the saved plan.
    if (
        plan.get("reference_sha256") != identity["reference_sha256"]
        or plan.get("golf_candidate_manifest_sha256") != identity["trajectory_manifest_sha256"]
        or command_digest(plan) != plan["command_sha256"]
    ):
        raise ValueError("Log belongs to another reference or has an inconsistent command plan")
    samples = [r for r in rows if r.get("outcome") == "continuous_feedback"]
    if modes == {"ASSIGNED_CONTROLLER"} and any(
        (r.get("joint_quantity") != "ACTUAL_JOINT_READ_IS_REAL_TRUE" for r in samples)
    ):
        raise ValueError("Assigned-controller targets alone are not physical evidence")
    if len(samples) < 3:
        raise ValueError("At least three genuine feedback samples are needed")
    t = np.array([r["swing_time_s"] for r in samples])
    q = np.array([r["q_measured_rad"] for r in samples])
    if np.any(np.diff(t) <= 0) or not np.isfinite(q).all():
        raise ValueError("Invalid measured timing or joints")
    # Time-align the mathematical trajectory to the planned controller duration.
    reference = ScaledReference(curve, plan["target_swing_duration_s"])
    target = reference.at(np.clip(t, 0, reference.duration))
    kin = Kinematics("mjcf")
    # Cartesian deviations are reconstructed by FK, not directly measured.
    errors = np.array(
        [pose_error(kin.fk(actual), kin.fk(wanted)) for actual, wanted in zip(q, target)]
    )
    # Measure geometric path deviation independently of timing errors.
    points = np.array([plan["address_rad"], *[r["target_rad"] for r in plan["commands"]]])
    distance, progress = project_trace(q, points)
    # Assess continuity from feedback samples and check for a completion event.
    fluidity = assess_fluidity(t, q)
    completed = any((r.get("outcome") == "completed_continuous_swing" for r in rows))
    result = dict(
        source="PHYSICAL_LOG_OFFLINE_COMPARISON",
        reference=identity,
        input_sha256=hashlib.sha256(raw).hexdigest(),
        samples=len(samples),
        completed_event_present=completed,
        measured_last_swing_time_s=float(t[-1]),
        controller_target_duration_s=reference.duration,
        simulation_duration_s=curve.duration,
        maximum_time_aligned_joint_error_rad=float(abs(q - target).max()),
        maximum_reference_path_distance_rad=float(distance.max()),
        maximum_model_reconstructed_position_error_m=float(
            np.linalg.norm(errors[:, :3], axis=1).max()
        ),
        maximum_model_reconstructed_orientation_error_rad=float(
            np.linalg.norm(errors[:, 3:], axis=1).max()
        ),
        fluidity=fluidity,
        faults=[
            r for r in rows if r.get("outcome") in ("failed", "STOP_FAILED_USE_PHYSICAL_ESTOP")
        ],
        scope="Received controller joints and host timing; Cartesian errors are model reconstructions, not independent physical metrology. Reference holds its final pose after the configured target duration.",
    )
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output / "comparison.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    # Export measured joints and time-aligned targets for independent inspection.
    with (output / "feedback.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "swing_time_s",
                "state",
                "mode",
                "error_code",
                "warning_code",
                "queue_count",
                "q_rad",
                "q_reference_rad",
                "path_distance_rad",
                "path_progress",
            ]
        )
        for row, actual, wanted, d, progress_i in zip(samples, q, target, distance, progress):
            writer.writerow(
                [
                    row["swing_time_s"],
                    row["state"],
                    row["mode"],
                    row["error_code"],
                    row["warning_code"],
                    row["queue_count"],
                    json.dumps(actual.tolist()),
                    json.dumps(wanted.tolist()),
                    d,
                    progress_i,
                ]
            )
    # Plot joint tracking and model-reconstructed Cartesian position error.
    matplotlib.use("Agg")
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    ax[0].plot(t, np.rad2deg(q))
    ax[0].plot(t, np.rad2deg(target), "--", alpha=0.5)
    ax[0].set_ylabel("Joints (deg); dashed reference")
    ax[1].plot(t, 1000 * np.linalg.norm(errors[:, :3], axis=1))
    ax[1].set_ylabel("Model tool position error (mm)")
    ax[1].set_xlabel("Host receive swing time (s)")
    fig.tight_layout()
    fig.savefig(output / "comparison.png", dpi=150)
    plt.close(fig)
    return {k: v for k, v in result.items() if k not in ("faults", "reference")}


# Compute acceleration along the instantaneous TCP motion direction.
def tangential_acceleration(kin, q, qd, qdd):
    q, qd, qdd = [np.asarray(a, dtype=float) for a in (q, qd, qdd)]
    if (
        q.ndim != 2
        or q.shape[1] != 6
        or q.shape != qd.shape
        or (q.shape != qdd.shape)
        or (not np.isfinite(np.r_[q, qd, qdd]).all())
    ):
        raise ValueError("Finite matching six-joint position, velocity and acceleration required")
    # TCP velocity is J(q)qdot; acceleration also includes Jdot(q)qdot
    h = 0.0001
    v = np.array([kin.jacobian(a)[:3] @ b for a, b in zip(q, qd)])
    acc = np.array(
        [
            kin.jacobian(a)[:3] @ c
            + (kin.jacobian(a + h * b)[:3] - kin.jacobian(a - h * b)[:3]) / (2 * h) @ b
            for a, b, c in zip(q, qd, qdd)
        ]
    )
    # Project acceleration onto the instantaneous direction of motion
    return np.sum(v * acc, axis=1) / np.maximum(np.linalg.norm(v, axis=1), 1e-10)

# Check whether tangential acceleration stays above a selected threshold
def assess_positive_acceleration(values, minimum, tolerance=2e-05):
    a = np.asarray(values, dtype=float)
    if minimum <= 0 or len(a) < 2 or (not np.isfinite(a).all()):
        raise ValueError("A positive floor and finite acceleration samples required")
    # Report raw samples and the fraction that violate the acceleration floor.
    return dict(
        passed=bool(a.min() >= minimum - tolerance),
        minimum_required_m_s2=float(minimum),
        minimum_observed_m_s2=float(a.min()),
        fraction_below_floor=float(np.mean(a < minimum - tolerance)),
        tolerance_m_s2=tolerance,
        filtered=False,
    )


# Validate the timing, coordinate frame and poses of IK requests
def validate_requests(requests):
    if requests.get("units") != "m,rad,s" or requests.get("frame") != "world":
        raise ValueError("Requests must use SI units in world coordinates")
    samples = requests.get("samples", [])
    if len(samples) < 101:
        raise ValueError("At least 101 full-trajectory requests required by this workflow")
    t = np.array([s["t_s"] for s in samples])
    if not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError("Invalid request timestamps")
    # Every target must be a valid homogeneous rigid-body transform.
    for s in samples:
        validate_transform(s["T_world_tcp"])
    return samples


# Task 4: query built-in controller IK without issuing motion commands.
def acquire_controller_ik(requests, config=None, execute=False, factory=None):
    samples = validate_requests(requests)
    # Dry-run mode reports workload without connecting to a controller.
    if not execute:
        return {
            "source": "ACQUISITION_DRY_RUN",
            "connected": False,
            "requested_count": len(samples),
            "hardware_results_available": False,
        }
    validate_config(config)
    # Keep motion permissions out of the read-only IK acquisition record.
    base = {k: v for k, v in config.items() if k not in MOTION_KEYS}
    arm = (factory or connect_real)(config)
    rows = []
    metadata = {
        "schema_version": 1,
        "source": SOURCE_REAL,
        "configuration": base,
        "configuration_sha256": config_hash(base),
        "units": "m,rad,s",
        "requests": requests,
        "records": rows,
        "started_utc": utc_now(),
        "sdk_version": version("xarm-python-sdk"),
        "test_mode": "READ_ONLY_IK",
    }
    try:
        metadata["controller"] = preflight(arm, config)
        # Convert each world-frame TCP target to the frame expected by SDK IK.
        B = np.asarray(config["T_world_base"])
        F = np.asarray(config["T_flange_tcp"])
        for sample in samples:
            # Read state before each IK query
            measured = snapshot(arm)
            if measured["error_code"] or measured["warning_code"] or measured["state"] == 1:
                raise RuntimeError("IK acquisition requires a stationary, fault-free robot")
            target = np.linalg.inv(B) @ np.asarray(sample["T_world_tcp"])
            if config["ik_pose_frame"] == "flange":
                target = target @ np.linalg.inv(F)
            pose = sdk_pose(target)
            # Keep raw SDK responses for traceable reconstruction and failures.
            code, angles = arm.get_inverse_kinematics(
                pose, input_is_radian=True, return_is_radian=True
            )
            row = {
                "index": sample["index"],
                "t_s": sample["t_s"],
                "sdk_requested_pose_mm_rad": pose,
                "status_code": int(code),
                "raw_returned_angles": list(angles) if angles is not None else None,
                "q_rad": None,
                "validation_error": None,
                "timestamp_utc": utc_now(),
                "measured_stationary_state": measured,
            }
            # Accept only valid six-joint solutions within the mechanical limits.
            if code == 0:
                try:
                    q = sdk_joints(angles)
                    if np.any(q < LIMITS[:, 0]) or np.any(q > LIMITS[:, 1]):
                        raise ValueError("Joint limits violated")
                    row["q_rad"] = q.tolist()
                except ValueError as exc:
                    row["validation_error"] = str(exc)
            rows.append(row)
        metadata["complete"] = True
        metadata["completed_utc"] = utc_now()
    # Retain the partial acquisition record if communication or validation fails.
    except BaseException as exc:
        metadata["acquisition_error"] = str(exc)
        metadata["complete"] = False
        exc.acquisition_record = metadata
        raise
    finally:
        arm.disconnect()
    return metadata

# Recompute the requested poses with independent FK and quantify IK errors.
def analyze_ik(record):
    source = record.get("source")
    if source not in (SOURCE_REAL, SOURCE_SIM, SOURCE_DOCKER):
        raise ValueError("Unrecognized provenance")
    if record.get("units") != "m,rad,s":
        raise ValueError("Record units must be explicit SI")
    requests = {s["index"]: s for s in validate_requests(record["requests"])}
    if len(requests) != len(record["requests"]["samples"]):
        raise ValueError("Duplicate requested indices")
    # Independent reconstruction uses nominal DH
    c = record["configuration"]
    B = validate_transform(c["T_world_base"])
    F = validate_transform(c["T_flange_tcp"])
    kin = Kinematics("nominal")
    rows = []
    failed = []
    seen = set()
    previous = None
    jumps = []
    # Track failed queries, missing samples and joint-branch discontinuities.
    for r in sorted(record["records"], key=lambda r: r["t_s"]):
        idx = r["index"]
        if idx not in requests or idx in seen:
            raise ValueError("Invalid/duplicate result index")
        if not np.isfinite(r["t_s"]) or abs(r["t_s"] - requests[idx]["t_s"]) > 1e-10:
            raise ValueError("Result timestamp differs from requested pose")
        seen.add(idx)
        success = (
            r.get("status_code") == 0
            if source in (SOURCE_REAL, SOURCE_DOCKER)
            else r.get("simulation_valid") is True
        )
        if not success or r.get("q_rad") is None:
            failed.append(
                {"index": idx, "code": r.get("status_code"), "reason": r.get("validation_error")}
            )
            continue
        q = sdk_joints(r["q_rad"])
        if np.any(q < LIMITS[:, 0]) or np.any(q > LIMITS[:, 1]):
            failed.append({"index": idx, "code": r.get("status_code"), "reason": "joint_limits"})
            continue
        wanted = np.asarray(requests[idx]["T_world_tcp"])
        # Apply the measured base and TCP transforms to the DH flange pose.
        actual = B @ kin.fk(q, tcp=False) @ F
        error = pose_error(actual, wanted)
        # Flag adjacent IK solutions differing by more than 0.3 rad.
        if previous is not None and abs(q - previous).max() > 0.3:
            jumps.append(idx)
        previous = q
        rows.append(
            {
                "index": idx,
                "t_s": requests[idx]["t_s"],
                "q_rad": q.tolist(),
                "T_reconstructed": actual.tolist(),
                "position_error_vector_m": error[:3].tolist(),
                "orientation_error_vector_rad": error[3:].tolist(),
                "position_error_m": float(np.linalg.norm(error[:3])),
                "orientation_error_rad": float(np.linalg.norm(error[3:])),
            }
        )
    # Preserve missing requests separately from returned but invalid results.
    missing = sorted(set(requests) - seen)
    result = {
        "source": source,
        "fulfills_controller_acquisition": source == SOURCE_REAL,
        "hardware_pending": source != SOURCE_REAL,
        "virtual_controller_acquisition": source == SOURCE_DOCKER,
        "requested_count": len(requests),
        "successful_count": len(rows),
        "failed": failed,
        "missing_indices": missing,
        "branch_jump_indices": jumps,
        "rows": rows,
        "reconstruction": "Manufacturer nominal standard DH, then explicit calibrated/base transforms",
    }
    if rows:
        result["position_error_m"] = summary([r["position_error_m"] for r in rows])
        result["orientation_error_rad"] = summary([r["orientation_error_rad"] for r in rows])
    return result

# Export per-sample IK errors
def export_ik_analysis(record, output):
    """JSON, per-request CSV (including failures) and provenance-labelled plot."""
    matplotlib.use("Agg")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    result = analyze_ik(record)
    (output / "analysis.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    # Index valid and raw records so failed IK requests remain in the CSV.
    good = {r["index"]: r for r in result["rows"]}
    raw = {r["index"]: r for r in record["records"]}
    with (output / "errors.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "source",
                "index",
                "reference_t_s",
                "status_code",
                "position_error_mm",
                "orientation_error_deg",
                "q_rad",
                "validation_error",
            ]
        )
        for request in record["requests"]["samples"]:
            i = request["index"]
            row = good.get(i)
            r = raw.get(i, {})
            writer.writerow(
                [
                    record["source"],
                    i,
                    request["t_s"],
                    r.get("status_code"),
                    row["position_error_m"] * 1000 if row else None,
                    float(np.rad2deg(row["orientation_error_rad"])) if row else None,
                    json.dumps(r.get("q_rad")),
                    r.get("validation_error") or ("missing/failed" if not row else ""),
                ]
            )
    # Plot position and orientation reconstruction errors against swing time.
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 5))
    rows = result["rows"]
    axes[0].plot([r["t_s"] for r in rows], [1000 * r["position_error_m"] for r in rows], ".")
    axes[1].plot(
        [r["t_s"] for r in rows], [np.rad2deg(r["orientation_error_rad"]) for r in rows], "."
    )
    axes[0].set_ylabel("Position error (mm)")
    axes[1].set_ylabel("Orientation error (deg)")
    axes[1].set_xlabel("Task 2 reference time (s)")
    fig.suptitle(
        f"{record['source']}: {len(rows)}/{result['requested_count']} valid reconstructions"
    )
    fig.tight_layout()
    fig.savefig(output / "errors.png", dpi=160)
    plt.close(fig)
    return {
        "source": record["source"],
        "successful": len(rows),
        "requested": result["requested_count"],
        "output": str(output),
    }

# Report descriptive statistics for numerical error metrics.
def summary(values):
    a = np.asarray(values, dtype=float)
    if not a.size or not np.isfinite(a).all():
        raise ValueError("Metrics require nonempty finite data")
    return {
        "mean": float(a.mean()),
        "rms": float(np.sqrt(np.mean(a * a))),
        "max": float(a.max()),
        "p95": float(np.percentile(a, 95)),
    }

from matplotlib.widgets import Slider, Button
# Allow camera adjustment and manual export of report-ready views.
def enable_interactive_export(fig, name, out):
    """Keep the chosen camera and export a separate report image on key s."""
    spatial = [a for a in fig.axes if hasattr(a, "elev")]
    if spatial:
        ax = spatial[0]

        def rotate_mode(event=None):
            toolbar = fig.canvas.manager.toolbar
            mode = ax.get_navigate_mode()
            if mode == "PAN":
                toolbar.pan()
            elif mode == "ZOOM":
                toolbar.zoom()
            ax.mouse_init(rotate_btn=[1, 3], pan_btn=2, zoom_btn=[])

        rotate_mode()
        # Provide separate azimuth/elevation controls for the 3D figure.
        controls = plt.figure(figsize=(6.4, 2.5))
        controls.canvas.manager.set_window_title("Camera 3D - change the viewing angle here")
        azimuth = Slider(
            controls.add_axes([0.19, 0.64, 0.73, 0.1]), "Azimuth", -180, 180, valinit=ax.azim
        )
        elevation = Slider(
            controls.add_axes([0.19, 0.39, 0.73, 0.1]), "Elevation", -90, 90, valinit=ax.elev
        )
        rotate = Button(controls.add_axes([0.29, 0.08, 0.48, 0.16]), "Enable mouse rotation")

        def change_angle(value):
            ax.view_init(elev=elevation.val, azim=azimuth.val, roll=0)
            fig.canvas.draw_idle()

        azimuth.on_changed(change_angle)
        elevation.on_changed(change_angle)
        rotate.on_clicked(rotate_mode)
        controls._camera_widgets = (azimuth, elevation, rotate)
    fig.canvas.manager.set_window_title(
        name + " | mouse: rotate/pan/zoom | s: export custom PDF + PNG"
    )

    # Pressing "s" preserves both the rendered view and camera parameters.
    def export_view(event):
        if event.key != "s":
            return
        target = out / (name + "-custom")
        for extension in ("png", "pdf"):
            fig.savefig(target.with_suffix("." + extension), dpi=220)
        camera = [
            dict(
                elev=float(a.elev),
                azim=float(a.azim),
                roll=float(a.roll),
                xlim=list(a.get_xlim()),
                ylim=list(a.get_ylim()),
                zlim=list(a.get_zlim()),
            )
            for a in fig.axes
            if hasattr(a, "elev")
        ]
        if camera:
            target.with_suffix(".json").write_text(
                json.dumps(camera, indent=2) + "\n", encoding="utf-8"
            )
        print("Saved: " + str(target) + ".pdf / .png", flush=True)

    fig.canvas.mpl_connect("key_press_event", export_view)


# Plot the selected swing trajectory, gripper orientation and velocity.
def view_figures(interactive=True, elev=23.0, azim=-57.0, output=None):
    from types import SimpleNamespace
    from matplotlib.collections import LineCollection
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    from scipy.spatial.transform import Rotation
    import matplotlib

    matplotlib.use("TkAgg" if interactive else "Agg", force=True)
    import matplotlib.pyplot as plt

    if interactive:
        matplotlib.rcParams["keymap.save"] = ["ctrl+s"]
    ARGS = SimpleNamespace(interactive=interactive, elev=elev, azim=azim)
    out = Path(output) if output is not None else LAB / "results/task2/figures"
    out.mkdir(parents=True, exist_ok=True)
    swing, curve, _ = load(LAB / "data")
    strike_dir = LAB / "results/task2"
    # Use the saved simulation result to locate the ball and contact phase.
    strike = json.loads((strike_dir / "summary.json").read_bytes())
    dynamics = np.load(strike_dir / "reference-dynamics.npz")
    swing.ball = np.array(strike["ball_center_m"])

    def ball_at(t):
        return np.array(
            [np.interp(t, dynamics["t_s"], dynamics["ball_xyz_m"][:, j]) for j in range(3)]
        )

    # Use denser sampling for static report exports
    times = np.unique(
        np.r_[np.linspace(0, curve.duration, 401 if ARGS.interactive else 1601), curve.times]
    )
    q, qd = [curve.at(times, order) for order in (0, 1)]
    qdd = None if ARGS.interactive else curve.at(times, 2)
    flange = Kinematics("mjcf", tcp_offset=[0, 0, 0])
    gripper = Kinematics("mjcf")
    # Reconstruct gripper poses from sampled joint configurations.
    transforms = np.array([gripper.fk(row) for row in q])
    positions = transforms[:, :3, 3]
    active_positions = np.array([flange.fk(row)[:3, 3] for row in q])
    # Compare the flange and virtual gripper-point speeds using their Jacobians.
    speed = np.array([np.linalg.norm(flange.jacobian(a)[:3] @ b) for a, b in zip(q, qd)])
    tip_speed = np.array([np.linalg.norm(gripper.jacobian(a)[:3] @ b) for a, b in zip(q, qd)])
    angular_speed = np.array([np.linalg.norm(gripper.jacobian(a)[3:] @ b) for a, b in zip(q, qd)])
    # Choose consistent quaternion signs for continuous orientation plots.
    quaternion = Rotation.from_matrix(transforms[:, :3, :3]).as_quat()
    for i in range(1, len(quaternion)):
        if quaternion[i - 1] @ quaternion[i] < 0:
            quaternion[i] *= -1
    # Identify the key swing phases for labels and highlighted intervals.
    top = float(curve.clock(curve.path.times[curve.path.phase_indices["top"]]) - curve.origin)
    passage = strike["reference"]["first_contact_s"]
    mid = (top + passage) / 2
    key_times = [0.0, top, mid, passage, curve.duration]
    key_names = ["Address", "Top", "Downswing", "Passage", "Finish"]

    def save(fig, name):
        if ARGS.interactive:
            enable_interactive_export(fig, name, out)
            return
        for extension in ("png", "pdf"):
            fig.savefig(out / (name + "." + extension), dpi=180)
        plt.close(fig)

    # Encode the gripper-point speed along the 3D trajectory by color.
    fig = plt.figure(figsize=(12, 8), layout="constrained")
    ax = fig.add_subplot(projection="3d")
    segments = np.stack([positions[:-1], positions[1:]], axis=1) * 1000
    collection = Line3DCollection(segments, cmap="viridis", linewidth=2.6)
    collection.set_array(100 * tip_speed[:-1])
    ax.add_collection3d(collection)
    fig.colorbar(collection, ax=ax, shrink=0.65, label="Gripper reference-point speed (cm/s)")
    ax.scatter(*swing.ball * 1000, color="orange", s=65, label="Initial ball position on tee")
    for t, label in zip(key_times, key_names):
        transform = gripper.fk(curve.at(t))
        p = transform[:3, 3] * 1000
        ax.scatter(*p, color="black", s=18)
        offset = np.array(
            [0.0, 0.0, -25.0 if label == "Address" else 20.0 if label == "Passage" else 0.0]
        )
        ax.text(*p + offset, " " + label, fontsize=8)
        # Draw the local tool-frame axes at representative swing configurations.
        for j, color in enumerate(["#c83737", "#32804a", "#365cad"]):
            direction = transform[:3, j] * 35
            ax.quiver(*p, *direction, color=color, arrow_length_ratio=0.2)
    all_p = np.vstack([positions * 1000, swing.ball * 1000])
    ax.auto_scale_xyz(all_p[:, 0], all_p[:, 1], all_p[:, 2])
    span = np.ptp(all_p, axis=0)
    ax.set_box_aspect(np.maximum(span, 1))
    ax.set(
        xlabel="x (mm)",
        ylabel="y (mm)",
        zlabel="z (mm)",
        title="Swing signature: trajectory, speed and gripper orientation",
    )
    ax.view_init(elev=ARGS.elev, azim=ARGS.azim)
    ax.legend(loc="upper left")
    save(fig, "01-trajectory-orientation")
    # Display Cartesian position, quaternion orientation and angular speed.
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True, layout="constrained")
    for j, label in enumerate("xyz"):
        axes[0].plot(times, positions[:, j] * 1000, label=label + " gripper point")
        axes[0].plot(times, active_positions[:, j] * 1000, ls=":", alpha=0.55)
    axes[0].set_ylabel("Position (mm)")
    axes[0].legend(ncol=3)
    for j, label in enumerate(["qx", "qy", "qz", "qw"]):
        axes[1].plot(times, quaternion[:, j], label=label)
    axes[1].set_ylabel("Continuous-sign quaternion")
    axes[1].legend(ncol=4)
    axes[2].plot(times, angular_speed, label="Angular speed norm")
    axes[2].set(xlabel="Analytical reference time (s)", ylabel="Angular speed (rad/s)")
    for ax in axes:
        ax.axvspan(top, passage, color="green", alpha=0.1)
        ax.grid(alpha=0.25)
    fig.suptitle("Selected swing: position and orientation functions")
    save(fig, "02-pose-versus-time")
    if ARGS.interactive:
        print(
            "Rotate figure 01 with the mouse. Press s in either window to export its current view. Custom files are saved under "
            + str(out),
            flush=True,
        )
        plt.show()
        return
