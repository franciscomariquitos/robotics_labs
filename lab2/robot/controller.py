"""Plan, validate and execute the selected Lite 6 golf-swing trajectory.

Converts the joint-space reference into native controller commands with blending,
checks approach and swing geometry, and optionally compares recorded controller
interpolation. Manages the stationary preload, continuous motion,
live joint feedback, fault handling and execution logs. Also supports UFACTORY
Studio simulation capture and read-only inverse-kinematics tests via Docker.
Simulation results and controller targets are kept distinct from physical joint
measurements.
"""

from core.evaluation import (
    analyze_ik,
    assess_positive_acceleration,
    export_current_analysis,
    export_ik_continuity,
    selected_requests,
    tangential_acceleration,
    write_new,
)
from core.kinematics import Kinematics, LIMITS, joint_vector, pose_error, transform
from core.simulation import (
    CollisionAudit,
    PreviewLimits,
    audit_reference,
    make_model,
    set_configuration,
)
from core.trajectory import (
    DATA,
    load,
    load_geometry,
    package,
    selected_geometry,
    selected_reference,
)
from robot.safety import (
    CLEARANCE,
    JOINT_ACC,
    JOINT_SPEED,
    SOURCE_DOCKER,
    TCP_SPEED,
    assess,
    checked,
    clearance_margin,
    command_joint_speed,
    connect_readonly,
    diagnostic_only,
    from_sdk_pose,
    inspect_controller,
    live_preflight,
    motors_ready,
    planning_tcp_cap,
    preflight,
    read_value,
    review_binding,
    review_kinematics,
    sdk_joints,
    sdk_pose,
    snapshot,
    utc_now,
    validate_fast_config,
    validate_frame,
    virtual_policy,
)
from contextlib import contextmanager
from importlib.metadata import version
from pathlib import Path
from scipy.spatial import cKDTree
import copy
import hashlib
import ipaddress
import json
import math
import mujoco
import numpy as np
import re
import socket
import struct
import subprocess
import threading
import time

MAX_QUEUE = 384
BLEND_MM = 0.5
TUBE_RAD = 0.01
MAX_DWELL_S = 0.15
HOST = "127.0.0.1"
DIAGNOSTIC_SOURCE = "UFACTORY_STUDIO_SIMULATION_DIAGNOSTIC"
PARTIAL_SOURCE = "UFACTORY_STUDIO_SIMULATION_PARTIAL"
STARTUP_HOLD_S = 12.0
PRELOAD_TIMEOUT_S = 10.0
PRELOAD_STRATEGY = "active_nonmotion_hold_then_owned_pause_v1"


def native_swing_budget(plan):
    """Separate reference phase time from the bounded native execution window.

    The total motion budget already includes approach; reserve one second for
    completion checks. Startup hold remains separately accounted by the executor.
    Legacy minimal fixtures retain their reference-plus-one-second budget."""
    if "hard_execution_budget_s" not in plan:
        return float(plan["target_swing_duration_s"]) + 1.0
    approach = float(plan["approach_audit"]["ideal_duration_s"])
    budget = float(plan["hard_execution_budget_s"]) - approach - 1.0
    if not np.isfinite([approach, budget]).all() or approach < 0 or budget <= 0:
        raise ValueError("Invalid native execution budget after approach reservation")
    return budget

def physical_fast_feedback(arm, config, value):
    """New physical fast profiles monitor actual joints, keeping targets distinct.

    SDK is_real=True silently falls back on old firmware; reject that firmware
    explicitly. Simulated native reviews continue to use controller targets."""
    match = re.search("(\\d+)\\.(\\d+)\\.(\\d+)", config.get("firmware_version", ""))
    if match is None or tuple(map(int, match.groups())) < (1, 9, 110):
        raise ValueError(
            "Fast physical monitoring requires firmware >=1.9.110 for actual joint reads"
        )
    actual = sdk_joints(read_value(arm, "get_servo_angle", is_radian=True, is_real=True))
    return {
        **value,
        "q_controller_target_rad": value["q_measured_rad"],
        "q_measured_rad": actual.tolist(),
        "joint_quantity": "ACTUAL_JOINT_READ_IS_REAL_TRUE",
    }

def require_native_firmware(config):
    """Old SDK dispatch falls back to stopped MoveJoint: reject it explicitly."""
    match = re.search("(\\d+)\\.(\\d+)\\.(\\d+)", config.get("firmware_version", ""))
    if match is None or tuple(map(int, match.groups())) < (1, 5, 20):
        raise ValueError(
            "Native joint blending requires firmware >=1.5.20; stopped fallback is forbidden"
        )

# Scale the reference duration without changing the joint-space geometry.
class ScaledReference:
    def __init__(self, reference, duration):
        self.path = reference
        self.duration = float(duration)
        self.scale = reference.duration / self.duration
        self.times = np.asarray(reference.times) / self.scale

    def at(self, t, derivative=0):
        return self.path.at(np.asarray(t) * self.scale, derivative) * self.scale**derivative


def curve_distance_upper_bound(curve, q):
    """Distance to actual curve points; avoids a chord's inaccurate time phase."""
    curve_points = curve.at(np.unique(np.r_[curve.times, np.linspace(0, curve.duration, 20001)]))
    return float(cKDTree(curve_points).query(q, p=np.inf)[0].max())

# Hash exactly the commands and preload protocol used by the reviewed controller capture.
def command_digest(plan):
    packet = dict(
        address_rad=plan["address_rad"],
        commands=plan["commands"],
        ball_m=plan["ball_m"],
        duration_s=plan["target_swing_duration_s"],
        startup_hold_s=plan.get("startup_hold_s"),
        preload_strategy=plan.get("preload_strategy"),
    )
    if "native_phase_criteria" in plan:
        packet["native_phase_criteria"] = plan["native_phase_criteria"]
    return hashlib.sha256(
        json.dumps(packet, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()

# Select command waypoints adaptively to approximate the reference path.
def adaptive_path_times(curve, kin):
    """Keep phase knots; refine only where a joint line loses the selected shape.

    Sampled chord criteria: 0.006 rad per joint, 2 mm at the virtual TCP,
    0.5 degrees orientation."""
    pending = list(zip(curve.times[:-1], curve.times[1:]))
    accepted = []
    maxima = np.zeros(3)
    while pending:
        first, last = pending.pop()
        fractions = np.linspace(0.125, 0.875, 7)
        t = first + (last - first) * fractions
        wanted = curve.at(t)
        line = (
            curve.at(first)[None, :] * (1 - fractions[:, None])
            + curve.at(last)[None, :] * fractions[:, None]
        )
        errors = np.array([pose_error(kin.fk(a), kin.fk(b)) for a, b in zip(line, wanted)])
        values = np.column_stack(
            (
                np.max(abs(line - wanted), axis=1),
                np.linalg.norm(errors[:, :3], axis=1),
                np.linalg.norm(errors[:, 3:], axis=1),
            )
        )
        score = np.max(values / np.array([0.006, 0.002, np.deg2rad(0.5)]), axis=1)
        if score.max() > 1.0:
            if len(pending) + len(accepted) >= 255:
                raise ValueError("Adaptive geometry refinement exceeds the command budget")
            middle = t[int(np.argmax(score))]
            pending.extend(((first, middle), (middle, last)))
        else:
            accepted.append((first, last))
            maxima = np.maximum(maxima, values.max(axis=0))
    times = np.unique(np.asarray(accepted).ravel())
    return (
        times,
        dict(
            maximum_sampled_joint_chord_error_rad=float(maxima[0]),
            maximum_sampled_tcp_chord_error_mm=float(maxima[1] * 1000),
            maximum_sampled_orientation_chord_error_deg=float(np.rad2deg(maxima[2])),
            criteria="Seven interior samples per accepted chord, then full nominal segment collision audit",
        ),
    )


# Build and audit the approach and continuous joint-command sequence.
def build_plan(
    start,
    duration=25.0,
    total_budget=45.0,
    speed=0.65,
    acceleration=1.0,
    tcp_speed=TCP_SPEED,
    reference=None,
    scene=None,
    sampling_nodes=257,
    command_profile="reference",
    blend_mm=0.5,
    minimum_clearance_m=CLEARANCE,
):
    """Audit a time-scaled copy of the approved curve and prepare native commands.

    'passed' concerns the reference and approach. 'execution_ready' additionally
    needs a matching native-controller trace; no stopped swing is substituted."""
    if reference is None:
        reference, _ = load_geometry()
    swing, original = reference
    if command_profile not in (
        "reference",
        "continuous_fast",
        "continuous_fast_adaptive",
        "continuous_smooth_adaptive",
    ):
        raise ValueError("Unknown continuous command profile")
    if not np.isfinite(blend_mm) or not 0.1 <= blend_mm <= 50.0:
        raise ValueError(
            "Blending radius cap must be within 0.1..50 mm; every radius is also bounded by adjacent tracks"
        )
    if command_profile == "reference" and blend_mm != BLEND_MM:
        raise ValueError("The preserved reference profile uses its original 0.5 mm blend cap")
    if (
        isinstance(sampling_nodes, bool)
        or not isinstance(sampling_nodes, int)
        or (not 33 <= sampling_nodes <= 257)
    ):
        raise ValueError("Sampling nodes must be an integer within 33..257")
    if (
        not np.isfinite([duration, total_budget]).all()
        or not 20 <= duration <= 30
        or (not 20 <= total_budget <= 120)
    ):
        raise ValueError(
            "Continuous swing duration must be 20..30 s; total motion budget 20..120 s"
        )
    approach_plan = build_approach_plan(
        start,
        duration,
        min(total_budget, 30.0),
        speed,
        acceleration,
        tcp_speed,
        nodes=5,
        reference=reference,
        scene=scene,
        minimum_clearance_m=minimum_clearance_m,
    )
    approach = [row for row in approach_plan["segments"] if row["stage"] == "approach"]
    approach_time = approach_plan["approach_audit"]["ideal_duration_s"]
    target = float(duration)
    failures = [failure for failure in approach_plan["failures"] if failure.startswith("approach:")]
    if approach_time + target + 1.0 > total_budget:
        failures.append("duration_budget")
    curve = ScaledReference(original, max(target, 0.001))
    criteria = PreviewLimits(
        joint_speed=speed,
        acceleration=acceleration,
        tcp_speed=tcp_speed,
        jerk=20.0,
        model_acceleration=6.0,
    )
    metrics = audit_reference(curve, swing.ball, period=0.01, limits=criteria)
    failures.extend(("reference:" + name for name in metrics["failures"]))
    times = np.unique(np.r_[np.linspace(0.0, curve.duration, sampling_nodes), curve.times])
    chord_metrics = None
    if command_profile in ("continuous_fast_adaptive", "continuous_smooth_adaptive"):
        times, chord_metrics = adaptive_path_times(curve, Kinematics("mjcf"))
    q = curve.at(times)
    keep = np.r_[True, np.max(abs(np.diff(q, axis=0)), axis=1) > 1e-08]
    times, q = (times[keep], q[keep])
    kin = Kinematics("mjcf")
    tcp = np.array([kin.fk(qi)[:3, 3] for qi in q])
    commands = []
    polyline_audit = []
    if command_profile != "reference":
        model = make_model(swing.ball)
        data = mujoco.MjData(model)
        collision = CollisionAudit(model)
    for index in range(1, len(times)):
        sample = np.linspace(times[index - 1], times[index], 9)
        peak = float(abs(curve.at(sample, 1)).max())
        radius = -1.0
        if index < len(times) - 1:
            adjacent = (
                min(
                    np.linalg.norm(tcp[index] - tcp[index - 1]),
                    np.linalg.norm(tcp[index + 1] - tcp[index]),
                )
                * 1000
            )
            radius = min(blend_mm, adjacent * (0.45 if command_profile != "reference" else 0.25))
            if radius <= 1e-06:
                failures.append("degenerate_blend_track")
        command_speed = min(speed, max(0.01, peak))
        if command_profile != "reference":
            audit = _audit_segment(
                q[index - 1],
                q[index],
                model,
                data,
                collision,
                kin,
                speed,
                acceleration,
                tcp_speed,
                minimum_clearance_m,
            )
            polyline_audit.append(audit)
            failures.extend(("polyline:" + name for name in audit["failures"]))
            command_speed = audit["speed_rad_s"]
        commands.append(
            dict(
                target_rad=q[index].tolist(),
                source_time_s=float(times[index]),
                speed_rad_s=command_speed,
                acceleration_rad_s2=float(acceleration),
                radius_mm=float(radius),
            )
        )
    if command_profile == "continuous_smooth_adaptive":
        for row in commands:
            row["speed_rad_s"] *= 0.6
            row["acceleration_rad_s2"] *= 0.6
    if not 2 <= len(commands) <= MAX_QUEUE:
        failures.append("queue_capacity")
    result = dict(
        schema_version=1,
        mode="MODE0_BUFFERED_CONTINUOUS_SWING",
        connected=False,
        source="APPROVED_SIMULATION_REFERENCE",
        passed=not failures,
        failures=sorted(set(failures)),
        execution_ready=False,
        native_geometry_verified=False,
        fluidity_required=True,
        start_rad=joint_vector(start).tolist(),
        address_rad=q[0].tolist(),
        final_rad=q[-1].tolist(),
        ball_m=np.asarray(swing.ball).tolist(),
        approach_segments=approach,
        approach_audit=approach_plan["approach_audit"],
        approach_route=approach_plan["approach_route"],
        direct_approach_audit=approach_plan["direct_approach_audit"],
        commands=commands,
        requested_swing_duration_s=float(duration),
        target_swing_duration_s=curve.duration,
        ideal_total_duration_s=approach_time + curve.duration,
        hard_execution_budget_s=float(total_budget),
        reference_audit=metrics,
        queue_capacity=MAX_QUEUE,
        fully_preloaded_before_start=True,
        intermediate_settling_waits=0,
        intermediate_stop_commands=0,
        exact_controller_time_law=False,
        hardware_qualified=False,
        preload_timeout_s=PRELOAD_TIMEOUT_S,
        startup_hold_s=STARTUP_HOLD_S,
        preload_strategy=PRELOAD_STRATEGY,
        execution_budget_excludes_stationary_preload=True,
        scope="Native positive-radius joint blending. Controller timing and blended geometry differ from the mathematical reference; a matching controller trace is required before hardware use.",
    )
    if command_profile != "reference":
        result.update(
            command_profile=command_profile,
            blend_cap_mm=float(blend_mm),
            sampling_nodes=sampling_nodes,
            nominal_polyline_audit=polyline_audit,
            adaptive_chord_metrics=chord_metrics,
            timing_policy="Local reviewed joint/TCP velocity ceilings; native acceleration-limited timing. source_time_s retains path phase only; no intermediate stop commands.",
        )
    if command_profile == "continuous_smooth_adaptive":
        result.update(
            smooth_speed_policy=dict(
                local_velocity_fraction=0.6,
                local_acceleration_fraction=0.6,
                blend_fraction_of_adjacent_tcp_tracks=0.45,
                scope="Reduced local joint/TCP ceilings; native motion must be independently reviewed",
            ),
            timing_policy="60 percent of each audited line velocity and acceleration ceiling, with native positive-radius blending. source_time_s retains phase only; measured speed ripple and dynamics must be reviewed separately from standstill detection.",
        )
    result["command_sha256"] = command_digest(result)
    return result


# Project measured joints onto the reviewed path to evaluate progress.
def project_trace(q, points):
    """Distance and monotone path coordinate on a six-dimensional polyline."""
    points, q = (np.asarray(points), np.atleast_2d(q))
    delta = np.diff(points, axis=0)
    lengths = np.sum(delta * delta, axis=1)
    distances, progress = ([], [])
    for chunk in np.array_split(q, max(1, int(np.ceil(len(q) / 128)))):
        offset = chunk[:, None, :] - points[None, :-1, :]
        fraction = np.clip(np.sum(offset * delta, axis=2) / np.maximum(lengths, 1e-20), 0, 1)
        residual = offset - fraction[..., None] * delta
        square = np.sum(residual * residual, axis=2)
        best = np.argmin(square, axis=1)
        rows = np.arange(len(chunk))
        distances.extend(np.sqrt(square[rows, best]))
        progress.extend((best + fraction[rows, best]) / (len(points) - 1))
    return (np.array(distances), np.array(progress))


def check_feedback_against_review(
    value, points, reviewed_q=None, review_source=None, *, actual_path_diagnostic=False
):
    """Compare like quantities; actual path distance can be diagnostic with live geometry."""
    measured = joint_vector(value["q_measured_rad"])
    distance, progress = project_trace(measured, points)
    if distance[0] > TUBE_RAD and (not actual_path_diagnostic):
        raise RuntimeError("Measured motion left the reviewed reference tube")
    result = dict(
        path_progress=float(progress[0]),
        actual_reference_distance_rad=float(distance[0]),
        actual_reference_tube_passed=bool(distance[0] <= TUBE_RAD),
        actual_reference_tube_diagnostic_only=actual_path_diagnostic,
        native_comparison_quantity=None,
        native_reference_distance_rad=None,
    )
    if reviewed_q is None:
        return result
    compare = measured
    quantity = "q_measured_rad"
    if (
        review_source == "UFACTORY_STUDIO_SIMULATION"
        and value.get("joint_quantity") == "ACTUAL_JOINT_READ_IS_REAL_TRUE"
    ):
        compare = joint_vector(value.get("q_controller_target_rad"))
        quantity = "q_controller_target_rad"
    review_distance, _ = project_trace(compare, reviewed_q)
    if review_distance[0] > 0.002:
        raise RuntimeError(
            "Native interpolation mismatch for "
            + quantity
            + ": "
            + str(float(review_distance[0]))
            + " rad"
        )
    result.update(
        native_comparison_quantity=quantity,
        native_reference_distance_rad=float(review_distance[0]),
    )
    return result


# Check interpolated actual-joint samples for model collisions.
def check_actual_geometry(first, last, scene, minimum_clearance_m):
    """Check observed actual positions and swept interpolants independently of targets."""
    minimum_clearance_m = clearance_margin(minimum_clearance_m)
    model, data, collision = scene
    first, last = (joint_vector(first), joint_vector(last))
    gap = 0.5
    for qi in np.linspace(first, last, max(2, int(np.ceil(abs(last - first).max() / 0.002)) + 1)):
        if np.minimum(qi - LIMITS[:, 0], LIMITS[:, 1] - qi).min() < np.deg2rad(5):
            raise RuntimeError("Actual joints violate the reviewed joint margin")
        set_configuration(model, data, qi)
        current, _, contacts = collision.measure(data)
        gap = min(gap, float(current))
        if current < minimum_clearance_m or contacts:
            raise RuntimeError("Actual motion fails model clearance/contact checks")
    return gap


# Detect sustained pauses in the measured swing.
def assess_fluidity(t, q):
    """Reject sustained interior standstill; endpoint ramps are excluded.

    This sampled acceptance check does not prove continuous-time behavior.
    A velocity reversal with no dwell is permitted."""
    t, q = (np.asarray(t, dtype=float), np.asarray(q, dtype=float))
    if (
        t.ndim != 1
        or q.shape != (len(t), 6)
        or len(t) < 3
        or (not np.isfinite(t).all())
        or (not np.isfinite(q).all())
        or np.any(np.diff(t) <= 0)
    ):
        raise ValueError(
            "Fluidity requires finite, strictly increasing timestamps and six measured joints"
        )
    dt = np.diff(t)
    pace = np.linalg.norm(np.diff(q, axis=0) / dt[:, None], axis=1)
    elapsed = t[-1] - t[0]
    midpoint = (t[1:] + t[:-1]) / 2 - t[0]
    interior = (midpoint >= 0.05 * elapsed) & (midpoint <= 0.95 * elapsed)
    longest = running = 0.0
    for step, slow in zip(dt, (pace < 0.005) & interior):
        running = running + step if slow else 0.0
        longest = max(longest, running)
    return dict(
        passed=bool(longest < MAX_DWELL_S and dt.max() <= 0.1),
        maximum_interior_dwell_s=float(longest),
        maximum_sample_gap_s=float(dt.max()),
        dwell_limit_s=MAX_DWELL_S,
        joint_speed_norm_threshold_rad_s=0.005,
        scope="Sampled standstill detection; excludes the first/last 5 percent and permits instantaneous reversals",
    )


# Validate saved native interpolation before sending the selected queue.
# Validate native controller feedback against the exact command plan.
def load_review(path, plan, config):
    """Validate the actual native interpolation, not another interpolating model.

    The caller supplies a controller/Studio export with t_s and q_rad. This
    function cannot authenticate a hand-labelled file; provenance is recorded."""
    if config:
        require_native_firmware(config)
    raw = Path(path).read_bytes()
    review = json.loads(raw)
    acceleration_diagnostic = diagnostic_only(review, config or {})
    transient_targets = virtual_policy(review, config or {})
    binding = review_binding(config) if config else None
    if binding is not None and review.get("active_tcp_binding") != binding:
        raise ValueError(
            "Native review must bind the current TCP, payload, frames and speed limits"
        )
    if review.get("source") not in ("UFACTORY_STUDIO_SIMULATION", "PHYSICAL_CONTROLLER_FEEDBACK"):
        raise ValueError(
            "A native controller/Studio trace is required; MuJoCo is not native blending evidence"
        )
    if review.get("command_sha256") != plan["command_sha256"]:
        raise ValueError("Native trace belongs to different commands, timing or blending radii")
    if (
        not config
        or review.get("robot_serial") != config["robot_serial"]
        or review.get("firmware_version") != config["firmware_version"]
    ):
        raise ValueError(
            "Native trace identity/firmware must match the reviewed controller configuration"
        )
    t, q = (np.asarray(review["t_s"], dtype=float), np.asarray(review["q_rad"], dtype=float))
    fluidity = assess_fluidity(t, q)
    if len(t) < 101 or np.diff(t).max() > 0.02 + 1e-09 or (not fluidity["passed"]):
        raise ValueError("Native trace has insufficient coverage or intermediate standstill")
    if t[-1] - t[0] > native_swing_budget(plan):
        raise ValueError("Measured native duration does not fit the execution budget")
    if max(abs(q[0] - plan["address_rad"]).max(), abs(q[-1] - plan["final_rad"]).max()) > 0.001:
        raise ValueError("Native trace does not cover both swing endpoints")
    raw_active_peak = 0.0
    if binding is not None:
        prefix = "actual" if review["source"] == "PHYSICAL_CONTROLLER_FEEDBACK" else "target"
        qd = np.asarray(review.get(prefix + "_qd_rad_s", []), dtype=float)
        qdd = np.asarray(review.get(prefix + "_qdd_rad_s2", []), dtype=float)
        if (
            qd.shape != q.shape
            or qdd.shape != q.shape
            or (not np.isfinite(qd).all())
            or (not np.isfinite(qdd).all())
        ):
            raise ValueError(
                "Active TCP review requires complete unfiltered native velocities and accelerations"
            )
        kin_active = review_kinematics(config)
        raw_active_peak = max(
            (float(np.linalg.norm(kin_active.jacobian(x)[:3] @ v)) for x, v in zip(q, qd))
        )
        if (
            abs(qd).max() > config["joint_speed_limit_rad_s"] + 0.001
            or (
                not acceleration_diagnostic
                and abs(qdd).max() > config["joint_acc_limit_rad_s2"] + 0.001
            )
            or (not transient_targets and raw_active_peak > config["tcp_speed_limit_m_s"] + 0.001)
        ):
            raise ValueError("Unfiltered native feedback exceeds active TCP or joint limits")
    points = np.array([plan["address_rad"], *[row["target_rad"] for row in plan["commands"]]])
    distance, progress = project_trace(q, points)
    if distance.max() > TUBE_RAD or np.diff(progress).min() < -0.01:
        raise ValueError("Native blending leaves the reviewed reference path or reverses its order")
    if plan.get("command_profile", "reference") != "reference":
        (_, selected), identity = load_geometry()
        if plan.get("experimental_candidate_folder"):
            selected, identity = selected_geometry(plan["experimental_candidate_folder"])
            if identity["golf_candidate_manifest_sha256"] != plan.get(
                "golf_candidate_manifest_sha256"
            ):
                raise ValueError("Experimental geometry package does not match reviewed plan")
        reference_hash = plan.get(
            "reference_sha256", plan.get("reference", {}).get("reference_sha256")
        )
        if reference_hash != identity["reference_sha256"]:
            raise ValueError("Fast native review must identify the selected mathematical curve")
        phase_key = "original_source_s" if plan.get("realism_required") else "source_time_s"
        phase_times = np.r_[0.0, [row[phase_key] for row in plan["commands"]]]
        phase = np.interp(progress, np.linspace(0.0, 1.0, len(points)), phase_times)
        selected_q = selected.at(
            phase
            if plan.get("realism_required")
            else phase / plan["target_swing_duration_s"] * selected.duration
        )
        curve_deviation = float(abs(q - selected_q).max())
        if plan.get("experimental_candidate_folder"):
            curve_deviation = curve_distance_upper_bound(selected, q)
        if curve_deviation > TUBE_RAD:
            raise ValueError("Fast native interpolation leaves the original selected-curve tube")
    golf_review = None
    if plan.get("realism_required"):
        braking_policy = config.get("experimental_downswing_braking_policy", "enforce")
        if braking_policy not in ("enforce", "diagnostic_only"):
            raise ValueError("Unknown experimental downswing braking policy")
        golf_review = native_realism(
            review,
            plan,
            q,
            target_acceleration_diagnostic=acceleration_diagnostic,
            downswing_deceleration_diagnostic=bool(
                plan.get("experimental") and braking_policy == "diagnostic_only"
            ),
        )
    dt = np.diff(t)
    velocity = np.diff(q, axis=0) / dt[:, None]
    acceleration = np.diff(velocity, axis=0) / ((dt[1:] + dt[:-1]) / 2)[:, None]
    if abs(velocity).max() > config["joint_speed_limit_rad_s"] + 0.001:
        raise ValueError(
            "Native trace joint speed "
            + str(float(abs(velocity).max()))
            + " rad/s exceeds configured "
            + str(config["joint_speed_limit_rad_s"])
            + " rad/s"
        )
    if (
        not acceleration_diagnostic
        and abs(acceleration).max() > config["joint_acc_limit_rad_s2"] + 0.001
    ):
        raise ValueError("Native trace exceeds configured joint acceleration")
    m = make_model(plan["ball_m"])
    d = mujoco.MjData(m)
    audit = CollisionAudit(m)
    kin = review_kinematics(config)
    if plan.get("experimental_candidate_folder"):
        if not np.allclose(validate_frame(config), np.eye(4), atol=1e-08, rtol=0):
            raise ValueError("Experimental zero-TCP plan requires the matching configured zero TCP")
        kin = Kinematics("mjcf", tcp_offset=[0.0, 0.0, 0.0])
    gap, contacts, tcp = (0.5, 0, raw_active_peak)
    interval_tcp = []
    for index, (first, last) in enumerate(zip(q[:-1], q[1:])):
        count = max(2, int(np.ceil(abs(last - first).max() / 0.002)) + 1)
        current_tcp = 0.0
        for qi in np.linspace(first, last, count):
            set_configuration(m, d, qi)
            current, _, bad = audit.measure(d)
            gap, contacts = (min(gap, current), contacts + len(bad))
            current_tcp = max(
                current_tcp, float(np.linalg.norm(kin.jacobian(qi)[:3] @ velocity[index]))
            )
        interval_tcp.append(current_tcp)
        tcp = max(tcp, current_tcp)
    transient_report = None
    if transient_targets:
        raw_qd = np.asarray(review.get("target_qd_rad_s"), dtype=float)
        if raw_qd.shape != q.shape or not np.isfinite(raw_qd).all():
            raise ValueError("Complete raw target velocities required")
        raw_tcp = np.array([np.linalg.norm(kin.jacobian(qi)[:3] @ v) for qi, v in zip(q, raw_qd)])
        transient_report = dict(
            raw_targets=assess(t, raw_tcp, config["tcp_speed_limit_m_s"]),
            position_derived=assess(
                t[:-1], np.asarray(interval_tcp), config["tcp_speed_limit_m_s"]
            ),
        )
        if not all((row["passed"] for row in transient_report.values())):
            raise ValueError("Sustained virtual TCP speed excess: " + str(transient_report))
    margin = float(np.minimum(q - LIMITS[:, 0], LIMITS[:, 1] - q).min())
    required_clearance = clearance_margin(config.get("minimum_clearance_m", 0.008))
    if (
        gap < required_clearance
        or contacts
        or margin < np.deg2rad(5)
        or (not transient_targets and tcp > config["tcp_speed_limit_m_s"] + 0.001)
    ):
        raise ValueError("Native trace fails clearance, contact, joint margin or TCP speed checks")
    return (
        dict(
            source=review["source"],
            sha256=hashlib.sha256(raw).hexdigest(),
            command_sha256=plan["command_sha256"],
            native_geometry_verified=True,
            simulation_target_acceleration_diagnostic_only=acceleration_diagnostic,
            physical_acceleration_verified=review["source"] == "PHYSICAL_CONTROLLER_FEEDBACK",
            clearance_criterion_m=required_clearance,
            joint_speed_acceptance_limit_rad_s=config["joint_speed_limit_rad_s"],
            virtual_target_tcp_transients=transient_report,
            required_controller_tcp_cap_m_s=(
                config["tcp_speed_limit_m_s"] if transient_report is not None else tcp
            ),
            max_position_derived_joint_acceleration_rad_s2=float(abs(acceleration).max()),
            fluidity=fluidity,
            golf_realism=golf_review,
            minimum_clearance_m=float(gap),
            max_tcp_speed_m_s=tcp,
            max_reference_deviation_rad=float(distance.max()),
            samples=len(t),
        ),
        (t, q),
    )


def check_terminal_feedback(value, queue, final, elapsed, settle_since):
    """Allow one second for actual joints after an empty queue reaches its final target."""
    error = float(abs(joint_vector(value["q_measured_rad"]) - joint_vector(final)).max())
    if value["state"] != 2 or error <= 0.001:
        return settle_since
    target = value.get("q_controller_target_rad")
    if (
        queue == 0
        and target is not None
        and (abs(joint_vector(target) - joint_vector(final)).max() <= 0.001)
    ):
        settle_since = elapsed if settle_since is None else settle_since
        if elapsed - settle_since >= 1.0:
            raise RuntimeError(
                "Final actual joints did not settle within 1 s: maximum error "
                + str(error)
                + " rad"
            )
        return settle_since
    if elapsed > 0.1:
        raise RuntimeError("Intermediate standstill: mandatory continuous swing was not achieved")
    if queue == 0:
        raise RuntimeError("Swing queue drained before the final pose")
    return settle_since


def authorize_motion(serial, journal):
    """Record the explicit run action without an interactive prompt."""
    journal.write("motion_authorized", robot_serial=serial, authorization="explicit_cli_run")


# Real execution preserves the audited approach and monitors actual joint readback
# Task 3: execute the approved joint queue on the Lite 6
def execute(
    arm,
    config,
    journal,
    duration=25.0,
    total_budget=45.0,
    enable=False,
    clock=time.perf_counter,
    sleep=time.sleep,
    reference=None,
    reference_metadata=None,
    review_path=None,
    command_profile="reference",
    blend_mm=0.5,
    sampling_nodes=257,
    trajectory_folder=None,
):
    """Approach, pause while stationary, preload, verify the full queue, resume once.

    State 0 is used only to resume this invocation's own deliberate pause after
    a fault-free recheck. An existing pause/stop/fault is never recovered."""
    validate_fast_config(config)
    require_native_firmware(config)
    core = getattr(arm, "arm", None)
    if core is not None and (core._check_is_pause or core._check_cmdnum_limit):
        raise ValueError("Use the guarded nonblocking SDK connector for paused-queue admission")
    # Obtain the current joint state and build the plan from that start.
    initial = snapshot(arm)
    if command_profile != "reference":
        initial = physical_fast_feedback(arm, config, initial)
    profile_options = (
        dict(command_profile=command_profile, blend_mm=blend_mm, sampling_nodes=sampling_nodes)
        if command_profile != "reference" or blend_mm != 0.5 or sampling_nodes != 257
        else {}
    )
    if trajectory_folder is not None:
        plan = native_plan(
            initial["q_measured_rad"],
            duration,
            total_budget,
            command_joint_speed(config),
            config["joint_acc_limit_rad_s2"],
            planning_tcp_cap(config),
            folder=trajectory_folder,
            minimum_clearance_m=config.get("minimum_clearance_m", 0.008),
        )
    else:
        plan = build_plan(
            initial["q_measured_rad"],
            duration,
            total_budget,
            command_joint_speed(config),
            config["joint_acc_limit_rad_s2"],
            planning_tcp_cap(config),
            reference=reference,
            minimum_clearance_m=config.get("minimum_clearance_m", 0.008),
            **profile_options,
        )
    if reference_metadata:
        plan.update(reference_metadata)
    # Require a valid plan and live preflight; a prior native review is optional.
    journal.write("continuous_plan", plan=plan)
    if not plan["passed"]:
        raise ValueError("Continuous plan rejected: " + ", ".join(plan["failures"]))
    native_review, trace = (
        load_review(review_path, plan, config) if review_path is not None else (None, None)
    )
    plan.update(
        execution_ready=True,
        native_geometry_verified=native_review is not None,
        native_review=native_review,
    )
    maximum_speed = max(
        (row["speed_rad_s"] for row in [*plan["approach_segments"], *plan["commands"]])
    )
    maximum_tcp = max(
        plan["reference_audit"]["max_tcp_speed_m_s"],
        plan["approach_audit"]["tcp_speed_bound_m_s"],
        (
            native_review.get("required_controller_tcp_cap_m_s", native_review["max_tcp_speed_m_s"])
            if native_review is not None else config["tcp_speed_limit_m_s"]
        ),
    )
    info = live_preflight(arm, config, plan["start_rad"], maximum_speed, maximum_tcp)
    journal.base["firmware_version"] = info["firmware_version"]
    actual_scene = None
    if command_profile != "reference":
        actual_model = make_model(plan["ball_m"])
        actual_scene = (actual_model, mujoco.MjData(actual_model), CollisionAudit(actual_model))
    actual_path_policy = config.get("actual_path_tube_policy", "enforce")
    if actual_path_policy not in ("enforce", "diagnostic_with_live_geometry"):
        raise ValueError("Unknown actual path tube policy")
    actual_path_diagnostic = actual_path_policy == "diagnostic_with_live_geometry"
    if actual_path_diagnostic and actual_scene is None:
        raise ValueError("Diagnostic actual path distance requires live actual geometry checks")
    print(
        json.dumps(
            dict(
                robot=info["robot_serial"],
                mode="CONTINUOUS BUFFERED JOINT BLENDING",
                approach_route=plan["approach_route"],
                approach_targets_deg=[
                    np.rad2deg(row["target_rad"]).tolist() for row in plan["approach_segments"]
                ],
                preloaded_swing_commands=len(plan["commands"]),
                intermediate_settling_waits=0,
                native_review_sha256=native_review["sha256"] if native_review is not None else None,
            ),
            indent=2,
        )
    )
    authorize_motion(info["robot_serial"], journal)
    live_preflight(arm, config, plan["start_rad"], maximum_speed, maximum_tcp)
    active = completed = False
    began = clock()
    deadline = began + total_budget

    def state(expected_states):
        if clock() >= deadline:
            raise TimeoutError("Continuous swing execution budget exceeded")
        value = snapshot(arm)
        if command_profile != "reference":
            value = physical_fast_feedback(arm, config, value)
        if (
            value["mode"] != 0
            or value["state"] not in expected_states
            or value["error_code"]
            or value["warning_code"]
        ):
            journal.write(
                "controller_state_rejected", **value, expected_states=list(expected_states)
            )
            raise RuntimeError(
                f"Fault or unexpected controller feedback: mode={value['mode']}, state={value['state']}, error={value['error_code']}, warning={value['warning_code']}, expected_states={expected_states}; no automatic recovery"
            )
        return value

    def at_pose(value, target):
        return np.max(abs(np.array(value["q_measured_rad"]) - target)) <= 0.001

    try:
        if enable:
            active = True
            checked(arm.motion_enable(enable=True), "motion_enable")
        if not motors_ready(arm):
            raise RuntimeError("Motors must already be ready")
        # Move to the swing address using separately verified approach segments.
        previous = np.array(plan["start_rad"])
        for row in plan["approach_segments"]:
            value = state((2,))
            if not at_pose(value, previous) or read_value(arm, "get_cmdnum") != 0:
                raise RuntimeError("Start or queue changed before approach")
            active = True
            target = np.array(row["target_rad"])
            checked(
                arm.set_servo_angle(
                    angle=target.tolist(),
                    is_radian=True,
                    relative=False,
                    speed=row["speed_rad_s"],
                    mvacc=row["acceleration_rad_s2"],
                    radius=-1,
                    wait=False,
                ),
                "approach",
            )
            settled = 0
            while settled < 2:
                value = state((1, 2))
                measured = np.array(value["q_measured_rad"])
                if np.any(measured < np.minimum(previous, target) - 0.005) or np.any(
                    measured > np.maximum(previous, target) + 0.005
                ):
                    raise RuntimeError("Approach left its audited joint envelope")
                settled = (
                    settled + 1
                    if value["state"] == 2
                    and at_pose(value, target)
                    and (read_value(arm, "get_cmdnum") == 0)
                    else 0
                )
                journal.write("approach_feedback", **value, duration_s=clock() - began)
                sleep(0.02)
            previous = target
        value = state((2,))
        if not at_pose(value, plan["address_rad"]) or read_value(arm, "get_cmdnum") != 0:
            raise RuntimeError("Address must be settled before preloading the continuous swing")
        # Hold position and preload the entire joint queue before resuming.
        active = True
        preload_began, motion_deadline = (clock(), deadline)
        deadline = preload_began + plan["preload_timeout_s"]
        hold_began = begin_preload(arm, plan, journal, state, clock, sleep)
        for index, row in enumerate(plan["commands"]):
            value = state((3,))
            if not at_pose(value, plan["address_rad"]) or read_value(arm, "get_cmdnum") != index:
                raise RuntimeError("Controller moved or did not retain the complete paused queue")
            checked(
                arm.set_servo_angle(
                    angle=row["target_rad"],
                    is_radian=True,
                    relative=False,
                    speed=row["speed_rad_s"],
                    mvacc=row["acceleration_rad_s2"],
                    radius=row["radius_mm"],
                    wait=False,
                ),
                "queue blended joint target",
            )
            journal.write("swing_command_buffered", index=index, **row)
        value = state((3,))
        if not at_pose(value, plan["address_rad"]) or read_value(arm, "get_cmdnum") != len(
            plan["commands"]
        ):
            raise RuntimeError("Complete swing queue was not acknowledged; refusing to start")
        journal.write("whole_swing_preloaded", commands=len(plan["commands"]))
        preload_duration = clock() - preload_began
        deadline = motion_deadline + plan["startup_hold_s"]
        journal.write("stationary_preload_completed", duration_s=preload_duration)
        check_resume_deadline(hold_began, clock)
        checked(arm.set_state(0), "resume our fully buffered, fault-free swing")
        wait_for_motion_window(
            arm, plan, journal, state, hold_began, clock, sleep, allow_resume_transition=True
        )
        # Monitor actual joints, safety conditions and completion.
        swing_began = clock()
        samples_t, samples_q = ([], [])
        settled = 0
        points = np.array([plan["address_rad"], *[row["target_rad"] for row in plan["commands"]]])
        previous_actual = np.array(plan["address_rad"])
        final_settle_since = None
        while settled < 2:
            value = state((1, 2))
            measured = np.array(value["q_measured_rad"])
            queue = read_value(arm, "get_cmdnum")
            try:
                actual_gap = None
                if actual_scene is not None:
                    actual_gap = check_actual_geometry(
                        previous_actual,
                        measured,
                        actual_scene,
                        config.get("minimum_clearance_m", 0.008),
                    )
                feedback_checks = check_feedback_against_review(
                    value,
                    points,
                    trace[1] if trace is not None else None,
                    native_review["source"] if native_review is not None else None,
                    actual_path_diagnostic=actual_path_diagnostic,
                )
                if actual_gap is not None:
                    feedback_checks["actual_minimum_model_clearance_m"] = actual_gap
            except (ValueError, RuntimeError) as exc:
                journal.write(
                    "continuous_feedback_rejected",
                    **value,
                    error=str(exc),
                    swing_time_s=clock() - swing_began,
                    queue_count=queue,
                )
                raise
            previous_actual = measured
            elapsed = clock() - swing_began
            try:
                previous_settle_since = final_settle_since
                final_settle_since = check_terminal_feedback(
                    value, queue, plan["final_rad"], elapsed, final_settle_since
                )
                if previous_settle_since is None and final_settle_since is not None:
                    journal.write(
                        "final_actual_settling",
                        **value,
                        queue_count=queue,
                        swing_time_s=elapsed,
                        settling_timeout_s=1.0,
                    )
            except RuntimeError as exc:
                journal.write(
                    "continuous_feedback_rejected",
                    **value,
                    error=str(exc),
                    swing_time_s=elapsed,
                    queue_count=queue,
                )
                raise
            samples_t.append(elapsed)
            samples_q.append(measured)
            journal.write(
                "continuous_feedback",
                **value,
                duration_s=clock() - began,
                swing_time_s=elapsed,
                queue_count=queue,
                **feedback_checks,
            )
            settled = (
                settled + 1
                if value["state"] == 2 and queue == 0 and at_pose(value, plan["final_rad"])
                else 0
            )
            sleep(0.02)
        # Accept only executions meeting the measured fluidity criterion.
        acceptance = assess_fluidity(samples_t, samples_q)
        journal.write("fluidity_acceptance", **acceptance)
        if not acceptance["passed"]:
            raise RuntimeError("Measured swing failed the mandatory fluidity acceptance check")
        completed = True
        plan.update(measured_fluidity=acceptance, measured_swing_duration_s=clock() - swing_began)
        journal.write(
            "completed_continuous_swing",
            duration_s=clock() - began,
            final_q_rad=samples_q[-1].tolist(),
            measured_fluidity=acceptance,
        )
        return plan
    except BaseException as exc:
        journal.write("failed", error=str(exc) or type(exc).__name__, duration_s=clock() - began)
        raise
    # Request a software stop if an active execution fails
    finally:
        if active and (not completed):
            try:
                checked(arm.set_state(4), "abort and discard incomplete queue")
                journal.write("software_stop_requested")
            except BaseException as exc:
                journal.write("STOP_FAILED_USE_PHYSICAL_ESTOP", error=str(exc))
                raise RuntimeError("Software stop failed; use physical E-stop") from exc


# Docker utilities below are for isolated virtual-controller tests.
def docker_command(*args):
    result = subprocess.run(
        ["docker", *args], capture_output=True, text=True, encoding="utf-8", timeout=20, check=True
    )
    return result.stdout


def validate_docker_proof(info, processes):
    """Fail closed before any socket connection when Docker isolation differs."""
    if not info.get("State", {}).get("Running"):
        raise RuntimeError("Virtual controller container is not running")
    host = info.get("HostConfig", {})
    if host.get("NetworkMode") in ("host", "container") or str(
        host.get("NetworkMode", "")
    ).startswith("container:"):
        raise RuntimeError("An isolated Docker bridge network is required")
    if (
        host.get("Privileged")
        or host.get("Devices")
        or host.get("DeviceRequests")
        or info.get("Mounts")
    ):
        raise RuntimeError("Virtual test container must have no privileges, devices or host mounts")
    image = info.get("Config", {}).get("Image", "")
    if image.split(":")[0] != "danielwang123321/uf-ubuntu-docker":
        raise RuntimeError("Unexpected virtual controller image")
    ports = info.get("NetworkSettings", {}).get("Ports", {})
    for port in ("502/tcp", "30002/tcp", "18333/tcp"):
        bindings = ports.get(port)
        if bindings != [{"HostIp": HOST, "HostPort": port.split("/")[0]}]:
            raise RuntimeError(
                "Required Docker port must be bound exclusively to loopback: " + port
            )
    if any((b["HostIp"] != HOST for bindings in ports.values() if bindings for b in bindings)):
        raise RuntimeError("All published virtual controller ports must be loopback-only")
    executables = re.findall("xarm\\d+-type\\d+-controller", processes)
    if not executables or set(executables) != {"xarm6-type9-controller"}:
        raise RuntimeError("Docker must run the Lite 6 (6 9) executable exclusively")
    return dict(
        environment="docker_virtual",
        host=HOST,
        container_id=info["Id"],
        image_id=info["Image"],
        image=image,
        ports=ports,
        processes=processes,
        observed_utc=utc_now(),
        physical_motion=False,
    )


def prove_docker(container="uf_software"):
    if not re.fullmatch("[A-Za-z0-9][A-Za-z0-9_.-]*", container):
        raise ValueError("Use a Docker container name, not an address or options")
    info = json.loads(docker_command("inspect", "--type", "container", container))[0]
    return validate_docker_proof(info, docker_command("top", container))

def start_docker(container="uf_software"):
    """Start the existing container/controller once; never pull/create or restart a live controller."""
    if not re.fullmatch("[A-Za-z0-9][A-Za-z0-9_.-]*", container):
        raise ValueError("Invalid container name")
    info = json.loads(docker_command("inspect", "--type", "container", container))[0]
    candidate = dict(info, State=dict(info["State"], Running=True))
    if not info["State"]["Running"]:
        candidate["NetworkSettings"] = dict(Ports=info["HostConfig"]["PortBindings"])
    validate_docker_proof(candidate, "xarm6-type9-controller")
    if not info["State"]["Running"]:
        docker_command("start", container)
    processes = docker_command("top", container)
    if re.search("xarm\\d+-type\\d+-controller", processes):
        return prove_docker(container)
    docker_command("exec", "-d", container, "/xarm_scripts/xarm_start.sh", "6", "9")
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        processes = docker_command("top", container)
        if "xarm6-type9-controller" in processes:
            return prove_docker(container)
        time.sleep(0.25)
    raise TimeoutError("Docker Lite 6 controller did not start within 20 seconds")


class DockerSession:
    def __init__(self, arm, container, proof):
        self.arm, self.container, self.proof = (arm, container, proof)
        self.initial = self.verify()
        self.config = dict(
            environment="docker_virtual",
            robot_ip=HOST,
            robot_serial=self.initial["robot_serial"],
            firmware_version=self.initial["firmware_version"],
            sdk_version="1.18.4",
            container_id=proof["container_id"],
            image_id=proof["image_id"],
            T_world_base=np.eye(4).tolist(),
            T_flange_tcp=from_sdk_pose(self.initial["tcp_offset_mm_rad"]).tolist(),
            controller_world_offset_mm_rad=self.initial["world_offset_mm_rad"],
            payload_kg=self.initial["payload"][0],
            payload_cog_mm=self.initial["payload"][1],
            joint_speed_limit_rad_s=0.65,
            joint_acc_limit_rad_s2=1.0,
            tcp_speed_limit_m_s=0.5,
            hardware_qualified=False,
        )

    def verify(self):
        if self.arm.arm._port != HOST:
            raise RuntimeError("Docker SDK connection must stay on fixed loopback")
        info = inspect_controller(self.arm)
        if not info["simulation_robot"] or info["axis"] != 6 or info["device_type"] != 9:
            raise RuntimeError("Docker requires simulated Lite 6 feedback")
        if info["mode"] != 0 or info["error_code"] or info["warning_code"]:
            raise RuntimeError(
                "Fault-free mode 0 is required; no automatic fault clearing or mode changes"
            )
        if not np.allclose(info["world_offset_mm_rad"], np.zeros(6), atol=1e-10, rtol=0):
            raise RuntimeError("Nonzero world offset requires separate frame validation")
        active = from_sdk_pose(info["tcp_offset_mm_rad"])
        if not any(
            (
                np.allclose(active, frame, atol=1e-06, rtol=0)
                for frame in (np.eye(4), transform(p=[0, 0, 0.0811]))
            )
        ):
            raise RuntimeError("Unreviewed virtual TCP; not changing it automatically")
        if hasattr(self, "config"):
            preflight(self.arm, self.config)
        return info

    def authorize_capture(self, arm, config):
        if (
            arm is not self.arm
            or config != self.config
            or config.get("environment") != "docker_virtual"
        ):
            raise ValueError(
                "Capture must use this verified Docker connection and observed configuration"
            )
        fresh = prove_docker(self.container)
        if any((fresh[k] != self.proof[k] for k in ("container_id", "image_id", "ports"))):
            raise RuntimeError("Docker endpoint changed since connection")
        info = self.verify()
        if info["state"] != 2 or not motors_ready(arm):
            raise RuntimeError("Docker must confirm standby with motors already enabled")

    def reconnect_before_motion(self, expected_q):
        """Renew a read-only connection after expensive offline planning, before any motion."""
        fresh = prove_docker(self.container)
        if any((fresh[k] != self.proof[k] for k in ("container_id", "image_id", "ports"))):
            raise RuntimeError("Docker identity changed while planning")
        self.arm.disconnect()
        self.arm = connect_readonly(HOST)
        info = self.verify()
        if np.max(abs(np.asarray(info["q_measured_rad"]) - expected_q)) > 0.001:
            raise RuntimeError("Virtual arm moved while planning; the approach must be rebuilt")
        return info


@contextmanager
def connect_docker(container="uf_software"):
    proof = prove_docker(container)
    arm = connect_readonly(HOST)
    session = None
    try:
        session = DockerSession(arm, container, proof)
        yield session
    finally:
        (session.arm if session is not None else arm).disconnect()


def diagnose_docker(session):
    """Read SDK features and independently check base/TCP conventions."""
    arm = session.arm
    before = session.verify()
    q = before["q_measured_rad"]
    active = np.asarray(session.config["T_flange_tcp"])
    kin = Kinematics("nominal")
    probes = {}
    calls = {
        "get_cmdnum": lambda: arm.get_cmdnum(),
        "get_forward_kinematics": lambda: arm.get_forward_kinematics(
            q, input_is_radian=True, return_is_radian=True
        ),
        "get_inverse_kinematics": lambda: arm.get_inverse_kinematics(
            before["tcp_measured_mm_rad"], input_is_radian=True, return_is_radian=True
        ),
        "is_joint_limit": lambda: arm.is_joint_limit(q, is_radian=True),
        "get_reduced_states": lambda: arm.get_reduced_states(is_radian=True),
    }
    for name, call in calls.items():
        try:
            raw = call()
            probes[name] = dict(status_code=int(raw[0]), raw_return=raw, supported=raw[0] == 0)
        except Exception as exc:
            probes[name] = dict(supported=False, error=str(exc))
    error = pose_error(kin.fk(q, False) @ active, from_sdk_pose(before["tcp_measured_mm_rad"]))
    fk = probes["get_forward_kinematics"]
    fk_error = None
    if fk["supported"]:
        fk_error = pose_error(kin.fk(q, False) @ active, from_sdk_pose(fk["raw_return"][1]))
    after = session.verify()
    result = dict(
        source="UFACTORY_DOCKER_VIRTUAL_DIAGNOSTIC",
        docker_proof=session.proof,
        before=before,
        after=after,
        configuration=session.config,
        sdk_read_probes=probes,
        frame_check=dict(
            convention="T_world_base=I; R=Rz(yaw)Ry(pitch)Rx(roll); SDK mm/rad; independent DH metres/radians",
            active_tcp_preserved=True,
            position_error_mm=float(np.linalg.norm(error[:3]) * 1000),
            orientation_error_deg=float(np.rad2deg(np.linalg.norm(error[3:]))),
            sdk_fk_position_error_mm=(
                None if fk_error is None else float(np.linalg.norm(fk_error[:3]) * 1000)
            ),
            sdk_fk_orientation_error_deg=(
                None if fk_error is None else float(np.rad2deg(np.linalg.norm(fk_error[3:])))
            ),
        ),
        stationary=bool(np.max(np.abs(np.asarray(q) - after["q_measured_rad"])) <= 0.001),
        motion_features="Not tested by read-only diagnostics; verified separately by capture feedback",
        hardware_qualified=False,
    )
    result["passed"] = bool(
        result["stationary"]
        and fk["supported"]
        and (result["frame_check"]["position_error_mm"] < 1.0)
        and (result["frame_check"]["orientation_error_deg"] < 0.1)
        and (result["frame_check"]["sdk_fk_position_error_mm"] < 1.0)
        and (result["frame_check"]["sdk_fk_orientation_error_deg"] < 0.1)
    )
    return result


# Task 4: collect read-only IK responses from the verified Docker controller.
def acquire_ik(session, output, count=201):
    """Actual read-only requests to Docker; preserve failures and all returned slots."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    diagnostic = diagnose_docker(session)
    write_new(output / "diagnostic.json", diagnostic)
    if not diagnostic["passed"]:
        raise RuntimeError("Independent frame check failed; refusing IK acquisition")
    requests = selected_requests(count, session.config["T_flange_tcp"])
    (_, curve), _ = selected_reference()
    record = dict(
        schema_version=1,
        source=SOURCE_DOCKER,
        environment="docker_virtual",
        units="m,rad,s",
        docker_proof=session.proof,
        configuration=session.config,
        requests=requests,
        records=[],
        started_utc=utc_now(),
        complete=False,
        physical_motion=False,
        hardware_qualified=False,
        test_mode="READ_ONLY_IK",
        ik_options="No reference joint seed supplied; returned joint limits checked independently. Optional SDK limited/ref_angles controls are firmware-dependent.",
    )
    initial = np.asarray(session.verify()["q_measured_rad"])
    try:
        for sample in requests["samples"]:
            info = session.verify()
            if info["state"] == 1 or np.max(np.abs(initial - info["q_measured_rad"])) > 0.001:
                raise RuntimeError("IK queries require unchanged stationary feedback")
            pose = sdk_pose(sample["T_world_tcp"])
            code, raw = session.arm.get_inverse_kinematics(
                pose, input_is_radian=True, return_is_radian=True
            )
            row = dict(
                index=sample["index"],
                t_s=sample["t_s"],
                timestamp_utc=utc_now(),
                sdk_requested_pose_mm_rad=pose,
                status_code=int(code),
                raw_returned_angles=None if raw is None else list(raw),
                q_rad=None,
                q_reference_rad=curve.at(sample["t_s"]).tolist(),
                validation_error=None,
                measured_stationary_state=info,
            )
            if code == 0:
                try:
                    q = sdk_joints(raw)
                    if np.any(q < LIMITS[:, 0]) or np.any(q > LIMITS[:, 1]):
                        raise ValueError("Returned solution violates Lite 6 joint limits")
                    row["q_rad"] = q.tolist()
                    fk_code, fk_pose = session.arm.get_forward_kinematics(
                        q.tolist(), input_is_radian=True, return_is_radian=True
                    )
                    row["sdk_forward_kinematics"] = dict(
                        status_code=int(fk_code),
                        pose_mm_rad=None if fk_pose is None else list(fk_pose),
                    )
                except ValueError as exc:
                    row["validation_error"] = str(exc)
            record["records"].append(row)
        final = session.verify()
        if np.max(np.abs(initial - final["q_measured_rad"])) > 0.001:
            raise RuntimeError("Stationary feedback changed after the last IK request")
        record.update(complete=True, completed_utc=utc_now(), final_stationary_state=final)
    except BaseException as exc:
        record["acquisition_error"] = str(exc)
        raise
    finally:
        write_new(output / "record.json", record)
    export_current_analysis(record, output / "analysis")
    export_ik_continuity(record, output)
    analysis = analyze_ik(record)
    metrics = dict(
        source=SOURCE_DOCKER,
        requested=analysis["requested_count"],
        successful=analysis["successful_count"],
        success_rate=analysis["successful_count"] / analysis["requested_count"],
        branch_jump_indices=analysis["branch_jump_indices"],
        hardware_qualified=False,
    )
    for name, values in [
        ("position_error_mm", [r["position_error_m"] * 1000 for r in analysis["rows"]]),
        (
            "orientation_error_deg",
            [np.rad2deg(r["orientation_error_rad"]) for r in analysis["rows"]],
        ),
    ]:
        if values:
            metrics[name] = dict(
                mean=float(np.mean(values)),
                median=float(np.median(values)),
                p95=float(np.percentile(values, 95)),
                max=float(np.max(values)),
            )
    write_new(output / "metrics.json", metrics)






















    return metrics

def move_time(distance, speed, acceleration):
    if distance <= 1e-12:
        return 0.0
    return (
        2 * np.sqrt(distance / acceleration)
        if distance <= speed**2 / acceleration
        else distance / speed + speed / acceleration
    )

# Audit each native joint segment for motion and clearance constraints.
def _audit_segment(
    first,
    last,
    model,
    data,
    audit,
    kin,
    speed,
    acceleration,
    tcp_speed,
    minimum_clearance_m=CLEARANCE,
):
    minimum_clearance_m = clearance_margin(minimum_clearance_m)
    delta = last - first
    distance = float(np.max(abs(delta)))
    samples = np.linspace(first, last, max(3, int(np.ceil(distance / 0.002)) + 1))
    minimum, closest, tcp_gain, contacts = (0.5, None, 0.0, 0)
    direction = delta / max(distance, 1e-12)
    for q in samples:
        set_configuration(model, data, q)
        gap, pair, bad = audit.measure(data)
        if gap < minimum:
            minimum, closest = (float(gap), pair)
        contacts += len(bad)
        tcp_gain = max(tcp_gain, float(np.linalg.norm(kin.jacobian(q)[:3] @ direction)))
    speed = min(speed, tcp_speed / max(tcp_gain, 1e-12))
    margin = float(np.min(np.minimum(samples - LIMITS[:, 0], LIMITS[:, 1] - samples)))
    failures = []
    if margin < np.deg2rad(5):
        failures.append("joint_margin")
    if minimum < minimum_clearance_m:
        failures.append("clearance")
    if contacts:
        failures.append("forbidden_contact")
    return dict(
        target_rad=last.tolist(),
        speed_rad_s=float(speed),
        acceleration_rad_s2=float(acceleration),
        ideal_duration_s=float(move_time(distance, speed, acceleration)),
        minimum_clearance_m=minimum,
        closest_pair=closest,
        sample_count=len(samples),
        tcp_speed_bound_m_s=float(speed * tcp_gain),
        failures=failures,
    )

# Plan a collision-checked approach from the current pose to the swing start.
def build_approach_plan(
    start,
    duration=25.0,
    total_budget=30.0,
    speed=0.65,
    acceleration=1.0,
    tcp_speed=TCP_SPEED,
    nodes=9,
    reference=None,
    scene=None,
    minimum_clearance_m=CLEARANCE,
):
    """Plan approach -> address -> swing; fail closed if either path is invalid.

    `duration` is the desired swing duration; approach shares `total_budget`.
    The swing target may shorten to 20 s to leave room for the approach.
    Nothing is sent to hardware. Caller must use fresh feedback for `start`."""
    start = joint_vector(start)
    values = [duration, total_budget, speed, acceleration, tcp_speed]
    if not np.isfinite(values).all() or not 20 <= duration <= 30 or (not 20 <= total_budget <= 30):
        raise ValueError("Swing target and total execution budget must be 20..30 seconds")
    if (
        not 0 < speed <= JOINT_SPEED
        or not 0 < acceleration <= JOINT_ACC
        or (not 0 < tcp_speed <= TCP_SPEED)
    ):
        raise ValueError("Fast profile exceeds project speed/acceleration bounds")
    if not isinstance(nodes, int) or not 5 <= nodes <= 65:
        raise ValueError("Use 5..65 reference nodes")
    if reference is None:
        raise ValueError("Supply the selected trajectory explicitly")
    swing, original = reference
    times = np.unique(np.r_[np.linspace(0, swing.duration, nodes), swing.knots])
    q = original.at(times)
    q = q[np.r_[True, np.max(abs(np.diff(q, axis=0)), axis=1) > 1e-08]]
    if scene is None:
        model = make_model(swing.ball)
        data = mujoco.MjData(model)
        audit = CollisionAudit(model)
        kin = Kinematics("mjcf")
    else:
        model, data, audit, kin = scene
    segments = []
    approach = _audit_segment(
        start,
        q[0],
        model,
        data,
        audit,
        kin,
        min(speed, 0.35),
        acceleration,
        min(tcp_speed, 0.125),
        minimum_clearance_m,
    )
    approach["stage"] = "approach"
    direct_approach = approach.copy()
    approach_route = "direct"
    approach_rows = [approach]
    if (
        getattr(swing, "approach_wrist_first", False)
        and approach["failures"] == ["clearance"]
        and (abs(start[4] - q[0, 4]) > 0.002)
    ):
        waypoint = start.copy()
        waypoint[4] = (start[4] + q[0, 4]) / 2
        candidate = [
            _audit_segment(
                a,
                b,
                model,
                data,
                audit,
                kin,
                min(speed, 0.35),
                acceleration,
                min(tcp_speed, 0.125),
                minimum_clearance_m,
            )
            for a, b in ((start, waypoint), (waypoint, q[0]))
        ]
        if all((not row["failures"] for row in candidate)):
            for row in candidate:
                row["stage"] = "approach"
            approach_rows = candidate
            approach_route = "wrist_first"
            closest = min(candidate, key=lambda row: row["minimum_clearance_m"])
            approach = dict(
                closest,
                target_rad=q[0].tolist(),
                ideal_duration_s=sum((row["ideal_duration_s"] for row in candidate)),
                sample_count=sum((row["sample_count"] for row in candidate)),
                speed_rad_s=max((row["speed_rad_s"] for row in candidate)),
                tcp_speed_bound_m_s=max((row["tcp_speed_bound_m_s"] for row in candidate)),
            )
    if np.max(abs(start - q[0])) > 1e-08:
        segments.extend(approach_rows)
    swing_segments = []
    for first, last in zip(q[:-1], q[1:]):
        segment = _audit_segment(
            first,
            last,
            model,
            data,
            audit,
            kin,
            speed,
            acceleration,
            tcp_speed,
            minimum_clearance_m,
        )
        segment["stage"] = "swing"
        swing_segments.append(segment)
    fastest = sum((row["ideal_duration_s"] for row in swing_segments))
    approach_time = approach["ideal_duration_s"]
    available = total_budget - approach_time - 1.0
    target = min(duration, available)
    failures = []
    if target < 20 or fastest > target:
        failures.append("duration_budget")
    scale = max(1.0, target / max(fastest, 1e-12))
    for segment in swing_segments:
        segment["speed_rad_s"] /= scale
        segment["acceleration_rad_s2"] /= scale**2
        segment["tcp_speed_bound_m_s"] /= scale
        segment["ideal_duration_s"] *= scale
    segments.extend(swing_segments)
    for row in [approach, *swing_segments]:
        failures.extend((f"{row['stage']}:{failure}" for failure in row["failures"]))
    if not segments:
        failures.append("empty_motion")
    return dict(
        schema_version=1,
        mode="MODE0_FAST_SWING",
        source="FROZEN_JOINT_REFERENCE",
        passed=not failures,
        failures=sorted(set(failures)),
        connected=False,
        start_rad=start.tolist(),
        address_rad=q[0].tolist(),
        final_rad=q[-1].tolist(),
        automatic_approach=True,
        approach_audit=approach,
        segments=segments,
        approach_route=approach_route,
        direct_approach_audit=direct_approach,
        requested_swing_duration_s=float(duration),
        target_swing_duration_s=float(max(0.0, target)),
        fastest_ideal_swing_duration_s=float(fastest),
        ideal_total_duration_s=float(
            approach_time + sum((row["ideal_duration_s"] for row in swing_segments))
        ),
        hard_execution_budget_s=float(total_budget),
        duration_measured_on_hardware=False,
        baseline_time_law_preserved=False,
        frame="Joint commands; active SDK TCP is used only for feedback comparison",
        scope="Sparse approximation with controller-timed stopped joint moves; nominal sampled geometry, not a continuous collision certificate.",
    )

def reported_speeds(arm):
    """Optional cached rich-report speeds; not synchronized controller timestamps."""
    joints = getattr(arm, "realtime_joint_speeds", None)
    tcp = getattr(arm, "realtime_tcp_speed", None)
    if (
        not isinstance(joints, (list, tuple))
        or len(joints) < 6
        or (not isinstance(tcp, (int, float)))
    ):
        return dict(controller_speed_report_available=False)
    values = np.asarray([*joints[:6], tcp], dtype=float)
    if not np.isfinite(values).all():
        return dict(controller_speed_report_available=False)
    return dict(
        controller_speed_report_available=True,
        reported_joint_speed_rad_s=values[:6].tolist(),
        reported_tcp_speed_m_s=float(values[6] / 1000.0),
        speed_timestamp_basis="Cached asynchronous rich report; not atomic with joint-position read",
    )

def write_record(path, record):
    """Save a new measured record without overwriting earlier evidence."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(record, stream, allow_nan=False)
        stream.write("\n")

def confirm_drained_endpoint(arm, target):
    """Recheck the endpoint through a synchronous SDK read, at the same tolerance.

    The rich-report position and SDK state/queue reads are not atomic. This
    never sends motion or widens the endpoint tolerance."""
    fresh = joint_vector(read_value(arm, "get_servo_angle", is_radian=True)[:6])
    if np.max(abs(fresh - joint_vector(target))) > 0.001:
        raise RuntimeError("Studio queue drained before the final pose")
    return fresh


# Native Sim acquisition uses the same queue while refusing physical mode
def capture_simulation(
    arm,
    config,
    plan,
    output,
    journal,
    input_fn=input,
    clock=time.perf_counter,
    sleep=time.sleep,
    diagnostic=False,
    capture_timeout_s=None,
    docker_session=None,
    controller_clock=False,
    confirm_simulation=True,
):
    if (plan.get("diagnostic_speed_scale") is not None or plan.get("diagnostic_fluidity")) and (
        not diagnostic
    ):
        raise ValueError("Scaled command speeds require simulation-only diagnostic mode")
    if capture_timeout_s is not None and (not diagnostic):
        raise ValueError("A custom capture timeout requires simulation-only diagnostic mode")
    budget = (
        (90.0 if capture_timeout_s is None else capture_timeout_s)
        if diagnostic
        else native_swing_budget(plan)
    )
    if (
        not isinstance(budget, (int, float))
        or not np.isfinite(budget)
        or (not 1.0 <= budget <= 180.0)
    ):
        raise ValueError("Diagnostic capture timeout must be finite and within 1..180 seconds")
    if docker_session is None:
        validate_fast_config(config)
    else:
        if not isinstance(docker_session, DockerSession) or not diagnostic:
            raise ValueError(
                "Docker capture requires a verified Docker session and diagnostic provenance"
            )
        docker_session.authorize_capture(arm, config)
    require_native_firmware(config)
    core = getattr(arm, "arm", None)
    if core is not None and (core._check_is_pause or core._check_cmdnum_limit):
        raise ValueError("Use the guarded nonblocking SDK connector")
    output = Path(output)
    if output.exists():
        raise FileExistsError(output)
    if not plan["passed"] or command_digest(plan) != plan["command_sha256"]:
        raise ValueError("Only a passing, unmodified continuous plan may be captured")
    info = inspect_controller(arm)
    if not info["simulation_robot"] or info["axis"] != 6 or info["device_type"] != 9:
        raise RuntimeError(
            "record-studio requires a simulated Lite6; physical motion is forbidden here"
        )
    preflight(arm, config)
    if info["mode"] != 0 or info["state"] != 2 or info["error_code"] or info["warning_code"]:
        raise RuntimeError("Prepare a fault-free, ready mode-0 Studio simulation manually")
    if (
        read_value(arm, "get_cmdnum") != 0
        or np.max(abs(joint_vector(info["q_measured_rad"]) - plan["address_rad"])) > 0.001
    ):
        raise RuntimeError(
            "Studio simulation must already be at the approved address with an empty queue"
        )
    print(
        json.dumps(
            dict(
                mode="STUDIO SIMULATED ROBOT ONLY",
                robot=info["robot_serial"],
                address_deg=np.rad2deg(plan["address_rad"]).tolist(),
                commands=len(plan["commands"]),
                command_sha256=plan["command_sha256"],
                diagnostic=diagnostic,
                capture_budget_s=budget,
            ),
            indent=2,
        )
    )
    phrase = "SIMULATE " + info["robot_serial"]
    if (
        confirm_simulation
        and input_fn("Studio simulation selected. Type " + phrase + ": ") != phrase
    ):
        raise RuntimeError("Simulation confirmation declined")
    if not confirm_simulation:
        journal.write(
            "simulation_authorization", reason="explicit_cli_record_sim", simulation_robot=True
        )
    active = completed = False
    motion_completed = False
    failure = None
    stop_error = None
    queued_commands = 0
    t, q = ([], [])
    telemetry = None
    deadline = clock() + plan["preload_timeout_s"]
    clock_info = time.get_clock_info("perf_counter") if clock is time.perf_counter else None

    def record(source, complete):
        if docker_session is not None:
            source = "UFACTORY_DOCKER_VIRTUAL_FEEDBACK"
        return dict(
            schema_version=1,
            source=source,
            environment="docker_virtual" if docker_session is not None else "controller_studio",
            docker_proof=docker_session.proof if docker_session is not None else None,
            robot_serial=info["robot_serial"],
            firmware_version=info["firmware_version"],
            sdk_version="1.18.4",
            command_sha256=plan["command_sha256"],
            active_tcp_binding=review_binding(config),
            startup_hold_s=plan["startup_hold_s"],
            preload_strategy=plan["preload_strategy"],
            reference_duration_s=plan["target_swing_duration_s"],
            capture_budget_s=budget,
            capture_complete=complete,
            diagnostic=diagnostic,
            clock_implementation=clock_info.implementation if clock_info else "injected clock",
            clock_resolution_s=clock_info.resolution if clock_info else None,
            timestamp_basis="High-resolution monotonic host-clock midpoint of synchronous feedback reads; receive windows in companion journal",
            t_s=t,
            q_rad=q,
            physical_motion=False,
            hardware_qualified=False,
        )

    def state(allowed):
        if clock() >= deadline:
            raise TimeoutError("Native simulation/capture deadline exceeded")
        if not arm.is_simulation_robot:
            journal.write(
                "studio_state_rejected",
                simulation_robot=False,
                expected_states=list(allowed),
                queued_commands=queued_commands,
            )
            raise RuntimeError("Simulation flag lost; refusing physical motion")
        value = snapshot(arm)
        if (
            not arm.is_simulation_robot
            or value["mode"] != 0
            or value["state"] not in allowed
            or value["error_code"]
            or value["warning_code"]
        ):
            simulation = bool(arm.is_simulation_robot)
            journal.write(
                "studio_state_rejected",
                **value,
                simulation_robot=simulation,
                expected_states=list(allowed),
                queued_commands=queued_commands,
            )
            raise RuntimeError(
                f"Studio simulation state/fault changed: simulation={simulation}, mode={value['mode']}, state={value['state']}, expected={allowed}, error={value['error_code']}, warning={value['warning_code']}, queued={queued_commands}"
            )
        return value

    try:
        if controller_clock:
            telemetry = ControllerTelemetry(arm).start()
        journal.write(
            "native_capture_plan",
            command_sha256=plan["command_sha256"],
            diagnostic=diagnostic,
            capture_budget_s=budget,
            reference_duration_s=plan["target_swing_duration_s"],
            clock_implementation=clock_info.implementation if clock_info else "injected clock",
            clock_resolution_s=clock_info.resolution if clock_info else None,
        )
        preflight(arm, config)
        value = state((2,))
        if (
            read_value(arm, "get_cmdnum") != 0
            or np.max(abs(joint_vector(value["q_measured_rad"]) - plan["address_rad"])) > 0.001
        ):
            raise RuntimeError("Studio start changed during confirmation")
        active = True
        hold_began = begin_preload(arm, plan, journal, state, clock, sleep)
        journal.write("studio_pause_requested", requested_state=3)
        for index, row in enumerate(plan["commands"]):
            value = state((3,))
            queue = read_value(arm, "get_cmdnum")
            pose_error = float(
                np.max(abs(joint_vector(value["q_measured_rad"]) - plan["address_rad"]))
            )
            if queue != index or pose_error > 0.001:
                journal.write(
                    "studio_queue_rejected",
                    **value,
                    simulation_robot=bool(arm.is_simulation_robot),
                    queue_count=queue,
                    expected_queue_count=index,
                    queued_commands=queued_commands,
                    pose_error_rad=pose_error,
                    pose_tolerance_rad=0.001,
                )
                raise RuntimeError(
                    f"Studio did not retain the stationary native queue: expected={index}, observed={queue}, acknowledged={queued_commands}, pose_error_rad={pose_error:.9f}. SDK success alone does not verify paused buffering; refusing resume"
                )
            checked(
                arm.set_servo_angle(
                    angle=row["target_rad"],
                    is_radian=True,
                    relative=False,
                    speed=row["speed_rad_s"],
                    mvacc=row["acceleration_rad_s2"],
                    radius=row["radius_mm"],
                    wait=False,
                ),
                "queue simulated blended target",
            )
            queued_commands += 1
        value = state((3,))
        queue = read_value(arm, "get_cmdnum")
        if queue != len(plan["commands"]):
            journal.write(
                "studio_queue_rejected",
                **value,
                queue_count=queue,
                expected_queue_count=len(plan["commands"]),
                queued_commands=queued_commands,
            )
            raise RuntimeError(
                f"Incomplete Studio queue; refusing to start: expected={len(plan['commands'])}, observed={queue}"
            )
        check_resume_deadline(hold_began, clock)
        checked(arm.set_state(0), "resume our simulated queue")
        deadline = hold_began + plan["startup_hold_s"] + budget
        wait_for_motion_window(
            arm, plan, journal, state, hold_began, clock, sleep, allow_resume_transition=True
        )
        sample_before = clock()
        initial_sample = state((1, 2))
        began = (sample_before + clock()) / 2
        t.append(0.0)
        q.append(initial_sample["q_measured_rad"])
        settled = 0
        while settled < 2:
            before = clock()
            value = state((1, 2))
            after = clock()
            measured = value["q_measured_rad"]
            stamp = (before + after) / 2 - began
            if stamp > t[-1]:
                t.append(stamp)
                q.append(measured)
            queue = read_value(arm, "get_cmdnum")
            journal.write(
                "studio_native_feedback",
                **value,
                swing_time_s=stamp,
                receive_window_s=after - before,
                queue_count=queue,
                **reported_speeds(arm),
            )
            final = np.max(abs(joint_vector(measured) - plan["final_rad"])) <= 0.001
            if queue == 0 and value["state"] == 2 and (not final):
                fresh = confirm_drained_endpoint(arm, plan["final_rad"])
                fresh_stamp = clock() - began
                if fresh_stamp > t[-1]:
                    t.append(fresh_stamp)
                    q.append(fresh.tolist())
                journal.write(
                    "studio_endpoint_synchronous_confirmation",
                    q_measured_rad=fresh.tolist(),
                    swing_time_s=fresh_stamp,
                    tolerance_rad=0.001,
                    quantity="SDK_TARGET_JOINT_READ",
                )
                final = True
            settled = settled + 1 if final and value["state"] == 2 and (queue == 0) else 0
            sleep(0.005)
        motion_completed = True
        result = record(DIAGNOSTIC_SOURCE if diagnostic else "UFACTORY_STUDIO_SIMULATION", True)
        if telemetry is not None:
            telemetry.close()
            result.update(telemetry.trace(plan, began))
            telemetry = None
            t, q = (result["t_s"], result["q_rad"])
        write_record(output, result)
        if diagnostic:
            completed = True
            summary = dict(
                record=str(output),
                capture_complete=True,
                native_review_passed=False,
                hardware_qualified=False,
                measured_duration_s=t[-1] - t[0],
                samples=len(t),
            )
            journal.write("diagnostic_capture_complete", **summary)
            return summary
        review, _ = load_review(output, plan, config)
        journal.write("native_review_passed", review=review)
        completed = True
        return review
    except BaseException as exc:
        failure = dict(type=type(exc).__name__, message=str(exc) or type(exc).__name__)
        journal.write("failed", error=str(exc) or type(exc).__name__, samples=len(t))
        raise
    finally:
        try:
            if active and (not completed):
                try:
                    checked(arm.set_state(4), "abort simulated queue")
                    journal.write("software_stop_requested")
                except BaseException as exc:
                    stop_error = str(exc)
                    journal.write("STOP_FAILED_USE_PHYSICAL_ESTOP", error=stop_error)
                    raise RuntimeError("Software stop failed; use physical E-stop") from exc
        finally:
            if telemetry is not None:
                telemetry.close()
            if failure and t:
                partial = record(PARTIAL_SOURCE, motion_completed)
                partial.update(failure=failure, stop_error=stop_error, native_review_passed=False)
                partial_path = output.with_suffix(".partial.json")
                try:
                    write_record(partial_path, partial)
                    journal.write("partial_capture_saved", record=str(partial_path), samples=len(t))
                except Exception as exc:
                    journal.write("partial_capture_save_failed", error=str(exc))


# Admit all swing commands during the owned stationary hold, then resume once.
# Hold the simulated or real arm stationary while the queue is admitted.
def begin_preload(arm, plan, journal, state, clock, sleep):
    """Start a non-motion hold, confirm it is active, then own a stationary pause."""
    if (
        plan.get("startup_hold_s") != STARTUP_HOLD_S
        or plan.get("preload_timeout_s") != PRELOAD_TIMEOUT_S
        or plan.get("preload_strategy") != PRELOAD_STRATEGY
    ):
        raise ValueError("Unreviewed native preload protocol")
    value = state((2,))
    if read_value(arm, "get_cmdnum") != 0:
        raise RuntimeError("Empty queue required before non-motion startup hold")
    start_q = np.asarray(value["q_measured_rad"])
    began = clock()
    checked(arm.set_pause_time(STARTUP_HOLD_S, wait=False), "start non-motion preload hold")
    ready_deadline = began + 1.0
    while True:
        value = state((1, 2))
        queue = read_value(arm, "get_cmdnum")
        if np.max(abs(np.asarray(value["q_measured_rad"]) - start_q)) > 0.001:
            raise RuntimeError("Robot moved during non-motion startup hold")
        if value["state"] == 1 and queue == 0:
            break
        if queue not in (0, 1) or clock() >= ready_deadline:
            raise RuntimeError("Active non-motion startup hold was not confirmed")
        sleep(0.005)
    checked(arm.set_state(3), "pause our active non-motion preload hold")
    value = state((3,))
    if read_value(arm, "get_cmdnum") != 0:
        raise RuntimeError("Unexpected queue before native motion admission")
    journal.write(
        "nonmotion_hold_paused",
        **value,
        startup_hold_s=STARTUP_HOLD_S,
        preload_strategy=PRELOAD_STRATEGY,
    )
    return began


def check_resume_deadline(began, clock):
    """Leave a margin before expiry; never resume an expired preload hold."""
    if clock() - began >= PRELOAD_TIMEOUT_S:
        raise TimeoutError("Preload hold admission deadline exceeded; refusing resume")


def wait_for_motion_window(
    arm, plan, journal, state, began, clock, sleep, allow_resume_transition=False
):
    """Observe the stationary remainder after resume, before recording swing time."""
    earliest_expiry = began + STARTUP_HOLD_S
    transition_deadline = clock() + 0.5
    resumed = False
    while clock() < earliest_expiry:
        value = state((0, 1, 2) if allow_resume_transition and (not resumed) else (1, 2))
        queue = read_value(arm, "get_cmdnum")
        observed = clock()
        journal.write(
            "startup_hold_feedback", **value, queue_count=queue, time_since_hold_s=observed - began
        )
        if observed >= earliest_expiry:
            break
        if (
            queue != len(plan["commands"])
            or np.max(abs(np.asarray(value["q_measured_rad"]) - plan["address_rad"])) > 0.001
        ):
            raise RuntimeError("Queue or stationary pose changed before startup hold expired")
        if value["state"] == 0:
            if observed >= transition_deadline:
                raise TimeoutError("Resume transition did not reach an active state within 0.5 s")
        else:
            resumed = True
        sleep(min(0.02, max(0.0, earliest_expiry - clock())))
    journal.write(
        "startup_hold_window_elapsed",
        time_since_hold_s=clock() - began,
        time_basis="Host monotonic time before sending hold; swing samples follow this window",
    )


# Evaluate golf-swing timing criteria from native controller feedback.
def native_realism(
    review,
    plan,
    q,
    *,
    target_acceleration_diagnostic=False,
    downswing_deceleration_diagnostic=False,
):
    """Raw reported velocity criterion; never differentiate held target positions."""
    criteria = plan["native_phase_criteria"]
    physical = review.get("source") == "PHYSICAL_CONTROLLER_FEEDBACK"
    acceleration_diagnostic = (
        target_acceleration_diagnostic and review.get("source") == "UFACTORY_STUDIO_SIMULATION"
    )
    key = "actual_qd_rad_s" if physical else "target_qd_rad_s"
    if key not in review:
        raise ValueError("Golf native review requires explicit " + key)
    qd = np.asarray(review[key])
    q = np.asarray(q)
    t = np.asarray(review["t_s"])
    if qd.shape != q.shape or not np.isfinite(qd).all():
        raise ValueError("Invalid golf native velocities")
    points = np.array([plan["address_rad"], *[r["target_rad"] for r in plan["commands"]]])
    _, progress = project_trace(q, points)
    source = np.r_[0.0, [r["original_source_s"] for r in plan["commands"]]]
    phase = np.interp(progress, np.linspace(0, 1, len(source)), source)
    down = (phase >= criteria["top_original_s"]) & (phase <= criteria["passage_original_s"])
    if down.sum() < 20:
        raise ValueError("Insufficient native downswing coverage")
    offset = plan.get("native_tcp_offset_m")
    if offset is not None and offset != [0.0, 0.0, 0.0]:
        raise ValueError("Unsupported experimental native TCP")
    kin = Kinematics("mjcf", tcp_offset=offset) if offset is not None else Kinematics("mjcf")
    speed = np.array([np.linalg.norm(kin.jacobian(a)[:3] @ b) for a, b in zip(q, qd)])
    values = speed[down]
    drop = float(np.max(np.maximum.accumulate(values) - values))
    braking_floor = criteria.get("minimum_allowed_tangential_acceleration_m_s2")
    passed = bool(
        (braking_floor is not None or drop <= criteria["maximum_tcp_drop_m_s"])
        and values.min() >= criteria["minimum_tcp_speed_m_s"]
    )
    result = dict(
        passed=passed,
        quantity=key,
        source="NATIVE_GOLF_DOWNSWING_CRITERION",
        maximum_raw_downswing_drop_m_s=drop,
        allowed_drop_m_s=criteria["maximum_tcp_drop_m_s"] if braking_floor is None else None,
        running_peak_drop_is_acceptance_criterion=braking_floor is None,
        minimum_downswing_speed_m_s=float(values.min()),
        samples=int(down.sum()),
        raw_velocities_filtered=False,
        scope="Reported target or actual velocity, explicitly distinguished; not standalone physical approval",
    )
    if values.min() < criteria["minimum_tcp_speed_m_s"]:
        raise ValueError("Native golf downswing stands still: " + str(result))
    result["deceleration_diagnostic_only"] = bool(downswing_deceleration_diagnostic)
    if not passed and (not downswing_deceleration_diagnostic):
        raise ValueError("Native golf downswing decelerates or stands still: " + str(result))
    minimum = criteria.get("minimum_tangential_acceleration_m_s2")
    if minimum or braking_floor is not None:
        acceleration_key = "actual_qdd_rad_s2" if physical else "target_qdd_rad_s2"
        acceleration = review.get(acceleration_key)
        if acceleration is None:
            raw = review.get("raw_controller_telemetry", [])
            if len(raw) != len(q) or any((acceleration_key not in r for r in raw)):
                raise ValueError("Native acceleration review requires explicit " + acceleration_key)
            acceleration = [r[acceleration_key] for r in raw]
        at = tangential_acceleration(kin, q, qd, acceleration)
        if braking_floor is not None:
            result["smooth_braking"] = dict(
                passed=bool(np.all(at[down] >= braking_floor)),
                minimum_allowed_m_s2=braking_floor,
                minimum_measured_m_s2=float(at[down].min()),
            )
            result["smooth_braking"]["diagnostic_only"] = (
                acceleration_diagnostic or downswing_deceleration_diagnostic
            )
            if not result["smooth_braking"]["passed"] and (
                not (acceleration_diagnostic or downswing_deceleration_diagnostic)
            ):
                raise ValueError(
                    "Native downswing braking exceeds reviewed bound: "
                    + str(result["smooth_braking"])
                )
        else:
            result["positive_acceleration"] = assess_positive_acceleration(at[down], minimum)
            result["positive_acceleration"]["diagnostic_only"] = (
                acceleration_diagnostic or downswing_deceleration_diagnostic
            )
            if not result["positive_acceleration"]["passed"] and (
                not (acceleration_diagnostic or downswing_deceleration_diagnostic)
            ):
                raise ValueError(
                    "Native downswing fails positive acceleration: "
                    + str(result["positive_acceleration"])
                )
    return result


# Persist structured records, including incomplete or failed attempts.
class Journal:
    """Exclusive, append-and-flush log: even interrupted attempts retain evidence."""

    def __init__(self, path, test, mode):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open("x", encoding="utf-8")
        self.base = {
            "test_id": self.path.stem,
            "test": test,
            "test_mode": mode,
            "sdk_version": version("xarm-python-sdk"),
            "firmware_version": None,
            "q_command_rad": None,
            "q_measured_rad": None,
            "tcp_command_mm_rad": None,
            "tcp_measured_mm_rad": None,
            "duration_s": None,
            "error_code": None,
            "warning_code": None,
        }
        self.write("started")

    def write(self, outcome, **data):
        self.file.write(
            json.dumps(
                {**self.base, "timestamp_utc": utc_now(), "outcome": outcome, **data},
                allow_nan=False,
            )
            + "\n"
        )
        self.file.flush()

    def close(self):
        self.file.close()


# Decode the inspected binary controller telemetry packet.
def decode_packet(packet):
    if len(packet) != 784 or struct.unpack(">I", packet[:4])[0] != 784:
        raise ValueError("Only the inspected 784-byte port 30000 layout is supported")
    result = dict(
        controller_timestamp_us=struct.unpack(">Q", packet[4:12])[0],
        state=packet[12] & 15,
        mode=packet[12] >> 4,
        queue_count=struct.unpack(">H", packet[13:15])[0],
    )
    for name, offset, count in (
        ("target_q_rad", 32, 7),
        ("target_qd_rad_s", 60, 7),
        ("target_qdd_rad_s2", 88, 7),
        ("actual_q_rad", 116, 7),
        ("actual_qd_rad_s", 144, 7),
        ("actual_qdd_rad_s2", 172, 7),
        ("target_tcp_mm_rad", 424, 6),
        ("target_tcp_speed_mm_rad_s", 448, 6),
    ):
        values = struct.unpack("<" + str(count) + "f", packet[offset : offset + count * 4])
        if not np.isfinite(values).all():
            raise ValueError("Non-finite controller telemetry: " + name)
        result[name] = list(values[:6])
    if result["controller_timestamp_us"] <= 0 or result["state"] > 5:
        raise ValueError("Invalid controller timestamp/state")
    return result


# Collect controller telemetry independently of command submission.
class ControllerTelemetry:

    def __init__(self, arm):
        self.arm = arm
        self.rows, self.error = ([], None)
        self.read_timeouts = 0
        self.stopping = threading.Event()
        self.ready = threading.Event()

    def start(self):
        host = self.arm.arm._port
        ipaddress.IPv4Address(host)
        if not self.arm.connected:
            raise RuntimeError("Existing verified SDK connection required before telemetry")
        self.socket = socket.create_connection((host, 30000), timeout=2.0)
        self.socket.settimeout(0.5)
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        if not self.ready.wait(2.0) or self.error:
            self.close()
            raise RuntimeError("Controller telemetry unavailable: " + str(self.error))
        code, q = self.arm.get_servo_angle(is_radian=True)
        if (
            code
            or np.max(abs(np.asarray(self.rows[-1]["target_q_rad"]) - np.asarray(q[:6]))) > 0.001
        ):
            self.close()
            raise RuntimeError("Port 30000 target joints disagree with the verified SDK connection")
        return self

    def _read(self):
        buffer = bytearray()
        try:
            while not self.stopping.is_set():
                try:
                    chunk = self.socket.recv(8192)
                except socket.timeout:
                    self.read_timeouts += 1
                    continue
                stamp = time.perf_counter()
                if not chunk:
                    raise EOFError("Controller telemetry socket closed")
                buffer.extend(chunk)
                while len(buffer) >= 4:
                    size = struct.unpack(">I", buffer[:4])[0]
                    if size != 784:
                        raise ValueError(
                            "Uninspected controller telemetry packet size: " + str(size)
                        )
                    if len(buffer) < size:
                        break
                    row = decode_packet(buffer[:size])
                    del buffer[:size]
                    row["host_receive_perf_counter_s"] = stamp
                    if (
                        self.rows
                        and row["controller_timestamp_us"]
                        <= self.rows[-1]["controller_timestamp_us"]
                    ):
                        raise ValueError("Controller telemetry clock is not strictly increasing")
                    if len(self.rows) >= 100000:
                        raise RuntimeError("Controller telemetry capture capacity exceeded")
                    self.rows.append(row)
                    self.ready.set()
        except Exception as exc:
            if not self.stopping.is_set():
                self.error = str(exc)
            self.ready.set()

    def close(self):
        self.stopping.set()
        try:
            self.socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.socket.close()
        self.thread.join(timeout=1.0)

    def trace(self, plan, not_before_host_s):
        if self.error:
            raise RuntimeError("Controller telemetry failed: " + self.error)
        rows = [r for r in self.rows if r["host_receive_perf_counter_s"] >= not_before_host_s - 0.5]
        address = np.asarray(plan["address_rad"])
        moving = next(
            (
                i
                for i, r in enumerate(rows)
                if np.max(abs(np.asarray(r["target_q_rad"]) - address)) > 2e-06
            ),
            None,
        )
        if moving is None or moving == 0:
            raise ValueError("Controller telemetry did not cover the stationary swing start")
        rows = rows[moving - 1 :]
        first = rows[0]["controller_timestamp_us"]
        return dict(
            timestamp_basis="Raw port 30000 controller timestamp in microseconds; no resampling",
            clock_implementation="Controller-provided microsecond counter, port 30000",
            clock_resolution_s=None,
            timestamp_units="microseconds",
            joint_quantity="Controller target joints: native interpolation, not measured physical joints",
            t_s=[(r["controller_timestamp_us"] - first) / 1000000.0 for r in rows],
            q_rad=[r["target_q_rad"] for r in rows],
            target_qd_rad_s=[r["target_qd_rad_s"] for r in rows],
            target_qdd_rad_s2=[r["target_qdd_rad_s2"] for r in rows],
            target_tcp_speed_mm_rad_s=[r["target_tcp_speed_mm_rad_s"] for r in rows],
            raw_controller_telemetry=rows,
        )


# Prepare a  physical controller
def prepare_ready(arm, config, clock=time.monotonic, sleep=time.sleep):
    preflight(arm, config)

    def inspect_empty():
        info = inspect_controller(arm)
        if (
            info["robot_serial"] != config["robot_serial"]
            or info["firmware_version"] != config["firmware_version"]
            or info["simulation_robot"]
            or (info["mode"] != 0)
            or info["error_code"]
            or info["warning_code"]
            or (read_value(arm, "get_cmdnum") != 0)
        ):
            raise RuntimeError(
                "Fault, identity mismatch, Sim, wrong mode or occupied queue; no recovery permitted"
            )
        return info

    info = inspect_empty()
    if info["state"] == 2:
        return dict(state=2, changed=False, motion_commands_sent=0)
    if info["state"] not in (4, 5):
        raise RuntimeError("Only an empty Stop(4/5) can be prepared")
    inspect_empty()
    checked(arm.set_state(0), "prepare empty controller, no motion")
    deadline = clock() + 3.0
    while clock() < deadline:
        info = inspect_empty()
        if info["state"] == 2:
            return dict(state=2, changed=True, motion_commands_sent=0)
        if info["state"] not in (0, 4, 5):
            raise RuntimeError("Unexpected state after Ready request")
        sleep(0.05)
    raise TimeoutError("Controller did not report Ready(2); no motion commands were sent")

# Move the robot to the address pose before the continuous swing
def return_to_address(
    arm,
    config,
    journal,
    address,
    clock=time.perf_counter,
    sleep=time.sleep,
    speed=0.15,
    acceleration=0.3,
):
    """One slow joint move exclusively in Sim; never use this as a physical approach."""
    target = joint_vector(address)
    if not (
        math.isfinite(speed)
        and math.isfinite(acceleration)
        and (0 < speed <= 0.15)
        and (0 < acceleration <= 0.3)
    ):
        raise ValueError(
            "Sim address limits require speed <=0.15 rad/s and acceleration <=0.3 rad/s2"
        )
    initial = verify_simulation(arm, config)
    if initial["state"] != 2:
        raise RuntimeError("Address requer standby confirmado")
    if max(abs(joint_vector(initial["q_measured_rad"]) - target)) <= 0.001:
        journal.write("studio_address_already_reached", **initial)
        return initial
    active = False
    try:
        verify_simulation(arm, config)
        active = True
        checked(
            arm.set_servo_angle(
                angle=target.tolist(),
                is_radian=True,
                relative=False,
                speed=speed,
                mvacc=acceleration,
                radius=-1,
                wait=False,
            ),
            "reposicao Sim address",
        )
        began = clock()
        settled = 0
        while True:
            info = inspect_controller(arm)
            queue = read_value(arm, "get_cmdnum")
            journal.write("studio_address_feedback", **info, queue_count=queue)
            if (
                not info["simulation_robot"]
                or info["mode"] != 0
                or info["state"] not in (0, 1, 2)
                or info["error_code"]
                or info["warning_code"]
            ):
                raise RuntimeError("Estado/falha mudou durante reposicao Sim")
            if info["state"] == 0 and clock() - began > 0.5:
                raise RuntimeError("Transicao de arranque Sim excedeu 0.5 s")
            reached = max(abs(joint_vector(info["q_measured_rad"]) - target)) <= 0.001
            settled = settled + 1 if reached and info["state"] == 2 and (queue == 0) else 0
            if settled >= 2:
                verify_simulation(arm, config)
                journal.write("studio_address_reached", **info)
                active = False
                return info
            if clock() - began >= 90.0:
                raise TimeoutError("Reposicao Sim excedeu 90 s")
            sleep(0.05)
    finally:
        if active:
            checked(arm.set_state(4), "paragem apos falha na reposicao Sim")
            journal.write("software_stop_requested")


# Reject a real controller when a Studio simulation is required.
def verify_simulation(arm, config, allow_stopped=False):
    """Verifica novamente o simulador, identidade, motores, falhas e fila vazia."""
    info = inspect_controller(arm)
    if not info["simulation_robot"] or info["axis"] != 6 or info["device_type"] != 9:
        raise RuntimeError("Requer Sim selecionado num Lite6; recuso preparar o robo real")
    allowed = (2, 4, 5) if allow_stopped else (2, 5)
    if info["mode"] != 0 or info["state"] not in allowed:
        raise RuntimeError(
            f"Requer mode 0 e state em {allowed}; observado mode={info['mode']}, state={info['state']}"
        )
    if info["error_code"] or info["warning_code"]:
        raise RuntimeError("Existem falhas; nao serao limpas")
    preflight(arm, config)
    if not motors_ready(arm):
        raise RuntimeError("Motores nao preparados; nao serao habilitados")
    if read_value(arm, "get_cmdnum") != 0:
        raise RuntimeError("Fila nao esta vazia; recuso retomar comandos")
    return info


def prepare_simulation(
    arm, config, journal, clock=time.monotonic, sleep=time.sleep, recover_stop=False
):
    """Faz um único pedido de standby após duas verificações; sem retries."""
    journal.write(
        "studio_standby_before", **verify_simulation(arm, config, allow_stopped=recover_stop)
    )
    info = verify_simulation(arm, config, allow_stopped=recover_stop)
    if info["state"] == 5 or (recover_stop and info["state"] == 4):
        checked(arm.set_state(0), "standby simulado")
    deadline = clock() + 2.0
    while True:
        info = verify_simulation(arm, config, allow_stopped=recover_stop)
        if info["state"] == 2:
            journal.write("studio_standby_ready", **info)
            return info
        if clock() >= deadline:
            raise TimeoutError("Simulador nao confirmou state 2; nao repetir automaticamente")
        sleep(0.05)


# Confirm stored command limits match the approved configuration.
def require_limits(folder, config):
    package()
    plan = json.loads((DATA / "controller_plan.json").read_bytes())
    if (
        max((r["speed_rad_s"] for r in plan["commands"])) > command_joint_speed(config) + 1e-08
        or max((r["acceleration_rad_s2"] for r in plan["commands"]))
        > config["joint_acc_limit_rad_s2"] + 1e-08
        or config["tcp_speed_limit_m_s"] > 0.5
    ):
        raise ValueError("Selected commands exceed configured controller limits")
    return dict(
        limits=dict(
            joint_speed=command_joint_speed(config),
            acceleration=config["joint_acc_limit_rad_s2"],
            tcp_speed=config["tcp_speed_limit_m_s"],
        )
    )


# Rebuild the approach from measured starting joints; keep the recorded 60 swing commands.
# Load the selected native plan and validate it for the current start.
def native_plan(
    start,
    duration=20.0,
    total_budget=120.0,
    speed=np.pi,
    acceleration=12.0,
    tcp_speed=0.5,
    folder=None,
    minimum_clearance_m=0.008,
):
    if duration != 20.0:
        raise ValueError("The selected native queue uses its recorded 20 s sampling frame")
    swing, curve, identity = load()
    plan = copy.deepcopy(json.loads((DATA / "controller_plan.json").read_bytes()))
    if command_digest(plan) != plan["command_sha256"]:
        raise ValueError("Selected native command digest mismatch")
    if (
        max((r["speed_rad_s"] for r in plan["commands"])) > speed + 1e-08
        or max((r["acceleration_rad_s2"] for r in plan["commands"])) > acceleration + 1e-08
        or tcp_speed < 0.5 - 1e-08
    ):
        raise ValueError("Selected commands exceed the requested motion limits")
    fresh = build_plan(
        start,
        20.0,
        total_budget,
        0.64,
        1.0,
        tcp_speed,
        reference=(swing, curve),
        command_profile="continuous_fast_adaptive",
        blend_mm=50.0,
        minimum_clearance_m=minimum_clearance_m,
    )
    for key in (
        "start_rad",
        "approach_segments",
        "approach_audit",
        "approach_route",
        "direct_approach_audit",
        "hard_execution_budget_s",
        "ideal_total_duration_s",
        "passed",
        "failures",
    ):
        plan[key] = fresh[key]
    plan.update(
        identity, native_tcp_offset_m=[0.0, 0.0, 0.0], experimental_candidate_folder=str(DATA)
    )
    plan["command_sha256"] = command_digest(plan)
    return plan
