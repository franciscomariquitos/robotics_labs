"""Controller identity, frames, payload, limits and bounded SDK reads. No automatic fault clearing."""

from core.kinematics import Kinematics, joint_vector, pose_error, transform, validate_transform
SDK_VERSION = "1.18.4"
from datetime import datetime
from datetime import timezone
from importlib.metadata import version
from scipy.spatial.transform import Rotation
import hashlib
import ipaddress
import json
import math
import numpy as np
import time

# Reviewed TCP policy and project-specific motion limits.
POLICY = "axial_tcp_100mm_original_narrow_gripper"
JOINT_ACC = 1.0
TCP_SPEED = 0.5
CLEARANCE = 0.008
# Legacy motion fields are omitted from read-only IK acquisition metadata.
MOTION_KEYS = {
    "mounting_reviewed",
    "workspace_reviewed",
    "estop_verified",
    "reduced_mode_verified",
    "low_speed_test_authorized",
    "timing_qualified",
    "physical_review_id",
    "timing_validation_id",
    "validated_controller_record_sha256",
    "joint_speed_limit_rad_s",
    "tcp_speed_limit_m_s",
    "execution_speed_scale",
}
# Labels identifying the source of IK and simulation evidence.
SOURCE_DOCKER = "UFACTORY_DOCKER_VIRTUAL_IK"
SOURCE_REAL = "UFACTORY_CONTROLLER_IK"
SOURCE_SIM = "SIMULATION_ONLY"
JOINT_SPEED = 1.0


# Accept only previously reviewed flange-to-TCP transformations.
def validate_frame(config):
    frame = validate_transform(config["T_flange_tcp"])
    legacy = (np.eye(4), transform(p=[0, 0, 0.0811]))
    if any((np.allclose(frame, f, atol=1e-06, rtol=0) for f in legacy)):
        return frame
    if config.get("active_tcp_policy") != POLICY or not np.allclose(
        frame, transform(p=[0, 0, 0.1]), atol=1e-08, rtol=0
    ):
        raise ValueError("Active controller TCP frame requires revalidation")
    return frame


# Reserve TCP speed capacity for differences between the nominal and active tool offsets.
def planning_tcp_cap(config):
    frame = validate_frame(config)
    cap = float(config["tcp_speed_limit_m_s"])
    if config.get("active_tcp_policy") != POLICY:
        return cap
    distance = float(np.linalg.norm(frame[:3, 3] - [0, 0, 0.0811]))
    reserve = distance * 6 * float(config["joint_speed_limit_rad_s"])
    if not np.isfinite([cap, reserve]).all() or cap <= reserve:
        raise ValueError("No positive nominal TCP speed budget after offset reserve")
    return cap - reserve


# Select the MJCF kinematic model with the reviewed active TCP offset.
def review_kinematics(config):
    frame = validate_frame(config)
    if config.get("active_tcp_policy") != POLICY:
        return Kinematics("mjcf")
    return Kinematics("mjcf", tcp_offset=frame[:3, 3])


# Bind a simulation review to the active tool, payload and motion limits.
def review_binding(config):
    """A native review of the new TCP must bind the tool and its speed policy."""
    if config.get("active_tcp_policy") != POLICY:
        return None
    validate_frame(config)
    return {
        k: config[k]
        for k in (
            "active_tcp_policy",
            "T_flange_tcp",
            "payload_kg",
            "payload_cog_mm",
            "controller_world_offset_mm_rad",
            "joint_speed_limit_rad_s",
            "joint_acc_limit_rad_s2",
            "tcp_speed_limit_m_s",
        )
    }

# Confirm that controller reduced-mode limits match the reviewed values.
def validate_reduced_caps(config, reduced):
    expected = config.get("reviewed_controller_reduced_caps")
    if (
        len(reduced) < 4
        or reduced[0] != 1
        or (not isinstance(expected, dict))
        or (
            not np.allclose(
                [reduced[2] / 1000, reduced[3]],
                [expected.get("tcp_m_s", -1), expected.get("joint_rad_s", -1)],
                atol=1e-06,
                rtol=0,
            )
        )
        or (not 0 < config["tcp_speed_limit_m_s"] <= reduced[2] / 1000 + 1e-08)
        or (not 0 < config["joint_speed_limit_rad_s"] <= reduced[3] + 1e-08)
    ):
        raise RuntimeError(
            "Active-TCP execution needs unchanged reviewed reduced-mode caps supporting the software limits"
        )

# UTC timestamps for traceable controller records.
def utc_now():
    return datetime.now(timezone.utc).isoformat()

# Connect to the Lite 6 without automatic fault clearing or motion preparation.
def connect_readonly(ip):
    from xarm.wrapper import XArmAPI

    if ipaddress.ip_address(ip).version != 4:
        raise ValueError("The inspected SDK Ethernet connector requires an IPv4 address")
    require_sdk_version()
    arm = XArmAPI(
        ip,
        is_radian=True,
        do_not_open=True,
        report_type="rich",
        check_is_pause=False,
        check_cmdnum_limit=False,
        timed_comm=False,
        enable_heartbeat=False,
        timeout=2,
    )
    # Track connection and rich-report freshness through SDK callbacks.
    arm._lab_report_health = {"reported": False, "updated": None}

    def on_connection(data):
        arm._lab_report_health["reported"] = bool(data.get("reported"))

    def on_report(data):
        arm._lab_report_health["updated"] = time.monotonic()

    try:
        # Prevent SDK connection routines from silently clearing faults.
        install_fault_guards(arm)
        if not arm.register_connect_changed_callback(
            on_connection
        ) or not arm.register_report_callback(on_report):
            raise RuntimeError("SDK report callbacks could not be registered")
        bounded_connect(arm)
        arm.set_timeout(2)
        # Require a valid six-axis Lite 6 telemetry report within five seconds
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            health = arm._lab_report_health
            if (
                arm.connected
                and arm.axis == 6
                and (arm.device_type == 9)
                and health["reported"]
                and (health["updated"] is not None)
            ):
                return arm
            time.sleep(0.1)
        raise RuntimeError(
            "No six-axis Lite 6 rich report within 5 s; check IP, cable and controller"
        )
    except BaseException as exc:
        arm.disconnect()
        if isinstance(exc, Exception):
            raise RuntimeError(f"Read-only connection to {ip} failed: {exc}") from exc
        raise

# Wrap SDK getters and reject nonzero return codes
def read_value(arm, name, **kwargs):
    code, value = getattr(arm, name)(**kwargs)
    checked(code, name)
    return value

# Read a current controller state snapshot; reject stale telemetry
def snapshot(arm):
    if not arm.connected:
        raise RuntimeError("Controller disconnected")
    health = getattr(arm, "_lab_report_health", None)
    if health is not None and (
        not health["reported"]
        or health["updated"] is None
        or time.monotonic() - health["updated"] > 1.0
    ):
        raise RuntimeError(
            "Rich report disconnected or stale (>1 s); controller mode/configuration cannot be trusted"
        )
    # Record measured joints, TCP pose, operating mode, state and faults
    q = sdk_joints(read_value(arm, "get_servo_angle", is_radian=True))
    pose = read_value(arm, "get_position", is_radian=True)
    from_sdk_pose(pose)
    errors = read_value(arm, "get_err_warn_code")
    result = {
        "timestamp_utc": utc_now(),
        "connected": bool(arm.connected),
        "q_measured_rad": q.tolist(),
        "tcp_measured_mm_rad": list(pose),
        "state": int(read_value(arm, "get_state")),
        "mode": int(arm.mode),
        "error_code": int(errors[0]),
        "warning_code": int(errors[1]),
    }
    if not arm.connected:
        raise RuntimeError("Controller disconnected during read")
    return result

# Extend the snapshot with controller identity and installed limits
def inspect_controller(arm):
    result = snapshot(arm)
    result.update(
        robot_serial=read_value(arm, "get_robot_sn"),
        firmware_version=read_value(arm, "get_version"),
        sdk_version=version("xarm-python-sdk"),
        axis=int(arm.axis),
        device_type=int(arm.device_type),
        simulation_robot=bool(arm.is_simulation_robot),
        tcp_offset_mm_rad=list(arm.tcp_offset),
        world_offset_mm_rad=list(arm.world_offset),
        payload=arm.tcp_load,
        joint_speed_limit_rad_s=list(arm.joint_speed_limit),
        joint_acc_limit_rad_s2=list(arm.joint_acc_limit),
        suppressed_sdk_fault_clears=getattr(arm, "_lab_suppressed_fault_clears", None),
        units="joint rad; TCP mm, rad; R=Rz(yaw) Ry(pitch) Rx(roll)",
    )
    return result


# Validate the selected physical swing configuration before using it.
def validate_fast_config(c, nominal_joint_limits=False):
    """Validate joint-motion facts without requiring a supervisor or IK record IDs.

    This profile commands joint angles directly in the robot base frame. It
    does not consume a user-calibrated external world frame or controller IK.
    Active TCP/identity/payload readback and FK consistency are still checked
    against the real arm in live_preflight()."""
    if not isinstance(c, dict):
        raise ValueError("A controller configuration is required")
    # A Docker-only profile cannot authorize a physical robot operation.
    if c.get("environment") == "docker_virtual":
        raise ValueError("Docker profiles cannot authorize physical motion")
    for key in ("robot_ip", "robot_serial", "firmware_version"):
        if not isinstance(c.get(key), str) or not c[key].strip() or "REQUIRED" in c[key]:
            raise ValueError("Missing controller identity: " + key)
    ipaddress.ip_address(c["robot_ip"])
    validate_transform(c.get("T_world_base"))
    validate_transform(c.get("T_flange_tcp"))
    offset = np.asarray(c.get("controller_world_offset_mm_rad"), dtype=float)
    if offset.shape != (6,) or not np.isfinite(offset).all() or np.linalg.norm(offset) > 1e-10:
        raise ValueError(
            "Record a verified zero controller world offset; it is never reset automatically"
        )
    if c.get("gripper_variant") != "narrow":
        raise ValueError("Revalidate geometry for the actual gripper")
    mass = c.get("payload_kg")
    center = np.asarray(c.get("payload_cog_mm"), dtype=float)
    if not isinstance(mass, (int, float)) or not np.isfinite(mass) or (not 0 <= mass <= 0.6):
        raise ValueError("Record the reviewed payload")
    if center.shape != (3,) or not np.isfinite(center).all():
        raise ValueError("Record the payload centre of gravity")
    if c.get("motion_profile") != "mode0_fast_swing":
        raise ValueError(
            "Fast swing requires a reviewed motion_profile=mode0_fast_swing configuration"
        )
    if c.get("sdk_version") != SDK_VERSION or version("xarm-python-sdk") != SDK_VERSION:
        raise ValueError("SDK version differs from inspected version")
    if c.get("reference_frame") != "robot_base" or not np.allclose(
        c["T_world_base"], np.eye(4), atol=1e-08, rtol=0
    ):
        raise ValueError("Scene base frame requires revalidation")
    validate_frame(c)
    # Validate configured speeds, acceleration and nonnegative clearance
    speed_cap = joint_acceptance_cap(c, nominal_joint_limits)
    if c.get("joint_speed_acceptance_policy") == "manufacturer_180_deg_s":
        command_joint_speed(c)
    clearance_margin(c.get("minimum_clearance_m", CLEARANCE))
    acceleration_cap = (
        np.deg2rad(1145.0)
        if nominal_joint_limits or c.get("command_limits_policy") == "nominal_lite6"
        else JOINT_ACC
    )
    for key, cap in (
        ("joint_speed_limit_rad_s", speed_cap),
        ("joint_acc_limit_rad_s2", acceleration_cap),
        ("tcp_speed_limit_m_s", TCP_SPEED),
    ):
        value = c.get(key)
        if not isinstance(value, (int, float)) or not np.isfinite(value) or (not 0 < value <= cap):
            raise ValueError("Invalid fast profile limit: " + key)
    return c

# Final live-motion gate: confirm state, limits, start pose and FK consistency
def live_preflight(
    arm,
    config,
    expected_start,
    required_joint_speed=0.0,
    required_tcp_speed=0.0,
    nominal_joint_limits=False,
):
    validate_fast_config(config, nominal_joint_limits=nominal_joint_limits)
    info = inspect_controller(arm)
    preflight(arm, config)
    if info["axis"] != 6 or info["device_type"] != 9 or info["simulation_robot"]:
        raise RuntimeError("A physical Lite6 is required")
    if info["mode"] != 0 or info["state"] != 2 or info["error_code"] or info["warning_code"]:
        raise RuntimeError(
            f"Fault-free, ready mode 0 required; no automatic recovery (mode={info['mode']}, state={info['state']}, error={info['error_code']}, warning={info['warning_code']})"
        )
    # Reject queued commands and changes in the measured starting position
    if read_value(arm, "get_cmdnum") != 0:
        raise RuntimeError("Controller queue must be empty before starting")
    if np.max(abs(np.array(info["q_measured_rad"]) - expected_start)) > 0.002:
        raise RuntimeError("Measured start changed: rebuild the automatic approach")
    # Confirm reduced mode and sufficient speed allowance for the reviewed plan.
    reduced = read_value(arm, "get_reduced_states", is_radian=True)
    if (
        config.get("active_tcp_policy") == POLICY
        or config.get("reviewed_controller_reduced_caps") is not None
    ):
        validate_reduced_caps(config, reduced)
    elif (
        len(reduced) < 4
        or reduced[0] != 1
        or (not 0 < reduced[2] <= config["tcp_speed_limit_m_s"] * 1000)
        or (not 0 < reduced[3] <= config["joint_speed_limit_rad_s"])
    ):
        raise RuntimeError(
            "Reduced mode and reviewed speed limits must be configured on the controller"
        )
    if reduced[3] + 1e-06 < required_joint_speed or reduced[2] / 1000 + 1e-06 < required_tcp_speed:
        raise RuntimeError(
            "Controller reduced limits would slow the plan beyond its estimated timing; re-plan at those limits"
        )
    for key, field in (
        ("joint_speed_limit_rad_s", "joint_speed_limit_rad_s"),
        ("joint_acc_limit_rad_s2", "joint_acc_limit_rad_s2"),
    ):
        bounds = np.array(info[field])
        if bounds.shape != (2,) or not bounds[0] <= config[key] <= bounds[1]:
            raise RuntimeError("Controller would clamp the requested limit: " + key)
    # Compare SDK-reported TCP pose with independent forward kinematics
    predicted = Kinematics("nominal").fk(info["q_measured_rad"], tcp=False) @ np.array(
        config["T_flange_tcp"]
    )
    error = pose_error(from_sdk_pose(info["tcp_measured_mm_rad"]), predicted)
    if np.linalg.norm(error[:3]) > 0.005 or np.linalg.norm(error[3:]) > np.deg2rad(2):
        raise RuntimeError("Measured pose disagrees with the reviewed kinematic frame")
    info["reduced_states"] = reduced
    return info


# Standardize SDK error-code handling.
def checked(code, operation):
    if code != 0:
        raise RuntimeError(f"{operation} failed with SDK code {code}")

# Convert the SDK joint response to the six physical arm joints.
def sdk_joints(values):
    """Protocol may return seven slots; preserve raw record and use six arm joints."""
    a = np.asarray(values, dtype=float)
    if a.shape not in ((6,), (7,)) or not np.isfinite(a).all():
        raise ValueError("SDK joint vector must contain six joints or seven protocol slots")
    return joint_vector(a[:6])

# Convert an SI homogeneous transform to the SDK position/Euler format
def sdk_pose(T):
    """SI homogeneous pose -> [mm,mm,mm,roll,pitch,yaw in rad], R=Rz Ry Rx."""
    T = validate_transform(T)
    return np.r_[T[:3, 3] * 1000.0, Rotation.from_matrix(T[:3, :3]).as_euler("xyz")].tolist()

# Convert the SDK position/Euler format to an SI homogeneous transform
def from_sdk_pose(pose):
    p = np.asarray(pose, dtype=float)
    if p.shape != (6,) or not np.isfinite(p).all():
        raise ValueError("Invalid SDK pose")
    return transform(Rotation.from_euler("xyz", p[3:]).as_matrix(), p[:3] / 1000.0)

def config_hash(config):
    return hashlib.sha256(
        json.dumps(config, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()

# Validate the measured hardware profile
def validate_config(c, motion=False):
    if not isinstance(c, dict):
        raise ValueError("A measured hardware configuration is required")
    if c.get("environment") == "docker_virtual":
        raise ValueError("Docker profiles cannot authorize physical acquisition or motion")
    for k in [
        "robot_ip",
        "robot_serial",
        "firmware_version",
    ]:
        if not isinstance(c.get(k), str) or not c[k].strip() or "REQUIRED" in c[k]:
            raise ValueError(f"Missing measured configuration: {k}")
    ipaddress.ip_address(c["robot_ip"])
    validate_transform(c.get("T_world_base"))
    validate_transform(c.get("T_flange_tcp"))
    if c.get("ik_pose_frame") not in ("flange", "active_tcp"):
        raise ValueError("Specify whether controller IK uses the flange or active TCP")
    offset = np.asarray(c.get("controller_world_offset_mm_rad"), dtype=float)
    if offset.shape != (6,) or not np.isfinite(offset).all():
        raise ValueError("Record controller world offset")
    if np.linalg.norm(offset) > 1e-10:
        raise ValueError(
            "This adapter requires a supervised zero controller world offset; it never resets it"
        )
    if c.get("gripper_variant") != "narrow":
        raise ValueError("Revalidate geometry for the actual gripper")
    mass = c.get("payload_kg")
    if not isinstance(mass, (int, float)) or not np.isfinite(mass) or (not 0 <= mass <= 0.6):
        raise ValueError("Valid measured payload including the tool is required")
    center = np.asarray(c.get("payload_cog_mm"), dtype=float)
    if center.shape != (3,) or not np.isfinite(center).all():
        raise ValueError("Record payload centre of gravity")
    # Legacy commissioning requirements for reduced-speed initial motion
    if motion:
        for k, cap in [("joint_speed_limit_rad_s", 0.5), ("tcp_speed_limit_m_s", 0.125)]:
            v = c.get(k)
            if not isinstance(v, (int, float)) or not np.isfinite(v) or (not 0 < v <= cap):
                raise ValueError(f"Commissioning reduced limit invalid: {k}")
        scale = c.get("execution_speed_scale")
        if not isinstance(scale, (int, float)) or not np.isfinite(scale) or (not 0 < scale <= 0.25):
            raise ValueError("First hardware execution must be <=25% of reference speed")
    return c


# Connect using the IP recorded in the approved configuration
def connect_real(c):
    return connect_readonly(c["robot_ip"])

# Check physical controller identity, faults, reference frames and payload
def preflight(arm, c):
    if not arm.connected or arm.axis != 6:
        raise RuntimeError("Connected six-axis Lite6 required")
    code, sn = arm.get_robot_sn()
    checked(code, "get_robot_sn")
    code, version = arm.get_version()
    checked(code, "get_version")
    if sn != c["robot_serial"] or version != c["firmware_version"]:
        raise RuntimeError("Robot identity/firmware differs from reviewed configuration")
    if arm.error_code or arm.warn_code:
        raise RuntimeError("Controller error or warning active")
    if not np.allclose(
        np.asarray(arm.world_offset), c["controller_world_offset_mm_rad"], atol=1e-06, rtol=0
    ):
        raise RuntimeError("Controller world offset mismatch")
    # Require the active TCP to match the reviewed calibration.
    expected = validate_transform(c["T_flange_tcp"])
    actual = from_sdk_pose(arm.tcp_offset)
    if not np.allclose(actual, expected, atol=1e-06, rtol=0):
        raise RuntimeError("Active TCP differs from reviewed calibration")
    # Require the configured tool mass and centre of gravity to match.
    load = arm.tcp_load
    if abs(load[0] - c["payload_kg"]) > 0.0001 or not np.allclose(
        load[1], c["payload_cog_mm"], atol=0.1, rtol=0
    ):
        raise RuntimeError(
            f"Payload configuration mismatch: controller={load!r}; expected mass={c['payload_kg']} kg, CoG={c['payload_cog_mm']} mm"
        )
    return {"serial": sn, "firmware": version, "axis": arm.axis}


# Inspect motor-enable and brake-release flags for all six axes.
def motors_ready(arm):
    """Read the six motor enable/brake flags exposed by XArmAPI 1.18.4.

    A brake flag of 1 means released. Reserved slots after axis six are
    ignored, matching the SDK's own readiness calculation. Mode, state,
    faults and report freshness are checked separately by motion preflight."""
    if arm.axis != 6:
        return False
    enabled = arm.motor_enable_states
    brakes = arm.motor_brake_states
    return (
        len(enabled) >= 6
        and len(brakes) >= 6
        and all((value == 1 for value in enabled[:6]))
        and all((value == 1 for value in brakes[:6]))
    )

# Pin the inspected UFACTORY SDK version to preserve known behavior
def require_sdk_version():
    if version("xarm-python-sdk") != "1.18.4":
        raise RuntimeError("Read-only connection guard requires inspected xarm-python-sdk==1.18.4")

# Override internal SDK fault-clear calls to preserve the observed fault state.
def install_fault_guards(arm):
    require_sdk_version()
    core = arm.arm
    arm._lab_suppressed_fault_clears = {"warning": 0, "error": 0}

    def preserve_warning(*args, **kwargs):
        arm._lab_suppressed_fault_clears["warning"] += 1
        return 2

    def preserve_error(*args, **kwargs):
        arm._lab_suppressed_fault_clears["error"] += 1
        return 1

    core.clean_warn = preserve_warning
    core.clean_error = preserve_error

# Bound the SDK version-handshake loop; this is not a motion safety watchdog.
def bounded_connect(arm, timeout_s=10.0, clock=time.monotonic):
    """Bound the SDK's repeated version query loop, including empty successes.

    SDK socket connect/read operations have their own timeouts. This bound is
    checked at query boundaries, not a hard-real-time watchdog or safety stop."""
    core = arm.arm
    original = core.get_version
    deadline = clock() + timeout_s

    def get_version(*args, **kwargs):
        if clock() >= deadline:
            raise TimeoutError("Controller version handshake exceeded deadline")
        value = original(*args, **kwargs)
        if clock() >= deadline:
            raise TimeoutError("Controller version response exceeded deadline")
        return value

    core.get_version = get_version
    try:
        arm.connect()
    finally:
        core.get_version = original

# Select the permitted joint-speed ceiling for reference acceptance
def joint_acceptance_cap(config, nominal_joint_limits=False):
    policy = config.get("joint_speed_acceptance_policy", "project")
    if policy not in ("project", "manufacturer_180_deg_s"):
        raise ValueError("Unknown joint speed acceptance policy")
    return math.pi if nominal_joint_limits or policy == "manufacturer_180_deg_s" else 1.0

# Validate the actual joint-speed limit used in motion commands
def command_joint_speed(config):
    value = config.get("command_joint_speed_limit_rad_s", config["joint_speed_limit_rad_s"])
    policy = config.get("command_limits_policy", "project")
    if policy not in ("project", "nominal_lite6"):
        raise ValueError("Unknown command limits policy")
    cap = math.pi if policy == "nominal_lite6" else 1.0
    if (
        not isinstance(value, (float, int))
        or not math.isfinite(value)
        or (not 0 < value <= min(cap, config["joint_speed_limit_rad_s"]))
    ):
        raise ValueError("Invalid commanded joint speed limit")
    return value

def clearance_margin(value=0.008):
    if not isinstance(value, (float, int)) or not math.isfinite(value) or value < 0:
        raise ValueError("Extra model clearance must be finite and nonnegative")
    return float(value)


# Identify when acceleration exceedances are diagnostic only in Studio Sim.
def diagnostic_only(review, config):
    policy = config.get("simulation_target_acceleration_policy", "enforce")
    if policy not in ("enforce", "diagnostic_only"):
        raise ValueError("Unknown simulation target acceleration policy")
    return policy == "diagnostic_only" and review.get("source") == "UFACTORY_STUDIO_SIMULATION"


# Quantify isolated speed-limit exceedances in recorded virtual targets.
def assess(t, values, limit, maximum_run_s=0.02, maximum_fraction=0.05):
    t = np.asarray(t, dtype=float)
    values = np.asarray(values, dtype=float)
    if (
        t.ndim != 1
        or values.shape != t.shape
        or len(t) < 2
        or (not np.isfinite(np.r_[t, values, limit, maximum_run_s, maximum_fraction]).all())
        or np.any(np.diff(t) <= 0)
        or (limit <= 0)
        or (maximum_run_s <= 0)
        or (not 0 < maximum_fraction < 1)
    ):
        raise ValueError("Finite ordered speed samples and positive transient criteria required")
    # Weight exceedances by duration and measure the longest consecutive run.
    weights = np.r_[np.diff(t), np.diff(t)[-1]]
    over = values > limit + 0.001
    running = longest = 0.0
    for dt, flag in zip(weights, over):
        running = running + dt if flag else 0.0
        longest = max(longest, running)
    fraction = float(weights[over].sum() / weights.sum())
    return dict(
        passed=bool(longest <= maximum_run_s + 1e-09 and fraction <= maximum_fraction),
        raw_peak=float(values.max()),
        limit=float(limit),
        over_limit_samples=int(over.sum()),
        maximum_over_limit_run_s=float(longest),
        over_limit_time_fraction=fraction,
        maximum_allowed_run_s=maximum_run_s,
        maximum_allowed_fraction=maximum_fraction,
        filtered=False,
        scope="Virtual-target diagnostic convention, not a manufacturer transient rating",
    )

# Enable transient-speed diagnostics only for the reviewed Studio simulation.
def virtual_policy(review, config):
    policy = config.get("simulation_target_speed_policy", "enforce")
    if policy not in ("enforce", "isolated_transients_diagnostic"):
        raise ValueError("Unknown simulation target speed policy")
    return (
        policy == "isolated_transients_diagnostic"
        and review.get("source") == "UFACTORY_STUDIO_SIMULATION"
    )
