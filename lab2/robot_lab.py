"""Windows laboratory CLI. No controller connection without an explicit opt-in."""
import argparse
import json
import os
from pathlib import Path
import sys
import numpy as np
from lite6lab import diagnostics as diag
from lite6lab import session


def write_new(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as f:
        json.dump(value, f, indent=2, allow_nan=False)
        f.write("\n")


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("command", choices=["diagnose", "jog", "swing", "preflight", "ik", "analyze-ik", "export-log"])
    p.add_argument("--ip", default=os.environ.get("LITE6_IP"))
    p.add_argument("--connect", action="store_true", help="Allow read-only connection")
    p.add_argument("--execute", action="store_true", help="Allow motion, also requires --connect and typed confirmation")
    p.add_argument("--enable", action="store_true", help="Enable motors after motion confirmation; never recovers a stopped robot")
    p.add_argument("--config", type=Path)
    p.add_argument("--record", type=Path, help="Genuine controller IK JSON for swing rehearsal")
    p.add_argument("--output", type=Path, help="New log/JSON/CSV filename; existing files are never overwritten")
    p.add_argument("--start-deg", nargs=6, type=float, help="Six reviewed starting angles; required for jog")
    p.add_argument("--delta-deg", nargs=6, type=float, help="One/two approved joint increments, each <=1 degree")
    p.add_argument("--start-s", type=float, default=0.)
    p.add_argument("--end-s", type=float, help="Reference time at which this rehearsal stops")
    return p


def main(argv=None):
    p = parser(); a = p.parse_args(argv)
    if a.execute and (not a.connect or a.command not in ("jog", "swing")):
        p.error("--execute requires --connect and jog/swing")
    if a.enable and not a.execute:
        p.error("--enable requires --execute")
    if a.connect and (a.output is None or a.output.exists()):
        p.error("Controller access requires a new --output filename")
    c = json.loads(a.config.read_text(encoding="utf-8-sig")) if a.config else None
    record = json.loads(a.record.read_text(encoding="utf-8-sig")) if a.record else None
    ip = a.ip or (c or {}).get("robot_ip")
    if c and a.ip and a.ip != c["robot_ip"]:
        p.error("--ip and reviewed configuration disagree")
    if a.command == "export-log":
        if not a.record or not a.output or a.connect:
            p.error("export-log requires --record JSONL --output CSV, without --connect")
        print(json.dumps(session.export_log(a.record, a.output), indent=2)); return
    if a.command == "analyze-ik":
        if not record or not a.output or a.connect:
            p.error("analyze-ik requires --record JSON --output NEW_DIRECTORY, without --connect")
        from lite6lab.task4 import export_analysis
        print(json.dumps(export_analysis(record, a.output), indent=2)); return
    if a.command == "diagnose":
        if not a.connect:
            print(json.dumps(diag.diagnose(), indent=2)); return
        log = session.Journal(a.output, "diagnose", "READ_ONLY_HARDWARE")
        try:
            result = diag.diagnose(ip, True)
            log.base["firmware_version"] = result["firmware_version"]
            log.write("diagnostic_complete", **result)
            print(json.dumps(result, indent=2))
        except BaseException as exc:
            log.write("failed", error=str(exc), partial_diagnostic=getattr(exc,"partial_diagnostic",None)); raise
        finally:
            log.close()
        return
    if a.command == "ik":
        from lite6lab.task4 import acquire
        requests = json.loads((session.LAB/"results/final/task4_pose_requests.json").read_text())
        if a.connect and c is None:
            p.error("IK acquisition requires --config (measured frames and identity)")
        try:
            result = acquire(requests, c, execute=a.connect)
        except BaseException as exc:
            if a.output:
                write_new(a.output, getattr(exc, "acquisition_record", {"complete": False, "error": str(exc)}))
            raise
        if a.output:
            write_new(a.output, result)
        print(json.dumps({k: v for k, v in result.items() if k not in ("records", "requests")}, indent=2)); return
    if a.command == "jog" or a.delta_deg is not None:
        if a.start_deg is None or a.delta_deg is None:
            p.error("Jog needs --start-deg (actual reviewed pose) and --delta-deg; no assumed home")
        targets = session.jog_targets(np.deg2rad(a.start_deg), a.delta_deg)
        times = None
    else:
        if a.connect and record is None:
            p.error("Connected swing preflight requires --record genuine controller IK")
        times, targets = session.swing_targets(a.start_s, a.end_s, record)
    limits = c or {"joint_speed_limit_rad_s": .01, "joint_acc_limit_rad_s2": .02, "tcp_speed_limit_m_s": .025}
    audit = session.audit_path(targets, limits["joint_speed_limit_rad_s"], limits["joint_acc_limit_rad_s2"], limits["tcp_speed_limit_m_s"])
    result = {"mode": "MODE0_REHEARSAL_PLAN", "connected": False, "audit": audit,
              "command_count": len(targets)-1, "first_q_deg": np.rad2deg(targets[0]).tolist(),
              "last_q_deg": np.rad2deg(targets[-1]).tolist(),
              "reference_interval_s": None if times is None else [float(times[0]), float(times[-1])],
              "baseline_timing_preserved_in_saved_files": True,
              "execution_blockers": ["Physical identity, frames, limits, scene and start pose require live preflight",
                                     "Instructor approval and typed confirmation required",
                                     "Rehearsal uses controller timing and stops; timed servo remains unqualified"]}
    print(json.dumps(result, indent=2))
    if not a.connect:
        result["planned_calls"] = [{"api": "set_servo_angle", "angle": q.tolist(), "is_radian": True,
                                    "speed": limits["joint_speed_limit_rad_s"], "mvacc": limits["joint_acc_limit_rad_s2"],
                                    "radius": -1, "wait": False} for q in targets[1:]]
        if a.output:
            write_new(a.output, result)
            print("Complete planned command sequence:", a.output)
        else:
            print(json.dumps(result["planned_calls"], indent=2))
        return
    session.validate_session(c)
    if record is not None:
        from lite6lab.hardware import config_hash, MOTION_KEYS
        from lite6lab.task4 import validate_controller_motion, controller_plan
        if record.get("configuration_sha256") != config_hash({k:v for k,v in c.items() if k not in MOTION_KEYS}):
            raise ValueError("Controller record calibration differs from configuration")
        validate_controller_motion(record, controller_plan(record), c, check_timing=False)
    log = session.Journal(a.output, a.command, "HARDWARE_MOTION" if a.execute else "READ_ONLY_PREFLIGHT")
    arm = None
    try:
        log.write("plan_validated", plan=result)
        arm = diag.connect_readonly(ip)
        if a.execute:
            session.execute_waypoints(arm, c, targets, log, a.enable)
        else:
            info = session.motion_preflight(arm, c, targets)
            log.base["firmware_version"] = info["firmware_version"]
            log.write("preflight_passed_no_motion", diagnostics=info)
            print(json.dumps(info, indent=2))
    except BaseException as exc:
        log.write("failed", error=str(exc) or type(exc).__name__); raise
    finally:
        try:
            if arm is not None:
                arm.disconnect()
                log.write("disconnected")
        finally:
            log.close()


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, TimeoutError, OSError, KeyboardInterrupt) as exc:
        print("STOP:", str(exc) or type(exc).__name__, file=sys.stderr)
        sys.exit(2)
