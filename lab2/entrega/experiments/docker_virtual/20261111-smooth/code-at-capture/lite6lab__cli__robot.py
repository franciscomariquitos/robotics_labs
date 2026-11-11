r"""
Windows laboratory CLI. No controller connection without an explicit opt-in.

Notas de leitura (PT)
Adaptador interno dos comandos SDK e commissioning. Distingue leitura, plano e movimento, exige
nomes novos para os logs e regista falhas antes de desligar. A CLI pública delega aqui os
caminhos já cobertos pelos testes de segurança.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import numpy as np
from lite6lab.robot import diagnostics as diag
from lite6lab.robot import session
from lite6lab.io import write_new




def parser():
    r"""
    Notas de leitura (PT)
    Define argumentos sem os executar. Os flags connect/execute/enable são independentes e
    recebem validação adicional antes de entrar em caminhos com efeitos no robô.
    """
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("command", choices=["diagnose", "jog", "swing", "swing-fast", "swing-continuous", "preflight", "ik", "analyze-ik", "export-log"])
    p.add_argument("--ip", default=os.environ.get("LITE6_IP"))
    p.add_argument("--connect", action="store_true", help="Allow read-only connection")
    p.add_argument("--execute", action="store_true", help="Allow motion, also requires --connect and typed confirmation")
    p.add_argument("--enable", action="store_true", help="Enable motors after motion confirmation; never recovers a stopped robot")
    p.add_argument("--config", type=Path)
    p.add_argument("--trajectory", type=Path, help="swing-fast: hash-verified approved swing JSON; otherwise uses the historical frozen swing")
    p.add_argument("--review", type=Path, help="swing-continuous: native controller/Studio trace for these exact blended commands")
    p.add_argument("--record", type=Path, help="Genuine controller IK JSON for swing rehearsal")
    p.add_argument("--output", type=Path, help="New log/JSON/CSV filename; existing files are never overwritten")
    p.add_argument("--start-deg", nargs=6, type=float, help="Six reviewed starting angles; required for jog")
    p.add_argument("--delta-deg", nargs=6, type=float, help="One/two approved joint increments, each <=1 degree")
    p.add_argument("--start-s", type=float, default=0.)
    p.add_argument("--end-s", type=float, help="Reference time at which this rehearsal stops")
    p.add_argument("--duration", type=float, default=25., help="swing-fast: desired swing duration, 20..30 seconds")
    p.add_argument("--max-total-s", type=float, help="Motion budget: defaults to 45 s for continuous, 30 s for stopped swing")
    p.add_argument('--command-profile', choices=('reference', 'continuous_fast', 'continuous_fast_adaptive', 'continuous_smooth_adaptive'), default='reference')
    p.add_argument('--blend-mm', type=float, default=.5)
    p.add_argument('--sampling-nodes', type=int, default=257)
    return p


def main(argv=None):
    r"""
    Notas de leitura (PT)
    Valida os argumentos e opt-ins, prepara a referência e delega a operação adequada. Mantém
    diagnóstico, planeamento e execução como caminhos distintos e devolve erro se o
    plano/verificação falhar.
    """
    p = parser(); a = p.parse_args(argv)
    if (a.command_profile != 'reference' or a.blend_mm != .5 or a.sampling_nodes != 257) and a.command != 'swing-continuous':
        p.error('Continuous profile options require swing-continuous')
    if a.max_total_s is None:
        a.max_total_s = 45. if a.command == 'swing-continuous' else 30.
    if a.execute and (not a.connect or a.command not in ("jog", "swing", "swing-fast", "swing-continuous")):
        p.error("--execute requires --connect and a motion command")
    if a.enable and not a.execute:
        p.error("--enable requires --execute")
    if a.trajectory and a.command not in ('swing-fast', 'swing-continuous'):
        p.error('--trajectory applies only to swing-fast/swing-continuous')
    if a.review and a.command != 'swing-continuous':
        p.error('--review applies only to swing-continuous')
    if a.command == 'swing-continuous' and a.execute and not a.review:
        p.error('Continuous execution needs --review with the matching native-controller trace; no stopped fallback')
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
        from lite6lab.analysis.task4 import export_analysis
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
        from lite6lab.analysis.task4 import acquire
        from lite6lab.analysis.current_swing import selected_requests
        requests = selected_requests(active_tcp=c["T_flange_tcp"] if c else None)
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
    if a.command in ("swing-fast", "swing-continuous"):
        continuous = a.command == 'swing-continuous'
        if continuous:
            from lite6lab.robot import continuous_swing as fast_swing
        else:
            from lite6lab.robot import fast_swing
        reference, reference_metadata = None, None
        if a.trajectory:
            from lite6lab.swing.approved_swing import load_approved
            reference, reference_metadata = load_approved(a.trajectory)
        if a.record or a.delta_deg is not None or a.end_s is not None or a.start_s != 0:
            p.error("swing-fast uses the frozen whole-swing joint reference; segment/IK-record options do not apply")
        if not a.connect and a.start_deg is None:
            p.error("Offline automatic approach needs --start-deg; connected runs read the actual joints")
        if a.execute and c is None:
            p.error("Physical execution requires a reviewed fast profile --config")
        limits = c if c and c.get("motion_profile") == "mode0_fast_swing" else {
            "joint_speed_limit_rad_s": .65, "joint_acc_limit_rad_s2": 1., "tcp_speed_limit_m_s": .25}
        def make_fast_plan(start):
            r"""
            Notas de leitura (PT)
            Constrói o plano a partir da pose recebida e liga-o à revisão nativa, se fornecida.
            Não envia comandos; uma revisão de outra fila ou geometria é rejeitada.
            """
            options = dict(reference=reference) if reference is not None else {}
            if reference is not None and not continuous:
                options['nodes'] = 5
            if continuous and (a.command_profile != 'reference' or a.blend_mm != .5 or a.sampling_nodes != 257):
                options.update(command_profile=a.command_profile, blend_mm=a.blend_mm, sampling_nodes=a.sampling_nodes)
            plan = fast_swing.build_plan(start, a.duration, a.max_total_s,
                limits["joint_speed_limit_rad_s"], limits["joint_acc_limit_rad_s2"], limits["tcp_speed_limit_m_s"], **options)
            if reference_metadata:
                plan.update(reference_metadata)
            if continuous and a.review:
                review, _ = fast_swing.load_review(a.review, plan, c)
                plan.update(native_review=review, native_geometry_verified=True,
                            execution_ready=plan['passed'])
            return plan
        if not a.connect:
            result = make_fast_plan(np.deg2rad(a.start_deg))
            if a.output:
                write_new(a.output, result)
            print(json.dumps(result, indent=2))
            return result
        log = session.Journal(a.output, a.command, "HARDWARE_MOTION" if a.execute else "READ_ONLY_PLAN")
        arm = None
        try:
            arm = diag.connect_readonly(ip)
            if a.execute:
                options = (dict(reference=reference, reference_metadata=reference_metadata)
                           if reference is not None else {})
                if continuous:
                    options['review_path'] = a.review
                    if a.command_profile != 'reference' or a.blend_mm != .5 or a.sampling_nodes != 257:
                        options.update(command_profile=a.command_profile, blend_mm=a.blend_mm, sampling_nodes=a.sampling_nodes)
                elif reference is not None:
                    options['nodes'] = 5
                result = fast_swing.execute(arm, c, log, a.duration, a.max_total_s, a.enable, **options)
            else:
                measured = diag.snapshot(arm)
                result = make_fast_plan(measured["q_measured_rad"])
                result["connected"] = True
                log.write("fast_plan_no_motion", plan=result, measured=measured)
            print(json.dumps(result, indent=2))
            return result
        except BaseException as exc:
            log.write("failed", error=str(exc) or type(exc).__name__)
            raise
        finally:
            try:
                if arm is not None:
                    arm.disconnect()
                    log.write("disconnected")
            finally:
                log.close()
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
        from lite6lab.robot.hardware import config_hash, MOTION_KEYS
        from lite6lab.analysis.task4 import validate_controller_motion, controller_plan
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
