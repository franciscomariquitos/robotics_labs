r"""
Supervised mode-0 commissioning; saved Task 2 reference is never modified.

The controller interpolates stopped joint moves. This is a rehearsal, not a
claim to reproduce the time law of the simulated swing. All defaults are offline.

Notas de leitura (PT)
Commissioning e diário da sessão. Cada tentativa usa um ficheiro novo, escrito e descarregado
progressivamente. As rotinas históricas de jog/rehearsal têm limites próprios e não devem ser
confundidas com o swing contínuo atual.
"""
from pathlib import Path
from importlib.metadata import version
import csv
import json
import time
import numpy as np
from .diagnostics import utc_now, connect_readonly, inspect, snapshot, read_value
from .hardware import checked, validate_config, preflight, from_sdk_pose, sdk_pose
from ..core.kinematics import Kinematics, LIMITS, pose_error, transform, joint_vector
from .sdk_guard import motors_ready
from ..paths import LAB

SDK_VERSION = "1.18.4"
CHECKS = ("mounting_reviewed", "workspace_reviewed", "estop_verified", "instructor_authorized",
          "scene_matches_simulation", "gripper_open_verified", "mode0_interpolation_reviewed")


class Journal:
    r"""
    Exclusive, append-and-flush log: even interrupted attempts retain evidence.

    Notas de leitura (PT)
    Diário exclusivo JSONL da tentativa, descarregado após cada evento. Guarda proveniência,
    timestamps e contexto de falha mesmo quando a execução não chega ao fim.
    """
    def __init__(self, path, test, mode):
        r"""
        Notas de leitura (PT)
        Cria o diário JSONL em modo exclusivo x, criando a pasta se necessário. path identifica
        um ficheiro novo; test e mode identificam o ensaio e a sua proveniência. Inicializa
        campos de feedback por preencher e grava imediatamente o evento started. Não estabelece
        ligação ao robô.
        """
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open("x", encoding="utf-8")
        self.base = {"test_id": self.path.stem, "test": test, "test_mode": mode,
                     "sdk_version": version("xarm-python-sdk"), "firmware_version": None,
                     "q_command_rad": None, "q_measured_rad": None,
                     "tcp_command_mm_rad": None, "tcp_measured_mm_rad": None,
                     "duration_s": None, "error_code": None, "warning_code": None}
        self.write("started")

    def write(self, outcome, **data):
        r"""
        Notas de leitura (PT)
        Acrescenta um evento JSON estrito e faz flush para conservar registos em falha.
        """
        self.file.write(json.dumps({**self.base, "timestamp_utc": utc_now(), "outcome": outcome,
                                    **data}, allow_nan=False) + "\n")
        self.file.flush()

    def close(self):
        r"""
        Notas de leitura (PT)
        Fecha o ficheiro do diário. É chamado no finally para terminar a sessão de registo mesmo
        quando houve rejeição, exceção ou interrupção.
        """
        self.file.close()


def export_log(path, output):
    r"""
    Notas de leitura (PT)
    Exporta todas as linhas do JSONL para CSV com campos compostos serializados. Abre o destino
    em modo exclusivo para não substituir um registo anterior.
    """
    rows = [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines() if line]
    keys = sorted(set().union(*(row.keys() for row in rows)))
    with Path(output).open("x", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: json.dumps(v) if isinstance(v, (dict, list)) else v for k, v in row.items()})
    return {"rows": len(rows), "csv": str(output)}


def validate_session(c):
    r"""
    Notas de leitura (PT)
    Valida o perfil conservador de commissioning, incluindo SDK, verificações manuais, frames e
    limites muito reduzidos. Este perfil histórico tem restrições de TCP próprias.
    """
    validate_config(c)
    if c.get("sdk_version") != SDK_VERSION or version("xarm-python-sdk") != SDK_VERSION:
        raise ValueError("This preparation was inspected with xarm-python-sdk==1.18.4")
    for key in CHECKS:
        if c.get(key) is not True:
            raise ValueError("Manual review required: " + key)
    for key in ("physical_review_id", "firmware_compatibility_review_id"):
        if not c.get(key) or "REQUIRED" in c[key]:
            raise ValueError("Record instructor/manufacturer review: " + key)
    # Existing nominal scene has exactly these base/tool frames; never reset hardware.
    if not np.allclose(c["T_world_base"], np.eye(4), atol=1e-8, rtol=0) or not np.allclose(
            c["T_flange_tcp"], transform(p=[0, 0, .0811]), atol=1e-6, rtol=0):
        raise ValueError("Measured base/tool differs from model: scene revalidation required")
    for key, cap in (("joint_speed_limit_rad_s", np.deg2rad(2)),
                     ("joint_acc_limit_rad_s2", np.deg2rad(5)), ("tcp_speed_limit_m_s", .025)):
        value = c.get(key)
        if not isinstance(value, (int, float)) or not np.isfinite(value) or not 0 < value <= cap:
            raise ValueError("Invalid approved conservative limit: " + key)
    if not np.isfinite(c.get("motion_timeout_s", np.nan)) or not 1 <= c["motion_timeout_s"] <= 120:
        raise ValueError("motion_timeout_s must be between 1 and 120")
    return c


def jog_targets(start, delta_deg):
    r"""
    Notas de leitura (PT)
    Cria início/alvo para um pequeno teste: uma ou duas juntas e incremento máximo de um grau.
    Requer uma pose inicial lida e revista; não presume uma posição home.
    """
    start = joint_vector(start)
    delta = joint_vector(delta_deg)
    if not 0 < np.max(np.abs(delta)) <= 1 or np.count_nonzero(delta) > 2:
        raise ValueError("Initial test: one or two joints, each at most 1 degree; direction needs approval")
    return np.vstack([start, start + np.deg2rad(delta)])


def swing_targets(start_s=0., end_s=None, record=None):
    r"""
    Notas de leitura (PT)
    Amostra um intervalo do baseline histórico ou da interpolação IK genuína correspondente.
    Subdivide até limitar incrementos e não reetiqueta esta referência como swing atual.
    """
    from ..analysis.evidence import load_final
    from ..analysis.task4 import controller_plan
    swing, plan = load_final()
    if record is not None:
        if record["requests"]["swing"] != swing.to_dict():
            raise ValueError("Controller record belongs to another swing")
        plan = controller_plan(record)
    end_s = swing.duration if end_s is None else end_s
    if not np.isfinite([start_s, end_s]).all() or not 0 <= start_s < end_s <= swing.duration:
        raise ValueError("Segment must be inside the saved reference duration")
    # Adaptive subdivision bounds increments without changing the saved reference.
    count = max(2, int(np.ceil((end_s-start_s)/.05)) + 1)
    while True:
        t = np.linspace(start_s, end_s, count)
        q = plan.at(t)
        if np.max(np.abs(np.diff(q, axis=0))) <= np.deg2rad(1):
            break
        count = count * 2 - 1
        if count > 100000:
            raise ValueError("Unreasonable/discontinuous waypoint sequence")
    return t, q


def audit_path(q, speed, acceleration, tcp_speed=.025):
    r"""
    Sample the complete unblended nominal joint segments, not just endpoints.

    Notas de leitura (PT)
    Audita cada segmento nominal entre alvos quanto a margem, folga e velocidade TCP. O
    refinamento reduz saltos geométricos entre amostras; a montagem real continua a precisar de
    revisão.
    """
    from ..simulation.simulation import make_model, set_configuration, CollisionAudit
    from ..analysis.evidence import load_final
    import mujoco
    q = np.asarray(q, dtype=float)
    if q.ndim != 2 or q.shape[1] != 6 or len(q) < 2 or not np.isfinite(q).all():
        raise ValueError("Expected finite Nx6 trajectory")
    if np.any(q < LIMITS[:, 0]) or np.any(q > LIMITS[:, 1]):
        raise ValueError("Joint limit violation")
    if np.max(np.abs(np.diff(q, axis=0))) > np.deg2rad(1)+1e-10:
        raise ValueError("Rehearsal step exceeds one degree")
    if not np.isfinite([speed, acceleration, tcp_speed]).all() or not (
            0 < speed <= np.deg2rad(2) and 0 < acceleration <= np.deg2rad(5) and 0 < tcp_speed <= .025):
        raise ValueError("Invalid rehearsal speed/acceleration limits")
    swing, _ = load_final()
    model = make_model(swing.ball); data = mujoco.MjData(model); audit = CollisionAudit(model)
    kin = Kinematics("mjcf")
    minimum = .5; samples = 0; tcp_bound = 0.; expected = 0.
    for first, last in zip(q[:-1], q[1:]):
        distance = float(np.max(np.abs(last-first)))
        # Ideal rest-to-rest triangular/trapezoidal timing, before controller jerk/dwell.
        expected += (2*np.sqrt(distance/acceleration) if distance <= speed**2/acceleration
                     else distance/speed + speed/acceleration)
        for point in np.linspace(first, last, max(3, int(np.ceil(distance/.001))+1)):
            set_configuration(model, data, point)
            gap, _, bad = audit.measure(data)
            minimum = min(minimum, gap); samples += 1
            if bad or gap < .008:
                raise ValueError(f"Nominal swept-segment sample failed 8 mm clearance: {gap*1000:.3f} mm")
            # Conservative bound for independently bounded joint speeds.
            bound = np.linalg.norm(np.abs(kin.jacobian(point)[:3]) @ np.full(6, speed))
            tcp_bound = max(tcp_bound, float(bound))
    if tcp_bound > tcp_speed:
        raise ValueError(f"Conservative TCP speed bound {tcp_bound:.5f} m/s exceeds approved limit")
    return {"sample_count": samples, "min_gap_m": minimum, "tcp_speed_bound_m_s": tcp_bound,
            "ideal_duration_s": expected, "duration_note": "Estimate; jerk, controller scheduling and dwell add time",
            "joint_speed_limit_rad_s": speed, "joint_acc_limit_rad_s2": acceleration,
            "scope": "Sampled nominal linear joint interpolation; actual scene/interpolation require supervision"}


def motion_preflight(arm, c, targets):
    r"""
    Notas de leitura (PT)
    Combina diagnóstico vivo e os requisitos do perfil conservador antes do commissioning. Uma
    diferença de frames, identidade, estado ou limites bloqueia o início.
    """
    validate_session(c)
    info = inspect(arm)
    preflight(arm, c)
    if info["axis"] != 6 or info["device_type"] != 9 or info["simulation_robot"]:
        raise RuntimeError("Identity is not a physical Lite 6")
    if info["state"] != 2 or info["mode"] != 0 or info["error_code"] or info["warning_code"]:
        raise RuntimeError("Require fault-free mode 0, feedback state 2; instructor handles stop recovery")
    if read_value(arm, "get_cmdnum") != 0:
        raise RuntimeError("Controller queue is not empty; no automatic clearing")
    reduced = read_value(arm, "get_reduced_states", is_radian=True)
    if len(reduced) < 4 or reduced[0] != 1 or not 0 < reduced[2] <= c["tcp_speed_limit_m_s"]*1000 or not 0 < reduced[3] <= c["joint_speed_limit_rad_s"]:
        raise RuntimeError("Instructor must configure reduced mode with approved TCP/joint speed bounds")
    info["reduced_states"] = reduced
    q = np.array(info["q_measured_rad"])
    if np.max(np.abs(q - targets[0])) > .002:
        raise RuntimeError("Start mismatch >0.002 rad; no automatic approach")
    for key, field in (("joint_speed_limit_rad_s", "joint_speed_limit_rad_s"),
                       ("joint_acc_limit_rad_s2", "joint_acc_limit_rad_s2")):
        bounds = np.asarray(info[field], dtype=float)
        if bounds.shape != (2,) or not np.isfinite(bounds).all() or not bounds[0] <= c[key] <= bounds[1]:
            raise RuntimeError("Requested limit would be clamped by controller: " + key)
    # Detect gross TCP/unit/frame disagreement before motion; nominal DH is not calibration.
    predicted = Kinematics("nominal").fk(q, tcp=False) @ np.array(c["T_flange_tcp"])
    error = pose_error(from_sdk_pose(info["tcp_measured_mm_rad"]), predicted)
    if np.linalg.norm(error[:3]) > .005 or np.linalg.norm(error[3:]) > np.deg2rad(2):
        raise RuntimeError("Task 1 FK disagrees with measured TCP by >5 mm / 2 degrees; inspect frames")
    info["fk_position_error_m"] = float(np.linalg.norm(error[:3]))
    info["fk_orientation_error_rad"] = float(np.linalg.norm(error[3:]))
    return info


def deliberate_confirmation(info, targets, input_fn=input):
    r"""
    Notas de leitura (PT)
    Pede uma confirmação deliberada associada ao robô efetivamente lido. Não aceita um simples
    booleano como substituto da intervenção do operador na bancada.
    """
    print(json.dumps({"robot": info["robot_serial"], "firmware": info["firmware_version"],
                      "mode": "0: stopped joint rehearsal", "commands": len(targets)-1,
                      "start_deg": np.rad2deg(targets[0]).tolist(),
                      "finish_deg": np.rad2deg(targets[-1]).tolist()}, indent=2))
    phrase = "MOVE " + info["robot_serial"]
    if input_fn("Instructor approved, envelope clear, physical E-stop accessible. Type " + phrase + ": ") != phrase:
        raise RuntimeError("Motion confirmation declined")


def execute_waypoints(arm, c, targets, journal, enable=False, input_fn=input,
                      clock=time.monotonic, sleep=time.sleep):
    r"""
    Notas de leitura (PT)
    Executa o rehearsal por alvos parados, observando pose/estado/fila entre comandos. Em
    interrupção ou falha pede stop e conserva o diário; não regressa automaticamente ao início.
    """
    validate_session(c)
    audit_path(targets, c["joint_speed_limit_rad_s"], c["joint_acc_limit_rad_s2"], c["tcp_speed_limit_m_s"])
    info = motion_preflight(arm, c, targets)
    journal.base["firmware_version"] = info["firmware_version"]
    journal.write("preflight_passed", diagnostics=info)
    deliberate_confirmation(info, targets, input_fn)
    # Recheck after the human pause; no motion can follow stale preflight feedback.
    motion_preflight(arm, c, targets)
    active = False
    began = clock()
    try:
        if enable:
            active = True
            checked(arm.motion_enable(enable=True), "motion_enable")
        if not motors_ready(arm):
            raise RuntimeError("Motors not ready: instructor must review initial enable; no automatic recovery")
        for index, (first, target) in enumerate(zip(targets[:-1], targets[1:])):
            motion_preflight(arm, c, np.vstack([first, target]))
            desired = Kinematics("nominal").fk(target, tcp=False) @ np.array(c["T_flange_tcp"])
            fields = {"waypoint": index, "q_command_rad": target.tolist(),
                      "tcp_command_mm_rad": sdk_pose(desired)}
            journal.write("command_planned", **fields)
            active = True
            checked(arm.set_servo_angle(angle=target.tolist(), is_radian=True,
                    speed=c["joint_speed_limit_rad_s"], mvacc=c["joint_acc_limit_rad_s2"],
                    radius=-1, relative=False, wait=False), "set_servo_angle")
            start = clock(); settled = 0
            while True:
                state = snapshot(arm)
                measured = np.array(state["q_measured_rad"])
                journal.write("feedback", **fields, **state, duration_s=clock()-start)
                if state["error_code"] or state["warning_code"] or state["state"] not in (1, 2) or state["mode"] != 0:
                    raise RuntimeError("Controller fault, warning or unexpected state/mode during motion")
                if np.any(measured < np.minimum(first, target)-.005) or np.any(measured > np.maximum(first, target)+.005):
                    raise RuntimeError("Measured joints left reviewed segment envelope")
                tolerance = min(.001, max(float(np.max(np.abs(target-first)))/4, 1e-7))
                near = np.max(np.abs(measured-target)) <= tolerance
                settled = settled+1 if near and state["state"] == 2 and read_value(arm, "get_cmdnum") == 0 else 0
                if settled >= 3:
                    break
                if clock()-start >= c["motion_timeout_s"]:
                    raise TimeoutError("Motion timeout; no retry or automatic return")
                sleep(.05)
            journal.write("waypoint_completed", **fields, **state, duration_s=clock()-start)
        final = motion_preflight(arm, c, np.vstack([targets[-1], targets[-1]]))
        journal.write("completed", duration_s=clock()-began, final=final)
    except BaseException as exc:
        journal.write("failed", error=str(exc) or type(exc).__name__, duration_s=clock()-began)
        raise
    finally:
        if active:
            try:
                checked(arm.set_state(4), "software stop")
                journal.write("software_stop_requested")
            except BaseException as exc:
                journal.write("STOP_FAILED_USE_PHYSICAL_ESTOP", error=str(exc))
                raise RuntimeError("Software stop failed; use physical E-stop") from exc
        # Disconnect is a separate action and does not itself stop a robot.
