r"""
Public command dispatch for the four academic tasks.

Notas de leitura (PT)
Interface pública das quatro tarefas académicas. Mantém parsing/encaminhamento separados da
construção da curva e da análise de IK. Os quatro comandos por defeito são offline; opções de
ligação não são inferidas automaticamente.
"""
import argparse
import json
from pathlib import Path
import sys
import numpy as np

from ..paths import LAB
from ..io import write_new, destination
from ..robot.selected_swing import selected_reference, DEFAULT
from ..analysis.current_swing import selected_requests, export_current_analysis


def task_fk(argv):
    r"""
    Notas de leitura (PT)
    Task 1: converte juntas opcionais em graus para radianos, calcula seis matrizes DH e poses
    flange/TCP. Guarda o resultado offline com identidade da seleção.
    """
    from ..core.kinematics import DH, Kinematics, dh_matrix, joint_vector
    p = argparse.ArgumentParser(description="Task 1: independent standard-DH forward kinematics")
    p.add_argument("--joints-deg", nargs=6, type=float)
    p.add_argument("--output", type=Path)
    a = p.parse_args(argv)
    (swing, curve), identity = selected_reference()
    q = joint_vector(np.deg2rad(a.joints_deg)) if a.joints_deg is not None else curve.at(0)
    matrices = [dh_matrix(q[i] + offset, d, length, alpha).tolist()
                for i, (offset, d, length, alpha) in enumerate(DH)]
    result = dict(task=1, units="m,rad", q_rad=q.tolist(), DH=DH.tolist(),
                  convention="RotZ(theta) TransZ(d) TransX(a) RotX(alpha); z_(i-1) is joint i",
                  six_A_matrices=matrices, T_base_flange=Kinematics("nominal").fk(q, False).tolist(),
                  T_base_tool_model=Kinematics("nominal").fk(q).tolist(),
                  T_base_tool_pinned=Kinematics("mjcf").fk(q).tolist(), reference=identity)
    output = a.output or destination("fk")
    write_new(output, result)
    print(json.dumps(dict(task=1, output=str(output), T_base_flange=result["T_base_flange"]), indent=2))
    return 0


def task_simulate(argv):
    """Verify saved arrays and ball-scene evidence for the selected trajectory.

    This command is offline and does not rerun dynamics. Fresh ball dynamics
    are reproduced with research/tools/simulate_central_strike.py.
    """
    p = argparse.ArgumentParser(description="Task 2: verify the selected swing and saved model evidence")
    p.add_argument("--verify-only", action="store_true", help="Offline verification (also the default)")
    p.add_argument("--output", type=Path)
    a = p.parse_args(argv)
    (_, curve), identity = selected_reference()
    with np.load(DEFAULT / "trajectory.npz") as saved:
        for key, order in [("q", 0), ("qd", 1), ("qdd", 2)]:
            np.testing.assert_allclose(curve.at(saved["t"], order), saved[key], atol=1e-12, rtol=0)
        samples = len(saved["t"])
    metrics = json.loads((DEFAULT / "simulation-metrics.json").read_bytes())
    scene = LAB / "results/analysis/20261112-central-strike/summary.json"
    ball_model = json.loads(scene.read_bytes())
    result = dict(task=2, mode="VERIFIED_SELECTED_TRAJECTORY_EVIDENCE", reference=identity,
                  samples=samples, passed=bool(metrics["passed"]), simulation=metrics,
                  ball_scene=str(scene.relative_to(LAB)), ball_model=ball_model,
                  dynamics_repeated=False, physical_ball_strike_measured=False)
    output = a.output or destination("simulation")
    write_new(output, result)
    print(json.dumps(dict(task=2, passed=result["passed"], output=str(output), mode=result["mode"]), indent=2))
    return 0 if result["passed"] else 1


def task_ik(argv):
    r"""
    Notas de leitura (PT)
    Task 4: sem connect prepara apenas pedidos; com opt-in consulta IK read-only usando
    configuração medida. A análise de registos é offline, rejeita outra seleção e conserva dados
    parciais em falha.
    """
    from ..analysis.task4 import acquire
    p = argparse.ArgumentParser(description="Task 4: current-swing built-in IK acquisition and independent DH analysis")
    p.add_argument("--connect", action="store_true", help="Explicit READ-ONLY controller IK queries")
    p.add_argument("--config", type=Path, help="Measured IK config; not the fast motion config")
    p.add_argument("--record", type=Path, help="Analyze a genuine CURRENT-swing acquisition offline")
    p.add_argument("--output", type=Path, help="New acquisition JSON, or new analysis directory with --record")
    p.add_argument("--samples", type=int, default=201)
    a = p.parse_args(argv)
    if a.record:
        if a.connect or a.config:
            p.error("Record analysis is offline; do not use --connect or --config")
        record = json.loads(a.record.read_text(encoding="utf-8-sig"))
        output = a.output or destination("ik-analysis", "")
        print(json.dumps(export_current_analysis(record, output), indent=2))
        return 0
    config = json.loads(a.config.read_text(encoding="utf-8-sig")) if a.config else None
    if config is not None:
        from ..robot.hardware import validate_config
        validate_config(config)
    requests = selected_requests(a.samples, config["T_flange_tcp"] if config else None)
    if a.connect and (a.config is None or a.output is None):
        p.error("Read-only acquisition needs measured --config and a new --output filename")
    output = a.output or destination("ik-requests")
    if output.exists():
        p.error("Use a new output filename")
    if not a.connect:
        write_new(output, requests)
        print(json.dumps(dict(**acquire(requests), output=str(output), reference=requests["reference"]), indent=2))
        return 0
    try:
        record = acquire(requests, config, execute=True)
    except BaseException as exc:
        partial = getattr(exc, "acquisition_record", dict(complete=False, error=str(exc), requests=requests))
        write_new(output, partial)
        raise
    write_new(output, record)
    print(json.dumps(dict(output=str(output), complete=record["complete"], records=len(record["records"])), indent=2))
    return 0


def task_robot(argv):
    r"""
    Notas de leitura (PT)
    Task 3: plano, captura e execução usam a única trajetória selecionada. Sem ação usa
    diagnóstico seco; análise e CSV são offline, e run exige autorização explícita.
    """
    from .main import main as laboratory
    # These aliases retain the exact same reviewed execution implementation.
    commands = {"diagnose": "diagnose", "preflight": "plan", "plan": "plan",
                "record-studio": "record-sim", "record-sim": "record-sim", "run": "run"}
    if argv and argv[0] in ("analyze", "export-log"):
        p = argparse.ArgumentParser(description="Offline controller-log analysis")
        p.add_argument("--record", type=Path, required=True)
        p.add_argument("--output", type=Path, required=True)
        a = p.parse_args(argv[1:])
        if argv[0] == "analyze":
            from ..analysis.execution import analyze_execution
            result = analyze_execution(a.record, a.output)
        else:
            from ..robot.session import export_log
            result = export_log(a.record, a.output)
        print(json.dumps(result, indent=2))
        return 0
    if argv and argv[0] == "jog":
        from .robot import main as commissioning
        result = commissioning(["jog", *argv[1:]])
        return 1 if isinstance(result, dict) and result.get("passed") is False else 0
    if not argv:
        return laboratory(["diagnose"])
    if argv[0] not in commands:
        p = argparse.ArgumentParser(description="Task 3: guarded SDK workflow (default: offline diagnostics)")
        p.add_argument("action", choices=[*commands, "jog", "analyze", "export-log"], nargs="?", default="diagnose")
        p.parse_args(argv)
    if argv[0] == "diagnose":
        return laboratory(["diagnose", *argv[1:]])
    from scripts.buffered_golf_session import main as execute_selected
    return execute_selected([commands[argv[0]], *argv[1:]])


def main(argv=None):
    r"""
    Notas de leitura (PT)
    Encaminha fk/simulate/ik/robot. Sem argumentos verifica a seleção atual com checks
    offline; ajuda e parsing não autorizam operações físicas.
    """
    args = list(sys.argv[1:] if argv is None else argv)
    if args and args[0] in ("fk", "simulate", "ik", "robot"):
        return {"fk": task_fk, "simulate": task_simulate, "ik": task_ik, "robot": task_robot}[args[0]](args[1:])
    if args and args[0] in ("-h", "--help"):
        print("Lite 6 laboratory: python golf.py {fk,simulate,ik,robot}\n"
              "Default: offline verification of trajectories/selected.\n"
              "Use <task> --help for task options.\n"
              "Aliases: check, diagnose, plan, record-studio, run. One selected trajectory.")
        return 0
    if not args or args[0] == "check":
        return task_simulate(args[1:] if args else [])
    if args[0] in ("diagnose", "plan", "record-studio", "record-sim", "run"):
        return task_robot(args)
    raise SystemExit("Use golf.py {fk,simulate,ik,robot} --help; historical tools are under research/.")
