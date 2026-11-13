"""Lab 2: one selected swing, four academic tasks and one controller workflow."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent


def output_path(category, label):
    return (
        ROOT
        / "results"
        / category
        / (label + "-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f") + ".json")
    )


def read_config(path):
    if not path.is_file():
        raise FileNotFoundError(
            "Copy data/config.template.json to data/config.local.json and confirm the bench settings"
        )
    return json.loads(path.read_text(encoding="utf-8-sig"))


def check():
    """A short acceptance check for the actual submission, entirely offline."""
    import numpy as np
    from core.trajectory import load, DATA, package
    from core.kinematics import Kinematics
    from robot.controller import command_digest

    metadata = package()
    _, curve, _ = load()
    with np.load(DATA / "reference_samples.npz") as saved:
        selected = np.unique(
            np.linspace(0, len(saved["t"]) - 1, min(301, len(saved["t"]))).astype(int)
        )
        for key, order in [("q", 0), ("qd", 1), ("qdd", 2)]:
            np.testing.assert_allclose(
                curve.at(saved["t"][selected], order), saved[key][selected], atol=1e-12, rtol=0
            )
    plan = json.loads((DATA / "controller_plan.json").read_bytes())
    if command_digest(plan) != plan["command_sha256"] or len(plan["commands"]) != 60:
        raise ValueError("Selected controller queue changed")
    kinematics = Kinematics("nominal")
    q = curve.at(0)
    np.testing.assert_allclose(
        kinematics.jacobian(q), kinematics.finite_difference_jacobian(q), atol=2e-7, rtol=0
    )
    return dict(
        passed=True,
        trajectory_duration_s=curve.duration,
        commands=60,
        checked_reference_samples=len(selected),
        command_sha256=plan["command_sha256"],
        checks=[
            "data/model integrity",
            "selected q, qdot, qddot",
            "native command identity",
            "independent Jacobian",
        ],
        controller_connected=False,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action",
        nargs="?",
        default="check",
        choices=(
            "check",
            "fk",
            "simulate",
            "figures",
            "ik",
            "plan",
            "diagnose",
            "prepare",
            "record-sim",
            "run",
            "analyze",
        ),
    )
    parser.add_argument("--output", type=Path)
    parser.add_argument("--record", type=Path)
    parser.add_argument("--joints-deg", type=float, nargs=6)
    parser.add_argument("--start-deg", type=float, nargs=6)
    parser.add_argument("--samples", type=int, default=501)
    parser.add_argument(
        "--export",
        action="store_true",
        help="Export figures 01/02 instead of opening interactive windows",
    )
    parser.add_argument("--elev", type=float, default=23.0)
    parser.add_argument("--azim", type=float, default=-57.0)
    parser.add_argument("--config", type=Path, default=ROOT / "data/config.local.json")
    parser.add_argument("--ip")
    parser.add_argument("--review", type=Path)
    parser.add_argument(
        "--connect", action="store_true", help="Explicitly allow a controller connection"
    )
    parser.add_argument(
        "--execute", action="store_true", help="Explicitly authorize the selected motion action"
    )
    parser.add_argument(
        "--prepare-ready",
        action="store_true",
        help="Prepare an empty fault-free real controller before run",
    )
    parser.add_argument(
        "--docker", action="store_true", help="Read-only IK on the verified local Docker controller"
    )
    parser.add_argument(
        "--verify-only", action="store_true", help="Verify saved simulation evidence (the default)"
    )
    parser.add_argument("--max-total-s", type=float, default=120.0)
    args = parser.parse_args(argv)
    if args.action in ("check", "fk", "simulate", "figures", "analyze") and (
        args.connect or args.execute
    ):
        parser.error("This action is offline; do not supply connection or execution flags")
    from core.evaluation import write_new
    from core.trajectory import load, DATA, package

    result = None

    if args.action == "check":
        result = check()
    elif args.action == "fk":
        import numpy as np
        from core.kinematics import DH, Kinematics, dh_matrix

        _, curve, identity = load()
        q = np.deg2rad(args.joints_deg) if args.joints_deg else curve.at(0)
        result = dict(
            task=1,
            units="m,rad",
            q_rad=q.tolist(),
            reference=identity,
            six_A_matrices=[
                dh_matrix(q[i] + offset, d, a, alpha).tolist()
                for i, (offset, d, a, alpha) in enumerate(DH)
            ],
            T_base_flange=Kinematics("nominal").fk(q, False).tolist(),
            T_base_gripper=Kinematics("nominal").fk(q).tolist(),
            T_base_gripper_mjcf=Kinematics("mjcf").fk(q).tolist(),
        )
    elif args.action == "simulate":
        result = check()
        result.update(
            task=2,
            source="SAVED_SIMULATION_EVIDENCE",
            dynamics_repeated=False,
            simulation=package()["simulation_metrics"],
        )
        scene = ROOT / "results/simulation/summary.json"
        if scene.exists():
            result["ball_model"] = json.loads(scene.read_bytes())
    elif args.action == "figures":
        from core.evaluation import view_figures

        view_figures(interactive=not args.export, elev=args.elev, azim=args.azim)
        return 0
    elif args.action == "analyze":
        if not args.record:
            parser.error("analyze requires --record")
        from core.evaluation import analyze_execution

        result = analyze_execution(
            args.record, args.output or output_path("physical", "analysis").with_suffix("")
        )
        print(json.dumps(result, indent=2))
        return 0
    elif args.action == "ik":
        from core.evaluation import (
            selected_requests,
            export_current_analysis,
            acquire_controller_ik,
        )

        if args.execute:
            parser.error("IK acquisition is read-only; do not use --execute")
        if args.record:
            if args.connect:
                parser.error("Saved IK analysis is offline")
            result = export_current_analysis(
                json.loads(args.record.read_bytes()),
                args.output or output_path("ik", "analysis").with_suffix(""),
            )
            print(json.dumps(result, indent=2))
            return 0
        if args.docker:
            if not args.connect:
                parser.error("Docker IK requires --connect; no motion is sent")
            from robot.controller import start_docker, connect_docker, acquire_ik

            start_docker()
            with connect_docker() as session:
                result = acquire_ik(
                    session,
                    args.output or output_path("docker", "ik").with_suffix(""),
                    count=args.samples,
                )
            print(json.dumps(result, indent=2))
            return 0
        config = read_config(args.config) if args.connect else None
        requests = selected_requests(args.samples, config["T_flange_tcp"] if config else None)
        if not args.connect:
            result = requests
        else:
            destination = args.output or output_path("ik", "controller")
            try:
                result = acquire_controller_ik(requests, config, execute=True)
            except BaseException as exc:
                write_new(
                    destination,
                    getattr(exc, "acquisition_record", dict(complete=False, error=str(exc))),
                )
                raise
            write_new(destination, result)
            print(
                json.dumps(
                    dict(
                        output=str(destination),
                        complete=result["complete"],
                        samples=len(result["records"]),
                    ),
                    indent=2,
                )
            )
            return 0
    else:
        import numpy as np
        from robot import controller, safety

        metadata = package()
        _, curve, _ = load()
        if args.execute and args.action not in ("run", "record-sim", "prepare"):
            parser.error("Execution flags are only valid for an explicit controller action")
        if args.action in ("run", "record-sim", "prepare") and not (args.connect and args.execute):
            parser.error("This controller action requires --connect --execute")
        config = read_config(args.config) if args.connect or args.config.is_file() else None
        if args.connect and args.ip and args.ip != config["robot_ip"]:
            parser.error("IP differs from the measured bench configuration")
        if args.action == "diagnose" and not args.connect:
            result = dict(
                controller_connected=False,
                instructions="Use --connect with the measured data/config.local.json to read controller state",
            )
        elif not args.connect:
            limits = (
                [
                    safety.command_joint_speed(config),
                    config["joint_acc_limit_rad_s2"],
                    safety.planning_tcp_cap(config),
                ]
                if config
                else [np.pi, 12.0, 0.5]
            )
            start = np.deg2rad(args.start_deg) if args.start_deg else curve.at(0)
            result = controller.native_plan(
                start,
                20.0,
                args.max_total_s,
                *limits,
                minimum_clearance_m=config.get("minimum_clearance_m", 0.008) if config else 0.008,
            )
            if args.review:
                result["native_review"], _ = controller.load_review(args.review, result, config)
        else:
            destination = args.output or output_path(
                "physical" if args.action == "run" else "docker", args.action
            )
            if destination.exists():
                raise FileExistsError(destination)
            arm = safety.connect_readonly(args.ip or config["robot_ip"])
            journal = controller.Journal(
                destination.with_suffix(".jsonl"), "selected_" + args.action, "ASSIGNED_CONTROLLER"
            )
            try:
                safety.preflight(arm, config)
                if args.action == "diagnose":
                    result = safety.inspect_controller(arm)
                elif args.action == "prepare":
                    result = controller.prepare_ready(arm, config)
                elif args.action == "plan":
                    info = safety.inspect_controller(arm)
                    start = (
                        safety.read_value(arm, "get_servo_angle", is_radian=True, is_real=True)[:6]
                        if not info["simulation_robot"]
                        else info["q_measured_rad"]
                    )
                    result = controller.native_plan(
                        start,
                        20.0,
                        args.max_total_s,
                        safety.command_joint_speed(config),
                        config["joint_acc_limit_rad_s2"],
                        safety.planning_tcp_cap(config),
                        minimum_clearance_m=config.get("minimum_clearance_m", 0.008),
                    )
                else:
                    safety.validate_fast_config(config)
                    controller.require_limits(DATA, config)
                    if args.action == "run":
                        review = args.review or ROOT / metadata["workflow"]["review"]
                        if not review.is_file():
                            raise FileNotFoundError(
                                "Matching native Sim review is missing: " + str(review)
                            )
                        if args.prepare_ready:
                            controller.prepare_ready(arm, config)
                        result = controller.execute(
                            arm,
                            config,
                            journal,
                            20.0,
                            args.max_total_s,
                            review_path=review,
                            command_profile="continuous_fast_adaptive",
                            blend_mm=50.0,
                            trajectory_folder=DATA,
                            confirm_motion=False,
                        )
                        write_new(destination, result)
                    else:
                        if not safety.inspect_controller(arm)["simulation_robot"]:
                            raise RuntimeError("record-sim requires Sim already selected in Studio")
                        controller.prepare_simulation(arm, config, journal, recover_stop=True)
                        controller.return_to_address(
                            arm, config, journal, curve.at(0), speed=0.05, acceleration=0.1
                        )
                        plan = controller.native_plan(
                            curve.at(0),
                            20.0,
                            args.max_total_s,
                            safety.command_joint_speed(config),
                            config["joint_acc_limit_rad_s2"],
                            safety.planning_tcp_cap(config),
                            minimum_clearance_m=config.get("minimum_clearance_m", 0.008),
                        )
                        result = controller.capture_simulation(
                            arm,
                            config,
                            plan,
                            destination,
                            journal,
                            controller_clock=True,
                            confirm_simulation=False,
                        )
                        metadata["workflow"]["review"] = str(destination.relative_to(ROOT))
                        (DATA / "package.json").write_text(
                            json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
                        )
                    print(
                        json.dumps(
                            dict(
                                output=str(destination),
                                journal=(
                                    str(journal.path)
                                    if hasattr(journal, "path")
                                    else str(destination.with_suffix(".jsonl"))
                                ),
                            ),
                            indent=2,
                        )
                    )
                    return 0
            finally:
                arm.disconnect()
                journal.close()
    if args.output:
        write_new(args.output, result)
        summary = dict(output=str(args.output))
        if args.action == "plan":
            summary.update(
                passed=result["passed"],
                commands=len(result["commands"]),
                command_sha256=result["command_sha256"],
            )
        elif args.action == "ik":
            summary.update(requested=len(result.get("samples", [])), controller_connected=False)
        print(json.dumps(summary, indent=2))
        return 0
    if args.action in ("plan", "ik"):
        destination = output_path("ik" if args.action == "ik" else "docker", args.action)
        write_new(destination, result)
        print(
            json.dumps(
                dict(
                    output=str(destination),
                    passed=result.get("passed"),
                    samples=len(result.get("samples", [])),
                    commands=len(result.get("commands", [])),
                ),
                indent=2,
            )
        )
        return 0
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
