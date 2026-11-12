r"""
Cross-process numeric baseline; no network or controller use is permitted.

Notas de leitura (PT)
Exporta arrays e dicionários para comparar versões em processos independentes. Bloqueia criação
de sockets e pode acrescentar telemetria histórica privada apenas como regressão de FK.
"""
import argparse
import hashlib
import json
from pathlib import Path
import socket
import sys
import zipfile
from unittest.mock import patch

import numpy as np

p = argparse.ArgumentParser()
p.add_argument("root", type=Path)
p.add_argument("out", type=Path)
p.add_argument("--private", type=Path)
a = p.parse_args()
sys.path.insert(0, str(a.root.resolve()))

with patch.object(socket, "socket", side_effect=AssertionError("OFFLINE REGRESSION: socket forbidden")):
    from lite6lab.swing.path_geometry import load_geometry
    from lite6lab.core.kinematics import Kinematics, LIMITS, pose_error
    from lite6lab.robot.continuous_swing import build_plan
    from lite6lab.robot.hardware import from_sdk_pose
    from lite6lab.simulation.fluidity_preview import PreviewLimits, simulate, audit_reference
    from lite6lab.analysis.evidence import read_json
    from lite6lab.analysis.task4 import analyze

    reference, metadata = load_geometry()
    swing, plan = reference
    times = np.unique(np.r_[np.linspace(0, plan.duration, 2001), plan.times])
    rng = np.random.default_rng(20261108)
    configurations = np.vstack([np.zeros(6), LIMITS[:, 0] + 1e-4,
                                LIMITS[:, 1] - 1e-4, rng.uniform(LIMITS[:, 0], LIMITS[:, 1], (128, 6))])
    arrays = {"t": times, "q": plan.at(times), "qd": plan.at(times, 1), "qdd": plan.at(times, 2)}
    for model in ("nominal", "mjcf"):
        kin = Kinematics(model)
        arrays["fk_" + model] = np.array([kin.fk(q) for q in configurations])
        arrays["frames_" + model] = np.array([kin.state(q).frames for q in configurations])
        arrays["cartesian_" + model] = np.array([kin.fk(q) for q in arrays["q"]])
        arrays["twist_" + model] = np.array([kin.jacobian(q) @ qd for q, qd in zip(arrays["q"], arrays["qd"])])
    limits = PreviewLimits(**json.loads((a.root.parent / "research/archive/geometric-construction/simulation_metrics.json").read_text())["limits"])
    audit = audit_reference(plan, swing.ball, limits=limits)
    metrics, simulation = simulate(plan, swing.ball, limits=limits)
    saved = np.load(a.root.parent / "research/archive/geometric-construction/motion.npz")
    for key, values in simulation.items():
        np.testing.assert_array_equal(values, saved[key], err_msg="Fresh dynamics differs from approved " + key)
        arrays["simulation_" + key] = values
    plans = {name: build_plan(start, reference=reference) for name, start in
             (("address", plan.at(0)), ("finish", plan.at(plan.duration)))}
    assert audit["passed"] and metrics["passed"] and all(v["passed"] for v in plans.values())
    ik = analyze(read_json("results/final/task4_simulation_only_records.json"))
    if a.private:
        with zipfile.ZipFile(a.private) as z:
            raw = z.read("results/physical/swing-20261105-131233-117.jsonl")
        rows = [json.loads(line) for line in raw.decode("utf-8-sig").splitlines()]
        physical = [r for r in rows if r.get("q_measured_rad") and r.get("tcp_measured_mm_rad")]
        kin = Kinematics("nominal")
        # The earlier controller has zero active TCP; compare its flange feedback,
        # not the model's 81.1 mm drawing/tool site. This is FK telemetry, not IK.
        arrays["preliminary_fk_errors"] = np.array([
            pose_error(kin.fk(r["q_measured_rad"], tcp=False), from_sdk_pose(r["tcp_measured_mm_rad"]))
            for r in physical])
        physical_summary = dict(samples=len(physical), raw_sha256=hashlib.sha256(raw).hexdigest(),
                                scope="Earlier trajectory controller FK telemetry; not current-swing IK")
    else:
        physical_summary = None
    a.out.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(a.out / "numerical.npz", **arrays)
    data = dict(reference=metadata, audit=audit, simulation=metrics, plans=plans,
                historical_ik_analysis=ik, preliminary_fk=physical_summary,
                sockets_allowed=False, hardware_operations=0)
    (a.out / "results.json").write_text(json.dumps(data, indent=2) + "\n")
    print(json.dumps(dict(output=str(a.out), samples=len(times), configurations=len(configurations),
                          simulation_passed=metrics["passed"], audit_passed=audit["passed"],
                          commands={k: len(v["commands"]) for k, v in plans.items()}), indent=2))
