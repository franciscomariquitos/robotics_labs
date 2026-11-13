"""Offline, reproducible self-clearance comparison for the single accepted trial."""

import hashlib
import json
from pathlib import Path
from datetime import datetime, timezone
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from scipy.optimize import minimize_scalar

ROOT = Path(__file__).resolve().parents[2]
DELIVERY = ROOT / "entrega"
sys.path.insert(0, str(DELIVERY))
from core.trajectory import load, package
from core.simulation import CollisionAudit, FINGERS, make_model, set_configuration
from robot.controller import command_digest

OUT = DELIVERY / "results/task3/self_clearance" / datetime.now(timezone.utc).strftime("run-%Y%m%d-%H%M%S-%f")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    OUT.mkdir(parents=True, exist_ok=False)
    metadata = package()  # Verify the selected mathematical/model input hashes.
    swing, curve, identity = load()
    plan_path = DELIVERY / "data/controller_plan.json"
    result_path = DELIVERY / metadata["workflow"]["physical_run"]
    journal_path = result_path.with_suffix(".jsonl")
    review_path = DELIVERY / metadata["workflow"]["review"]
    dynamics_path = DELIVERY / "results/task2/robot-dynamics.npz"
    report_metrics_path = DELIVERY / "results/task2/task2_metrics.json"
    report_metrics = json.loads(report_metrics_path.read_bytes())
    evidence = json.loads((DELIVERY / "results/evidence.json").read_bytes())
    for path in (result_path, journal_path, review_path, dynamics_path):
        assert sha(path) == evidence["files"][str(path.relative_to(DELIVERY)).replace("\\", "/")]
    plan = json.loads(plan_path.read_bytes())
    result = json.loads(result_path.read_bytes())
    rows = [json.loads(line) for line in journal_path.read_text().splitlines()]
    logged_plan = next(r["plan"] for r in rows if r["outcome"] == "continuous_plan")
    complete = next(r for r in rows if r["outcome"] == "completed_continuous_swing")
    digest = command_digest(plan)
    assert digest == command_digest(result) == command_digest(logged_plan)
    assert digest == metadata["workflow"]["command_sha256"]
    assert result["native_review"]["sha256"] == sha(review_path)
    assert result["reference_sha256"] == sha(DELIVERY / "data/swing_reference.json")
    assert result["golf_candidate_manifest_sha256"] == metadata["trajectory_manifest_sha256"]
    assert result["measured_fluidity"]["passed"]
    assert abs(result["measured_swing_duration_s"] - 10.581945500001893) < 1e-10
    samples = [r for r in rows if r["outcome"] == "continuous_feedback"]
    assert len(samples) == 292
    assert all(r["joint_quantity"] == "ACTUAL_JOINT_READ_IS_REAL_TRUE" for r in samples)
    t = np.array([r["swing_time_s"] for r in samples])
    q = np.array([r["q_measured_rad"] for r in samples])
    assert np.all(np.diff(t) > 0)
    model = make_model(swing.ball)
    data = mujoco.MjData(model)
    audit = CollisionAudit(model)
    pairs = [(a, b) for a, b in audit.pairs
             if model.geom_bodyid[a] != 0 and model.geom_bodyid[b] != 0]
    pair_names = [[audit.name(a), audit.name(b)] for a, b in pairs]
    pair_set = {frozenset(p) for p in pairs}

    def measure(qi):
        set_configuration(model, data, qi)
        distances = np.array([mujoco.mj_geomDistance(model, data, a, b, 0.5, None)
                              for a, b in pairs])
        k = int(np.argmin(distances))
        contacts = [[audit.name(c.geom1), audit.name(c.geom2), float(c.dist)]
                    for c in data.contact
                    if frozenset((int(c.geom1), int(c.geom2))) in pair_set]
        return float(distances[k]), k, contacts

    def scan(times, configs, label):
        values, indices = [], []
        contacts, nonpositive = [], 0
        for ti, qi in zip(times, configs):
            distance, k, bad = measure(qi)
            values.append(distance)
            indices.append(k)
            nonpositive += int(distance <= 0)
            if bad:
                contacts.append(dict(time_s=float(ti), contacts=bad))
        values = np.array(values)
        k = int(np.argmin(values))
        stats = dict(label=label, samples=len(times), minimum_mm=float(values[k]*1000),
                     time_s=float(times[k]), pair=pair_names[indices[k]],
                     nonpositive_distance_samples=nonpositive,
                     unwanted_contact_samples=len(contacts), contacts=contacts,
                     maximum_time_step_s=float(np.diff(times).max()) if len(times)>1 else 0,
                     maximum_joint_step_rad=float(np.abs(np.diff(configs, axis=0)).max()))
        print(json.dumps(stats | {"contacts": len(contacts)}), flush=True)
        return stats, values, np.array(indices)

    def replay(times):
        return np.column_stack([np.interp(times, t, q[:, j]) for j in range(6)])

    reference_scans, physical_scans = [], []
    for step, joint_step in [(0.002, 0.001), (0.001, 0.0005), (0.0005, 0.00025)]:
        rt = np.unique(np.r_[np.linspace(0, curve.duration, int(np.ceil(curve.duration/step))+1), curve.times])
        rs, rv, ri = scan(rt, curve.at(rt), f"reference {step}s")
        reference_scans.append(rs)
        chunks = []
        for i in range(len(t)-1):
            n = max(1, int(np.ceil((t[i+1]-t[i])/step)),
                    int(np.ceil(np.max(np.abs(q[i+1]-q[i]))/joint_step)))
            chunks.append(np.linspace(t[i], t[i+1], n+1)[:-1])
        pt = np.r_[np.concatenate(chunks), t[-1]]
        ps, pv, pi = scan(pt, replay(pt), f"physical interpolant {step}s/{joint_step}rad")
        physical_scans.append(ps)
    raw, raw_values, _ = scan(t, q, "actual readbacks only")

    def refine(times, values, evaluator):
        candidates = [0, len(times)-1]
        candidates.extend(np.flatnonzero((values[1:-1] <= values[:-2]) &
                                         (values[1:-1] <= values[2:]))+1)
        # Flat numerical plateaus need no redundant optimizer calls.
        candidates = [i for i in candidates if values[i] <= values.min()+0.0001]
        best_i = int(np.argmin(values))
        best_t, best_v = float(times[best_i]), float(values[best_i])
        for i in candidates:
            lo, hi = times[max(0, i-1)], times[min(len(times)-1, i+1)]
            if hi > lo:
                opt = minimize_scalar(lambda x: measure(evaluator(x))[0], bounds=(lo,hi),
                                      method="bounded", options={"xatol": 1e-11})
                if opt.fun < best_v:
                    best_t, best_v = float(opt.x), float(opt.fun)
        value, k, _ = measure(evaluator(best_t))
        return dict(minimum_mm=value*1000, time_s=best_t, pair=pair_names[k],
                    method="Local scalar refinement near fine-grid minima; not a certified global bound")

    reference_min = refine(rt, rv, lambda x: curve.at(x))
    physical_min = refine(pt, pv, lambda x: replay(np.array([x]))[0])
    i = min(len(t)-2, max(0, int(np.searchsorted(t, physical_min["time_s"])-1)))
    physical_min["bracketing_readbacks"] = dict(indices=[i,i+1], times_s=t[i:i+2].tolist())
    # Duration-normalized time is explicitly not geometric path registration.
    reference_min["elapsed_fraction"] = reference_min["time_s"]/curve.duration
    physical_min["elapsed_fraction_of_observed_span"] = (physical_min["time_s"]-t[0])/(t[-1]-t[0])

    global_min = dict(distance_m=0.5)
    for ti in rt:
        set_configuration(model, data, curve.at(ti))
        distance, pair, _, categories = audit.measure(data, details=True)
        if distance < global_min["distance_m"]:
            global_min = dict(distance_m=distance, pair=pair, time_s=float(ti), categories_m=categories)
    with np.load(dynamics_path) as z:
        k = int(np.argmin(z["clearance"]))
        set_configuration(model, data, z["q"][k])
        distance, pair, _, categories = audit.measure(data, details=True)
        historical = dict(stored_minimum_mm=float(z["clearance"][k]*1000),
                          time_s=float(z["t"][k]), reconstructed_global_mm=distance*1000,
                          global_pair=pair, categories_mm={k:v*1000 for k,v in categories.items()},
                          stored_package_minimum_mm=metadata["simulation_metrics"]["minimum_clearance_m"]*1000,
                          quantity="MuJoCo dynamic simulation q, not analytical q_ref and not physical readbacks")

    historical["task2_report"] = dict(
        minimum_self_clearance_mm=report_metrics["minimum_self_clearance_mm"],
        minimum_ball_clearance_mm=report_metrics["minimum_ball_clearance_mm"],
        minimum_environment_clearance_mm=report_metrics["minimum_environment_clearance_mm"],
        sampled_configurations=report_metrics["sampled_clearance_configurations"],
        conclusion="8.18 mm in Task 2 is explicitly self-clearance, independently categorized from ball and environment",
        extraction_source="research/tools/build_task2_figures.py: per-pair category minima")
    inputs = [plan_path, result_path, journal_path, review_path, dynamics_path, report_metrics_path,
              DELIVERY/"data/swing_reference.json", DELIVERY/"data/fast_retiming.json",
              DELIVERY/"data/reference_samples.npz", DELIVERY/"data/model/lite6_gripper_narrow.xml",
              DELIVERY/"core/simulation.py", DELIVERY/"robot/controller.py"]
    hashes = {str(p.relative_to(ROOT)):sha(p) for p in inputs}
    metrics = dict(schema_version=1, offline_only=True, controller_connection=False,
        correspondence=dict(command_sha256=digest, commands=len(plan["commands"]),
            native_review_sha256=sha(review_path), geometry_sha256=result["reference_sha256"],
            trajectory_manifest_sha256=metadata["trajectory_manifest_sha256"],
            physical_test_id=complete["test_id"], reported_duration_s=result["measured_swing_duration_s"],
            actual_readback_samples=len(t), first_swing_sample_s=float(t[0]), last_swing_sample_s=float(t[-1]),
            observed_span_s=float(t[-1]-t[0]), maximum_readback_gap_s=float(np.diff(t).max()),
            scope="Only continuous_feedback from accepted swing, including final settling; no approach/hold/other trial",
            unobserved_boundary_intervals_s=[[0,float(t[0])],[float(t[-1]),result["measured_swing_duration_s"]]]),
        model=dict(mujoco_version=mujoco.__version__, robot_input_hashes=metadata["files"],
            finger_positions_m=FINGERS.tolist(), finger_measurements_available=False,
            geometry="MuJoCo collision primitives/convex mesh hulls, not metrology or full visual triangle surfaces",
            distance_method="mj_geomDistance signed separation with 0.5 m search range"),
        policy=dict(self_pairs=pair_names, self_pair_count=len(pairs),
            robot_exemptions=[[audit.name(a),audit.name(b),r] for a,b,r in audit.exempt
                             if model.geom_bodyid[a] != 0 and model.geom_bodyid[b] != 0],
            original_policy=audit.policy(), filter="Retain original nonexempt pairs only when both bodies belong to robot",
            runtime_check_actual_geometry="Linear joint samples at <=0.002 rad maximum component step; global audit clearance plus contact and 5 degree joint-limit margin checks",
            threshold_note="Policy metadata margin is 5 mm; the executor uses its supplied minimum_clearance_m. Pair selection is separate from the threshold."),
        reference=dict(duration_s=curve.duration, convergence=reference_scans, refined_minimum=reference_min),
        physical=dict(raw_readbacks=raw, convergence=physical_scans, refined_minimum=physical_min,
            interpolation="Piecewise linear joint interpolation, original measured timestamps; no controller targets substituted"),
        comparison=dict(minimum_difference_physical_minus_reference_mm=physical_min["minimum_mm"]-reference_min["minimum_mm"],
                        interpretation="Difference of model minimum separations, not robot positioning error"),
        historical_8_18_mm=historical, analytical_global_fine_grid=global_min,
        limitations=["Finite samples and local refinement, not a continuous swept-volume guarantee",
          "True between-readback motion is unknown; convergence applies to assumed linear joint replay",
          "Gripper opening fixed to original audit values, not measured finger telemetry",
          "Distances reconstructed from joint angles in nominal geometry, not measured laboratory clearances"],
        input_sha256=hashes)
    (OUT/"metrics.json").write_text(json.dumps(metrics,indent=2)+"\n")
    np.savez_compressed(OUT/"clearance-series.npz", reference_t_s=rt, reference_clearance_m=rv,
                        reference_pair_index=ri, physical_t_s=pt, physical_clearance_m=pv,
                        physical_pair_index=pi, readback_t_s=t, readback_clearance_m=raw_values)
    fig, axes = plt.subplots(2,1,figsize=(10,7),constrained_layout=True)
    axes[0].plot(rt,rv*1000,label="Mathematical reference")
    axes[0].plot(pt,pv*1000,label="Measured joints: linear replay",alpha=.85)
    axes[0].set_xlabel("Time in each swing timebase (s)")
    axes[1].plot(rt/curve.duration*100,rv*1000,label="Mathematical reference")
    axes[1].plot((pt-t[0])/(t[-1]-t[0])*100,pv*1000,label="Measured joints: linear replay")
    axes[1].set_xlabel("Normalized elapsed time (%); not geometric path alignment")
    for ax in axes:
        ax.set_ylabel("Minimum self-clearance (mm)")
        ax.grid(alpha=.25)
        ax.legend()
    fig.suptitle("Selected Lite6 swing: nonexempt robot–robot separation only")
    for ext in ["pdf","png"]:
        fig.savefig(OUT/f"self-clearance-comparison.{ext}",dpi=190)
    assert all(sha(ROOT/p)==h for p,h in hashes.items())
    print(json.dumps(dict(reference=reference_min,physical=physical_min,historical=historical,
                         comparison=metrics["comparison"]),indent=2),flush=True)


if __name__ == "__main__":
    main()
