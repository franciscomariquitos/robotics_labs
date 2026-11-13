"""Reproduce Task 2, 3 and 4 figures offline from the delivered evidence.

Each invocation writes a new output directory. It never connects to a controller
or overwrites the original figures, measurements or simulation states.
"""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import sys
import tempfile
import zipfile
from datetime import datetime
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import findfont
from mpl_toolkits.mplot3d.art3d import Line3DCollection
import mujoco
import numpy as np
from scipy.optimize import least_squares
from PIL import Image, ImageDraw, ImageFont
LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from core.kinematics import Kinematics, LIMITS, pose_error, transform
from core.trajectory import load, selected_reference
from core.evaluation import verify_selected_record, analyze_ik as analyze, view_figures
from core.simulation import set_configuration, CollisionAudit
from robot.controller import project_trace
from robot.safety import SOURCE_DOCKER, from_sdk_pose
OUTPUT = None


def task2(elev=23., azim=-57.):
    out = OUTPUT / "figures"
    out.mkdir(parents=True, exist_ok=True)
    swing, curve, _ = load(LAB / "data")
    strike_dir = LAB / "results/task2"
    strike = json.loads((strike_dir / "summary.json").read_bytes())
    dynamics = np.load(strike_dir / "reference-dynamics.npz")
    swing.ball = np.array(strike["ball_center_m"])
    def ball_at(t):
        return np.array([np.interp(t, dynamics["t_s"], dynamics["ball_xyz_m"][:, j]) for j in range(3)])
    times = np.unique(np.r_[np.linspace(0, curve.duration, 1601), curve.times])
    q, qd = [curve.at(times, order) for order in (0, 1)]
    qdd = curve.at(times, 2)
    flange = Kinematics("mjcf", tcp_offset=[0, 0, 0])
    gripper = Kinematics("mjcf")
    transforms = np.array([gripper.fk(row) for row in q])
    positions = transforms[:, :3, 3]
    active_positions = np.array([flange.fk(row)[:3, 3] for row in q])
    speed = np.array([np.linalg.norm(flange.jacobian(a)[:3] @ b) for a, b in zip(q, qd)])
    tip_speed = np.array([np.linalg.norm(gripper.jacobian(a)[:3] @ b) for a, b in zip(q, qd)])
    top = float(curve.clock(curve.path.times[curve.path.phase_indices["top"]]) - curve.origin)
    passage = strike["reference"]["first_contact_s"]
    mid = (top + passage) / 2
    key_times = [0., top, mid, passage, curve.duration]
    key_names = ["Address", "Top", "Downswing", "Passage", "Finish"]

    def save(fig, name):
        for extension in ("png", "pdf"):
            fig.savefig(out / (name + "." + extension), dpi=180)
        plt.close(fig)

    view_figures(interactive=False, elev=elev, azim=azim, output=out)

    fig, axes = plt.subplots(3, 1, figsize=(12, 10), sharex=True, layout="constrained")
    for j in range(6):
        axes[0].plot(times, np.rad2deg(q[:, j]), label=f"J{j+1}")
        axes[1].plot(times, np.rad2deg(qd[:, j]), label=f"J{j+1}")
    axes[0].set_ylabel("Joint position (degrees)"); axes[0].legend(ncol=6)
    axes[1].axhline(180, color="red", ls="--"); axes[1].axhline(-180, color="red", ls="--")
    axes[1].set_ylabel("Joint speed (degrees/s)")
    axes[2].plot(times, speed * 100, label="Active controller TCP (zero offset)")
    axes[2].plot(times, tip_speed * 100, label="Virtual gripper point (+81.1 mm)")
    axes[2].axhline(50, color="red", ls="--", label="50 cm/s reference ceiling")
    axes[2].set(xlabel="Analytical reference time (s)", ylabel="Linear speed (cm/s)"); axes[2].legend()
    for ax in axes:
        ax.axvspan(top, passage, color="green", alpha=.1); ax.grid(alpha=.25)
    fig.suptitle("Analytical feasibility: joint motion and Cartesian speeds")
    save(fig, "03-joints-and-speed-limits")

    # Audit a static-geometry copy, with the ball repositioned from dynamics.
    import xml.etree.ElementTree as ET
    scene = ET.parse(strike_dir / "scene.xml").getroot()
    world = scene.find("worldbody")
    ball_body = world.find("body[@name='dynamic_ball']")
    sphere = ball_body.find("geom")
    sphere.set("pos", " ".join(map(str, swing.ball)))
    sphere.attrib.pop("mass", None)
    world.remove(ball_body); world.append(sphere)
    compiler = scene.find("compiler")
    compiler.set("meshdir", str((strike_dir / compiler.get("meshdir")).resolve()))
    model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"))
    data = mujoco.MjData(model); audit = CollisionAudit(model)
    ball_id = model.geom("ball_reference").id
    for name in ("gripper_lite_body_c", "gripper_left_finger", "gripper_right_finger"):
        audit.allowed.add(frozenset((ball_id, model.geom(name).id)))
    clearance_times = np.unique(np.r_[np.linspace(0, curve.duration, 837), key_times])
    categories, pairs, contacts = [], [], []
    for t in clearance_times:
        model.geom_pos[ball_id] = ball_at(t)
        set_configuration(model, data, curve.at(t))
        _, pair, bad, _ = audit.measure(data, details=True)
        distances = dict(self=.5, ball=.5, environment=.5)
        for a, b in audit.pairs:
            names = [model.geom(a).name, model.geom(b).name]
            category = "ball" if "ball_reference" in names else "environment" if any(n in ("table", "floor") or n.startswith("tee_") for n in names) else "self"
            distances[category] = min(distances[category], mujoco.mj_geomDistance(model, data, a, b, .5, None))
        categories.append([distances[key] for key in ("self", "ball", "environment")])
        pairs.append(pair); contacts.extend(bad)
    categories = np.array(categories)
    margin = np.minimum(q - LIMITS[:, 0], LIMITS[:, 1] - q)
    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True, layout="constrained")
    for j, label in enumerate(["Self clearance", "Ball gap (intended contact)", "Table/floor/tee clearance"]):
        axes[0].plot(clearance_times, categories[:, j] * 1000, label=label)
    axes[0].axhline(0, color="red", ls="--", label="Contact boundary; gripper-ball touch intended")
    axes[0].set_ylabel("Nominal geometry distance (mm)"); axes[0].legend(ncol=2)
    for j in range(6):
        axes[1].plot(times, np.rad2deg(margin[:, j]), label=f"J{j+1}")
    axes[1].set(xlabel="Analytical reference time (s)", ylabel="Distance to nearest joint limit (degrees)")
    axes[1].legend(ncol=6)
    for ax in axes:
        ax.axvspan(top, passage, color="green", alpha=.1); ax.grid(alpha=.25)
    fig.suptitle("Sampled geometry with dynamic ball: intended contact and other margins")
    save(fig, "04-clearance-and-joint-margins")

    # Phase alignment compares the same motion locations despite different clocks.
    plan = json.loads((LAB / "data/controller_plan.json").read_bytes())
    sim_path = LAB / "results/task3/native_sim/candidato-sim-20261112-160027-489.json"
    sim = json.loads(sim_path.read_bytes())
    real_path = LAB / "results/task3/physical/candidato-real-20261112-160404-610.jsonl"
    real_rows = [json.loads(x) for x in real_path.read_text().splitlines()]
    real = [x for x in real_rows if x["outcome"] == "continuous_feedback"]
    assert sim["command_sha256"] == plan["command_sha256"]
    points = np.array([plan["address_rad"], *[x["target_rad"] for x in plan["commands"]]])
    source = [0., *[x["original_source_s"] for x in plan["commands"]]]
    def phase(q):
        _, progress = project_trace(q, points)
        return np.interp(progress, np.linspace(0, 1, len(points)), source) / curve.path.duration
    sq, sv = np.array(sim["q_rad"]), np.array(sim["target_qd_rad_s"])
    ss = np.array([np.linalg.norm(flange.jacobian(a)[:3] @ b) for a, b in zip(sq, sv)])
    rt = np.array([x["swing_time_s"] for x in real]); rq = np.array([x["q_measured_rad"] for x in real])
    rqd = np.diff(rq, axis=0) / np.diff(rt)[:, None]
    rs = np.array([np.linalg.norm(flange.jacobian(a)[:3] @ b) for a, b in zip((rq[1:]+rq[:-1])/2, rqd)])
    fig, ax = plt.subplots(figsize=(12, 5), layout="constrained")
    ax.plot(curve.parameter_at(times)/curve.path.duration, speed*100, label="Analytical reference")
    ax.plot(phase(sq), ss*100, alpha=.65, label="Assigned-controller Sim: raw target velocity")
    ax.plot(phase((rq[1:]+rq[:-1])/2), rs*100, label="Real: derivative of actual joint readings")
    ax.axhline(50, color="red", ls="--", label="Configured 50 cm/s ceiling")
    ax.axvspan(curve.path.times[curve.path.phase_indices["top"]]/curve.path.duration,
               float(curve.parameter_at(passage))/curve.path.duration,
               color="green", alpha=.1)
    ax.set(xlabel="Projected geometric phase (0 to 1)", ylabel="Active TCP speed (cm/s)",
           title="Same command sequence: analytical reference, controller Sim and real run")
    ax.grid(alpha=.25); ax.legend(fontsize=9)
    save(fig, "05-simulation-real-phase-comparison")

    # Five fixed camera views form a storyboard, without simulating new dynamics.
    camera = mujoco.MjvCamera(); camera.lookat[:] = [.03, 0, .40]
    camera.distance, camera.azimuth, camera.elevation = 1.50, 130, -20
    option = mujoco.MjvOption(); option.geomgroup[3] = 0
    sheet = Image.new("RGB", (640*5, 520), "white")
    font = ImageFont.truetype(findfont("DejaVu Sans"), 23)
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        for j, (t, label) in enumerate(zip(key_times, key_names)):
            model.geom_pos[ball_id] = ball_at(t)
            set_configuration(model, data, curve.at(t))
            renderer.update_scene(data, camera, option)
            sheet.paste(Image.fromarray(renderer.render()), (640*j, 40))
            ImageDraw.Draw(sheet).text((640*j+15, 8), f"{label} | reference t={t:.2f} s", font=font, fill="black")
    sheet.save(out / "06-swing-storyboard.png")

    q_pass = curve.at(passage); p_pass = gripper.fk(q_pass)[:3, 3]
    metrics = dict(reference_duration_s=curve.duration, phase_top_s=top, phase_passage_s=passage,
        ball_m=swing.ball.tolist(), central_strike=strike, gripper_reference_offset_m=[0, 0, .0811], active_tcp_offset_m=[0, 0, 0],
        passage_gripper_position_m=p_pass.tolist(), passage_gripper_minus_ball_m=(p_pass-swing.ball).tolist(),
        max_reference_joint_speed_deg_s=float(np.rad2deg(abs(qd).max())),
        max_reference_joint_acceleration_rad_s2=float(abs(qdd).max()),
        max_reference_active_tcp_speed_m_s=float(speed.max()), max_reference_gripper_speed_m_s=float(tip_speed.max()),
        minimum_joint_margin_deg=float(np.rad2deg(margin.min())),
        joint_ranges_deg=np.rad2deg(LIMITS).tolist(), joint_observed_min_deg=np.rad2deg(q.min(axis=0)).tolist(),
        joint_observed_max_deg=np.rad2deg(q.max(axis=0)).tolist(),
        minimum_self_clearance_mm=float(categories[:,0].min()*1000),
        minimum_ball_clearance_mm=float(categories[:,1].min()*1000),
        minimum_environment_clearance_mm=float(categories[:,2].min()*1000),
        forbidden_contacts=len(contacts), sampled_clearance_configurations=len(clearance_times),
        active_position_min_m=active_positions.min(axis=0).tolist(), active_position_max_m=active_positions.max(axis=0).tolist(),
        virtual_gripper_position_min_m=positions.min(axis=0).tolist(), virtual_gripper_position_max_m=positions.max(axis=0).tolist(),
        reference_samples=len(times), command_sha256=plan["command_sha256"],
        sources={str(p.relative_to(LAB)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [sim_path,real_path,LAB/"data/package.json"]},
        scope="Central tee-strike scene. Gripper/ball contact is intentional; ball position is interpolated from model dynamics. Other contacts and joint bounds are audited. Real force or physical ball contact was not measured.")
    # A position-only witness confirms that the fixed ball lies in the model's
    # kinematic workspace. This pose is never executed and is not the swing.
    witness = least_squares(
        lambda a: gripper.fk(np.r_[a, q_pass[3:]])[:3, 3] - swing.ball,
        q_pass[:3], bounds=(LIMITS[:3, 0]+1e-6, LIMITS[:3, 1]-1e-6),
        xtol=1e-13, gtol=1e-13, ftol=1e-13, max_nfev=200)
    witness_q = np.r_[witness.x, q_pass[3:]]
    witness_error = np.linalg.norm(gripper.fk(witness_q)[:3, 3] - swing.ball)
    assert witness_error < 1e-8
    metrics["ball_reachability_witness"] = dict(q_deg=np.rad2deg(witness_q).tolist(),
        position_error_m=float(witness_error),
        scope="Offline position-only numerical reachability witness; not controller built-in IK or an executed pose.")
    metrics["phase_keyframes"] = [dict(name=name, reference_time_s=t,
        joints_deg=np.rad2deg(curve.at(t)).tolist(), gripper_position_m=gripper.fk(curve.at(t))[:3, 3].tolist())
        for name, t in [("address", 0.), ("top", top), ("passage", passage), ("finish", curve.duration)]]
    assert metrics["max_reference_joint_speed_deg_s"] < 180
    assert metrics["max_reference_active_tcp_speed_m_s"] < .5
    assert metrics["max_reference_gripper_speed_m_s"] < .5
    assert metrics["minimum_joint_margin_deg"] > 0 and not contacts
    (OUTPUT/"task2_metrics.json").write_text(json.dumps(metrics,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(metrics,indent=2), flush=True)


def plot_joint_path_distance(ax, t, actual_distance, native_distance):
    """The middle panel of figure 11, with its original quantities and units."""
    ax.plot(t, 1000*actual_distance, label="Actual joints to command polyline")
    ax.plot(t, 1000*native_distance, label="Controller targets to native Sim path")
    ax.axhline(10, color="red", ls="--", label="10 mrad diagnostic polyline reference")
    ax.set_ylabel("6D joint-path distance (mrad)")
    ax.legend(fontsize=8)


def export_joint_path_distance():
    """Export only the accepted trial's middle panel; preserve all other figures."""
    path = LAB/"results/task3/physical/candidato-real-20261112-160404-610.jsonl"
    raw = path.read_bytes()
    rows = [json.loads(line) for line in raw.splitlines()]
    assert any(row["outcome"] == "completed_continuous_swing" for row in rows)
    plan = next(row["plan"] for row in rows if row["outcome"] == "continuous_plan")
    selected = json.loads((LAB/"data/controller_plan.json").read_bytes())
    assert plan["command_sha256"] == selected["command_sha256"]
    evidence = json.loads((LAB/"results/evidence.json").read_bytes())
    assert hashlib.sha256(raw).hexdigest() == evidence["files"]["results/task3/physical/"+path.name]
    feedback = [row for row in rows if row["outcome"] == "continuous_feedback"]
    assert len(feedback) == 292
    t = np.array([row["swing_time_s"] for row in feedback])
    actual = np.array([row["actual_reference_distance_rad"] for row in feedback])
    native = np.array([row["native_reference_distance_rad"] for row in feedback])
    fig, ax = plt.subplots(figsize=(12, 4), layout="constrained")
    plot_joint_path_distance(ax, t, actual, native)
    ax.set_xlabel("Host swing time (s)")
    ax.grid(alpha=.25)
    out = OUTPUT/"figures"
    out.mkdir(parents=True, exist_ok=True)
    for suffix in ("pdf", "png"):
        destination = out/("11-sdk-joint-path-distance."+suffix)
        fig.savefig(destination, dpi=200)
        print(destination, flush=True)
    plt.close(fig)


def task3():
    folder=LAB/"results/task3/physical";out=OUTPUT/"figures";out.mkdir(exist_ok=True)
    exported=OUTPUT/"analysis";exported.mkdir(parents=True,exist_ok=True)
    records=[];arrays=[];kin=Kinematics("mjcf",tcp_offset=[0,0,0])
    for name in ["candidato-real-20261112-160240-058","candidato-real-20261112-160404-610"]:
        path=folder/(name+".jsonl");rows=[json.loads(line) for line in path.read_text().splitlines()]
        plan=next(row["plan"] for row in rows if row["outcome"]=="continuous_plan")
        feedback=[row for row in rows if row["outcome"]=="continuous_feedback"]
        assert all(row["joint_quantity"]=="ACTUAL_JOINT_READ_IS_REAL_TRUE" for row in feedback)
        t=np.array([row["swing_time_s"] for row in feedback]);q=np.array([row["q_measured_rad"] for row in feedback]);target=np.array([row["q_controller_target_rad"] for row in feedback])
        assert np.all(np.diff(t)>0)
        difference=q-target;dt=np.diff(t);qd=np.diff(q,axis=0)/dt[:,None];tmid=(t[:-1]+t[1:])/2
        speed=np.array([np.linalg.norm(kin.jacobian(a)[:3]@v) for a,v in zip((q[:-1]+q[1:])/2,qd)])
        outcome=next(row for row in rows if row["outcome"]=="fluidity_acceptance")
        completed=next((row for row in rows if row["outcome"]=="completed_continuous_swing"),None)
        fail=next((row for row in rows if row["outcome"]=="failed"),None)
        result_path=path.with_suffix(".json");result=json.loads(result_path.read_bytes()) if result_path.exists() else None
        preload=next(row for row in rows if row["outcome"]=="stationary_preload_completed")
        hold=next(row for row in rows if row["outcome"]=="startup_hold_window_elapsed")
        target_done=next(row for row in rows if row["outcome"]=="final_actual_settling")
        actual_distance=np.array([row["actual_reference_distance_rad"] for row in feedback])
        native_distance=np.array([row["native_reference_distance_rad"] for row in feedback])
        queue=np.array([row["queue_count"] for row in feedback]);progress=np.array([row["path_progress"] for row in feedback])
        total=(completed or fail)["duration_s"]
        record=dict(id=name,command_sha256=plan["command_sha256"],journal_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),completed=completed is not None,feedback_samples=len(t),median_gap_s=float(np.median(dt)),maximum_gap_s=float(dt.max()),preload_duration_s=preload["duration_s"],stationary_hold_s=hold["time_since_hold_s"],executor_duration_s=total,swing_completion_duration_s=result.get("measured_swing_duration_s") if result else None,observed_swing_feedback_span_s=float(np.ptp(t)),final_target_and_ready_observed_s=target_done["swing_time_s"],maximum_interior_dwell_s=outcome["maximum_interior_dwell_s"],fluidity_passed=outcome["passed"],maximum_sampled_joint_target_difference_deg=float(np.rad2deg(abs(difference).max())),per_joint_rms_target_difference_deg=np.rad2deg(np.sqrt(np.mean(difference**2,axis=0))).tolist(),maximum_actual_polyline_distance_mrad=float(actual_distance.max()*1000),maximum_target_native_review_distance_mrad=float(native_distance.max()*1000),estimated_tcp_peak_m_s=float(speed.max()),final_max_joint_target_difference_deg=float(np.rad2deg(abs(difference[-1]).max())),minimum_observed_nominal_clearance_mm=min(row["actual_minimum_model_clearance_m"] for row in feedback)*1000,nonzero_error_codes=sorted({row["error_code"] for row in feedback if row["error_code"]}),nonzero_warning_codes=sorted({row["warning_code"] for row in feedback if row["warning_code"]}))
        records.append(record);arrays.append(dict(t=t,q=q,target=target,difference=difference,tmid=tmid,speed=speed,actual_distance=actual_distance,native_distance=native_distance,queue=queue,progress=progress,rows=rows,plan=plan))
        np.savetxt(exported/(name+"-feedback.csv"),np.column_stack([t,q,target,actual_distance,native_distance,queue]),delimiter=",",header="host_swing_time_s,"+",".join(f"actual_q{j+1}_rad" for j in range(6))+","+",".join(f"target_q{j+1}_rad" for j in range(6))+",actual_polyline_distance_rad,target_native_review_distance_rad,queue_count",comments="")
    def save(fig,name):
        for suffix in ("pdf","png"):fig.savefig(out/(name+"."+suffix),dpi=170)
        plt.close(fig)
    a=arrays[1];r=records[1]
    swing=r["swing_completion_duration_s"];hold=r["stationary_hold_s"];approach=r["executor_duration_s"]-swing-hold
    fig,axes=plt.subplots(2,1,figsize=(12,5.5),layout="constrained")
    offset=0
    for duration,label,color in [(approach,"Initial approach","#6b8fa8"),(hold,"Stationary startup hold","#d2a55d"),(swing,"Swing + final settling","#55a788")]:
        axes[0].barh(0,duration,left=offset,color=color,height=.45)
        axes[0].text(offset+duration/2,0,f"{label}\n{duration:.3f} s",ha="center",va="center",fontsize=10)
        offset+=duration
    axes[0].set(xlabel="Execution timer (s); planning/connection overhead excluded",yticks=[],xlim=(0,offset+.3),title="Accepted real trial: command admission occurs before the swing")
    axes[0].plot([approach,approach+r["preload_duration_s"]],[.35,.35],color="black",lw=6)
    axes[0].annotate(f"60-command preload: {r['preload_duration_s']:.3f} s",xy=(approach,.35),xytext=(approach+2,.65),arrowprops=dict(arrowstyle="->"),fontsize=9)
    axes[0].set_ylim(-.35,.95)
    buffered=[row for row in a["rows"] if row["outcome"]=="swing_command_buffered"]
    start=datetime.fromisoformat(buffered[0]["timestamp_utc"])
    admission=np.array([(datetime.fromisoformat(row["timestamp_utc"])-start).total_seconds() for row in buffered])
    axes[1].step(admission,np.arange(1,len(buffered)+1),where="post",color="#315b81")
    axes[1].set(xlabel="Time from first buffered-command record (s)",ylabel="Commands sent and acknowledged",title="Detailed queue loading; no intervening target-settling waits",ylim=(0,63))
    axes[1].grid(alpha=.25);save(fig,"09-sdk-execution-timeline")

    fig,axes=plt.subplots(3,2,figsize=(12,9),sharex=True,layout="constrained")
    for j,ax in enumerate(axes.flat):
        ax.plot(a["t"],np.rad2deg(a["target"][:,j]),label="Controller target",lw=1.8)
        ax.plot(a["t"],np.rad2deg(a["q"][:,j]),label="Actual joint readback",lw=1.2,ls="--")
        ax.set(title=f"J{j+1}",ylabel="Angle (degrees)");ax.grid(alpha=.25)
    axes[0,0].legend(fontsize=8);axes[-1,0].set_xlabel("Host swing time (s)");axes[-1,1].set_xlabel("Host swing time (s)")
    fig.suptitle("Accepted physical trial: native controller targets and actual joint readbacks")
    save(fig,"10-sdk-actual-target-joints")

    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True,layout="constrained")
    for j in range(6):axes[0].plot(a["t"],np.rad2deg(a["difference"][:,j]),label=f"J{j+1}")
    axes[0].set_ylabel("Actual minus target (degrees)");axes[0].legend(ncol=6)
    axes[0].set_title("Sampled target/readback differences include timing lag and non-atomic reads")
    plot_joint_path_distance(axes[1], a["t"], a["actual_distance"], a["native_distance"])
    axes[2].step(a["t"],a["queue"],where="post",label="Pending queue count")
    second=axes[2].twinx();second.plot(a["t"],a["progress"],color="#568755",label="Projected geometric progress")
    axes[2].set(xlabel="Host swing time (s)",ylabel="Pending commands");second.set_ylabel("Projected phase (0 to 1)")
    axes[2].legend(loc="upper right");second.legend(loc="center right")
    for ax in axes:ax.grid(alpha=.25)
    save(fig,"11-sdk-tracking-and-queue")

    fig,axes=plt.subplots(2,1,figsize=(12,7),layout="constrained")
    for i,a in enumerate(arrays):axes[0].plot(a["tmid"],a["speed"]*100,label=f"Trial {i+1}: actual-joint estimate",alpha=.85)
    axes[0].axhline(50,color="red",ls="--",label="Configured TCP ceiling: 50 cm/s")
    axes[0].set(xlabel="Host swing time (s)",ylabel="Estimated active TCP speed (cm/s)",title="Both physical attempts; asynchronous finite-difference estimates")
    axes[0].legend(fontsize=9);axes[0].grid(alpha=.25)
    values=[r["maximum_interior_dwell_s"]*1000 for r in records]
    axes[1].bar(["Trial 1: final fluidity failed","Trial 2: accepted"],values,color=["#c77760","#58a58e"],width=.48)
    axes[1].axhline(150,color="red",ls="--",label="150 ms project dwell criterion")
    for i,v in enumerate(values):axes[1].text(i,v+3,f"{v:.1f} ms",ha="center")
    axes[1].set(ylabel="Maximum sampled interior dwell (ms)",ylim=(0,235));axes[1].legend()
    save(fig,"12-sdk-trial-comparison")
    summary=dict(source="OFFLINE_TASK3_ANALYSIS_OF_ACTUAL_SDK_RUNS",analysis_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),ball_present_during_physical_trials=False,command_count=60,mode=0,sdk_version="1.18.4",firmware="v2.7.1",reference_duration_s=8.346984255120868,native_sim_duration_s=9.790155,accepted_approach_duration_s=approach,command_speed_max_rad_s=max(row["speed_rad_s"] for row in arrays[1]["plan"]["commands"]),command_acceleration_max_rad_s2=max(row["acceleration_rad_s2"] for row in arrays[1]["plan"]["commands"]),intermediate_radius_min_mm=min(row["radius_mm"] for row in arrays[1]["plan"]["commands"][:-1]),intermediate_radius_max_mm=max(row["radius_mm"] for row in arrays[1]["plan"]["commands"][:-1]),final_radius_mm=arrays[1]["plan"]["commands"][-1]["radius_mm"],runs=records,scope="Measured robot joint readbacks with asynchronous controller targets. This is not metrology of absolute Cartesian accuracy or a physical ball-impact experiment.")
    (OUTPUT/"task3_metrics.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(summary,indent=2),flush=True)


def statistics(values):
    values = np.asarray(values)
    return dict(mean=float(values.mean()), median=float(np.median(values)),
                rms=float(np.sqrt(np.mean(values**2))),
                p95=float(np.percentile(values, 95)), max=float(values.max()))


def errors(reconstructed, requested):
    vectors = np.array([pose_error(a, b) for a, b in zip(reconstructed, requested)])
    return np.linalg.norm(vectors[:, :3], axis=1)*1000, np.rad2deg(np.linalg.norm(vectors[:, 3:], axis=1))


def pose_comparison(path):
    """Render corresponding reference and recorded IK poses without dynamics.

    Every column uses an actual acquisition timestamp and the same camera.
    The two samples around the largest IK branch jump are kept consecutive;
    no intermediate IK configuration is invented or interpolated.
    """
    import xml.etree.ElementTree as ET
    import mujoco
    from core.kinematics import MODEL
    from core.simulation import set_configuration

    raw = path.read_bytes()
    record = json.loads(raw)
    if record['source'] != SOURCE_DOCKER or not record['complete']:
        raise ValueError('A complete saved Docker IK acquisition is required')
    identity = verify_selected_record(record)
    analysis = analyze(record)
    rows = analysis['rows']
    if len(rows) != len(record['requests']['samples']):
        raise ValueError('Pose comparison requires successful IK at every requested pose')
    (_, curve), _ = selected_reference()
    t = np.array([row['t_s'] for row in rows])
    ik = np.array([row['q_rad'] for row in rows])
    reference = curve.at(t)
    stored = {row['index']: row for row in record['records']}
    np.testing.assert_allclose(
        [stored[row['index']]['q_reference_rad'] for row in rows], reference,
        atol=1e-12, rtol=0)
    steps = np.abs(np.diff(ik, axis=0))
    jump, joint = np.unravel_index(np.argmax(steps), steps.shape)
    after = jump + 1
    if np.max(steps[jump]) <= .3:
        raise ValueError('This storyboard expects the recorded IK branch change')
    phase = {name: float(curve.times[i]) for name, i in curve.path.phase_indices.items()}
    selected = [0, int(np.argmin(abs(t-phase['top']))),
                int(np.argmin(abs(t-phase['passage']))), jump, after, len(t)-1]
    labels = ['Address', 'Top', 'Ball passage', 'Before branch switch',
              'After branch switch', 'Finish']

    # Lighting, floor and marker are presentation-only additions to an XML copy.
    scene = ET.parse(MODEL).getroot()
    scene.find('compiler').set('meshdir', str(MODEL.parent/'assets'))
    visual = ET.SubElement(scene, 'visual')
    ET.SubElement(visual, 'global', offwidth='720', offheight='600')
    ET.SubElement(visual, 'headlight', ambient='.35 .35 .35', diffuse='.65 .65 .65')
    asset = scene.find('asset')
    ET.SubElement(asset, 'texture', type='skybox', builtin='gradient',
                  rgb1='.95 .97 .99', rgb2='.95 .97 .99', width='128', height='128')
    world = scene.find('worldbody')
    ET.SubElement(world, 'light', pos='0 -1 2', dir='0 0 -1', directional='true')
    ET.SubElement(world, 'geom', name='comparison_floor', type='plane',
                  pos='0 0 -.002', size='2 2 .01', rgba='.90 .92 .94 1',
                  contype='0', conaffinity='0')
    model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding='unicode'))
    data = mujoco.MjData(model)
    marker = model.site('end_effector').id
    model.site_rgba[marker] = [.06, .65, .30, 1]
    model.site_size[marker] = [.004, .004, .004]
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [.10, .0, .36]
    camera.distance, camera.azimuth, camera.elevation = 1.32, 135., -18.
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    option.sitegroup[4] = 1
    plt.rcParams.update({'font.size': 10, 'pdf.fonttype': 42, 'ps.fonttype': 42})
    fig, axes = plt.subplots(2, 6, figsize=(20, 8))
    fig.subplots_adjust(left=.025, right=.995, bottom=.12, top=.82,
                        wspace=.025, hspace=.16)
    frames = []
    with mujoco.Renderer(model, height=600, width=720) as renderer:
        for column, (index, label) in enumerate(zip(selected, labels)):
            for row, q in enumerate((reference[index], ik[index])):
                set_configuration(model, data, q)
                renderer.update_scene(data, camera, option)
                ax = axes[row, column]
                ax.imshow(renderer.render())
                ax.set_xticks([])
                ax.set_yticks([])
                color = '#2563a2' if row == 0 else '#c06b27'
                for spine in ax.spines.values():
                    spine.set_color(color)
                    spine.set_linewidth(1.3)
                if row == 0:
                    ax.set_title(f'({chr(97+column)}) {label}\nt = {t[index]:.4f} s',
                                 fontsize=10, color='#253547', pad=8)
                else:
                    delta = np.rad2deg(abs(ik[index, 0]-reference[index, 0]))
                    ax.set_xlabel(f'|J1 IK - J1 reference| = {delta:.3f} deg', fontsize=9)
            frames.append(dict(label=label, acquisition_index=rows[index]['index'],
                               reference_time_s=float(t[index]),
                               q_reference_rad=reference[index].tolist(),
                               q_ik_rad=ik[index].tolist()))
    fig.suptitle('Selected swing and built-in IK: corresponding robot configurations',
                 fontsize=18, y=.98)
    fig.text(.025, .915, 'TOP  Selected Task 2 joint trajectory',
             color='#2563a2', fontsize=12, weight='bold')
    fig.text(.025, .465, 'BOTTOM  Independent Docker IK solutions (not executed)',
             color='#c06b27', fontsize=12, weight='bold')
    fig.text(.995, .915,
             f'Branch switch (d) to (e): J{joint+1} changes by '
             f'{np.rad2deg(steps[jump, joint]):.2f} deg',
             color='#a63740', fontsize=11, ha='right')
    fig.text(.025, .055,
             'Same camera and scale in all panels. Green marker: virtual gripper reference point. '
             'Timestamps refer to the analytical swing.', fontsize=10, color='#405361')
    fig.text(.025, .025,
             'Offline MJCF pose rendering; no dynamics or interpolation across the IK branch switch. '
             'Small tool-pose differences reflect the DH/MJCF model mismatch.',
             fontsize=10, color='#405361')
    output = OUTPUT/'figures'
    output.mkdir(parents=True, exist_ok=True)
    name = '16-reference-versus-ik-poses'
    for extension in ('png', 'pdf'):
        fig.savefig(output/(name+'.'+extension), dpi=200, facecolor='white')
    plt.close(fig)
    metadata = dict(source=SOURCE_DOCKER, reference=identity,
                    acquisition_record_sha256=hashlib.sha256(raw).hexdigest(),
                    model_sha256=hashlib.sha256(MODEL.read_bytes()).hexdigest(),
                    physical_motion=False, dynamics_integrated=False,
                    ik_interpolated=False, frames=frames,
                    camera=dict(lookat_m=camera.lookat.tolist(), distance_m=camera.distance,
                                azimuth_deg=camera.azimuth, elevation_deg=camera.elevation))
    (output/(name+'.json')).write_text(json.dumps(metadata, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(dict(figure=str(output/(name+'.png')), frames_per_row=len(selected),
                         acquisition_record_sha256=metadata['acquisition_record_sha256']), indent=2))


def task4(path):
    record = json.loads(path.read_bytes())
    if record['source'] != SOURCE_DOCKER or not record['complete']:
        raise ValueError('This report requires a complete genuine Docker IK acquisition')
    identity = verify_selected_record(record)
    analysis = analyze(record)
    (_, curve), _ = selected_reference()
    requests = {r['index']: r for r in record['requests']['samples']}
    raw = {r['index']: r for r in record['records']}
    rows = analysis['rows']
    if not rows:
        raise ValueError('No valid IK solutions to reconstruct')
    indices = [r['index'] for r in rows]
    t = np.array([r['t_s'] for r in rows])
    q = np.array([r['q_rad'] for r in rows])
    reference = curve.at(t)
    # A regression check: the saved reference must use the selected 8.347 s
    # time law, rather than evaluating its internal geometric parameter as t.
    np.testing.assert_allclose([raw[i]['q_reference_rad'] for i in indices], reference,
                               atol=1e-12, rtol=0)
    desired = np.array([requests[i]['T_world_tcp'] for i in indices])
    desired_tool = np.array([requests[i]['T_world_tool_model'] for i in indices])
    base = np.asarray(record['configuration']['T_world_base'])
    active = np.asarray(record['configuration']['T_flange_tcp'])
    tool = transform(p=[0, 0, .0811])
    dh, mjcf = Kinematics('nominal'), Kinematics('mjcf')
    reconstructed = np.array([base @ dh.fk(a, False) @ active for a in q])
    model_reconstructed = np.array([base @ mjcf.fk(a, False) @ active for a in q])
    tool_reconstructed = np.array([base @ dh.fk(a, False) @ tool for a in q])
    # Only code-zero SDK FK results participate in the closure statistics.
    fk_indices = [j for j, i in enumerate(indices)
                  if raw[i].get('sdk_forward_kinematics', {}).get('status_code') == 0]
    sdk = np.array([base @ from_sdk_pose(raw[indices[j]]['sdk_forward_kinematics']['pose_mm_rad'])
                    for j in fk_indices])
    if not len(sdk):
        raise ValueError('No successful SDK FK closure diagnostics')
    residuals = dict(
        independent_dh=errors(reconstructed, desired),
        pinned_mjcf=errors(model_reconstructed, desired),
        sdk_closure=errors(sdk, desired[fk_indices]),
        dh_vs_sdk=errors(reconstructed[fk_indices], sdk),
        original_dh_vs_mjcf=errors(np.array([base @ dh.fk(a, False) @ active for a in reference]), desired),
        virtual_gripper_dh=errors(tool_reconstructed, desired_tool))
    step = np.diff(q, axis=0)
    wrapped_step = (step+np.pi) % (2*np.pi)-np.pi
    difference = q-reference
    wrapped_difference = (difference+np.pi) % (2*np.pi)-np.pi
    phase = {name: float(curve.times[i]) for name, i in curve.path.phase_indices.items()}
    stationary = np.array([r['measured_stationary_state']['q_measured_rad'] for r in record['records']]
                          + [record['final_stationary_state']['q_measured_rad']])
    metrics = dict(source=SOURCE_DOCKER, reference=identity,
        acquisition_record_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        analysis_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        sdk_version=record['configuration']['sdk_version'], firmware=record['configuration']['firmware_version'],
        requested=analysis['requested_count'], successful=len(rows),
        failed=analysis['failed'], missing=analysis['missing_indices'],
        sdk_fk_successful=len(sdk), duration_s=curve.duration,
        minimum_sample_spacing_s=float(np.diff(t).min()), maximum_sample_spacing_s=float(np.diff(t).max()),
        phases_s=phase, active_tcp_mm_rad=record['records'][0]['measured_stationary_state']['tcp_offset_mm_rad'],
        base_transform=base.tolist(), virtual_gripper_offset_mm=81.1,
        minimum_joint_limit_margin_deg=float(np.rad2deg(np.minimum(q-LIMITS[:, 0], LIMITS[:, 1]-q).min())),
        maximum_stationary_change_rad=float(abs(stationary-stationary[0]).max()),
        raw_jump_threshold_rad=.3, raw_jump_indices=analysis['branch_jump_indices'],
        raw_jump_times_s=[requests[i]['t_s'] for i in analysis['branch_jump_indices']],
        wrapped_jump_indices=[indices[j+1] for j in range(len(step)) if abs(wrapped_step[j]).max()>.3],
        maximum_adjacent_joint_step_deg=float(np.rad2deg(abs(step).max())),
        maximum_wrapped_adjacent_step_deg=float(np.rad2deg(abs(wrapped_step).max())),
        maximum_joint_difference_from_reference_deg=float(np.rad2deg(abs(difference).max())),
        maximum_wrapped_joint_difference_from_reference_deg=float(np.rad2deg(abs(wrapped_difference).max())),
        per_joint_maximum_difference_from_reference_deg=np.rad2deg(abs(difference).max(axis=0)).tolist(),
        models={name: dict(position_mm=statistics(p), orientation_deg=statistics(r))
                for name, (p, r) in residuals.items()},
        physical_motion=False,
        scope='Built-in virtual controller IK, independent nominal DH reconstruction, '
              'and SDK FK consistency. No physical Cartesian metrology or IK-derived motion.')
    result_dir = OUTPUT; result_dir.mkdir(parents=True, exist_ok=True)
    (result_dir/'task4_metrics.json').write_text(json.dumps(metrics, indent=2)+'\n', encoding='utf-8')
    exported = result_dir/'task4-reconstruction.csv'
    with exported.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['index', 'reference_t_s']+[f'q{j+1}_ik_rad' for j in range(6)]
                        +[f'q{j+1}_reference_rad' for j in range(6)]
                        +['dh_position_error_mm', 'dh_orientation_error_deg'])
        for j, i in enumerate(indices):
            writer.writerow([i, t[j], *q[j], *reference[j], residuals['independent_dh'][0][j],
                             residuals['independent_dh'][1][j]])
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False,
                         'pdf.fonttype': 42, 'ps.fonttype': 42})
    image_dir = result_dir/'figures'; image_dir.mkdir(parents=True, exist_ok=True)
    def save(fig, name):
        for suffix in ('pdf', 'png'):
            fig.savefig(image_dir/(name+'.'+suffix), dpi=190, bbox_inches='tight')
        plt.close(fig)
    def phases(ax):
        ax.axvspan(phase['top'], phase['passage'], color='#58a985', alpha=.10)
        ax.axvline(phase['passage'], color='#a87a42', lw=1, ls=':')
        ax.grid(alpha=.2)
    fig = plt.figure(figsize=(11.5, 6), layout='constrained')
    grid = fig.add_gridspec(3, 2, width_ratios=[1.3, 1])
    ax = fig.add_subplot(grid[:, 0], projection='3d')
    p, rec = desired_tool[:, :3, 3]*1000, tool_reconstructed[:, :3, 3]*1000
    ax.plot(*p.T, lw=2.2, label='Task 2 reference')
    ax.plot(*rec.T, lw=1.4, ls='--', color='#c16842', label='Independent DH from SDK IK')
    for name, label in [('top', 'Top'), ('passage', 'Ball passage')]:
        j = int(np.argmin(abs(t-phase[name])))
        ax.scatter(*p[j], s=30)
        ax.text(*p[j], ' '+label, fontsize=9)
    for j in np.linspace(0, len(t)-1, 7).astype(int):
        z = desired_tool[j, :3, 2]
        ax.quiver(*p[j], *z, length=25, color='#52826d', arrow_length_ratio=.18)
    ax.set(xlabel='x (mm)', ylabel='y (mm)', zlabel='z (mm)',
           title='Virtual gripper site (+81.1 mm from flange)')
    ax.set_box_aspect(np.maximum(np.ptp(p, axis=0), 20))
    ax.view_init(elev=21, azim=-57)
    ax.legend(loc='upper left', fontsize=8)
    for j, axis_name in enumerate('xyz'):
        a = fig.add_subplot(grid[j, 1])
        a.plot(t, p[:, j], lw=1.7, label='Reference')
        a.plot(t, rec[:, j], ls='--', lw=1.2, color='#c16842', label='DH reconstruction')
        a.set(ylabel=axis_name+' (mm)', xlim=(0, curve.duration))
        phases(a)
        if j == 0:
            a.set_title('Both curves overlap at this scale')
        if j == 2:
            a.set_xlabel('Analytical reference time (s)')
    fig.suptitle(f'Task 4: {len(rows)} built-in Docker IK solutions; independent Cartesian reconstruction')
    save(fig, '13-ik-cartesian-reconstruction')

    fig, axes = plt.subplots(2, 2, figsize=(11, 6.3), sharex=True, layout='constrained')
    for name, label, color, style, column in [
            ('independent_dh', 'Independent DH reconstruction', '#c16842', '-', 0),
            ('sdk_closure', 'SDK FK closure', '#315f90', '-', 0),
            ('pinned_mjcf', 'MJCF at returned IK joints', '#52826d', '-', 1),
            ('original_dh_vs_mjcf', 'DH vs MJCF at selected reference joints', '#7b7b7b', '--', 1)]:
        x = t[fk_indices] if name == 'sdk_closure' else t
        for j, ax in enumerate(axes[:, column]):
            ax.plot(x, residuals[name][j], color=color, ls=style, lw=1.4, label=label)
    axes[0, 0].set_title('Numerical reconstruction residuals')
    axes[0, 1].set_title('Effect of different kinematic models')
    for ax in axes[0]:
        ax.set_ylabel('Position residual (mm)')
        ax.legend(fontsize=8, loc='upper right')
    for ax in axes[1]:
        ax.set(ylabel='Orientation residual (degrees)', xlabel='Analytical reference time (s)', xlim=(0, curve.duration))
    for ax in axes.flat:
        phases(ax)
        ax.ticklabel_format(axis='y', style='sci', scilimits=(-3, 3))
        for index in analysis['branch_jump_indices']:
            ax.axvline(requests[index]['t_s'], color='#a63740', alpha=.45, lw=.8)
    fig.suptitle('Built-in IK: numerical closure and independent model comparison')
    save(fig, '14-ik-pose-errors')

    fig, axes = plt.subplots(3, 2, figsize=(11, 8.2), sharex=True, layout='constrained')
    for j, ax in enumerate(axes.flat):
        ax.plot(t, np.rad2deg(reference[:, j]), lw=1.8, label='Selected joint reference')
        ax.plot(t, np.rad2deg(q[:, j]), lw=1.2, ls='--', color='#c16842', label='Built-in IK solution (unseeded)')
        ax.set(ylabel='J'+str(j+1)+' (degrees)', xlim=(0, curve.duration))
        phases(ax)
        for index in analysis['branch_jump_indices']:
            ax.axvline(requests[index]['t_s'], color='#a63740', alpha=.5, lw=.8)
    for ax in axes[-1]:
        ax.set_xlabel('Analytical reference time (s)')
    axes[0, 0].legend(fontsize=8)
    fig.suptitle('Joint-space comparison: equal Cartesian poses can have different inverse solutions')
    save(fig, '15-ik-joint-solutions')

    # The original acquisition archive is immutable evidence. Figure
    # regeneration reads it without rewriting its bytes or hash manifest.
    print(json.dumps(metrics, indent=2))


def cartesian_joint_comparison(path):
    """Figure 17: Cartesian closure and unsmoothed, independently queried IK.

    Use the same saved requested tool poses and DH/tool reconstruction as
    Figure 13. Split the IK lines at branch changes: the figure does not
    interpolate between inverse branches or represent an executed motion.
    """
    from matplotlib.lines import Line2D
    from matplotlib.ticker import MaxNLocator

    original = path.read_bytes()
    record = json.loads(original)
    established = json.loads((LAB/'results/task4/task4_metrics.json').read_bytes())
    record_hash = hashlib.sha256(original).hexdigest()
    if record_hash != established['acquisition_record_sha256']:
        raise ValueError('Figure 17 requires the validated Task 4 acquisition')
    if record['source'] != SOURCE_DOCKER or not record['complete']:
        raise ValueError('Complete saved Docker IK responses required')
    verify_selected_record(record)
    analysis = analyze(record)
    rows = analysis['rows']
    if len(rows) != 510 or analysis['failed'] or analysis['missing_indices']:
        raise ValueError('All 510 validated IK configurations are required')
    (_, curve), identity = selected_reference()
    indices = [row['index'] for row in rows]
    requests = {row['index']: row for row in record['requests']['samples']}
    raw = {row['index']: row for row in record['records']}
    t = np.array([row['t_s'] for row in rows])
    ik = np.array([row['q_rad'] for row in rows])
    reference = curve.at(t)
    np.testing.assert_allclose([raw[i]['q_reference_rad'] for i in indices],
                               reference, atol=1e-12, rtol=0)
    requested = np.array([requests[i]['T_world_tcp'] for i in indices])
    desired_tool = np.array([requests[i]['T_world_tool_model'] for i in indices])
    base = np.asarray(record['configuration']['T_world_base'])
    active = np.asarray(record['configuration']['T_flange_tcp'])
    tool = transform(p=[0, 0, .0811])
    # IK requests use the recorded active TCP (zero-offset flange here).
    # Remove that offset before applying the same virtual tool to both paths.
    np.testing.assert_allclose(active, np.eye(4), atol=1e-12, rtol=0)
    requested_tool = requested @ np.linalg.inv(active) @ tool
    np.testing.assert_allclose(requested_tool, desired_tool, atol=1e-12, rtol=0)
    dh = Kinematics('nominal')
    reconstructed = np.array([base @ dh.fk(q, False) @ tool for q in ik])
    position, orientation = errors(reconstructed, desired_tool)
    np.testing.assert_allclose(position.max(),
        established['models']['virtual_gripper_dh']['position_mm']['max'], atol=1e-12, rtol=0)
    jumps = [indices.index(i) for i in analysis['branch_jump_indices']]
    if jumps != [429]:
        raise ValueError('Unexpected branch-change query indices')
    after = jumps[0]
    np.testing.assert_allclose(t[after-1:after+1],
        [7.011466774301528, 7.02816074281177], atol=1e-12, rtol=0)
    reference_deg, ik_deg = np.rad2deg(reference), np.rad2deg(ik)
    blue, orange, red = '#1f77b4', '#e67e22', '#ad4545'
    boundaries = [0, *jumps, len(t)]
    segments = [slice(a, b) for a, b in zip(boundaries[:-1], boundaries[1:])]
    np.testing.assert_array_equal(np.concatenate([ik_deg[s] for s in segments]), ik_deg)

    with plt.rc_context({'font.size': 8.5, 'axes.labelsize': 8.5,
                         'xtick.labelsize': 8, 'ytick.labelsize': 8,
                         'axes.spines.top': False, 'axes.spines.right': False,
                         'pdf.fonttype': 42, 'ps.fonttype': 42}):
        fig = plt.figure(figsize=(6.7, 4.35))
        outer = fig.add_gridspec(1, 2, left=.025, right=.985, bottom=.16, top=.87,
                                width_ratios=[1.05, 1.45], wspace=.25)
        spatial = fig.add_subplot(outer[0], projection='3d')
        p, rec = desired_tool[:, :3, 3]*1000, reconstructed[:, :3, 3]*1000
        spatial.plot(*p.T, color=blue, lw=1.5)
        spatial.plot(*rec.T, color=orange, ls='--', lw=1.05)
        spatial.set(xlabel='x (mm)', ylabel='y (mm)', zlabel='z (mm)')
        for axis in (spatial.xaxis, spatial.yaxis, spatial.zaxis):
            axis.set_major_locator(MaxNLocator(3))
            axis.labelpad = 1
            axis.pane.set_facecolor((.97, .97, .97, 1))
            axis._axinfo['grid'].update(color=(.85, .85, .85, .5), linewidth=.5)
        spatial.tick_params(pad=1, labelsize=8)
        spatial.set_box_aspect(np.maximum(np.ptp(p, axis=0), 20))
        spatial.view_init(elev=21, azim=-57)
        fig.text(.225, .915, '(a) Gripper point (+81.1 mm)', ha='center', fontsize=9)
        grid = outer[1].subgridspec(3, 2, hspace=.39, wspace=.48)
        axes = []
        for j in range(6):
            ax = fig.add_subplot(grid[j//2, j%2], sharex=axes[0] if axes else None)
            axes.append(ax)
            ax.plot(t, reference_deg[:, j], color=blue, lw=1.25)
            for segment in segments:
                ax.plot(t[segment], ik_deg[segment, j], color=orange, ls='--', lw=1.05)
            ax.axvline(t[after], color=red, lw=.65, alpha=.85, zorder=1)
            if j in (0, 1, 5):
                ax.scatter(t[after-1:after+1], ik_deg[after-1:after+1, j],
                           color=orange, s=8, zorder=4, linewidths=0)
            ax.set(xlim=(0, curve.duration), xticks=[0, 4, 8])
            ax.set_title(f'J{j+1}', loc='left', fontsize=8.5, pad=2)
            ax.yaxis.set_major_locator(MaxNLocator(3))
            ax.tick_params(length=2.5, pad=2)
            ax.tick_params(labelbottom=j >= 4)
            ax.grid(alpha=.18, lw=.45)
        fig.text(.757, .915, '(b) Joint angles (deg)', ha='center', fontsize=9)
        fig.text(.757, .085, 'Analytical reference time (s)', ha='center', fontsize=8.5)
        handles = [Line2D([], [], color=blue, lw=1.5, label='Task 2 reference'),
                   Line2D([], [], color=orange, lw=1.2, ls='--', label='IK-derived result'),
                   Line2D([], [], color=red, lw=.7, label='Branch switch')]
        fig.legend(handles=handles, loc='upper center', bbox_to_anchor=(.5, 1),
                   ncol=3, frameon=False, fontsize=8, handlelength=2.3,
                   columnspacing=1.3)
        fig.text(.5, .025, 'Independent IK queries; branch switch at 7.02816 s. '
                 'IK solutions were not executed.', ha='center', fontsize=8)
        output = OUTPUT/'figures'
        output.mkdir(parents=True, exist_ok=True)
        name = '17-ik-cartesian-and-joint-comparison'
        for suffix in ('pdf', 'png'):
            fig.savefig(output/(name+'.'+suffix), dpi=300, facecolor='white')
        plt.close(fig)
    validation = dict(source=SOURCE_DOCKER, acquisition_record_sha256=record_hash,
        reference=identity, configurations=510, physical_motion=False,
        ik_queries_rerun=False, ik_interpolated=False, active_tcp_offset_m=active[:3, 3].tolist(),
        virtual_gripper_offset_m=tool[:3, 3].tolist(),
        maximum_gripper_position_residual_mm=float(position.max()),
        maximum_gripper_orientation_residual_deg=float(orientation.max()),
        branch_before_query=indices[after-1], branch_after_query=indices[after],
        branch_before_time_s=float(t[after-1]), branch_after_time_s=float(t[after]),
        signed_joint_steps_deg=(ik_deg[after]-ik_deg[after-1]).tolist(),
        figure_size_inches=[6.7, 4.35], smallest_font_pt=8,
        ik_line_segments=[[indices[s.start], indices[s.stop-1]] for s in segments])
    (output/(name+'.json')).write_text(json.dumps(validation, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(validation, indent=2))


def main():
    global OUTPUT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', type=int, choices=(2, 3, 4), required=True)
    parser.add_argument('--output', type=Path, help='New output directory; never overwrites evidence')
    parser.add_argument('--record', type=Path, help='Optional Task 4 acquisition JSON')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--poses-only', action='store_true', help='Task 4: only comparison figure 16')
    modes.add_argument('--comparison-only', action='store_true', help='Task 4: only quantitative figure 17')
    parser.add_argument('--path-only', action='store_true', help='Task 3: only the middle panel of figure 11')
    parser.add_argument('--elev', type=float, default=23.)
    parser.add_argument('--azim', type=float, default=-57.)
    args = parser.parse_args()
    if (args.poses_only or args.comparison_only or args.record) and args.task != 4:
        parser.error('--poses-only, --comparison-only and --record require --task 4')
    if args.path_only and args.task != 3:
        parser.error('--path-only requires --task 3')
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    OUTPUT = (args.output or LAB/f'results/task{args.task}/generated'/f'plots-{stamp}').resolve()
    OUTPUT.mkdir(parents=True, exist_ok=False)
    if args.task == 2:
        task2(args.elev, args.azim)
        import render as ball_render
        ball_render.OUTPUT, ball_render.OUT = OUTPUT, OUTPUT/'figures'
        ball_render.contact_storyboard()
        ball_render.impact_figure()
    elif args.task == 3:
        if not args.path_only:
            task3()
        export_joint_path_distance()
    else:
        generate = (pose_comparison if args.poses_only else
                    cartesian_joint_comparison if args.comparison_only else task4)
        if args.record:
            generate(args.record)
            if not (args.poses_only or args.comparison_only):
                pose_comparison(args.record)
                cartesian_joint_comparison(args.record)
        else:
            with tempfile.TemporaryDirectory(prefix='lite6-ik-') as temporary:
                record = Path(temporary)/'record.json'
                with zipfile.ZipFile(LAB/'results/task4/controller-ik.zip') as archive:
                    record.write_bytes(archive.read('record.json'))
                generate(record)
                if not (args.poses_only or args.comparison_only):
                    pose_comparison(record)
                    cartesian_joint_comparison(record)
    print(f'Generated outputs: {OUTPUT}', flush=True)


if __name__ == '__main__':
    main()
