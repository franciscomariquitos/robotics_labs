"""Task 3 figures from saved native Sim and real SDK journals; offline only."""
from pathlib import Path
import argparse
import json,hashlib,sys
from datetime import datetime
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

LAB=Path(__file__).resolve().parents[2]/"entrega"
sys.path.insert(0,str(LAB))
from core.kinematics import Kinematics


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
    out = LAB/"results/task3/figures"
    for suffix in ("pdf", "png"):
        destination = out/("11-sdk-joint-path-distance."+suffix)
        fig.savefig(destination, dpi=200)
        print(destination, flush=True)
    plt.close(fig)


def main():
    folder=LAB/"results/task3/physical";out=LAB/"results/task3/figures";out.mkdir(exist_ok=True)
    exported=LAB/"results/task3/analysis";exported.mkdir(parents=True,exist_ok=True)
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
    (LAB/"results/task3/task3_metrics.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(summary,indent=2),flush=True)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--path-only", action="store_true",
                        help="Export only the middle panel of figure 11 as a separate PDF/PNG")
    args = parser.parse_args()
    export_joint_path_distance() if args.path_only else main()
