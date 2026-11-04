"""Reproducible offline experiments, candidate comparison, final evidence and reruns."""
from pathlib import Path
from dataclasses import asdict
import hashlib
import importlib.metadata
import json
import platform
import subprocess
import sys
import numpy as np
import mujoco
from .kinematics import *
from .trajectory import *
from .validation import *
from .simulation import *
from .task4 import prepare_requests,synthetic_records,analyze
from .hardware import run_motion
from .arm_swing import load_swing

RESULTS=LAB/"results"
FINAL=RESULTS/"final"
SEED=20261101

def save_json(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(data,indent=2,allow_nan=False,
                              default=lambda a:a.tolist() if hasattr(a,"tolist") else str(a))+"\n",encoding="utf-8")

def candidates():
    return [Swing(),Swing("compact",x=.29,z=.24,radius=.09,amplitude=.95,tilt_gain=.4),
            Swing("wide",x=.30,z=.25,radius=.12,amplitude=1.10,tilt_gain=.45),
            Swing("raised",x=.28,z=.28,radius=.10,amplitude=1.05,tilt_gain=.4),
            Swing("low",x=.30,z=.21,radius=.11,amplitude=1.05,tilt_gain=.4),
            Swing("slow_wide",x=.30,z=.25,radius=.12,amplitude=1.10,tilt_gain=.45,duration_scale=1.25),
            Swing("lower_arc",x=.30,z=.16,radius=.10,amplitude=1.05,tilt_gain=.35),
            Swing("lower_long",x=.29,z=.16,radius=.12,amplitude=1.10,tilt_gain=.30,duration_scale=1.1),
            Swing("overextended",x=.35,z=.22,radius=.19,amplitude=1.2,tilt_gain=.6)]

def audit_kinematics():
    rng=np.random.default_rng(SEED)
    q=np.vstack([np.zeros(6),[0,0,1.57,0,1.57,0],LIMITS[:,0]+1e-5,LIMITS[:,1]-1e-5,
                 rng.uniform(LIMITS[:,0]+.01,LIMITS[:,1]-.01,(512,6))])
    exact=Kinematics("mjcf");nominal=Kinematics("nominal")
    m=mujoco.MjModel.from_xml_path(str(MODEL));d=mujoco.MjData(m)
    rows=[];jac=[];fd=[];ideal_errors=[]
    matched_DH=DH.copy();matched_DH[0,1]=.2435;matched_DH[1,2]=.2002;matched_DH[3,1]=.22761;matched_DH[5,1]=.0625
    for i,qi in enumerate(q):
        d.qpos[:6]=qi;d.qpos[6:]=FINGERS;mujoco.mj_forward(m,d)
        for name,tcp in [("attachment_site",False),("end_effector",True)]:
            sid=m.site(name).id
            actual=transform(d.site_xmat[sid].reshape(3,3),d.site_xpos[sid])
            ee=pose_error(exact.fk(qi,tcp),actual);en=pose_error(nominal.fk(qi,tcp),actual)
            rows.append([i,int(tcp),np.linalg.norm(ee[:3]),np.linalg.norm(ee[3:]),np.linalg.norm(en[:3]),np.linalg.norm(en[3:])])
        jp=np.zeros((3,m.nv));jr=jp.copy();mujoco.mj_jacSite(m,d,jp,jr,m.site("end_effector").id)
        jac.append(np.max(abs(exact.jacobian(qi)-np.vstack([jp,jr])[:,:6])))
        if i%8==0 or i<4:
            for h in [1e-5,1e-6,1e-7]:
                fd.append([i,h,np.max(abs(exact.jacobian(qi)-exact.finite_difference_jacobian(qi,h)))])
        T=np.eye(4)
        for a,params in zip(qi,matched_DH):
            off,dd,aa,alpha=params;T=T@dh_matrix(a+off,dd,aa,alpha)
        ideal_errors.append(pose_error(T,exact.fk(qi,False)))
    a=np.array(rows);j=np.array(jac);f=np.array(fd);ideal=np.array(ideal_errors)
    metrics={"seed":SEED,"configurations":len(q),"pose_comparisons":len(a),"jacobian_configurations":len(j),
             "finite_difference_comparisons":len(f),"model_revision":REVISION,
             "matched_position_m":summary(a[:,2]),"matched_orientation_rad":summary(a[:,3]),
             "nominal_position_m":summary(a[:,4]),"nominal_orientation_rad":summary(a[:,5]),
             "jacobian_absolute_max":float(j.max()),"finite_difference_absolute_max":float(f[:,2].max()),
             "ideal_geometry_position_m":summary(np.linalg.norm(ideal[:,:3],axis=1)),
             "ideal_geometry_orientation_rad":summary(np.linalg.norm(ideal[:,3:],axis=1)),
             "nominal_zero_flange":nominal.fk(np.zeros(6),False).tolist(),
             "mjcf_zero_flange":exact.fk(np.zeros(6),False).tolist(),
             "alignment":"Same base/world and flange axes in the ideal chain; no fitted rigid transform. Internal DH and body frames differ by fixed rotations; rounded XML quaternions introduce microradian axis differences.",
             "passed":bool(a[:,2].max()<1e-12 and a[:,3].max()<1e-12 and j.max()<1e-12 and f[:,2].max()<2e-8)}
    if not metrics["passed"]:raise AssertionError(metrics)
    RESULTS.mkdir(exist_ok=True)
    save_json(RESULTS/"kinematics_metrics.json",metrics)
    np.savez_compressed(RESULTS/"kinematics_samples.npz",q=q,pose_errors=a,jacobian_errors=j,finite_difference_errors=f)
    np.savetxt(RESULTS/"kinematics_errors.csv",a,delimiter=",",header="configuration,tcp,matched_position_m,matched_orientation_rad,nominal_position_m,nominal_orientation_rad",comments="")
    print("Kinematics:",metrics["configurations"],"configurations;",metrics["matched_position_m"]["max"],"m",flush=True)
    return metrics

def score_candidate(plan_metrics,sim_metrics,swing):
    """Dimensionless compromise; no failed candidate can win by its numerical score."""
    p,s=plan_metrics,sim_metrics
    width=2*swing.radius*np.sin(swing.amplitude)
    if not p["passed"] or not s["passed"] or width<.19:return None
    return float(2*(CLEARANCE/s["minimum_clearance_m"])**2+
                 (p["max_joint_speed_rad_s"]/JOINT_SPEED)**2+
                 (p["max_tcp_speed_m_s"]/TCP_SPEED)**2+
                 .5*(.2/p["minimum_scaled_singular_value"])**2+
                 .2*(s["position_error_m"]["max"]/.003)**2+.02*swing.duration/10)

def search_candidates():
    output=[]
    for swing in candidates():
        record={"parameters":swing.to_dict(),"sweep_width_m":2*swing.radius*np.sin(swing.amplitude)}
        try:
            plan,ik=plan_swing(swing)
            p,_=evaluate_plan(plan,swing,dt=.02)
            record["metrics"]=p
            if p["passed"]:
                s,_=simulate(plan,swing)
                record["simulation"]=s
                record["selection_score"]=score_candidate(p,s,swing)
                if record["selection_score"] is None:
                    record["not_selected_reason"]=s["failures"] or ["sweep width below 0.19 m design preference"]
            else:record["not_selected_reason"]=p["failures"]
        except (ValueError,FloatingPointError) as exc:
            record["failure"]=str(exc)
        output.append(record)
        save_json(RESULTS/"candidate_screening.json",output)
        print("Candidate",swing.name,"score",record.get("selection_score"),record.get("failure",record.get("not_selected_reason","feasible")),flush=True)
    eligible=[r for r in output if r.get("selection_score") is not None]
    if not eligible:raise RuntimeError("No candidate met all acceptance conditions")
    winner=min(eligible,key=lambda r:r["selection_score"])
    save_json(RESULTS/"selection.json",{
        "selected":winner["parameters"],"score":winner["selection_score"],"candidate_count":len(output),
        "criterion":"All planning/dynamic gates, width >=0.19 m; minimize weighted clearance, speed, conditioning, tracking and duration objective in experiments.score_candidate.",
        "screening_period_s":.02,"final_validation_period_s":.005})
    return Swing(**winner["parameters"])

def metadata():
    manifest=json.loads((LAB/"model_checksums.json").read_text())
    sources={p.relative_to(LAB).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
             for p in (LAB/"lite6lab").glob("*.py")}
    return {"source":"SIMULATION_ONLY","python":sys.version,"platform":platform.platform(),"seed":SEED,
            "model_revision":REVISION,"model_checksums":manifest,"source_sha256":sources,
            "packages":{n:importlib.metadata.version(n) for n in ["numpy","scipy","mujoco","matplotlib","Pillow"]},
            "reference_units":"m,rad,s","gripper":"narrow",
            "assumed_scene":{"table_top_z_m":0.,"table_size_m":[1.3,1.3,.05],
                             "floor_z_m":-.7,"ball_radius_m":.02135,"ball":"fixed noncontact virtual reference",
                             "finger_initial_positions_m":FINGERS.tolist()},
            "all_geometry_is_nominal_or_assumed":True}

def run_final(swing=None):
    if swing is None:
        selection=RESULTS/"research"/"selection.json"
        if not selection.exists():selection=RESULTS/"redesign"/"selection.json"
        if not selection.exists():selection=RESULTS/"selection.json"
        swing=load_swing(json.loads(selection.read_text())["selected"])
    FINAL.mkdir(exist_ok=True)
    plan,ik=plan_swing(swing)
    pm,pa=evaluate_plan(plan,swing,dt=.005)
    if not pm["passed"]:raise RuntimeError(f"Final reference failed {pm['failures']}")
    print("Final reference validated at <=5 ms intervals",flush=True)
    baseline,_=simulate(plan,swing,feedforward=False)
    save_json(FINAL/"stock_servo_baseline_metrics.json",baseline)
    print("Stock servo baseline:",baseline["failures"],flush=True)
    record_period=.002 if getattr(swing,"kind",None) in ("arm_swing_v2","research_swing_v3") else .01
    sm,sa=simulate(plan,swing,feedforward=True,record_period=record_period,control_period=record_period)
    if not sm["passed"]:raise RuntimeError(f"Final tracking failed {sm['failures']}")
    print("Final compensated simulation passed",flush=True)
    repeat,ra=simulate(plan,swing,feedforward=True,record_period=record_period,control_period=record_period)
    same=all(np.array_equal(sa[k],ra[k]) for k in sa)
    difference=float(np.max(abs(sa["q"]-ra["q"])))
    if not repeat["passed"] or not same:raise RuntimeError("Fresh-state final repetition failed")
    print("Fresh-state repeat identical for all stored arrays",flush=True)
    save_json(FINAL/"repeatability.json",{"fresh_model_instances":2,"identical_all_arrays":same,
                                        "max_joint_difference_rad":difference,"second_run_metrics":repeat})
    save_json(FINAL/"parameters.json",swing.to_dict())
    save_json(FINAL/"plan_metrics.json",pm);save_json(FINAL/"simulation_metrics.json",sm)
    save_json(FINAL/"metadata.json",metadata())
    np.savez_compressed(FINAL/"joint_plan.npz",t=plan.times,q=plan.q,**ik)
    np.savez_compressed(FINAL/"reference.npz",**pa)
    np.savez_compressed(FINAL/"simulation.npz",**sa)
    np.savetxt(FINAL/"reference.csv",np.c_[pa["t"],pa["T_ref"][:,:3,3],pa["q_ref"],pa["qd_ref"],pa["clearance"]],
               delimiter=",",header="time_s,x_m,y_m,z_m,"+",".join(f"q{i}_rad" for i in range(1,7))+","+
               ",".join(f"qd{i}_rad_s" for i in range(1,7))+",clearance_m",comments="")
    np.savetxt(FINAL/"tracking.csv",np.c_[sa["t"],sa["position_error"],sa["orientation_error"],sa["clearance"],sa["tcp_speed"]],
               delimiter=",",header="time_s,position_error_m,orientation_error_rad,clearance_m,tcp_speed_m_s",comments="")
    # Include sampled worst conditioning/clearance and exact phase/passage times.
    extras=[pa["t"][np.argmin(pa["sigma_min"])],pa["t"][np.argmin(pa["clearance"])]]
    requests=prepare_requests(swing,extras)
    data=synthetic_records(requests,plan);analysis=analyze(data)
    save_json(FINAL/"task4_pose_requests.json",requests)
    save_json(FINAL/"task4_simulation_only_records.json",data)
    save_json(FINAL/"task4_simulation_only_analysis.json",analysis)
    save_json(FINAL/"dry_run.json",run_motion(plan))
    if getattr(swing,'kind',None)=='research_swing_v3':
        from .research_audit import audit_research
        audit_research()
    return pm,sm

def load_final():
    s=load_swing(json.loads((FINAL/"parameters.json").read_text()))
    z=np.load(FINAL/"joint_plan.npz")
    return s,JointPlan(z["t"],z["q"])

def verify_preservation():
    root=LAB.parent
    baseline=json.loads((LAB/"docs/frozen_baseline.json").read_text())
    changes=[]
    for name,expected in baseline["files"].items():
        path=LAB/name
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest()!=expected:changes.append(name)
    local=LAB/"verification/preparation_baseline.json"
    if local.exists():
        snapshot=json.loads(local.read_text())
        for name,expected in snapshot["files"].items():
            if name.startswith("lab1/") and (not (root/name).is_file() or hashlib.sha256((root/name).read_bytes()).hexdigest()!=expected):
                changes.append(name)
        for key,args in [("lab1_unstaged",["diff","--","lab1"]),("lab1_staged",["diff","--cached","--","lab1"])]:
            if subprocess.check_output(["git",*args],cwd=root).decode()!=snapshot[key]:changes.append(key)
    report={"passed":not changes,"checked_files":len(baseline["files"]),"changes":changes,
            "lab1_session_snapshot_checked":local.exists(),"scope":"Frozen Task 1/2 source and simulation evidence; unrelated Lab 1 state when local snapshot exists"}
    save_json(LAB/"verification/preservation_current.json",report)
    if changes:raise RuntimeError(f"Preservation audit failed: {changes}")
    return report
