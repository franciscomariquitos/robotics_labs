"""Deterministic comparison of distinct bare-arm swing concepts."""
from dataclasses import replace
import json
import numpy as np
from .arm_swing import ArmSwing,plan_arm_swing,whole_arm_metrics
from .trajectory import reference
from .validation import evaluate_plan
from .simulation import simulate
from .experiments import RESULTS,save_json

def concepts():
    base=ArmSwing(height=.15,radius=.21,orientation_gain=.30,gripper_pitch=.05,
                  passage_rate=.95,downswing_s=2.9,followthrough_s=3.3)
    return [
      replace(base,name="vertical_radial",inclination=0.,gripper_pitch=.0,orientation_gain=.65),
      replace(base,name="vertical_quiet_wrist",inclination=0.,orientation_gain=.20),
      replace(base,name="inclined_shallow",inclination=.35,orientation_gain=.25),
      replace(base,name="inclined_high",inclination=.60,orientation_gain=.25),
      replace(base,name="diagonal_sweep",azimuth=.35,inclination=.55,gripper_pitch=.10,orientation_gain=.35),
      replace(base,name="diagonal_roll",azimuth=-.30,inclination=.45,gripper_pitch=.10,orientation_gain=.35,grip_roll=.25,roll_gain=.12),
      replace(base,name="wide_low",reach=.29,height=.12,radius=.23,inclination=.55,gripper_pitch=.10,orientation_gain=.20,passage_rate=.90),
      replace(base,name="high_finish",reach=.30,height=.16,radius=.20,inclination=.50,gripper_pitch=.15,backswing=1.8,followthrough=2.05,orientation_gain=.30,downswing_s=3.2,followthrough_s=3.7,passage_rate=.9),
      replace(base,name="diagonal_long",reach=.30,height=.13,radius=.23,inclination=.65,azimuth=.25,orientation_gain=.20,gripper_pitch=.0,passage_rate=.90),
      replace(base,name="radial_turn",reach=.29,height=.16,radius=.22,inclination=.45,orientation_gain=.50,gripper_pitch=.0,grip_roll=.4,backswing=1.5,followthrough=1.85),
      replace(base,name="inclined_timed",inclination=.60,gripper_pitch=0.,orientation_gain=.30,backswing_s=4.2,downswing_s=2.6,followthrough_s=3.,passage_rate=1.1),
      replace(base,name="inclined_margin",inclination=.65,gripper_pitch=-.05,orientation_gain=.30,backswing_s=4.2,downswing_s=2.6,followthrough_s=3.,passage_rate=1.1),
      replace(base,name="open_sweep",inclination=.70,radius=.22,gripper_pitch=0.,orientation_gain=.30,backswing_s=4.2,downswing_s=2.8,followthrough_s=3.2,passage_rate=1.05),
      replace(base,name="diagonal_balanced",inclination=.65,azimuth=.20,gripper_pitch=0.,orientation_gain=.30,grip_roll=.15,roll_gain=.06,backswing_s=4.2,downswing_s=2.6,followthrough_s=3.,passage_rate=1.1),
    ]

def visual_metrics(s,plan):
    k=s.knots;p0=reference(0,s)[0][:3,3];pb=reference(k[2],s)[0][:3,3];pf=reference(k[5],s)[0][:3,3]
    t=np.linspace(0,s.duration,1201);theta=np.array([s.angle_state(v)[0] for v in t])
    position=np.array([reference(v,s)[0][:3,3] for v in t])
    quality=whole_arm_metrics(plan,s)
    failures=[]
    back_peak=max(np.linalg.norm(s.reference(ti)[1][:3]) for ti in np.linspace(k[1],k[2],501))
    down_peak=max(np.linalg.norm(s.reference(ti)[1][:3]) for ti in np.linspace(k[3],k[4],501))
    if down_peak/back_peak<1.4:failures.append("downswing_speed_contrast_below_1.4")
    if pb[2]-p0[2]<.12:failures.append("backswing_rise_below_120mm")
    if pf[2]-p0[2]<.14:failures.append("finish_rise_below_140mm")
    if np.linalg.norm(pf-pb)<.32:failures.append("sweep_span_below_320mm")
    if s.backswing_s<=s.downswing_s:failures.append("downswing_not_faster_than_backswing")
    if max(quality["joint_excursion_deg"][:3])<50:failures.append("insufficient_proximal_arm_participation")
    if quality["wrist_to_arm_travel_ratio"]>2.0:failures.append("wrist_dominated")
    if quality["wrist_peak_abs_rad"]>np.deg2rad(150):failures.append("wrapped_wrist_posture")
    if max(quality["joint_excursion_deg"])>170:failures.append("excessive_joint_excursion")
    return {"backswing_peak_speed_m_s":back_peak,"downswing_peak_speed_m_s":down_peak,
            "downswing_speed_ratio":down_peak/back_peak,"backswing_rise_m":float(pb[2]-p0[2]),"finish_rise_m":float(pf[2]-p0[2]),
            "top_to_finish_span_m":float(np.linalg.norm(pf-pb)),"tcp_path_length_m":float(np.linalg.norm(np.diff(position,axis=0),axis=1).sum()),
            "downswing_to_backswing_duration_ratio":s.downswing_s/s.backswing_s,
            "finish_differs_from_address":True,"quality":quality,"design_failures":failures}

def search_redesign(resume=False):
    rows=[];out=RESULTS/"redesign";out.mkdir(exist_ok=True)
    if resume and (out/"candidate_comparison.json").exists():
        rows=json.loads((out/"candidate_comparison.json").read_text())
    for s in concepts():
        if any(r["parameters"]==s.to_dict() for r in rows):continue
        print("Starting",s.name,flush=True);r={"parameters":s.to_dict()}
        try:
            p,extra=plan_arm_swing(s)
            m,arrays=evaluate_plan(p,s,.02);r["planning"]=m
            r["visual"]=visual_metrics(s,p);r["branches"]=json.loads(str(extra["branch_selection_json"]))
            if m["passed"]:
                sm,sa=simulate(p,s);r["simulation"]=sm
                np.savez_compressed(out/(s.name+"_simulation.npz"),**sa)
                if sm["passed"] and not r["visual"]["design_failures"]:
                    r["score"]=r["visual"]["quality"]["secondary_score"]+.3*(.2/m["minimum_scaled_singular_value"])**2+.15*(sm["position_error_m"]["max"]/.003)**2+.25*(.006/sm["minimum_clearance_m"])**2
            np.savez_compressed(out/(s.name+"_plan.npz"),t=p.times,q=p.q,**extra)
        except (ValueError,FloatingPointError,np.linalg.LinAlgError) as exc:r["failure"]=str(exc)
        rows.append(r);save_json(out/"candidate_comparison.json",rows)
        print(s.name,"score",r.get("score"),"design",r.get("visual",{}).get("design_failures"),
              "error",r.get("failure","")[:180],flush=True)
    for r in rows:
        name=r["parameters"]["name"];fp=out/(name+"_plan.npz")
        if "simulation" not in r or not fp.exists():continue
        from .trajectory import JointPlan
        z=np.load(fp);ss=ArmSwing(**r["parameters"]);pp=JointPlan(z["t"],z["q"])
        r["visual"]=visual_metrics(ss,pp);r.pop("score",None)
        m=r["planning"];sm=r["simulation"]
        if m["passed"] and sm["passed"] and not r["visual"]["design_failures"]:
            r["score"]=r["visual"]["quality"]["secondary_score"]+.3*(.2/m["minimum_scaled_singular_value"])**2+.15*(sm["position_error_m"]["max"]/.003)**2+.25*(.006/sm["minimum_clearance_m"])**2
    save_json(out/"candidate_comparison.json",rows)
    good=[r for r in rows if "score" in r]
    if not good:raise RuntimeError("No concept passes numerical and arm-motion design gates")
    best=min(good,key=lambda r:r["score"])
    selection={"selected":best["parameters"],"score":best["score"],"candidate_count":len(rows),
               "criterion":"Exact-pose complete-branch secondary objective plus conditioning/tracking; every safety and visual design gate must pass.",
               "visual_review":"Quantitative design proxies only; inspect actual-state two-camera animations before final acceptance."}
    save_json(out/"selection.json",selection)
    return ArmSwing(**best["parameters"])
