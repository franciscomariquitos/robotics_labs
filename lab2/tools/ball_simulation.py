"""Central tee strike with prescribed saved robot motion and a dynamic model ball.

Contact parameters and ball mass are explicit assumptions. No hardware force,
ball strike or ball flight was measured. No robot connection is opened.
"""
from pathlib import Path
import argparse
import hashlib
import os
from datetime import datetime
import json,sys,xml.etree.ElementTree as ET
import numpy as np
import mujoco
from scipy.interpolate import PchipInterpolator
from scipy.optimize import brentq

LAB=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(LAB))
from core.trajectory import load
from core.kinematics import Kinematics
from core.simulation import make_model,set_configuration,FINGERS

BALL=np.array([.2804429030434739,.130295219847626,.14845728477593786])
RADIUS=.02135
MASS=.046
SUPPORT=.06
OUTPUT=None

def scene(path):
    m=make_model(BALL,timestep=.0005)
    mujoco.mj_saveLastXML(str(path),m)
    root=ET.parse(path).getroot();world=root.find("worldbody")
    world.remove(world.find("geom[@name='ball_reference']"))
    # Three small supports form a stable cup. The ball starts at rest.
    cup_radius=.003
    cup_piece_radius=.0015
    cup_z=BALL[2]-np.sqrt((RADIUS+cup_piece_radius)**2-cup_radius**2)
    shaft_top=cup_z-.001
    ET.SubElement(world,"geom",name="tee_support",type="cylinder",pos=f"{BALL[0]} {BALL[1]} {SUPPORT/2}",size=f".025 {SUPPORT/2}",rgba=".32 .22 .12 1")
    ET.SubElement(world,"geom",name="tee_shaft",type="cylinder",pos=f"{BALL[0]} {BALL[1]} {(SUPPORT+shaft_top)/2}",size=f".0018 {(shaft_top-SUPPORT)/2}",rgba=".85 .78 .62 1")
    for i,angle in enumerate(np.arange(3)*2*np.pi/3):
        xy=BALL[:2]+cup_radius*np.array([np.cos(angle),np.sin(angle)])
        ET.SubElement(world,"geom",name=f"tee_cup_{i}",type="sphere",pos=f"{xy[0]} {xy[1]} {cup_z}",size=str(cup_piece_radius),rgba=".85 .78 .62 1",friction=".5 .005 .0001",solref=".005 1")
    body=ET.SubElement(world,"body",name="dynamic_ball",pos=" ".join(map(str,BALL)))
    ET.SubElement(body,"freejoint",name="ball_free")
    ET.SubElement(body,"geom",name="ball_reference",type="sphere",size=str(RADIUS),mass=str(MASS),rgba=".95 .73 .08 1",friction=".4 .005 .0001",solref=".005 1",solimp=".95 .99 .001",condim="4")
    # Existing keyframes do not include the newly added free body.
    key=root.find("keyframe")
    if key is not None:root.remove(key)
    root.find("option").set("integrator","implicitfast")
    root.find("compiler").set("meshdir",Path(os.path.relpath(LAB/"data/model/assets",path.parent)).as_posix())
    ET.ElementTree(root).write(path,encoding="unicode")
    return mujoco.MjModel.from_xml_path(str(path))

def run(m,path,source,times,qfun,vfun,duration):
    d=mujoco.MjData(m);bid=m.geom("ball_reference").id;ball_body=m.body("dynamic_ball").id
    grip={m.geom(n).id for n in ["gripper_lite_body_c","gripper_left_finger","gripper_right_finger"]}
    robot=[i for i in range(m.ngeom) if m.geom_bodyid[i] not in (0,ball_body) and (m.geom_contype[i] or m.geom_conaffinity[i])]
    other=[i for i in robot if i not in grip];tee=[i for i in range(m.ngeom) if m.geom(i).name.startswith("tee_")]
    free=m.joint("ball_free").id;qadr=m.jnt_qposadr[free];vadr=m.jnt_dofadr[free]
    d.qpos[qadr:qadr+3]=BALL;d.qpos[qadr+3:qadr+7]=[1,0,0,0]
    dt=m.opt.timestep;n=int(np.ceil((duration+.4)/dt));records=[];forces=[];contact_records=[];first=None;last=None;peak=0.;impulse=0.;max_ball_speed=0.;minimum_tee=1.;minimum_other_ball=1.
    sample_every=10
    for step in range(n+1):
        t=step*dt;tq=min(t,duration)
        d.qpos[:6]=qfun(tq);d.qvel[:6]=vfun(tq) if t<duration else 0.
        d.qpos[6:8]=FINGERS;d.qvel[6:8]=0.;d.ctrl[:6]=d.qpos[:6];d.ctrl[6]=0.
        mujoco.mj_forward(m,d)
        force_sum=0.
        for ci,contact in enumerate(d.contact):
            a,b=int(contact.geom1),int(contact.geom2)
            if bid not in (a,b):continue
            g=b if a==bid else a
            if g not in grip:continue
            wrench=np.zeros(6);mujoco.mj_contactForce(m,d,ci,wrench);force=max(0.,float(wrench[0]));force_sum+=force
            if force>.001:
                if first is None:
                    first=t
                    normal=contact.frame[:3].copy()*(1 if b==bid else -1)
                    bodypos=d.xpos[ball_body].copy();offset=contact.pos-bodypos
                    velocity=mujoco.MjData(m)
                    point_velocity=np.zeros(6);jacp=np.zeros((3,m.nv));jacr=np.zeros((3,m.nv));mujoco.mj_jac(m,d,jacp,jacr,contact.pos,int(m.geom_bodyid[g]));vp=jacp@d.qvel
                    alignment=float(normal@vp/max(np.linalg.norm(vp),1e-12))
                    contact_records.append(dict(time_s=t,gripper_geom=m.geom(g).name,height_offset_from_ball_center_m=float(offset[2]),normal_velocity_alignment=alignment,normal=normal.tolist(),gripper_contact_speed_m_s=float(np.linalg.norm(vp))))
                last=t
        impulse+=force_sum*dt;peak=max(peak,force_sum);max_ball_speed=max(max_ball_speed,float(np.linalg.norm(d.qvel[vadr:vadr+3])))
        forces.append([t,force_sum])
        if step%sample_every==0:
            minimum_tee=min(minimum_tee,min(mujoco.mj_geomDistance(m,d,a,b,.5,None) for a in robot for b in tee))
            minimum_other_ball=min(minimum_other_ball,min(mujoco.mj_geomDistance(m,d,a,bid,.5,None) for a in other))
            records.append(np.r_[t,d.qpos[:6].copy(),d.xpos[ball_body].copy(),d.qvel[vadr:vadr+3].copy(),force_sum])
        if step<n:mujoco.mj_step(m,d)
    arr=np.array(records);np.savez_compressed(path,t_s=arr[:,0],q_rad=arr[:,1:7],ball_xyz_m=arr[:,7:10],ball_velocity_m_s=arr[:,10:13],contact_force_N=arr[:,13],force_trace=np.array(forces))
    if first is None:raise RuntimeError("No dynamic contact occurred")
    # Report a clear post-contact velocity, before the ball reaches the table.
    post=int(np.searchsorted(arr[:,0],first+.06));vout=arr[post,10:13]
    summary=dict(source=source,first_contact_s=first,last_gripper_contact_s=last,first_contact=contact_records[0],maximum_ball_speed_m_s=max_ball_speed,ball_velocity_60ms_after_first_contact_m_s=vout.tolist(),ball_speed_60ms_after_first_contact_m_s=float(np.linalg.norm(vout)),maximum_ball_displacement_m=float(np.linalg.norm(arr[:,7:10]-BALL,axis=1).max()),model_peak_normal_contact_force_N=peak,model_integrated_normal_contact_impulse_Ns=impulse,minimum_robot_tee_distance_m=float(minimum_tee),minimum_other_arm_ball_distance_m=float(minimum_other_ball),maximum_precontact_ball_drift_m=float(np.linalg.norm(arr[arr[:,0]<first,7:10]-BALL,axis=1).max()),dt_s=float(dt),samples=len(arr))
    print(json.dumps(summary),flush=True)
    return summary


def main():
    global OUTPUT
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,help='New simulation directory')
    args=parser.parse_args()
    stamp=datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    OUTPUT=(args.output or LAB/'results/task2/generated'/f'ball-simulation-{stamp}').resolve()
    # Validate the accepted trial before creating outputs or integrating dynamics.
    journal=LAB/"results/task3/physical/candidato-real-20261112-160404-610.jsonl"
    evidence=json.loads((LAB/'results/evidence.json').read_bytes())['files']
    if hashlib.sha256(journal.read_bytes()).hexdigest()!=evidence[journal.relative_to(LAB).as_posix()]:
        raise ValueError('Accepted physical journal identity mismatch')
    rows=[json.loads(x) for x in journal.read_text().splitlines()]
    if not any(x['outcome']=='completed_continuous_swing' for x in rows):
        raise ValueError('The recorded-motion replay requires the accepted trial')
    OUTPUT.mkdir(parents=True,exist_ok=False)
    m=scene(OUTPUT/"scene.xml")
    s,c,_=load(LAB/"data")
    reference=run(m,OUTPUT/"reference-dynamics.npz","PRESCRIBED_ANALYTICAL_REFERENCE",None,c.at,lambda t:c.at(t,1),c.duration)
    journal=LAB/"results/task3/physical/candidato-real-20261112-160404-610.jsonl"
    rows=[json.loads(x) for x in journal.read_text().splitlines()];f=[x for x in rows if x["outcome"]=="continuous_feedback"]
    t=np.array([x["swing_time_s"] for x in f]);q=np.array([x["q_measured_rad"] for x in f]);t-=t[0]
    curve=PchipInterpolator(t,q,axis=0);actual=run(m,OUTPUT/"recorded-motion-dynamics.npz","PRESCRIBED_INTERPOLATED_ACTUAL_JOINT_READINGS",t,curve,curve.derivative(),float(t[-1]))
    for result, filename in [(reference, "reference-dynamics.npz"), (actual, "recorded-motion-dynamics.npz")]:
        arrays=np.load(OUTPUT/filename);i=np.searchsorted(arrays["t_s"],result["last_gripper_contact_s"]+.005);velocity=arrays["ball_velocity_m_s"][i]
        result.update(outgoing_velocity_after_separation_m_s=velocity.tolist(),outgoing_horizontal_speed_m_s=float(np.linalg.norm(velocity[:2])),outgoing_speed_m_s=float(np.linalg.norm(velocity)),whole_scene_peak_speed_includes_gravity_and_fall=True)
    summary=dict(source="SIMULATION_ONLY_CENTRAL_TEE_STRIKE",physical_ball_present_during_real_trials=False,physical_strike_measured=False,ball_center_m=BALL.tolist(),ball_radius_m=RADIUS,assumed_ball_mass_kg=MASS,support_height_m=SUPPORT,tee_contact_height_above_support_m=float(BALL[2]-RADIUS-SUPPORT),contact_parameters=dict(friction=[.4,.005,.0001],solref=[.005,1.],solimp=[.95,.99,.001]),scope="Robot joints are prescribed; ball dynamics use assumed, uncalibrated mass/contact/friction. Forces and outgoing ball speed are model predictions, not hardware measurements.",reference=reference,recorded_motion=actual)
    from core.trajectory import package
    inputs=[journal,LAB/'data/swing_reference.json',LAB/'data/fast_retiming.json',LAB/'data/model/lite6_gripper_narrow.xml']
    summary['input_sha256']={p.relative_to(LAB).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}
    summary['trajectory_manifest_sha256']=package()['trajectory_manifest_sha256']
    summary['output_sha256']={name:hashlib.sha256((OUTPUT/name).read_bytes()).hexdigest() for name in ['scene.xml','reference-dynamics.npz','recorded-motion-dynamics.npz']}
    (OUTPUT/"summary.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf-8")

    print(f"Simulation outputs: {OUTPUT}",flush=True)

if __name__=="__main__":main()
