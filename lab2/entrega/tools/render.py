"""Render saved model-ball dynamics, keeping simulated and physical data distinct."""
from pathlib import Path
from datetime import datetime
import argparse
import hashlib
import json,sys
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import findfont, FontProperties
from PIL import Image,ImageDraw,ImageFont
import imageio_ffmpeg
LAB=Path(__file__).resolve().parents[1]
DATA=LAB/"results/task2"
OUTPUT=None
OUT=None


def contact_storyboard():
    """Show approach, contact and free flight from the saved model states.

    Only the camera, lighting and background change. No new trajectory or
    ball dynamics are generated, and the same camera is used in every panel.
    """
    summary=json.loads((DATA/"summary.json").read_bytes())
    states=np.load(DATA/"reference-dynamics.npz")
    scene=ET.parse(DATA/"scene.xml").getroot()
    compiler=scene.find("compiler")
    compiler.set("meshdir",str((DATA/compiler.get("meshdir")).resolve()))
    visual=scene.find("visual")
    visual.find("global").set("offwidth","1200")
    visual.find("global").set("offheight","900")
    visual.find("headlight").set("ambient",".22 .22 .22")
    visual.find("headlight").set("diffuse",".45 .45 .45")
    ET.SubElement(scene.find("asset"),"texture",type="skybox",builtin="gradient",
                  rgb1=".93 .95 .97",rgb2=".93 .95 .97",width="256",height="256")
    model=mujoco.MjModel.from_xml_string(ET.tostring(scene,encoding="unicode"))
    model.light_diffuse[:]=.4
    data=mujoco.MjData(model)
    address=model.jnt_qposadr[model.joint("ball_free").id]
    ball_id=model.geom("ball_reference").id
    camera=mujoco.MjvCamera()
    camera.lookat[:]=np.array(summary["ball_center_m"])+[0,.025,-.045]
    camera.distance,camera.azimuth,camera.elevation=.43,155,-10
    option=mujoco.MjvOption();option.geomgroup[3]=0
    first=summary["reference"]["first_contact_s"]
    last=summary["reference"]["last_gripper_contact_s"]
    # Choose saved 5 ms samples, with a later frame that still precedes landing.
    instants=[float(states["t_s"][np.argmin(abs(states["t_s"]-t))])
              for t in (first-.16,first+.003,last+.11)]
    headings=["(a) Approach","(b) Gripper-ball contact","(c) Ball in free flight"]
    width,height,gutter,top=960,720,16,100
    sheet=Image.new("RGB",(3*width+2*gutter,top+height+64),"white")
    draw=ImageDraw.Draw(sheet)
    title=ImageFont.truetype(findfont(FontProperties(family="DejaVu Sans",weight="bold")),31)
    label=ImageFont.truetype(findfont("DejaVu Sans"),25)
    notes=[]
    with mujoco.Renderer(model,height=height,width=width) as renderer:
        for i,(t,heading) in enumerate(zip(instants,headings)):
            index=int(np.argmin(abs(states["t_s"]-t)))
            ball=states["ball_xyz_m"][index]
            mujoco.mj_resetData(model,data)
            data.qpos[:6]=states["q_rad"][index]
            data.qpos[6:8]=[-.006,.006]
            data.qpos[address:address+3]=ball
            data.qpos[address+3:address+7]=[1,0,0,0]
            mujoco.mj_forward(model,data)
            renderer.update_scene(data,camera,option)
            x=i*(width+gutter)
            sheet.paste(Image.fromarray(renderer.render()),(x,top))
            draw.text((x+18,14),heading,font=title,fill="#172b3a")
            timing=(f"{1000*(first-t):.1f} ms before contact" if i==0 else
                    "Near-equatorial strike" if i==1 else
                    f"{1000*(t-last):.1f} ms after release")
            draw.text((x+18,57),f"t = {t:.3f} s  |  {timing}",font=label,fill="#405361")
            distances={model.geom(j).name:float(mujoco.mj_geomDistance(model,data,ball_id,j,1.,None))
                       for j in range(model.ngeom) if model.geom(j).name.startswith("tee_")
                       or model.geom(j).name in ("table","floor","gripper_right_finger","gripper_left_finger","gripper_lite_body_c")}
            if i==0:
                assert t<first and states["contact_force_N"][index]==0
            elif i==1:
                assert first<=t<=last and states["contact_force_N"][index]>0
            else:
                assert t>last and min(distances.values())>0, "The flight frame must be clear of the gripper and support"
                assert ball[2]>summary["ball_radius_m"], "The ball must still be above the tabletop"
                assert states["contact_force_N"][index]==0
            notes.append(dict(phase=heading,time_s=t,ball_center_m=ball.tolist(),
                              ball_velocity_m_s=states["ball_velocity_m_s"][index].tolist(),
                              separation_from_model_geometries_m=distances))
    draw.text((18,top+height+19),
              "MuJoCo simulation | Prescribed robot motion and dynamic model ball | Same camera in all panels; physical trials had no ball",
              font=label,fill="#405361")
    OUT.mkdir(parents=True,exist_ok=True)
    sheet.save(OUT/"07-central-strike.png",dpi=(300,300))
    provenance=dict(source="SAVED_SIMULATION_STATES_ONLY",physical_ball_strike=False,
                    camera=dict(lookat_m=camera.lookat.tolist(),distance_m=camera.distance,
                                azimuth_deg=camera.azimuth,elevation_deg=camera.elevation),
                    frames=notes,inputs_sha256={name:hashlib.sha256((DATA/name).read_bytes()).hexdigest()
                                               for name in ("scene.xml","reference-dynamics.npz","summary.json")})
    (OUTPUT/"storyboard-frames.json").write_text(json.dumps(provenance,indent=2)+"\n",encoding="utf-8")
    print("Rendered approach, contact and airborne-ball panels from saved states.",flush=True)


def impact_figure():
    """Verify saved impact data and update figure 08 only; never rerun dynamics."""
    from scipy.interpolate import PchipInterpolator

    sys.path.insert(0, str(LAB))
    from core.trajectory import load, package
    from robot.controller import command_digest

    metadata = package()
    _, curve, _ = load()
    summary_path = DATA / "summary.json"
    summary = json.loads(summary_path.read_bytes())
    journal = LAB / "results/task3/physical/candidato-real-20261112-160404-610.jsonl"
    result_path = journal.with_suffix(".json")
    result = json.loads(result_path.read_bytes())
    plan = json.loads((LAB / "data/controller_plan.json").read_bytes())
    rows = [json.loads(line) for line in journal.read_text().splitlines()]
    feedback = [r for r in rows if r["outcome"] == "continuous_feedback"]
    logged_plan = next(r["plan"] for r in rows if r["outcome"] == "continuous_plan")
    assert any(r["outcome"] == "completed_continuous_swing" for r in rows)
    assert result["measured_fluidity"]["passed"] and len(feedback) == 292
    digest = command_digest(plan)
    assert digest == command_digest(result) == command_digest(logged_plan)
    assert digest == metadata["workflow"]["command_sha256"]
    assert result["reference_sha256"] == metadata["geometry_identity"]["reference_sha256"]
    assert result["golf_candidate_manifest_sha256"] == metadata["trajectory_manifest_sha256"]
    old_inputs = summary["input_sha256"]
    journal_sha = hashlib.sha256(journal.read_bytes()).hexdigest()
    if "trajectory_manifest_sha256" in summary:
        assert old_inputs[journal.relative_to(LAB).as_posix()] == journal_sha
        assert summary["trajectory_manifest_sha256"] == metadata["trajectory_manifest_sha256"]
        assert old_inputs['data/fast_retiming.json'] == hashlib.sha256((LAB/'data/fast_retiming.json').read_bytes()).hexdigest()
    else:
        assert old_inputs["entrega/results/physical/workflow/candidato-real-20261112-160404-610.jsonl"] == journal_sha
        assert old_inputs["entrega/trajectories/candidato/manifest.json"] == metadata["trajectory_manifest_sha256"]
        assert old_inputs["entrega/trajectories/candidato/retiming.json"] == hashlib.sha256((LAB / "data/fast_retiming.json").read_bytes()).hexdigest()
    evidence = json.loads((LAB / "results/evidence.json").read_bytes())["files"]
    times = np.array([r["swing_time_s"] for r in feedback])
    measured = np.array([r["q_measured_rad"] for r in feedback])
    assert all(r["joint_quantity"] == "ACTUAL_JOINT_READ_IS_REAL_TRUE" for r in feedback)
    shifted = times - times[0]
    replay = PchipInterpolator(shifted, measured, axis=0)
    inputs = [summary_path, journal, result_path, LAB / "data/controller_plan.json",
              LAB / "data/swing_reference.json", LAB / "data/fast_retiming.json", DATA / "scene.xml"]
    metrics = dict(source="SAVED_MUJOCO_IMPACT_PREDICTIONS_ONLY",
                   physical_ball_strike_measured=False,
                   accepted_physical_trial=journal.stem,
                   physical_duration_s=result["measured_swing_duration_s"],
                   command_sha256=digest,
                   impulse_method="Rectangle sum J_n = dt * sum_k sum_contacts max(0, normal_force_k). All saved force_trace steps; gripper-ball contacts only. Scalar normal-load integral, not vector momentum change or tee/table impulse.",
                   first_contact_definition="Original force-bearing contact threshold: individual normal force > 0.001 N; matching onset in saved summed force trace",
                   outgoing_velocity_method="First saved ball-velocity sample at or after last_gripper_contact_s + 0.005 s; horizontal speed sqrt(vx^2+vy^2). Ball states saved every 0.005 s.",
                   contact_episode_limitation="Force trace is summed over gripper-ball contact points. Zero-load gaps distinguish load episodes, but no full-rate geometric contact IDs/counts were saved; geometric separation and point switching cannot be determined uniquely.",
                   recorded_motion_timebase="Seconds from the first physical readback, shifted from logged swing_time_s by its first value; PCHIP prescribed joints, same as original simulation.",
                   replay_time_origin_logged_s=float(times[0]))
    fig, ax = plt.subplots(figsize=(8.6, 3.9), layout="constrained")
    for key, filename, label, color, qfun, duration in [
        ("reference", "reference-dynamics.npz", "Analytical reference", "tab:blue", curve.at, curve.duration),
        ("recorded_motion", "recorded-motion-dynamics.npz", "Recorded-motion replay", "tab:orange", replay, shifted[-1]),
    ]:
        path = DATA / filename
        inputs.append(path)
        assert hashlib.sha256(path.read_bytes()).hexdigest() == (summary["output_sha256"][filename] if "output_sha256" in summary else evidence[f"results/task2/{filename}"])
        with np.load(path) as states:
            qt = np.minimum(states["t_s"], duration)
            q_error = float(np.abs(states["q_rad"] - qfun(qt)).max())
            assert q_error < 1e-11, (filename, q_error)
            force = states["force_trace"]
            dt = summary[key]["dt_s"]
            np.testing.assert_allclose(np.diff(force[:, 0]), dt, atol=2e-14, rtol=0)
            active = force[:, 1] > 0.001
            edges = np.diff(np.r_[False, active, False].astype(int))
            starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)-1
            first, last = float(force[starts[0], 0]), float(force[ends[-1], 0])
            assert first == summary[key]["first_contact_s"]
            assert last == summary[key]["last_gripper_contact_s"]
            peak = float(force[:, 1].max())
            impulse = float(np.sum(force[:, 1]) * dt)
            index = int(np.searchsorted(states["t_s"], last + 0.005))
            velocity = states["ball_velocity_m_s"][index]
            horizontal = float(np.linalg.norm(velocity[:2]))
            assert abs(peak-summary[key]["model_peak_normal_contact_force_N"]) < 1e-12
            assert abs(impulse-summary[key]["model_integrated_normal_contact_impulse_Ns"]) < 1e-12
            assert abs(horizontal-summary[key]["outgoing_horizontal_speed_m_s"]) < 1e-12
            relative = states["t_s"] - first
            selected = (relative >= 0) & (relative <= 0.18)
            window_speed = np.linalg.norm(states["ball_velocity_m_s"][selected,:2], axis=1)
            metrics[key] = dict(first_contact_s=first, last_gripper_contact_s=last,
                peak_normal_force_N=peak, normal_impulse_Ns=impulse,
                outgoing_horizontal_speed_m_s=horizontal,
                outgoing_sample_time_s=float(states["t_s"][index]),
                outgoing_sample_delay_after_last_contact_s=float(states["t_s"][index]-last),
                force_step_s=dt, force_samples=len(force), maximum_saved_joint_source_difference_rad=q_error,
                horizontal_speed_at_end_of_plotted_window_m_s=float(window_speed[-1]),
                end_of_plotted_window_sample_s=float(states["t_s"][selected][-1]),
                outgoing_speed_interpretation="Early post-gripper-contact sample, not necessarily the later free-flight plateau",
                loaded_episodes_above_1mN=[dict(start_s=float(force[a,0]), end_s=float(force[b,0]),
                    peak_N=float(force[a:b+1,1].max())) for a,b in zip(starts,ends)])
            ax.plot(relative[selected], window_speed,
                    label=label, color=color, linewidth=1.8)
    ax.axvline(0, color="0.45", linestyle=":", linewidth=1)
    ax.text(0.008, 0.97, "First simulated contact", transform=ax.transAxes,
            ha="left", va="top", fontsize=9, color="0.4")
    ax.set(xlabel="Time relative to first simulated contact (s)",
           ylabel="Horizontal ball speed (m/s)", xlim=(0, 0.18), ylim=(0, 0.40))
    ax.grid(alpha=0.2, linewidth=0.6)
    ax.legend(loc="lower right", framealpha=0.95)
    OUT.mkdir(parents=True, exist_ok=True)
    for extension in ("pdf", "png"):
        fig.savefig(OUT / f"08-impact-model.{extension}", dpi=200)
    plt.close(fig)
    metrics["input_sha256"] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}
    (OUTPUT / "impact_metrics.json").write_text(json.dumps(metrics, indent=2)+"\n", encoding="utf-8")
    print(json.dumps(metrics, indent=2), flush=True)


def main():
    contact_storyboard()
    summary=json.loads((DATA/"summary.json").read_bytes());a=np.load(DATA/"reference-dynamics.npz");actual=np.load(DATA/"recorded-motion-dynamics.npz")
    model=mujoco.MjModel.from_xml_path(str(DATA/"scene.xml"));data=mujoco.MjData(model)
    address=model.jnt_qposadr[model.joint("ball_free").id]
    camera=mujoco.MjvCamera();camera.lookat[:]=np.array(summary["ball_center_m"])+[0,0,.03]
    camera.distance,camera.azimuth,camera.elevation=.48,115,-12
    option=mujoco.MjvOption();option.geomgroup[3]=0
    font=ImageFont.truetype(findfont("DejaVu Sans"),19)
    def frame(renderer,t,source=a,label="Reference motion + simulated ball"):
        q=np.array([np.interp(t,source["t_s"],source["q_rad"][:,j]) for j in range(6)])
        b=np.array([np.interp(t,source["t_s"],source["ball_xyz_m"][:,j]) for j in range(3)])
        mujoco.mj_resetData(model,data);data.qpos[:6]=q;data.qpos[6:8]=[-.006,.006]
        data.qpos[address:address+3]=b;data.qpos[address+3:address+7]=[1,0,0,0]
        mujoco.mj_forward(model,data);renderer.update_scene(data,camera,option)
        picture=Image.new("RGB",(640,560),"white");picture.paste(Image.fromarray(renderer.render()),(0,40))
        draw=ImageDraw.Draw(picture);draw.text((10,8),f"SIMULATION | {label}",font=font,fill="black")
        draw.text((10,526),f"t={t:.3f} s | model ball/contact parameters; no physical strike",font=font,fill="black")
        return picture
    first=summary["reference"]["first_contact_s"];last=summary["reference"]["last_gripper_contact_s"]
    with mujoco.Renderer(model,height=480,width=640) as renderer:
        selected=[first-.035,first+.003,last+.05];images=[frame(renderer,t) for t in selected]
        images[1].save(OUTPUT/"central-contact.png")
        frames=[frame(renderer,t) for t in np.linspace(first-.25,last+.4,22)]
        frames[0].save(OUTPUT/"central-strike.gif",save_all=True,append_images=frames[1:],duration=65,loop=0,disposal=2)
        for filename,source,start,end,label in [("central-strike-reference.mp4",a,0.,float(a["t_s"][-1]),"Reference motion + model ball"),("central-strike-recorded-motion.mp4",actual,summary["recorded_motion"]["first_contact_s"]-.35,summary["recorded_motion"]["last_gripper_contact_s"]+.45,"Recorded robot motion + MODEL ball")]:
            fps=20;times=np.arange(start,end,1/fps)
            writer=imageio_ffmpeg.write_frames(str(OUTPUT/filename),(640,560),fps=fps,codec="libx264",output_params=["-crf","21","-preset","fast"]);writer.send(None)
            try:
                for t in times:writer.send(np.asarray(frame(renderer,t,source,label)))
            finally:writer.close()
    impact_figure()
    print("Rendered contact storyboard, videos and model impulse/speed evidence.",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument("--figure-only",action="store_true",help="Update figure 07 without regenerating videos or impact plots")
    modes.add_argument("--impact-only",action="store_true",help="Verify saved impact metrics and update only figure 08")
    parser.add_argument('--source',type=Path,default=DATA,help='Saved original or newly simulated Task 2 directory')
    parser.add_argument('--output',type=Path,help='New directory for figures and media')
    args=parser.parse_args()
    DATA=args.source.resolve()
    stamp=datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    OUTPUT=(args.output or LAB/'results/task2/generated'/f'render-{stamp}').resolve()
    OUTPUT.mkdir(parents=True,exist_ok=False)
    OUT=OUTPUT/'figures'
    OUT.mkdir()
    if args.impact_only:
        impact_figure()
    elif args.figure_only:
        contact_storyboard()
    else:
        main()
    print(f'Rendered outputs: {OUTPUT}',flush=True)
