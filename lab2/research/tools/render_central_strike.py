"""Render saved model-ball dynamics, keeping simulated and physical data distinct."""
from pathlib import Path
import argparse
import hashlib
import json,sys
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image,ImageDraw,ImageFont
import imageio_ffmpeg
LAB=Path(__file__).resolve().parents[2]/"entrega"
DATA=LAB/"results/analysis/20261112-central-strike"
OUT=LAB/"report/Images"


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
    title=ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf",31)
    label=ImageFont.truetype("C:/Windows/Fonts/arial.ttf",25)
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
    (DATA/"storyboard-frames.json").write_text(json.dumps(provenance,indent=2)+"\n",encoding="utf-8")
    print("Rendered approach, contact and airborne-ball panels from saved states.",flush=True)


def main():
    contact_storyboard()
    summary=json.loads((DATA/"summary.json").read_bytes());a=np.load(DATA/"reference-dynamics.npz");actual=np.load(DATA/"recorded-motion-dynamics.npz")
    model=mujoco.MjModel.from_xml_path(str(DATA/"scene.xml"));data=mujoco.MjData(model)
    address=model.jnt_qposadr[model.joint("ball_free").id]
    camera=mujoco.MjvCamera();camera.lookat[:]=np.array(summary["ball_center_m"])+[0,0,.03]
    camera.distance,camera.azimuth,camera.elevation=.48,115,-12
    option=mujoco.MjvOption();option.geomgroup[3]=0
    font=ImageFont.truetype("C:/Windows/Fonts/arial.ttf",19)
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
        images[1].save(DATA/"central-contact.png")
        frames=[frame(renderer,t) for t in np.linspace(first-.25,last+.4,22)]
        frames[0].save(DATA/"central-strike.gif",save_all=True,append_images=frames[1:],duration=65,loop=0,disposal=2)
        for filename,source,start,end,label in [("central-strike-reference.mp4",a,0.,float(a["t_s"][-1]),"Reference motion + model ball"),("central-strike-recorded-motion.mp4",actual,summary["recorded_motion"]["first_contact_s"]-.35,summary["recorded_motion"]["last_gripper_contact_s"]+.45,"Recorded robot motion + MODEL ball")]:
            fps=20;times=np.arange(start,end,1/fps)
            writer=imageio_ffmpeg.write_frames(str(DATA/filename),(640,560),fps=fps,codec="libx264",output_params=["-crf","21","-preset","fast"]);writer.send(None)
            try:
                for t in times:writer.send(np.asarray(frame(renderer,t,source,label)))
            finally:writer.close()
    fig,axes=plt.subplots(2,1,figsize=(11,7),sharex=True,layout="constrained")
    for source,key,label in [(a,"reference","Analytical reference motion"),(actual,"recorded_motion","Recorded real motion, model ball")]:
        origin=summary[key]["first_contact_s"];forces=source["force_trace"]
        axes[0].plot(forces[:,0]-origin,forces[:,1],label=label)
        axes[1].plot(source["t_s"]-origin,np.linalg.norm(source["ball_velocity_m_s"][:,:2],axis=1),label=label)
    axes[0].set_ylabel("Model normal contact force (N)");axes[0].legend()
    axes[1].set(xlabel="Time from first contact (s)",ylabel="Model horizontal ball speed (m/s)",xlim=(-.04,.18))
    for ax in axes:ax.grid(alpha=.25);ax.axvline(0,color="black",ls=":")
    fig.suptitle("Predicted momentum transfer: assumed ball/contact parameters; no measured impact force")
    for extension in ("png","pdf"):fig.savefig(OUT/("08-impact-model."+extension),dpi=170)
    plt.close(fig)
    print("Rendered contact storyboard, videos and model impulse/speed evidence.",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--figure-only",action="store_true",help="Update figure 07 without regenerating videos or impact plots")
    args=parser.parse_args()
    contact_storyboard() if args.figure_only else main()
