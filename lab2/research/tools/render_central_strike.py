"""Render saved model-ball dynamics, keeping simulated and physical data distinct."""
from pathlib import Path
import json,sys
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


def main():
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
        sheet=Image.new("RGB",(640*3,600),"white")
        for i,(im,label) in enumerate(zip(images,["Before contact","Near-equatorial contact","Ball leaves the tee"])):
            sheet.paste(im,(i*640,40));ImageDraw.Draw(sheet).text((i*640+12,10),label,font=font,fill="black")
        sheet.save(OUT/"07-central-strike.png")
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


if __name__=="__main__":main()
