"""Fixed-camera actual-state renders, seven phases and baseline comparison."""
import json
import numpy as np
import matplotlib.pyplot as plt
from PIL import Image,ImageDraw,ImageFont
import mujoco
from .arm_swing import ArmSwing,whole_arm_metrics
from .trajectory import Swing,JointPlan,reference
from .simulation import make_model
from .experiments import LAB,FINAL,RESULTS,save_json

FIGURES=LAB/"report"/"figures"
BASELINE=RESULTS/"baseline_previous"/"final"

def _label(s,t):
    k=s.knots
    if t<k[1]:return "ADDRESS"
    if t<k[2]:return "BACKSWING"
    if t<k[3]:return "TRANSITION"
    if abs(t-k[4])<.10:return "BALL PASSAGE"
    if t<k[4]:return "DOWNSWING"
    if t<k[5]:return "FOLLOW-THROUGH"
    return "FINISH"

def _font(size=18):
    try:return ImageFont.truetype("C:/Windows/Fonts/arial.ttf",size)
    except OSError:return ImageFont.load_default()

class RecordedRenderer:
    def __init__(self,s,data,width=720,height=540,view="three_quarter"):
        self.s,self.data,self.width,self.height=s,data,width,height
        self.m=make_model(s.ball);self.d=mujoco.MjData(self.m)
        self.m.vis.headlight.ambient[:]=.30;self.m.vis.headlight.diffuse[:]=.45
        self.m.mat_specular[:]=.05;self.m.mat_shininess[:]=.15
        self.camera=mujoco.MjvCamera();self.camera.lookat[:]=[.10,0,.28]
        self.camera.distance=1.12
        a=getattr(s,"azimuth",0);incl=getattr(s,"inclination",0)
        self.camera.azimuth=180+np.rad2deg(a)+(35 if view=="three_quarter" else 0)
        self.camera.elevation=-25 if view=="three_quarter" else -np.rad2deg(incl)
        if view=="side" and not isinstance(s,ArmSwing):self.camera.elevation=-25
        if getattr(s,'kind',None)=='research_swing_v3':
            self.camera.lookat[:]=[.04,0,.39]
            self.camera.distance=1.65
            self.camera.azimuth=226.4591559026 if view=='three_quarter' else 191.4591559026
            self.camera.elevation=-18 if view=='three_quarter' else -8
        self.options=mujoco.MjvOption();self.options.geomgroup[3]=0
        self.renderer=mujoco.Renderer(self.m,height=height,width=width)
        self.path=np.array([reference(t,s)[0][:3,3] for t in np.linspace(0,s.duration,120)])
        self.camera_settings={"azimuth":float(self.camera.azimuth),"elevation":float(self.camera.elevation),
                              "lookat":self.camera.lookat.tolist(),"distance":float(self.camera.distance)}
    def frame(self,t,label=None,path=True):
        from .figures import add_path
        d=self.d;a=self.data
        d.qpos[:6]=[np.interp(t,a["t"],a["q"][:,j]) for j in range(6)]
        d.qpos[6:]=[np.interp(t,a["t"],a["finger_q"][:,j]) for j in range(2)]
        mujoco.mj_forward(self.m,d)
        self.renderer.update_scene(d,self.camera,self.options)
        if path:add_path(self.renderer.scene,self.path)
        im=Image.fromarray(self.renderer.render());draw=ImageDraw.Draw(im)
        draw.rectangle((0,0,self.width,42),fill=(244,247,250))
        label=label or (_label(self.s,t) if hasattr(self.s,'kind') else "PREVIOUS SWING")
        draw.text((12,7),f"{label}   |   {t:.2f} s",font=_font(18),fill=(15,30,45))
        draw.rectangle((0,self.height-27,self.width,self.height),fill=(244,247,250))
        draw.text((10,self.height-22),"SIMULATED STATES  |  Lite 6 arm + stock gripper  |  fixed ball, no impact",
                  font=_font(12),fill=(25,45,60))
        return im
    def close(self):self.renderer.close()

def render_redesign(s,data,animation):
    FIGURES.mkdir(parents=True,exist_ok=True);(FINAL/"frames").mkdir(exist_ok=True)
    images=[];settings={};samples=s.phase_samples()
    renderer=RecordedRenderer(s,data)
    for i,(t,label) in enumerate(samples):
        im=renderer.frame(t,label.upper());images.append(im)
        im.save(FINAL/"frames"/f"{i+1:02d}_{label.lower().replace(' ','_').replace('-','_')}.png")
    settings["three_quarter"]=renderer.camera_settings;renderer.close()
    montage=Image.new("RGB",(4*720,2*540),(244,247,250))
    for i,im in enumerate(images):montage.paste(im,((i%4)*720,(i//4)*540))
    draw=ImageDraw.Draw(montage)
    for j,line in enumerate(["BARE-ARM SWING","Seven phases, fixed camera","Actual simulated joint states","No club or added attachment","No return to address"]):
        draw.text((3*720+35,540+70+j*48),line,font=_font(25 if j==0 else 20),fill=(20,40,60))
    montage.save(FIGURES/"07_configurations.png")
    animation_meta={}
    for view in ["three_quarter","side"]:
        renderer=RecordedRenderer(s,data,width=720,height=540,view=view)
        settings[view]=renderer.camera_settings
        if animation:
            # GIF stores integer centiseconds. 50 ms frames preserve real phase duration.
            times=np.r_[np.arange(0,s.duration-1e-10,.05),s.duration]
            frames=[renderer.frame(float(t)) for t in times]
            durations=np.maximum(10,np.rint(np.r_[np.diff(times),.05]*1000/10)*10).astype(int)
            filename=f"swing_{view}.gif"
            frames[0].save(FINAL/filename,save_all=True,append_images=frames[1:],
                           duration=durations.tolist(),loop=0,optimize=False,disposal=2)
            animation_meta[view]={"file":filename,"frames":len(frames),"playback_duration_s":float(durations.sum()/1000),
                                  "simulated_duration_s":s.duration,"speed_multiplier":1.0}
        if view=="side":
            side=Image.new("RGB",(4*720,2*540),(244,247,250))
            for i,(t,label) in enumerate(samples):side.paste(renderer.frame(t,label.upper()),((i%4)*720,(i//4)*540))
            side.save(FINAL/"frames"/"side_all_phases.png")
        renderer.close()
    return {"configurations":[{"t_s":float(t),"phase":label} for t,label in samples],
            "rendered_source":"Saved actual simulated q and finger positions; linear interpolation only to display timestamps.",
            "camera_settings":settings,"animations":animation_meta,"attached_geometry":"stock narrow gripper only",
            "physical_state_override":False,"path_overlay":"Desired TCP path as a line, no collision or attached geometry"}

def comparison_figures(s,plan,data):
    from .figures import save,COLORS
    old=Swing(**json.loads((BASELINE/"parameters.json").read_text()))
    oz=np.load(BASELINE/"joint_plan.npz");op=JointPlan(oz["t"],oz["q"])
    od=np.load(BASELINE/"simulation.npz")
    fig=plt.figure(figsize=(12,8),layout="constrained")
    ax=fig.add_subplot(221,projection="3d")
    for ss,dd,label,color in [(old,od,"Previous",COLORS[1]),(s,data,"Redesigned",COLORS[0])]:
        pts=dd["T_actual"][:,:3,3];ax.plot(*pts.T,color=color,label=label)
    ax.set(xlabel="Base X (m)",ylabel="Base Y (m)",zlabel="Base Z (m)",title="Recorded TCP paths, equal scale")
    # Match box proportions to data ranges: one metre has the same geometric
    # scale on each axis, rather than merely drawing a cubic plotting box.
    ax.set_box_aspect([np.ptp(ax.get_xlim3d()),np.ptp(ax.get_ylim3d()),np.ptp(ax.get_zlim3d())])
    ax.legend();ax.view_init(23,25)
    ax=fig.add_subplot(222)
    for ss,dd,label,color in [(old,od,"Previous",COLORS[1]),(s,data,"Redesigned",COLORS[0])]:
        ax.plot(dd["t"],dd["tcp_speed"],label=label,color=color)
    ax.set(xlabel="Actual time (s)",ylabel="TCP speed (m/s)",title="Temporal progression");ax.legend()
    ax=fig.add_subplot(223);pos=np.arange(6)
    ax.bar(pos-.18,np.rad2deg(np.ptp(od["q"],axis=0)),.36,label="Previous",color=COLORS[1])
    ax.bar(pos+.18,np.rad2deg(np.ptp(data["q"],axis=0)),.36,label="Redesigned",color=COLORS[0])
    ax.set(xticks=pos,xticklabels=[f"J{i+1}" for i in pos],ylabel="Joint excursion (deg)",title="Participation of the six joints");ax.legend()
    ax=fig.add_subplot(224)
    for ss,dd,label,color in [(old,od,"Previous",COLORS[1]),(s,data,"Redesigned",COLORS[0])]:
        ax.plot(dd["t"],1000*dd["position_error"],label=label,color=color)
    ax.axhline(3,color="gray",ls="--");ax.set(xlabel="Actual time (s)",ylabel="Position error (mm)",title="Tracking within the same 3 mm gate");ax.legend()
    save(fig,"10_baseline_comparison.png")
    # Same three-quarter camera, same geometry display, independent actual-state records.
    rnew=RecordedRenderer(s,data,width=600,height=450);rold=RecordedRenderer(old,od,width=600,height=450)
    rold.camera.azimuth=rnew.camera.azimuth;rold.camera.elevation=rnew.camera.elevation
    phases=[("Address",0.,0.),("Top",old.knots[2],s.knots[2]),
            ("Passage",old.passage_time,s.passage_time),("Finish",old.duration,s.duration)]
    panel=Image.new("RGB",(2400,900),"white")
    for j,(name,ot,nt) in enumerate(phases):
        panel.paste(rold.frame(ot,"PREVIOUS: "+name.upper()),(600*j,0))
        panel.paste(rnew.frame(nt,"REDESIGNED: "+name.upper()),(600*j,450))
    rold.close();rnew.close();panel.save(FIGURES/"11_visual_comparison.png")
    oldp=np.array([reference(t,old)[0][:3,3] for t in [0,old.knots[2],old.knots[3]]])
    from .redesign import visual_metrics
    oldmetrics=json.loads((BASELINE/"simulation_metrics.json").read_text())
    newmetrics=json.loads((FINAL/"simulation_metrics.json").read_text())
    comparison={"previous":{"name":old.name,"backswing_rise_m":float(oldp[1,2]-oldp[0,2]),
          "top_to_followthrough_span_m":float(np.linalg.norm(oldp[2]-oldp[1])),
          "joint_excursion_deg":np.rad2deg(np.ptp(od["q"],axis=0)).tolist(),
          "finish_returns_to_address":True,"duration_s":old.duration,"simulation":oldmetrics},
        "redesigned":{"name":s.name,**visual_metrics(s,plan),"duration_s":s.duration,
                     "finish_returns_to_address":False,"simulation":newmetrics},
        "redesigned_100hz_comparable":json.loads((RESULTS/"redesign"/"sample_hold_100hz"/"simulation_metrics.json").read_text()),
        "comparison_scope":"Same pinned arm/gripper/servo/collision policy; different fixed ball position/reference. Previous command/distance periods 10 ms; final simulation 2 ms. Separate redesign 100 Hz evidence supports same-cadence comparison. Simulation 500 Hz is not a hardware SDK command rate."}
    save_json(FINAL/"baseline_comparison.json",comparison)
