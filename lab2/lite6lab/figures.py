"""Report figures and animation from recorded simulation data, with no hardware access."""
import json
import os
os.environ.setdefault("MUJOCO_GL","glfw")
os.environ.setdefault("MPLBACKEND","Agg")
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation
from PIL import Image,ImageDraw
import mujoco
from .kinematics import Kinematics,LIMITS
from .trajectory import reference
from .simulation import make_model
from .experiments import LAB,RESULTS,FINAL,load_final,save_json

FIGURES=LAB/"report"/"figures"
COLORS=["#007a98","#dc6b32","#2c8f5b","#8c5ca6","#b89518","#536a85"]

def save(fig,name):
    FIGURES.mkdir(parents=True,exist_ok=True)
    fig.savefig(FIGURES/name,bbox_inches="tight",facecolor="white",dpi=180)
    plt.close(fig)

def phases(ax,s):
    boundaries=s.knots[1:-1] if hasattr(s,"kind") else [s.knots[1],s.knots[2],s.passage_time,s.knots[3],s.knots[4]]
    for t in boundaries:
        ax.axvline(t,color=".6",lw=.65,ls=":",zorder=0)
    ax.set_xlim(0,s.duration);ax.set_xlabel("Time (s)")

def add_path(scene,points):
    for a,b in zip(points[:-1],points[1:]):
        g=scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_LINE,np.zeros(3),np.zeros(3),np.eye(3).ravel(),
                           np.array([.15,.8,.85,1.],dtype=np.float32))
        mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_LINE,2.,a,b)
        scene.ngeom+=1

def render_motion(s,data,animation):
    if getattr(s,'kind',None)=='research_swing_v3':
        from .research_figures import render_research
        return render_research(s,data,animation)
    if getattr(s,"kind",None)=="arm_swing_v2":
        from .redesign_figures import render_redesign
        return render_redesign(s,data,animation)
    m=make_model(s.ball);d=mujoco.MjData(m)
    camera=mujoco.MjvCamera();camera.lookat[:]=[.13,0,.28]
    camera.distance=1.03;camera.azimuth=135;camera.elevation=-24
    options=mujoco.MjvOption();options.geomgroup[3]=0
    path=np.array([reference(t,s)[0][:3,3] for t in np.linspace(s.knots[2],s.knots[3],80)])
    def state(t):
        d.qpos[:6]=[np.interp(t,data["t"],data["q"][:,j]) for j in range(6)]
        d.qpos[6:]=[np.interp(t,data["t"],data["finger_q"][:,j]) for j in range(2)]
        mujoco.mj_forward(m,d)
    samples=[(s.knots[2],"Backswing"),((s.knots[2]+s.passage_time)/2,"Downswing"),
             (s.passage_time,"Ball-region passage"),(s.knots[3],"Follow-through")]
    with mujoco.Renderer(m,height=500,width=720) as renderer:
        stills=[]
        for t,label in samples:
            state(t);renderer.update_scene(d,camera,options);add_path(renderer.scene,path)
            im=Image.fromarray(renderer.render());draw=ImageDraw.Draw(im)
            draw.rectangle((0,0,720,34),fill=(248,249,250))
            draw.text((14,10),f"{label} | t = {t:.2f} s | SIMULATION",fill=(20,35,45));stills.append(im)
        montage=Image.new("RGB",(1440,1000),"white")
        for i,im in enumerate(stills):montage.paste(im,((i%2)*720,(i//2)*500))
        montage.save(FIGURES/"07_configurations.png")
    if animation:
        frames=[]
        with mujoco.Renderer(m,height=480,width=640) as renderer:
            for t in np.linspace(0,s.duration,int(np.ceil(s.duration*12))+1):
                state(t);renderer.update_scene(d,camera,options);add_path(renderer.scene,path)
                im=Image.fromarray(renderer.render());draw=ImageDraw.Draw(im)
                draw.rectangle((0,0,640,28),fill=(248,249,250))
                draw.text((12,8),f"Lite 6 swing | SIMULATION ONLY | t = {t:05.2f} s",fill=(20,35,45));frames.append(im)
        frames[0].save(FINAL/"swing.gif",save_all=True,append_images=frames[1:],duration=83,loop=0,optimize=False)
    return {"configurations":[{"t_s":float(t),"phase":label} for t,label in samples],
            "rendered_source":"recorded simulation q and fingers, interpolated for visualization",
            "animation_fps":12 if animation else None}

def generate_figures(animation=False):
    plt.rcParams.update({"font.size":9,"font.family":"DejaVu Sans","axes.spines.top":False,
                         "axes.spines.right":False,"axes.grid":True,"grid.alpha":.2,
                         "axes.titleweight":"bold","legend.frameon":False})
    FIGURES.mkdir(parents=True,exist_ok=True)
    s,plan=load_final();r=np.load(FINAL/"reference.npz");d=np.load(FINAL/"simulation.npz")
    sim=json.loads((FINAL/"simulation_metrics.json").read_text())
    t=r["t"];ts=d["t"];xyz=r["T_ref"][:,:3,3];actual=d["T_actual"][:,:3,3];kin=Kinematics("mjcf")
    fig=plt.figure(figsize=(11,5));ax=fig.add_subplot(121,projection="3d")
    is_new=getattr(s,"kind",None) in ("arm_swing_v2","research_swing_v3")
    marks=[0,s.knots[2],s.passage_time,s.knots[5] if is_new else s.knots[3]]
    for ti in marks:
        pts=kin.state(plan.at(ti)).frames[:,:3,3]
        ax.plot(*pts.T,color=".55",alpha=.4,lw=2)
    ax.plot(*xyz.T,color=COLORS[0],lw=2,label="Desired TCP")
    ax.plot(*actual.T,color=COLORS[1],ls="--",lw=1,label="Simulated TCP")
    ax.scatter(*s.ball,color="#c8a225",s=65,label="Fixed ball")
    ax.set(xlabel="Base X (m)",ylabel="Base Y (m)",zlabel="Base Z (m)",title="Arm and gripper only")
    ax.set_box_aspect([np.ptp(ax.get_xlim3d()),np.ptp(ax.get_ylim3d()),np.ptp(ax.get_zlim3d())])
    ax.view_init(24,25);ax.legend(fontsize=8)
    ax=fig.add_subplot(122)
    if getattr(s,'kind',None)=='research_swing_v3':
        u,v,n=np.array([-np.sin(s.azimuth),np.cos(s.azimuth),0]),np.array([0,0,1]),np.array([np.cos(s.azimuth),np.sin(s.azimuth),0])
        origin=s.address
    elif is_new:
        u,v,n=s.basis;origin=s.address
    else:
        u,v,n=np.array([0,1,0]),np.array([0,0,1]),np.array([1,0,0]);origin=np.array([s.x,0,s.z])
    xx=(xyz-origin)@u;yy=(xyz-origin)@v;ball=s.ball-origin
    ax.plot(xx,yy,color=COLORS[0],label="Reference arc")
    ax.add_patch(plt.Circle((ball@u,ball@v),.02135,color="#d7b33d",label="Projected ball"))
    for ti,label in [(marks[1],"Top"),(s.passage_time,"Passage"),(marks[3],"Finish")]:
        T=reference(ti,s)[0];pp=T[:3,3]-origin;x,y=pp@u,pp@v
        ax.scatter(x,y,color=COLORS[1],s=25)
        ax.annotate(label,(x,y),xytext=(0,10),textcoords="offset points",ha="center",fontsize=8)
        vv=T[:3,2]*.035
        ax.arrow(x,y,vv@u,vv@v,head_width=.005,color=COLORS[2],length_includes_head=True)
    ax.set(xlabel="Lateral projection u (m)",ylabel="Rising projection v (m)",
           title="Projection of spatial path; arrows: gripper +Z")
    ax.set_aspect("equal");ax.margins(.2);ax.legend(loc="upper center",fontsize=8)
    fig.suptitle("Desired and simulated bare-arm swing geometry",fontweight="bold")
    fig.tight_layout();save(fig,"01_trajectory.png")

    fig,axes=plt.subplots(2,2,figsize=(11,7),layout="constrained")
    for j,name in enumerate(["X","Y","Z"]):axes[0,0].plot(t,xyz[:,j],label=name,color=COLORS[j])
    axes[0,0].set(ylabel="TCP position (m)",title="Position reference");axes[0,0].legend(ncol=3)
    rot=np.array([Rotation.from_matrix(R@r["T_ref"][0,:3,:3].T).as_rotvec() for R in r["T_ref"][:,:3,:3]])
    for j,name in enumerate(["X","Y","Z"]):axes[0,1].plot(t,np.rad2deg(rot[:,j]),label=name,color=COLORS[j])
    axes[0,1].set(ylabel="Relative rotation vector (deg)",title="Orientation relative to address");axes[0,1].legend(ncol=3)
    axes[1,0].plot(t,np.linalg.norm(r["twist_ref"][:,:3],axis=1),color=COLORS[0],label="Reference")
    axes[1,0].plot(ts,d["tcp_speed"],color=COLORS[1],ls="--",label="Simulated")
    axes[1,0].axhline(.25,color=".4",ls="--",label="Project cap 0.25")
    axes[1,0].axhline(.5,color="#b23c3c",ls=":",label="Nominal maximum 0.5")
    axes[1,0].set(ylabel="Linear speed (m/s)",title="TCP translational speed");axes[1,0].legend(fontsize=8)
    for j,name in enumerate(["X","Y","Z"]):axes[1,1].plot(t,r["twist_ref"][:,j+3],label=name,color=COLORS[j])
    axes[1,1].set(ylabel="Angular velocity (rad/s)",title="Spatial angular velocity");axes[1,1].legend(ncol=3)
    for ax in axes.flat:phases(ax,s)
    save(fig,"02_tcp_profiles.png")

    fig,axes=plt.subplots(3,2,figsize=(11,9),layout="constrained")
    for j,ax in enumerate(axes.flat):
        q=np.rad2deg(r["q_ref"][:,j]);qa=np.rad2deg(d["q"][:,j]);lo,hi=np.rad2deg(LIMITS[j])
        ax.axhspan(lo+5,hi-5,color="#eaf1f5")
        ax.axhline(lo,color="#a73737",lw=.8);ax.axhline(hi,color="#a73737",lw=.8)
        ax.plot(t,q,color=COLORS[0],label="Reference");ax.plot(ts,qa,color=COLORS[1],ls="--",label="Simulated")
        ax.set(ylabel="Angle (deg)",title=f"Joint {j+1}: nominal [{lo:g}, {hi:g}] deg");phases(ax,s)
        inset=ax.inset_axes([.52,.57,.43,.34]);inset.plot(t,q,color=COLORS[0]);inset.plot(ts,qa,color=COLORS[1],ls="--")
        inset.set_title("Motion detail",fontsize=7);inset.tick_params(labelsize=6);inset.grid(alpha=.15)
    axes[0,0].legend(fontsize=7,loc="lower left");save(fig,"03_joint_angles.png")

    fig,axes=plt.subplots(2,1,figsize=(10,6.5),layout="constrained")
    for j in range(6):
        axes[0].plot(t,r["qd_ref"][:,j],color=COLORS[j],label=f"J{j+1}")
        axes[0].plot(ts,d["qd"][:,j],color=COLORS[j],ls="--",lw=.65,alpha=.7)
        axes[1].plot(t,r["qdd_ref"][:,j],color=COLORS[j],label=f"J{j+1}")
        acceleration=d["qdd"][:,j] if "qdd" in d else np.gradient(d["qd"][:,j],ts)
        axes[1].plot(ts,acceleration,color=COLORS[j],ls="--",lw=.6,alpha=.65)
    for limit,ls,color in [(1.,"--",".4")]:
        axes[0].axhline(limit,ls=ls,color=color);axes[0].axhline(-limit,ls=ls,color=color)
    axes[0].set(ylabel="Joint velocity (rad/s)",title="Joint velocities: solid reference, dashed simulation; nominal cap +/-pi rad/s")
    axes[0].legend(ncol=6,loc="lower left")
    axes[1].set(ylabel="Joint acceleration (rad/s^2)",title="Reference and recorded simulated acceleration; manufacturer limit unverified")
    if getattr(s,'kind',None)=='research_swing_v3':
        for cap,style,label in [(1.,':','Reference cap'),(3.,'--','Simulation cap')]:
            axes[1].axhline(cap,color='.4',ls=style,label=f'{label} +/-{cap:g}')
            axes[1].axhline(-cap,color='.4',ls=style)
        axes[1].legend(fontsize=8)
    for ax in axes:phases(ax,s)
    save(fig,"04_joint_rates.png")

    fig,axes=plt.subplots(3,2,figsize=(11,8),layout="constrained")
    for j,ax in enumerate(axes[:,0]):
        ax.plot(t,xyz[:,j]*1000,color=COLORS[0],label="Desired");ax.plot(ts,actual[:,j]*1000,color=COLORS[1],ls="--",label="Simulated")
        ax.set(ylabel=f"TCP {'XYZ'[j]} (mm)");phases(ax,s)
    axes[0,0].legend(ncol=2);axes[0,0].set_title("Desired versus simulated position")
    axes[0,1].plot(ts,1000*d["position_error"],color=COLORS[0]);axes[0,1].axhline(3,color="#b23c3c",ls="--")
    axes[0,1].set(ylabel="Position error (mm)",title="Geometric tracking errors")
    axes[1,1].plot(ts,np.rad2deg(d["orientation_error"]),color=COLORS[1]);axes[1,1].axhline(1,color="#b23c3c",ls="--")
    axes[1,1].set(ylabel="SO(3) orientation error (deg)")
    for j in range(6):axes[2,1].plot(ts,np.rad2deg(d["ctrl"][:,j]-d["q_ref"][:,j]),color=COLORS[j],label=f"J{j+1}")
    axes[2,1].set(ylabel="Command minus reference (deg)",title="Simulation-only servo compensation");axes[2,1].legend(ncol=3,fontsize=7)
    for ax in axes[:,1]:phases(ax,s)
    save(fig,"05_tracking.png")

    fig,axes=plt.subplots(3,1,figsize=(10,8),layout="constrained")
    axes[0].plot(t,1000*r["clearance"],color=COLORS[0],label="Reference configurations (<=5 ms)")
    axes[0].plot(ts,1000*d["clearance"],color=COLORS[1],ls="--",label=f"Actual simulation ({1000*sim['record_period_s']:g} ms)")
    axes[0].axhline(5,color="#b23c3c",ls=":",label="Project margin 5 mm")
    if getattr(s,'kind',None)=='research_swing_v3':
        axes[0].axhline(8,color='.4',ls='--',label='Research redesign gate 8 mm')
    axes[0].set(ylabel="Minimum clearance (mm)",title="65 explicitly audited collision-geometry pairs");axes[0].legend(fontsize=8)
    axes[1].plot(t,r["sigma_min"],color=COLORS[2],label="Smallest scaled singular value")
    axes[1].axhline(.08,color="#b23c3c",ls=":",label="Project floor 0.08");axes[1].set(ylabel="Scaled singular value")
    other=axes[1].twinx();other.plot(t,r["condition"],color=COLORS[3],ls="--");other.set_ylabel("Scaled condition number",color=COLORS[3])
    axes[1].legend(fontsize=8)
    contacts=sim["forbidden_contacts"]
    counts=np.histogram([c["t"] for c in contacts],bins=np.r_[ts,ts[-1]+.01])[0]
    axes[2].plot(ts,counts,color="#b23c3c")
    axes[2].set(ylabel="Forbidden contact events / bin",title=f"{len(contacts)} forbidden contact events; all {sim['steps']} physics steps checked")
    axes[2].set_ylim(-.05,1.05)
    for ax in axes:phases(ax,s)
    save(fig,"06_safety_conditioning.png")
    if is_new:
        fig,axes=plt.subplots(2,1,figsize=(10,6),layout="constrained")
        for ax,key,label in zip(axes,["ball_clearance","environment_clearance"],["Ball / robot surface clearance","Environment / robot surface clearance"]):
            ax.plot(t,1000*r[key],color=COLORS[0],label="Reference")
            ax.plot(ts,1000*d[key],color=COLORS[1],ls="--",label="Simulated")
            ax.axhline(5,color="#b23c3c",ls=":",label="5 mm project margin")
            if getattr(s,'kind',None)=='research_swing_v3':
                ax.axhline(8,color='.4',ls='--',label='Research redesign gate 8 mm')
            ax.set(ylabel="Surface clearance (mm)",title=label);phases(ax,s);ax.legend(fontsize=8)
        save(fig,"12_ball_environment_clearance.png")
    save_json(FINAL/"visualization.json",render_motion(s,d,animation))
    if getattr(s,'kind',None)=='research_swing_v3':
        from .research_figures import comparison_figures
        comparison_figures(s,plan,d)
    elif is_new:
        from .redesign_figures import comparison_figures
        comparison_figures(s,plan,d)

    task=json.loads((FINAL/"task4_simulation_only_analysis.json").read_text());rows=task["rows"];tt=[r["t_s"] for r in rows]
    fig,axes=plt.subplots(2,1,figsize=(9,5.5),layout="constrained")
    axes[0].plot(tt,[1000*r["position_error_m"] for r in rows],color=COLORS[0]);axes[0].set(ylabel="Position mismatch (mm)")
    axes[1].plot(tt,[np.rad2deg(r["orientation_error_rad"]) for r in rows],color=COLORS[1]);axes[1].set(ylabel="Orientation mismatch (deg)")
    for ax in axes:phases(ax,s)
    fig.suptitle("SIMULATION ONLY: model-matched joints reconstructed with nominal DH",fontsize=11)
    save(fig,"08_task4_simulation_only.png")

    errors=np.load(RESULTS/"kinematics_samples.npz")["pose_errors"]
    fig,axes=plt.subplots(1,2,figsize=(10,4),layout="constrained")
    axes[0].plot(errors[::2,0],1000*errors[::2,4],".",ms=3,color=COLORS[1])
    axes[0].set(xlabel="Configuration index",ylabel="Flange position mismatch (mm)",title="Nominal DH versus pinned MJCF")
    axes[1].semilogy(errors[:,0],np.maximum(errors[:,2],1e-18),".",ms=2,label="Position (m)",color=COLORS[0])
    axes[1].semilogy(errors[:,0],np.maximum(errors[:,3],1e-18),".",ms=2,label="Orientation (rad)",color=COLORS[2])
    axes[1].set(xlabel="Configuration index",ylabel="Residual (log scale)",title="Independent chain versus MuJoCo");axes[1].legend()
    save(fig,"09_kinematics.png")
    print("Generated report figures and actual-state animations" if animation else "Generated report figures",flush=True)
