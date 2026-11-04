"""Audit final numerical/artifact consistency and framing; never connects to hardware."""
import contextlib
import hashlib
import io
import json
from pathlib import Path
import re
import runpy
import sys
from unittest.mock import patch
import numpy as np
from PIL import Image
import mujoco
from lite6lab.experiments import LAB,FINAL,RESULTS,load_final,save_json,verify_preservation
from lite6lab.kinematics import Kinematics,pose_error
from lite6lab.trajectory import reference
from lite6lab.redesign_figures import RecordedRenderer
from lite6lab.task4 import analyze

def main():
    s,plan=load_final();data=np.load(FINAL/"simulation.npz")
    metrics=json.loads((FINAL/"simulation_metrics.json").read_text())
    assert metrics["passed"]
    kin=Kinematics("mjcf")
    for i in np.linspace(0,len(data["t"])-1,301).astype(int):
        t=data["t"][i];T=reference(t,s)[0]
        np.testing.assert_allclose(T,data["T_ref"][i],atol=1e-12)
        np.testing.assert_allclose(kin.fk(data["q"][i]),data["T_actual"][i],atol=1e-12)
        err=pose_error(data["T_actual"][i],T)
        np.testing.assert_allclose(np.linalg.norm(err[:3]),data["position_error"][i],atol=1e-14)
    assert metrics["position_error_m"]["max"]==float(data["position_error"].max())
    records=json.loads((FINAL/"task4_simulation_only_records.json").read_text())
    assert analyze(records)==json.loads((FINAL/"task4_simulation_only_analysis.json").read_text())
    commands={}
    for command in ["dry-run","execute","acquire-ik"]:
        output=io.StringIO()
        with patch("socket.socket",side_effect=AssertionError("Unexpected socket")), \
             patch.object(sys,"argv",["run_lab.py",command]),contextlib.redirect_stdout(output):
            runpy.run_path(str(LAB/"run_lab.py"),run_name="__main__")
        commands[command]=json.loads(output.getvalue())
        assert commands[command]["connected"] is False
    animations={}
    for view in ["three_quarter","side"]:
        path=FINAL/f"swing_{view}.gif";durations=[]
        with Image.open(path) as gif:
            for i in range(gif.n_frames):
                gif.seek(i);durations.append(gif.info["duration"])
            count=gif.n_frames
            assert gif.size==(720,540)
        duration=sum(durations)/1000
        assert abs(duration-(s.duration+.05))<.015
        # Segment every display-time configuration, checking robot pixels against
        # the image edges and both label bars. Occlusion within the robot is natural.
        renderer=RecordedRenderer(s,data,view=view)
        renderer.renderer.enable_segmentation_rendering()
        limits=[720,540,0,0]
        robot_ids=np.flatnonzero(renderer.m.geom_bodyid>0)
        times=np.r_[np.arange(0,s.duration-1e-10,.05),s.duration]
        for t in times:
            d=renderer.d
            d.qpos[:6]=[np.interp(t,data["t"],data["q"][:,j]) for j in range(6)]
            d.qpos[6:]=[np.interp(t,data["t"],data["finger_q"][:,j]) for j in range(2)]
            mujoco.mj_forward(renderer.m,d)
            renderer.renderer.update_scene(d,renderer.camera,renderer.options)
            pixels=renderer.renderer.render()
            mask=np.isin(pixels[:,:,0],robot_ids)&(pixels[:,:,1]==int(mujoco.mjtObj.mjOBJ_GEOM))
            yy,xx=np.where(mask)
            assert len(xx)>500
            limits=[min(limits[0],int(xx.min())),min(limits[1],int(yy.min())),
                    max(limits[2],int(xx.max())),max(limits[3],int(yy.max()))]
        renderer.close()
        assert limits[0]>4 and limits[2]<715 and limits[1]>42 and limits[3]<513,limits
        animations[view]={"frames":count,"duration_s":duration,"robot_pixel_bounds_xyxy":limits,
                          "all_display_configurations_inside_frame_and_labels":True,
                          "sha256":hashlib.sha256(path.read_bytes()).hexdigest()}
    text=(LAB/"report"/"main.tex").read_text()
    depth=0
    for brace in re.findall(r"(?<!\\)[{}]",text):
        depth+=1 if brace=="{" else -1
        assert depth>=0
    assert depth==0
    assert "@@" not in text
    assert "49 tests" in text
    preservation=verify_preservation()
    source_files=list((LAB/"lite6lab").glob("*.py"))+list((LAB/"tests").glob("*.py"))+[LAB/"run_lab.py",LAB/"verify_outputs.py"]
    result={"passed":True,"source":"OFFLINE_ARTIFACT_AUDIT","simulation_samples_reconstructed":301,
            "simulation_sha256":hashlib.sha256((FINAL/"simulation.npz").read_bytes()).hexdigest(),
            "animations":animations,"cli_socket_guard_results":commands,"task4_analysis_reproduced":True,
            "tex_braces_balanced":True,"latex_compiled":False,"preservation":preservation,
            "source_sha256_at_handoff":{p.relative_to(LAB).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files},
            "visual_review":{"method":"Two fixed-camera seven-phase panels, quantitative design gates and per-frame robot segmentation bounds.",
                             "assessment":"Rising backswing, faster distinct descent, continuous ball passage and elevated follow-through/finish visible; six-joint participation verified in telemetry.",
                             "user_aesthetic_approval_claimed":False}}
    save_json(FINAL/"artifact_audit.json",result)
    print(json.dumps({k:v for k,v in result.items() if k not in ("source_sha256_at_handoff","cli_socket_guard_results")},indent=2))

if __name__=="__main__":main()
