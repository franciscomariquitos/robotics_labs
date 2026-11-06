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
from lite6lab.arm_swing import load_swing
from lite6lab.research_figures import match_camera


def verify_resume_preservation():
    """Keep the interrupted run's research and numerical evidence byte-identical."""
    path=LAB/'verification/resume_20261104_manifest.json'
    if not path.exists():return {'available':False}
    manifest=json.loads(path.read_text())['files']
    final_names={'parameters.json','joint_plan.npz','reference.npz','reference.csv',
        'simulation.npz','tracking.csv','metadata.json','plan_metrics.json',
        'simulation_metrics.json','repeatability.json','research_audit.json',
        'stock_servo_baseline_metrics.json','dry_run.json','task4_pose_requests.json',
        'task4_simulation_only_records.json','task4_simulation_only_analysis.json'}
    protected={name:digest for name,digest in manifest.items()
        if name.startswith(('review/','results/baseline_','results/research/',
                            'results/redesign/','results/kinematics_','vendor/'))
        or name == 'lite6lab/kinematics.py'
        or (name.startswith('results/final/') and Path(name).name in final_names)}
    # Selection parameters stay identical; only the pending visual-review status
    # may change after reviewing the newly rendered states.
    protected.pop('results/research/selection.json',None)
    changes=[name for name,digest in protected.items()
             if not (LAB/name).is_file() or hashlib.sha256((LAB/name).read_bytes()).hexdigest()!=digest]
    result={'passed':not changes,'checked_files':len(protected),'changes':changes,
            'manifest':str(path.relative_to(LAB))}
    assert result['passed'],result
    return result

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
    visualization=json.loads((FINAL/'visualization.json').read_text())
    selection=json.loads((RESULTS/'research/selection.json').read_text())
    assert selection['selected']==json.loads((FINAL/'parameters.json').read_text())
    assert selection['visual_review']['completed']
    for name,digest in selection['visual_review']['reviewed_sha256'].items():
        assert hashlib.sha256((LAB/name).read_bytes()).hexdigest()==digest,name
    assert visualization['rendered_source'].startswith('Saved actual')
    assert not visualization['physical_state_override']
    previous=RESULTS/'baseline_diagonal/final'
    old=load_swing(json.loads((previous/'parameters.json').read_text()))
    olddata=np.load(previous/'simulation.npz')
    animations={}
    cases=[(view,view,s,data,f'swing_{view}.gif') for view in ('three_quarter','side')]
    cases += [('previous_'+view,view,old,olddata,f'previous_matched_{view}.gif')
              for view in ('three_quarter','side')]
    for key,view,sw,states,filename in cases:
        path=FINAL/filename;durations=[]
        with Image.open(path) as gif:
            for i in range(gif.n_frames):
                gif.seek(i);durations.append(gif.info["duration"])
            count=gif.n_frames
            assert gif.size==(720,540)
        duration=sum(durations)/1000
        assert abs(duration-(sw.duration+.05))<.015
        assert count==visualization['animations'][key]['frames']
        assert abs(duration-visualization['animations'][key]['playback_duration_s'])<1e-9
        # Segment every display-time configuration, checking robot pixels against
        # the image edges and both label bars. Occlusion within the robot is natural.
        renderer=RecordedRenderer(sw,states,view=view)
        if key.startswith('previous_'):
            matched=RecordedRenderer(s,data,view=view)
            match_camera(matched,renderer);matched.close()
        assert renderer.camera_settings==visualization['camera_settings'][view]
        # Check the GIF itself against the saved simulated states. Quantization
        # into a 256-colour GIF palette permits small pixel differences.
        times=np.r_[np.arange(0,sw.duration-1e-10,.05),sw.duration]
        pixel_errors=[]
        with Image.open(path) as gif:
            for index in np.linspace(0,len(times)-1,9).astype(int):
                t=float(times[index]);gif.seek(int(index))
                label='PREVIOUS | '+str(round(t,2))+' s' if key.startswith('previous_') else None
                expected=np.asarray(renderer.frame(t,label),dtype=float)
                actual=np.asarray(gif.convert('RGB'),dtype=float)
                pixel_errors.append(float(np.mean(abs(expected-actual))))
        assert max(pixel_errors)<3.,(key,pixel_errors)
        renderer.renderer.enable_segmentation_rendering()
        limits=[720,540,0,0]
        robot_ids=np.flatnonzero(renderer.m.geom_bodyid>0)
        times=np.r_[np.arange(0,sw.duration-1e-10,.05),sw.duration]
        for t in times:
            d=renderer.d
            d.qpos[:6]=[np.interp(t,states["t"],states["q"][:,j]) for j in range(6)]
            d.qpos[6:]=[np.interp(t,states["t"],states["finger_q"][:,j]) for j in range(2)]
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
        animations[key]={"frames":count,"duration_s":duration,"robot_pixel_bounds_xyxy":limits,
                          "gif_to_actual_state_max_mean_pixel_error":max(pixel_errors),
                          "gif_frames_compared_to_actual_states":len(pixel_errors),
                          "all_display_configurations_inside_frame_and_labels":True,
                          "sha256":hashlib.sha256(path.read_bytes()).hexdigest()}
        print(f'Checked {key}: {count} actual-state frames, {duration:.2f} s, bounds {limits}',flush=True)
    text=(LAB/"report"/"main.tex").read_text()
    depth=0
    for brace in re.findall(r"(?<!\\)[{}]",text):
        depth+=1 if brace=="{" else -1
        assert depth>=0
    assert depth==0
    assert "@@" not in text
    report_check=json.loads((RESULTS/'report_checks.json').read_text())
    test_count = re.escape(str(report_check['test_count']))
    assert re.search(rf'\b{test_count}\s+(?:passing\s+)?tests\b', text), 'Report test count differs from report_checks.json'
    assert not report_check['missing_figures'] and report_check['environments_balanced']
    report_figures=re.findall(r'\\includegraphics(?:\[[^]]*\])?\{([^}]+)\}',text)
    assert len(report_figures)==report_check['figure_count']
    assert all((LAB/'report'/name).is_file() for name in report_figures)
    if getattr(s,'kind',None)=='research_swing_v3':
        assert json.loads((FINAL/'research_audit.json').read_text())['passed']
        archive=RESULTS/'baseline_diagonal'
        for path,digest in json.loads((archive/'manifest.json').read_text())['files'].items():
            assert hashlib.sha256((archive/path).read_bytes()).hexdigest()==digest,path
    preservation=verify_preservation()
    resume_preservation=verify_resume_preservation()
    source_files=list((LAB/"lite6lab").glob("*.py"))+list((LAB/"tests").glob("*.py"))+[LAB/"run_lab.py",LAB/"verify_outputs.py"]
    result={"passed":True,"source":"OFFLINE_ARTIFACT_AUDIT","simulation_samples_reconstructed":301,
            "simulation_sha256":hashlib.sha256((FINAL/"simulation.npz").read_bytes()).hexdigest(),
            "animations":animations,"cli_socket_guard_results":commands,"task4_analysis_reproduced":True,
            "tex_braces_balanced":True,"latex_compiled":False,"preservation":preservation,
            "resume_preservation":resume_preservation,
            "report_figure_sha256":{name:hashlib.sha256((LAB/'report'/name).read_bytes()).hexdigest() for name in report_figures},
            "source_sha256_at_handoff":{p.relative_to(LAB).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files},
            "visual_review":{"method":"Two fixed-camera phase panels, quantitative design gates and per-frame robot segmentation bounds.",
                             "assessment":"Rising backswing, faster distinct descent, continuous ball passage and elevated follow-through/finish visible; six-joint participation verified in telemetry.",
                             "user_aesthetic_approval_claimed":False}}
    save_json(FINAL/"artifact_audit.json",result)
    print(json.dumps({k:v for k,v in result.items() if k not in ("source_sha256_at_handoff","cli_socket_guard_results")},indent=2))

if __name__=="__main__":main()
