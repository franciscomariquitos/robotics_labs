"""Render both saved dynamic simulations at 1x; no SDK or new physics steps."""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path
import imageio_ffmpeg,mujoco,numpy as np
from PIL import Image,ImageDraw
LAB=Path(__file__).resolve().parents[1];sys.path.insert(0,str(LAB))
from scripts.render_docker_capture import font
from lite6lab.simulation.simulation import make_model,set_configuration
from lite6lab.simulation.fluidity_preview import preview_markers
from lite6lab.swing.golf_release import HEAD_REFERENCE
from lite6lab.core.kinematics import Kinematics
from lite6lab.io import write_new

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    fps=30;paths=[];reports=[];kin=Kinematics('mjcf')
    for name,label,stem in [('20261111-speed-priority-configured','Limites articulares guardados','compativel-12s'),
                            ('20261111-speed-priority-nominal','CONDICIONAL: limites articulares superiores','rapido-6s')]:
        folder=LAB/'experiments/docker_virtual'/name
        arrays=np.load(folder/'simulation-motion.npz');t,q,qd=arrays['t'],arrays['q'],arrays['qd']
        audit=json.loads((folder/'realism-audit.json').read_bytes());table=json.loads((folder/'servo-targets.json').read_bytes())
        metrics=json.loads((folder/'simulation-metrics.json').read_bytes())
        if not audit['passed'] or not metrics['passed']:raise ValueError('Saved candidate has not passed simulation')
        duration=float(t[-1]);count=int(np.ceil(duration*fps));out=args.output/(stem+'.mp4');paths.append(out)
        speeds=np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a,b in zip(q,qd)])
        acc=np.diff(speeds)/np.diff(t);at=(t[1:]+t[:-1])/2
        model=make_model(table['ball_m']);data=mujoco.MjData(model);camera=mujoco.MjvCamera()
        camera.lookat[:]=[.03,0,.43];camera.distance=1.55;camera.azimuth=130;camera.elevation=-20
        option=mujoco.MjvOption();option.geomgroup[3]=0
        writer=imageio_ffmpeg.write_frames(str(out),(640,624),fps=fps,codec='libx264',output_params=['-crf','20','-preset','fast','-movflags','+faststart'])
        writer.send(None)
        try:
            with mujoco.Renderer(model,height=480,width=640) as renderer:
                for frame in range(count):
                    stamp=min(frame/fps,duration);joints=np.array([np.interp(stamp,t,q[:,j]) for j in range(6)])
                    set_configuration(model,data,joints);renderer.update_scene(data,camera,option)
                    preview_markers(renderer.scene,model,data,HEAD_REFERENCE,True)
                    sheet=Image.new('RGB',(640,624),'#101c2c');sheet.paste(Image.fromarray(renderer.render()),(0,72))
                    draw=ImageDraw.Draw(sheet);draw.text((14,9),f'SIMULACAO DINAMICA | {duration:.2f} s | 1x',font=font(21),fill='white')
                    draw.text((14,42),label,font=font(16),fill='#ffca80')
                    down=audit['downswing_interval_s'][0]<=stamp<=audit['downswing_interval_s'][1]
                    draw.text((14,558),f't={stamp:.2f}s | TCP {np.interp(stamp,t,speeds)*100:.1f} cm/s | a_t {np.interp(stamp,at,acc):+.3f} m/s2',font=font(16),fill='white')
                    draw.text((14,589),('DOWNSWING | ' if down else '')+'Modelo MuJoCo; nao e video do robo real ou Docker',font=font(15),fill='#62d3a8' if down else '#b9def2')
                    writer.send(np.asarray(sheet))
                    if frame==count//2:sheet.save(args.output/(stem+'-preview.png'))
                    if frame%(5*fps)==0:print(f'{stem}: {stamp:.1f}/{duration:.2f}s',flush=True)
        finally:writer.close()
        reports.append(dict(video=out.name,source='SAVED_MUJOCO_DYNAMIC_JOINTS',duration_s=duration,frames=count,fps=fps,
            playback_duration_s=count/fps,maximum_timing_rounding_s=1/fps,
            input_path=(folder/'simulation-motion.npz').relative_to(LAB).as_posix(),input_sha256=sha(folder/'simulation-motion.npz'),
            conditional_nominal_limits=table.get('conditional_nominal_limits',False),physical_execution_ready=False))
    comparison=args.output/'comparacao-1x.mp4'
    result=subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(),'-v','error','-i',str(paths[0]),'-i',str(paths[1]),
        '-filter_complex','[0:v][1:v]hstack=inputs=2:shortest=0[v]','-map','[v]','-c:v','libx264','-crf','20','-preset','fast',
        '-movflags','+faststart',str(comparison)],capture_output=True,text=True)
    if result.returncode:raise RuntimeError(result.stderr)
    write_new(args.output/'provenance.json',dict(source='SAVED_DYNAMIC_SIMULATION_VIDEO_REPLAY',videos=reports,
        comparison='Both at 1x; the faster panel holds the last frame after finishing',new_dynamics_steps=0,
        robot_connections=0,physical_execution_ready=False,script_sha256=sha(Path(__file__)),
        display_interpolation='Linear interpolation of saved actual model joint positions; never used for validation',
        files={f.name:sha(f) for f in args.output.iterdir() if f.is_file()}))
    print('Videos complete:',args.output,flush=True)

if __name__=='__main__':main()
