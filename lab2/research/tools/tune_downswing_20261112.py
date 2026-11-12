"""Prepare a separate empirical queue from measured native interpolation."""
import argparse,copy,hashlib,json,shutil,sys
from pathlib import Path
import numpy as np
LAB=(Path(__file__).resolve().parents[2] / 'entrega');sys.path.insert(0,str(LAB))
from lite6lab.robot.continuous_swing import project_trace,command_digest
from lite6lab.core.kinematics import Kinematics
from lite6lab.robot.fast_swing import _audit_segment
from lite6lab.simulation.simulation import make_model,CollisionAudit
import mujoco


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--capture',type=Path,default=LAB/'results/physical/fast-trials-20261112/same-geometry-sim-review-v2.json')
    p.add_argument('--parent',type=Path,default=LAB/'experiments/docker_virtual/20261112-fast-active-zero-v2')
    p.add_argument('--passage-speed',type=float,default=.36)
    p.add_argument('--acceleration',type=float,default=4.)
    p.add_argument('--quantile',type=float,default=.5)
    p.add_argument('--downswing-only',action='store_true')
    p.add_argument('--radius-scale',type=float,default=1.)
    p.add_argument('--active-tcp-only',action='store_true',help='Use configured zero TCP for speed bounds; geometry stays unchanged')
    a=p.parse_args()
    if not .2<=a.passage_speed<=.45:raise ValueError('Experimental target outside reserved TCP range')
    if not 1<=a.acceleration<=12 or not .5<=a.quantile<=.95:raise ValueError('Invalid experimental tuning bounds')
    if not 1<=a.radius_scale<=2:raise ValueError('Invalid experimental blending radius scale')
    from lite6lab.robot.experimental_golf import verified
    parent,manifest=verified(a.parent);plan=json.loads((parent/'native-plan.json').read_bytes())
    r=json.loads(a.capture.read_bytes())
    if not r.get('capture_complete') or r['command_sha256']!=plan['command_sha256']:
        raise ValueError('Complete capture of the parent queue required')
    q,qd=np.asarray(r['q_rad']),np.asarray(r['target_qd_rad_s'])
    kin=Kinematics('mjcf',tcp_offset=[0,0,0]);nominal=Kinematics('mjcf')
    speed=np.array([np.linalg.norm(kin.jacobian(x)[:3]@v) for x,v in zip(q,qd)])
    points=np.array([plan['address_rad'],*[row['target_rad'] for row in plan['commands']]])
    _,progress=project_trace(q,points)
    phase_nodes=np.r_[0.,[row['original_source_s'] for row in plan['commands']]]
    phase=np.interp(progress,np.linspace(0,1,len(points)),phase_nodes)
    top,passage=[plan['native_phase_criteria'][k] for k in ('top_original_s','passage_original_s')]
    mid=(phase_nodes[1:]+phase_nodes[:-1])/2
    scales=[];diagnostics=[]
    for i, s in enumerate(mid):
        nearby=(phase>=phase_nodes[i])&(phase<=phase_nodes[i+1])
        observed=float(np.quantile(speed[nearby],a.quantile)) if nearby.any() else float(speed[np.argmin(abs(phase-s))])
        x=(s-top)/(passage-top)
        weight=np.clip((s-(top-.12))/.12,0,1)*np.clip((passage+.45-s)/.45,0,1)
        desired=.12+(a.passage_speed-.12)*np.sqrt(np.clip(x,0,1))
        scale=(1-weight)+weight*np.clip(desired/max(observed,.04),.65,2.5)
        scales.append(scale);diagnostics.append(dict(phase_s=float(s),observed_median_m_s=observed,desired_m_s=float(desired)))
    # Smooth command changes rather than injecting isolated per-point jumps.
    scales=np.convolve(np.pad(scales,(1,1),mode='edge'),[.2,.6,.2],mode='valid')
    model=make_model(plan['ball_m']);data=mujoco.MjData(model);collision=CollisionAudit(model)
    previous=np.asarray(plan['address_rad']);audits=[]
    for i,row in enumerate(plan['commands']):
        target=np.asarray(row['target_rad'])
        weight=np.clip((mid[i]-top)/(passage-top),0,1)*np.clip((passage+.45-mid[i])/.45,0,1)
        acceleration=4.+(a.acceleration-4.)*weight if a.downswing_only else a.acceleration
        audit=_audit_segment(previous,target,model,data,collision,kin if a.active_tcp_only else nominal,
            min(np.pi if a.active_tcp_only else 1.8,row['speed_rad_s']*scales[i]),acceleration,.45,0.)
        if audit['failures']:raise ValueError('New command rejected: '+str(audit))
        diagnostics[i].update(requested_scale=float(scales[i]),old_speed_rad_s=row['speed_rad_s'],new_speed_rad_s=audit['speed_rad_s'])
        row['speed_rad_s']=audit['speed_rad_s'];row['acceleration_rad_s2']=acceleration
        if row['radius_mm']>0:row['radius_mm']=min(50.,row['radius_mm']*(1.+(a.radius_scale-1.)*weight))
        audits.append(audit);previous=target
    plan.update(native_command_segment_audits=audits,empirical_native_timing=True,
                physical_execution_ready=False,hardware_qualified=False,
                tuning_goal='Faster downswing with less persistent speed drop; native capture required')
    plan['command_sha256']=command_digest(plan)
    a.output.mkdir(parents=True,exist_ok=False)
    for name in manifest['files']:
        file=parent/name;dest=a.output/name;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(file,dest)
    (a.output/'native-plan.json').write_text(json.dumps(plan,indent=2)+'\n',encoding='utf-8')
    (a.output/'tuning.json').write_text(json.dumps(dict(parent=str(parent),capture_sha256=hashlib.sha256(a.capture.read_bytes()).hexdigest(),
        desired_passage_m_s=a.passage_speed,rows=diagnostics),indent=2)+'\n',encoding='utf-8')
    manifest=copy.deepcopy(manifest)
    manifest.update(empirical_native_timing=True,parent_command_sha256=r['command_sha256'])
    manifest['files']={f.relative_to(a.output).as_posix():hashlib.sha256(f.read_bytes()).hexdigest() for f in a.output.rglob('*') if f.is_file()}
    (a.output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(dict(folder=str(a.output),command_sha256=plan['command_sha256'],commands=len(plan['commands']),
        adjusted=sum(abs(x['old_speed_rad_s']-x['new_speed_rad_s'])>1e-8 for x in diagnostics)),indent=2))


if __name__=='__main__':main()
