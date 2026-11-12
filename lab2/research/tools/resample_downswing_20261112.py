"""Refine long downswing chords and command a rising local TCP speed."""
import argparse,copy,hashlib,json,shutil,sys
from pathlib import Path
import numpy as np
import mujoco
LAB=(Path(__file__).resolve().parents[2] / 'entrega');sys.path.insert(0,str(LAB))
from lite6lab.robot.experimental_golf import selected_geometry,verified
from lite6lab.robot.fast_swing import _audit_segment
from lite6lab.robot.continuous_swing import command_digest
from lite6lab.core.kinematics import Kinematics
from lite6lab.simulation.simulation import make_model,CollisionAudit


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=LAB/'experiments/docker_virtual/20261112-downswing-resampled-v4')
    parser.add_argument('--coarse',action='store_true')
    args=parser.parse_args()
    parent,manifest=verified(LAB/'experiments/docker_virtual/20261112-fast-active-zero-v2')
    out=args.output
    if out.exists():raise FileExistsError(out)
    plan=json.loads((parent/'native-plan.json').read_bytes());geometry,_=selected_geometry(parent)
    original=copy.deepcopy(plan['commands']);crit=plan['native_phase_criteria']
    top,passage=crit['top_original_s'],crit['passage_original_s']
    if args.coarse:
        old_phases=np.r_[0.,[r['original_source_s'] for r in original]]
        old_times=np.r_[0.,[r['source_time_s'] for r in original]]
        nodes=np.unique(np.r_[old_phases[(old_phases>0)&(old_phases<top)],
            np.linspace(top,passage,11),passage+.30,old_phases[old_phases>passage+.30]])
        coarse=[]
        for phase in nodes:
            row=copy.deepcopy(original[min(np.searchsorted(old_phases[1:],phase),len(original)-1)])
            row.update(original_source_s=float(phase),source_time_s=float(np.interp(phase,old_phases,old_times)),target_rad=geometry.at(float(phase)).tolist())
            coarse.append(row)
        coarse[-1]=copy.deepcopy(original[-1]);original=coarse
    previous_phase=0.;previous=np.array(plan['address_rad']);rows=[];audits=[]
    zero=Kinematics('mjcf',tcp_offset=[0,0,0]);nominal=Kinematics('mjcf')
    model=make_model(plan['ball_m']);data=mujoco.MjData(model);collision=CollisionAudit(model)
    for old in original:
        last=old['original_source_s']
        refine=last>=top and previous_phase<=passage+.35
        phases=np.linspace(previous_phase,last,max(2,int(np.ceil((last-previous_phase)/.09))+1))[1:] if refine and not args.coarse else [last]
        for phase in phases:
            row=copy.deepcopy(old)
            target=geometry.at(float(phase))
            if abs(phase-last)<1e-9:target=np.asarray(old['target_rad'])
            row.update(target_rad=target.tolist(),original_source_s=float(phase),
                source_time_s=float(np.interp(phase,np.r_[0.,[r['original_source_s'] for r in original]],np.r_[0.,[r['source_time_s'] for r in original]])))
            acceleration=old['acceleration_rad_s2'];requested=old['speed_rad_s']
            if refine:
                x=np.clip((phase-top)/(passage-top),0,1)
                desired=.10+.25*np.sqrt(x)
                delta=target-previous;direction=delta/max(abs(delta).max(),1e-9)
                gain=np.median([np.linalg.norm(zero.jacobian(q)[:3]@direction) for q in np.linspace(previous,target,5)])
                requested=min(1.8,desired/max(gain,1e-4));acceleration=4.+8.*x
                if row['radius_mm']>0:row['radius_mm']=50. if args.coarse else 20.
            audit=_audit_segment(previous,target,model,data,collision,nominal,requested,acceleration,.45,0.)
            if audit['failures']:raise ValueError(str(audit))
            row.update(speed_rad_s=audit['speed_rad_s'],acceleration_rad_s2=acceleration)
            rows.append(row);audits.append(audit);previous=target
        previous_phase=last
    plan.update(commands=rows,native_command_segment_audits=audits,empirical_native_timing=True,
                physical_execution_ready=False,hardware_qualified=False,
                tuning_goal='Refined geometry sampling and rising local zero-TCP command speed')
    plan['command_sha256']=command_digest(plan)
    out.mkdir(parents=True)
    for name in manifest['files']:
        destination=out/name;destination.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(parent/name,destination)
    (out/'native-plan.json').write_text(json.dumps(plan,indent=2)+'\n',encoding='utf-8')
    manifest=copy.deepcopy(manifest);manifest.update(empirical_native_timing=True,parent_command_sha256=json.loads((parent/'native-plan.json').read_bytes())['command_sha256'])
    manifest['files']={f.relative_to(out).as_posix():hashlib.sha256(f.read_bytes()).hexdigest() for f in out.rglob('*') if f.is_file()}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(dict(folder=str(out),commands=len(rows),command_sha256=plan['command_sha256']),indent=2))


if __name__=='__main__':main()
