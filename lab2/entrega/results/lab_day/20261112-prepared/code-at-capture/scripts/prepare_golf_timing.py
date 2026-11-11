"""Prepare a golf-realistic candidate offline; no SDK, network or simulation reruns by default."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.interpolate import PchipInterpolator
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg

LAB=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(LAB))
from lite6lab.swing.approved_swing import load_approved
from lite6lab.core.kinematics import Kinematics
from lite6lab.robot.golf_retiming import optimize_golf
from lite6lab.robot.path_retiming import RetimingLimits,RetimedPath
from lite6lab.analysis.swing_realism import audit_realism
from lite6lab.io import write_new


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--simulate',action='store_true',help='One dynamics validation of the new timing')
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    (swing,original),identity=load_approved();kin=Kinematics('mjcf')
    s=np.unique(np.r_[np.linspace(0,original.duration,4801),original.times])
    gain=np.array([np.linalg.norm(kin.jacobian(q)[:3]@v) for q,v in zip(original.at(s),original.at(s,1))])
    print('Optimizing: nondecreasing downswing TCP speed, smooth peak at virtual ball passage',flush=True)
    path,metrics=optimize_golf(original,PchipInterpolator(s,gain),RetimingLimits())
    print('Duration:',path.duration,'s; independently auditing exact Jacobians...',flush=True)
    audit,series=audit_realism(path)
    write_new(args.output/'realism-audit.json',audit)
    if not audit['passed']:
        raise RuntimeError('Golf realism rejected: '+str(audit['failures']))
    previous=json.loads((LAB/'experiments/docker_virtual/20261111-continuous-timing/retiming.json').read_bytes())
    before=RetimedPath(original,previous['nodes'],previous['slowness'])
    before_audit,before_series=audit_realism(before)
    write_new(args.output/'previous-realism-audit.json',before_audit)
    t=np.linspace(0,path.duration,int(np.ceil(path.duration*100))+1)
    q,qd,qdd=(path.at(t,i) for i in (0,1,2))
    np.savez_compressed(args.output/'trajectory.npz',t=t,q=q,qd=qd,qdd=qdd)
    write_new(args.output/'retiming.json',dict(nodes=path.slowness.x.tolist(),
              slowness=path.slowness(path.slowness.x).tolist(),metrics=metrics,reference=identity))
    write_new(args.output/'servo-targets.json',dict(source='OFFLINE_C2_PATH_RETIMING',
        timing_profile='golf_monotonic_downswing',hardware_qualified=False,physical_execution_ready=False,
        limits=vars(RetimingLimits()),reference=identity,phase_times_s=metrics['phase_times_s'],
        realism_audit_sha256=hashlib.sha256((args.output/'realism-audit.json').read_bytes()).hexdigest(),
        t_s=t.tolist(),q_rad=q.tolist(),duration_s=path.duration,
        address_rad=q[0].tolist(),final_rad=q[-1].tolist(),ball_m=swing.ball.tolist()))
    fig=Figure(figsize=(11,7),layout='constrained');FigureCanvasAgg(fig);axes=fig.subplots(2,1)
    for ax,label,data,report in zip(axes,['Anterior: 12,70 s','Novo: downswing sem travagem'],
                                  [before_series,series],[before_audit,audit]):
        tau=data['t']-report['virtual_ball_passage_s']
        ax.plot(tau,data['speed']*100,label='Rapidez TCP nominal')
        ax.axvspan(report['downswing_interval_s'][0]-report['virtual_ball_passage_s'],0,color='#62b785',alpha=.15,label='Downswing')
        ax.axvline(0,color='#b53030',linestyle='--',label='Passagem virtual pela bola')
        ax.axhline(50,color='#888',linestyle=':',label='Teto 50 cm/s')
        ax.set(title=label,xlabel='Tempo relativamente a passagem (s)',ylabel='TCP (cm/s)',ylim=(0,52))
        ax.legend(fontsize=8);ax.grid(alpha=.2)
    fig.savefig(args.output/'downswing-comparison.png',dpi=150)
    if args.simulate:
        from lite6lab.simulation.fluidity_preview import simulate,PreviewLimits
        print('One 500 Hz dynamics validation of the new timing',flush=True)
        simulated,arrays=simulate(path,swing.ball,PreviewLimits(joint_speed=.64,acceleration=1.,tcp_speed=.5,jerk=20.,model_acceleration=6.))
        write_new(args.output/'simulation-metrics.json',simulated)
        np.savez_compressed(args.output/'simulation-motion.npz',**arrays)
        if not simulated['passed']:raise RuntimeError('Dynamics validation failed: '+str(simulated['failures']))
    write_new(args.output/'manifest.json',dict(source='GOLF_REALISTIC_TIMING_CANDIDATE',hardware_qualified=False,
        physical_execution_ready=False,reference=identity,
        files={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in args.output.iterdir() if f.is_file()},
        code={name:hashlib.sha256((LAB/name).read_bytes()).hexdigest() for name in
              ['scripts/prepare_golf_timing.py','lite6lab/robot/golf_retiming.py','lite6lab/analysis/swing_realism.py']}))
    print(json.dumps(dict(timing=metrics,realism=audit),indent=2))


if __name__=='__main__':main()
