"""Prepare and audit meaningful continuous downswing acceleration offline."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg
LAB=Path(__file__).resolve().parents[1];sys.path.insert(0,str(LAB))
from lite6lab.swing.approved_swing import load_approved
from lite6lab.core.kinematics import Kinematics
from lite6lab.robot.path_retiming import RetimingLimits
from lite6lab.robot.speed_priority_retiming import optimize_speed_priority
from lite6lab.analysis.swing_realism import audit_realism
from lite6lab.io import write_new

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--nominal',action='store_true',help='Conditional offline study, not the saved controller configuration')
    parser.add_argument('--simulate',action='store_true')
    parser.add_argument('--solution',type=Path,help='Reuse a saved optimizer solution; all derivatives and limits are revalidated')
    parser.add_argument('--impact-speed',type=float,default=0.)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    (swing,original),identity=load_approved();kin=Kinematics('mjcf')
    limits=RetimingLimits(joint_speed=np.pi,acceleration=4.,tcp_speed=.5,jerk=40.) if args.nominal else RetimingLimits()
    minimum=-.5
    s=np.unique(np.r_[np.linspace(0,original.duration,4801),original.times])
    g=np.array([np.linalg.norm(kin.jacobian(q)[:3]@v) for q,v in zip(original.at(s),original.at(s,1))])
    print('Optimizing faster downswing with smooth braking:',vars(limits),'floor:',minimum,flush=True)
    solution=json.loads(args.solution.read_bytes()) if args.solution else None
    curve,metrics=optimize_speed_priority(original,PchipInterpolator(s,g),limits,minimum,checkpoint=args.output/'squared-speed-solution.json',solution=solution,impact_speed=args.impact_speed)
    if args.solution:
        metrics['reused_solver_solution_sha256']=hashlib.sha256(args.solution.read_bytes()).hexdigest()
    print('Duration:',curve.duration,'s; independent exact-Jacobian audit',flush=True)
    audit,series=audit_realism(curve,impact_peak=False)
    down=(series['t']>=audit['downswing_interval_s'][0])&(series['t']<=audit['downswing_interval_s'][1])
    audit['failures']=[f for f in audit['failures'] if f!='downswing_deceleration']
    if series['tangential'][down].min()<minimum-2e-5:audit['failures'].append('abrupt_downswing_braking')
    audit['passed']=not audit['failures']
    audit['criterion']='Speed priority; C2 timing, bounded joint jerk and tangential braking >= -0.5 m/s^2'
    audit['downswing_duration_s']=float(np.diff(audit['downswing_interval_s'])[0])
    audit['mean_downswing_tcp_speed_cm_s']=float(np.trapezoid(series['speed'][down],series['t'][down])/audit['downswing_duration_s']*100)
    audit.update(minimum_allowed_downswing_acceleration_m_s2=minimum,impact_peak_required=False,
        downswing_speed_gain_cm_s=audit['impact_tcp_speed_cm_s']-audit['top_tcp_speed_cm_s'])
    write_new(args.output/'realism-audit.json',audit)
    if not audit['passed']:raise RuntimeError('Reference audit failed: '+str(audit['failures']))
    write_new(args.output/'retiming.json',dict(nodes=curve.slowness.x.tolist(),slowness=curve.slowness(curve.slowness.x).tolist(),metrics=metrics,reference=identity))
    t=np.linspace(0,curve.duration,int(np.ceil(curve.duration*100))+1);q,qd,qdd=[curve.at(t,i) for i in (0,1,2)]
    np.savez_compressed(args.output/'trajectory.npz',t=t,q=q,qd=qd,qdd=qdd)
    write_new(args.output/'servo-targets.json',dict(source='OFFLINE_C2_PATH_RETIMING',timing_profile='speed_priority_smooth_braking',
        hardware_qualified=False,physical_execution_ready=False,limits=vars(limits),reference=identity,phase_times_s=metrics['phase_times_s'],
        realism_audit_sha256=hashlib.sha256((args.output/'realism-audit.json').read_bytes()).hexdigest(),
        t_s=t.tolist(),q_rad=q.tolist(),duration_s=curve.duration,address_rad=q[0].tolist(),final_rad=q[-1].tolist(),ball_m=swing.ball.tolist(),
        conditional_nominal_limits=args.nominal,minimum_allowed_downswing_acceleration_m_s2=minimum))
    fig=Figure(figsize=(11,8),layout='constrained');FigureCanvasAgg(fig);axes=fig.subplots(2,1,sharex=True)
    axes[0].plot(series['t'],series['speed']*100,label='TCP reference');axes[0].axhline(50,color='red',ls='--',label='50 cm/s TCP ceiling')
    axes[1].plot(series['t'],series['tangential'],label='Tangential acceleration');axes[1].axhline(0,color='black',lw=.7)
    axes[1].plot(series['t'][down],np.full(down.sum(),minimum),ls='--',label='Allowed smooth braking bound')
    for ax in axes:
        ax.axvspan(*audit['downswing_interval_s'],alpha=.12,color='green',label='Downswing');ax.grid(alpha=.25);ax.legend()
    axes[0].set_ylabel('TCP speed (cm/s)');axes[1].set_ylabel('Tangential acceleration (m/s^2)');axes[1].set_xlabel('Time (s)')
    fig.suptitle(('CONDITIONAL nominal-limit study' if args.nominal else 'Saved joint-cap profile')+'; '+format(curve.duration,'.3f')+' s')
    fig.savefig(args.output/'speed-and-acceleration.png',dpi=150)
    np.savetxt(args.output/'speed-and-acceleration.csv',np.column_stack([series['t'],series['speed'],series['tangential']]),delimiter=',',header='t_s,tcp_speed_m_s,tangential_acceleration_m_s2',comments='')
    if args.simulate:
        from lite6lab.simulation.fluidity_preview import simulate,PreviewLimits
        print('One dynamics validation',flush=True)
        simulation,arrays=simulate(curve,swing.ball,PreviewLimits(joint_speed=limits.joint_speed,acceleration=limits.acceleration,tcp_speed=.5,jerk=limits.jerk,model_acceleration=20. if args.nominal else 6.))
        write_new(args.output/'simulation-metrics.json',simulation);np.savez_compressed(args.output/'simulation-motion.npz',**arrays)
        if not simulation['passed']:raise RuntimeError('Dynamics failed: '+str(simulation['failures']))
    write_new(args.output/'manifest.json',dict(source='GOLF_REALISTIC_TIMING_CANDIDATE',hardware_qualified=False,physical_execution_ready=False,
        conditional_nominal_limits=args.nominal,reference=identity,
        files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in args.output.iterdir() if p.is_file()},
        code={name:hashlib.sha256((LAB/name).read_bytes()).hexdigest() for name in ['scripts/prepare_speed_priority_swing.py','lite6lab/robot/speed_priority_retiming.py','lite6lab/analysis/swing_realism.py']}))
    print(json.dumps(dict(timing=metrics,realism=audit),indent=2))

if __name__=='__main__':main()
