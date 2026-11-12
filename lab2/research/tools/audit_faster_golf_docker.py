"""Audit experimental Docker targets at the actual zero TCP; never approves hardware."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
import mujoco
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
LAB=(Path(__file__).resolve().parents[2] / 'entrega');sys.path.insert(0,str(LAB))
from lite6lab.core.kinematics import Kinematics,LIMITS
from lite6lab.robot.continuous_swing import command_digest,project_trace,assess_fluidity
from lite6lab.simulation.simulation import make_model,CollisionAudit,set_configuration
from lite6lab.analysis.positive_acceleration import tangential_acceleration
from lite6lab.io import write_new


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path)
    p.add_argument('--acceleration-cap',type=float,default=4.)
    p.add_argument('--isolated-target-transients',action='store_true')
    a=p.parse_args()
    if not np.isfinite(a.acceleration_cap) or not 0<a.acceleration_cap<=20:raise ValueError('Invalid acceleration cap')
    folder=a.folder;plan=json.loads((folder/'plan.json').read_bytes());r=json.loads((folder/'capture.json').read_bytes())
    if r['source']!='UFACTORY_DOCKER_VIRTUAL_FEEDBACK' or r.get('physical_motion') is not False or r['command_sha256']!=command_digest(plan):
        raise ValueError('Expected matching isolated Docker capture')
    t,q,qd,qdd=[np.asarray(r[k],dtype=float) for k in ['t_s','q_rad','target_qd_rad_s','target_qdd_rad_s2']]
    if not np.isfinite(np.r_[t,q.ravel(),qd.ravel(),qdd.ravel()]).all() or np.any(np.diff(t)<=0):raise ValueError('Invalid raw capture')
    kin=Kinematics('mjcf',tcp_offset=[0,0,0]);speed=np.array([np.linalg.norm(kin.jacobian(x)[:3]@v) for x,v in zip(q,qd)])
    at=tangential_acceleration(kin,q,qd,qdd)
    points=np.array([plan['address_rad'],*[row['target_rad'] for row in plan['commands']]])
    distance,progress=project_trace(q,points)
    phase=np.interp(progress,np.linspace(0,1,len(points)),np.r_[0.,[row['original_source_s'] for row in plan['commands']]])
    crit=plan['native_phase_criteria'];down=(phase>=crit['top_original_s'])&(phase<=crit['passage_original_s'])
    model=make_model(plan['ball_m']);data=mujoco.MjData(model);collision=CollisionAudit(model)
    gap=.5;contacts=0
    for first,last in zip(q[:-1],q[1:]):
        for qi in np.linspace(first,last,max(2,int(np.ceil(abs(last-first).max()/.002))+1)):
            set_configuration(model,data,qi);current,_,bad=collision.measure(data)
            gap=min(gap,float(current));contacts+=len(bad)
    # Median is diagnostic only. Raw speed peaks remain acceptance criteria.
    median=np.array([np.median(speed[np.searchsorted(t,x-.04):np.searchsorted(t,x+.04,side='right')]) for x in t])
    drop=float(np.max(np.maximum.accumulate(median[down])-median[down]))
    checks=dict(complete=bool(r.get('capture_complete')),sample_gap=bool(np.diff(t).max()<=.02+1e-9),
        raw_tcp_speed=bool(speed.max()<=.5+1e-3),raw_joint_speed=bool(abs(qd).max()<=np.pi+1e-3),
        command_acceleration=all(row['acceleration_rad_s2']<=a.acceleration_cap for row in plan['commands']),
        geometry=bool(gap>=0 and contacts==0),joint_margin=bool(np.minimum(q-LIMITS[:,0],LIMITS[:,1]-q).min()>=np.deg2rad(5)),
        path_tube=bool(distance.max()<=.01),fluidity=assess_fluidity(t,q)['passed'],
        observed_downswing_no_large_persistent_drop=bool(drop<=.03))
    transient=None
    if a.isolated_target_transients:
        from lite6lab.robot.transient_speed import assess
        transient=assess(t,speed,.5)
        checks.pop('raw_tcp_speed')
        checks['no_sustained_virtual_tcp_excess']=transient['passed']
    result=dict(source='EXPERIMENTAL_DOCKER_ONLY_ZERO_TCP_REVIEW',passed=all(checks.values()),checks=checks,
        requested_command_acceleration_cap_rad_s2=a.acceleration_cap,virtual_target_tcp_transients=transient,
        duration_s=float(t[-1]-t[0]),raw_tcp_peak_m_s=float(speed.max()),raw_joint_peak_rad_s=float(abs(qd).max()),
        raw_target_acceleration_peak_rad_s2=float(abs(qdd).max()),raw_acceleration_diagnostic_only=True,
        minimum_clearance_m=gap,contacts=contacts,maximum_native_path_distance_rad=float(distance.max()),
        downswing_duration_s=float(t[down][-1]-t[down][0]),downswing_median_peak_drop_m_s=drop,
        diagnostics_filter='80 ms centered median for persistent speed-drop diagnosis only; never used for hard speed limits',
        zero_deceleration_proven=False,physical_execution_ready=False,hardware_qualified=False,
        command_sha256=plan['command_sha256'],capture_sha256=hashlib.sha256((folder/'capture.json').read_bytes()).hexdigest())
    write_new(folder/'experimental-qualification.json',result)
    fig,axes=plt.subplots(2,1,figsize=(12,8),sharex=True,layout='constrained')
    axes[0].plot(t,100*speed,label='Alvo Docker sem filtro',alpha=.5,lw=.7)
    axes[0].plot(t,100*median,label='Mediana 80 ms: apenas diagnóstico',lw=1)
    axes[0].axhline(50,color='red',ls='--',label='Teto TCP 50 cm/s')
    axes[1].plot(t,at,color='darkorange',lw=.6,label='Aceleração tangencial alvo: diagnóstico sem filtro')
    for ax in axes:ax.axvspan(t[down][0],t[down][-1],color='green',alpha=.1,label='Downswing');ax.grid(alpha=.25);ax.legend(fontsize=8)
    axes[0].set_ylabel('TCP configurado a zero (cm/s)');axes[1].set_ylabel('Aceleração (m/s²)');axes[1].set_xlabel('Tempo nativo Docker (s)')
    fig.suptitle(f'Docker experimental: {plan.get("geometry_variant")} — {result["duration_s"]:.2f} s\nNão é medição do robô real; qualificação física pendente')
    fig.savefig(folder/'docker-speed-acceleration.png',dpi=150);fig.savefig(folder/'docker-speed-acceleration.pdf');plt.close(fig)
    print(json.dumps(result,indent=2))
    return 0 if result['passed'] else 2


if __name__=='__main__':raise SystemExit(main())
