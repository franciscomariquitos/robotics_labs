"""Freeze the successful physical run and export its sampled measurements offline."""
import argparse,csv,hashlib,json,shutil,sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
LAB=(Path(__file__).resolve().parents[2] / 'entrega');sys.path.insert(0,str(LAB))
from lite6lab.core.kinematics import Kinematics
from lite6lab.robot.continuous_swing import project_trace


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,default=LAB/'results/physical/real-20261112-121014-766.json')
    parser.add_argument('--output',type=Path,default=LAB/'results/physical/20261112-real-success-baseline')
    parser.add_argument('--config',type=Path,default=LAB/'config/bench_20261112_104725.local.json')
    args=parser.parse_args()
    original=args.run
    plan=json.loads(original.read_bytes())
    if not plan.get('measured_fluidity',{}).get('passed'):raise ValueError('Expected completed physical run')
    out=args.output
    out.mkdir(exist_ok=False)
    shutil.copy2(original,out/'completed-plan.json')
    shutil.copy2(original.with_suffix('.jsonl'),out/'physical-journal.jsonl')
    rows=[json.loads(x) for x in original.with_suffix('.jsonl').read_text().splitlines()]
    f=[x for x in rows if x['outcome']=='continuous_feedback']
    t=np.array([x['swing_time_s'] for x in f]);q=np.array([x['q_measured_rad'] for x in f])
    target=np.array([x['q_controller_target_rad'] for x in f])
    np.savez_compressed(out/'recorded-joints.npz',t_s=t,actual_q_rad=q,target_q_rad=target)
    with (out/'recorded-joints.csv').open('w',newline='',encoding='utf-8') as stream:
        writer=csv.writer(stream);writer.writerow(['host_swing_time_s',*[f'actual_j{i+1}_rad' for i in range(6)],*[f'target_j{i+1}_rad' for i in range(6)]])
        writer.writerows(np.column_stack([t,q,target]))
    kin=Kinematics('mjcf',tcp_offset=[0,0,0]);v=np.diff(q,axis=0)/np.diff(t)[:,None]
    speed=np.array([np.linalg.norm(kin.jacobian(x)[:3]@a) for x,a in zip((q[:-1]+q[1:])/2,v)])
    points=np.array([plan['address_rad'],*[x['target_rad'] for x in plan['commands']]])
    _,progress=project_trace(q,points)
    phase=np.interp(progress,np.linspace(0,1,len(points)),np.r_[0.,[x['original_source_s'] for x in plan['commands']]])
    crit=plan['native_phase_criteria'];down=(phase[:-1]>=crit['top_original_s'])&(phase[:-1]<=crit['passage_original_s'])
    summary=dict(source='COMPLETED_SINGLE_PHYSICAL_RUN_ARCHIVE',measured_duration_s=plan['measured_swing_duration_s'],
        fluidity=plan['measured_fluidity'],command_sha256=plan['command_sha256'],samples=len(t),
        estimated_tcp_peak_m_s=float(speed.max()),estimated_downswing_peak_m_s=float(speed[down].max()),
        estimated_downswing_mean_m_s=float(speed[down].mean()),estimated_joint_peak_rad_s=float(abs(v).max()),
        minimum_observed_model_clearance_m=min(x['actual_minimum_model_clearance_m'] for x in f),
        estimate_scope='Finite differences of asynchronously read actual joints on host time; not controller-clock instantaneous speed certification',
        new_physical_connections=0,repeatability_qualified=False)
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    fig,axes=plt.subplots(2,1,figsize=(12,8),sharex=True,layout='constrained')
    axes[0].plot((t[1:]+t[:-1])/2,speed*100,label='Estimativa TCP real por amostras no PC')
    axes[0].axhline(50,color='red',ls='--',label='Teto TCP 50 cm/s');axes[0].set_ylabel('TCP (cm/s)')
    for j in range(6):axes[1].plot(t,np.rad2deg(q[:,j]),label=f'J{j+1}')
    axes[1].set_ylabel('Juntas reais (°)');axes[1].set_xlabel('Tempo amostrado no PC (s)')
    top=float(np.interp(crit['top_original_s'],phase,t));passage=float(np.interp(crit['passage_original_s'],phase,t))
    for ax in axes:ax.axvspan(top,passage,color='green',alpha=.1,label='Downswing');ax.grid(alpha=.25);ax.legend(fontsize=8)
    fig.suptitle(f'Execução real concluída — 12/11/2026 — {plan["measured_swing_duration_s"]:.2f} s\nVelocidade estimada de leituras assíncronas; não é captura nativa a 250 Hz')
    fig.savefig(out/'real-baseline.png',dpi=150);fig.savefig(out/'real-baseline.pdf');plt.close(fig)
    code=['lite6lab/robot/continuous_swing.py','lite6lab/robot/selected_swing.py','lite6lab/robot/fast_swing.py','lite6lab/robot/queue_admission.py','lite6lab/robot/session_limits.py','scripts/buffered_golf_session.py']
    for name in code:
        destination=out/'code-at-archive'/name;destination.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(LAB/name,destination)
    cfg=args.config.resolve()
    (out/'manifest.json').write_text(json.dumps(dict(source='FROZEN_SUCCESSFUL_PHYSICAL_BASELINE',
        configuration_local_path=str(cfg.relative_to(LAB)),configuration_sha256=hashlib.sha256(cfg.read_bytes()).hexdigest(),
        files={p.relative_to(out).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in out.rglob('*') if p.is_file()}),indent=2)+'\n',encoding='utf-8')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
