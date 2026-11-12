"""Compare saved Docker trials and physical baseline evidence offline."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
LAB=(Path(__file__).resolve().parents[2] / 'entrega');sys.path.insert(0,str(LAB))
from lite6lab.core.kinematics import Kinematics
from lite6lab.robot.continuous_swing import project_trace


def main():
    out=LAB/'results/analysis/20261112-downswing-comparison';out.mkdir(exist_ok=False)
    kin=Kinematics('mjcf',tcp_offset=[0,0,0]);records=[]
    fig,ax=plt.subplots(figsize=(12,6),layout='constrained')
    for folder,label,plot in [('fast-active-zero-v2','Baseline Docker',True),
            ('downswing-tuned-v1','V1',False),('downswing-tuned-v2','V2',False),
            ('downswing-tuned-v3-resumed','V3: candidato escolhido',True),
            ('downswing-resampled-v4','V4: mais pontos',False),
            ('downswing-coarse-v5','V5: menos pontos',False),('downswing-active-v6','V6',True)]:
        base=LAB/'results/docker/20261112'/folder
        r=json.loads((base/'capture.json').read_bytes());p=json.loads((base/'plan.json').read_bytes())
        t,q,qd=[np.asarray(r[k]) for k in ('t_s','q_rad','target_qd_rad_s')]
        speed=np.array([np.linalg.norm(kin.jacobian(x)[:3]@v) for x,v in zip(q,qd)])
        median=np.array([np.median(speed[np.searchsorted(t,x-.04):np.searchsorted(t,x+.04,side='right')]) for x in t])
        points=np.array([p['address_rad'],*[row['target_rad'] for row in p['commands']]])
        _,progress=project_trace(q,points)
        phase=np.interp(progress,np.linspace(0,1,len(points)),np.r_[0.,[row['original_source_s'] for row in p['commands']]])
        c=p['native_phase_criteria'];down=(phase>=c['top_original_s'])&(phase<=c['passage_original_s'])
        passage=t[down][-1]
        record=dict(folder=folder,label=label,duration_s=float(t[-1]-t[0]),
            downswing_duration_s=float(passage-t[down][0]),downswing_mean_target_m_s=float(speed[down].mean()),
            downswing_median_peak_drop_m_s=float(np.max(np.maximum.accumulate(median[down])-median[down])),
            passage_median_target_m_s=float(median[down][-1]),raw_tcp_peak_m_s=float(speed.max()),
            capture_sha256=hashlib.sha256((base/'capture.json').read_bytes()).hexdigest(),physical_test_done=False)
        if (base/'experimental-qualification.json').exists():record['audit']=json.loads((base/'experimental-qualification.json').read_bytes())
        records.append(record)
        if plot:ax.plot(t[down]-passage,100*median[down],label=label)
        np.savetxt(out/(folder+'-targets.csv'),np.column_stack([t,phase,speed,median]),delimiter=',',
                   header='controller_time_s,projected_original_phase_s,raw_zero_tcp_target_m_s,median_80ms_diagnostic_m_s',comments='')
    ax.axhline(50,color='red',ls='--',label='Limite configurado TCP 50 cm/s')
    ax.set(xlabel='Tempo até à passagem virtual (s)',ylabel='Velocidade alvo TCP zero (cm/s)',
           title='Downswing no Docker — mediana 80 ms apenas para diagnóstico\nNão é medição física nem prova de ausência de travagem')
    ax.grid(alpha=.25);ax.legend();fig.savefig(out/'downswing-comparison.png',dpi=150);fig.savefig(out/'downswing-comparison.pdf');plt.close(fig)
    physical=[]
    for f in [LAB/'results/physical/fast-trials-20261112/rapida-real-20261112-131148-917.json',
              *sorted((LAB/'results/physical/workflow').glob('baseline-real-*.json'))]:
        p=json.loads(f.read_bytes())
        if p.get('measured_fluidity',{}).get('passed'):
            physical.append(dict(file=str(f.relative_to(LAB)),duration_s=p['measured_swing_duration_s'],command_sha256=p['command_sha256']))
    summary=dict(source='SAVED_DOCKER_TARGET_COMPARISON_WITH_SEPARATE_PHYSICAL_BASELINE',
        docker=records,physical_baseline_runs=physical,selected_candidate='downswing-tuned-v3-resumed',
        no_deceleration_achieved=False,new_candidate_physically_tested=False,
        native_assigned_controller_review='Pending: user no longer connected to controller')
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(dict(output=str(out),docker_trials=len(records),completed_physical_baseline_runs=len(physical)),indent=2))


if __name__=='__main__':main()
