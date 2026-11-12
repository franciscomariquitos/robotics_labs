"""Read-only attribution of TCP derivative spikes to saved target publication.

This explains a virtual telemetry graph, not physical motor dynamics. No
samples are smoothed, and no motion acceptance check is relaxed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg

LAB=(Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0,str(LAB))
from lite6lab.core.kinematics import Kinematics
from lite6lab.io import write_new


def align_target_clock(times,send_times,observed_indices,mask):
    """Fit one constant clock/latency offset; never fit per-sample timing."""
    residual=times[mask]-send_times[observed_indices[mask]]
    offsets=np.linspace(float(np.quantile(residual,.01))-.01,
                        float(np.quantile(residual,.99))+.002,601)
    scores=[]
    for offset in offsets:
        predicted=np.clip(np.searchsorted(send_times+offset,times,side='right')-1,0,len(send_times)-1)
        scores.append(np.mean(predicted[mask]!=observed_indices[mask]))
    best=int(np.argmin(scores));offset=float(offsets[best])
    predicted=np.clip(np.searchsorted(send_times+offset,times,side='right')-1,0,len(send_times)-1)
    return offset,predicted,float(1.-scores[best])


def derivatives(t,p):
    tv=(t[1:]+t[:-1])/2
    v=np.diff(p,axis=0)/np.diff(t)[:,None]
    ta=(tv[1:]+tv[:-1])/2
    a=np.diff(v,axis=0)/np.diff(tv)[:,None]
    return tv,v,ta,a


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture-folder',type=Path,default=LAB/'results/docker/20261111/c2-servo-100hz-02')
    parser.add_argument('--timing-folder',type=Path,default=LAB/'experiments/docker_virtual/20261111-continuous-timing')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    inputs=[args.capture_folder/'capture.json',args.capture_folder/'worker-result.json',
            args.timing_folder/'servo-targets.json',args.timing_folder/'trajectory.npz']
    c=json.loads(inputs[0].read_bytes());w=json.loads(inputs[1].read_bytes());table=json.loads(inputs[2].read_bytes())
    if (not c['capture_complete'] or c.get('physical_motion') is not False
            or c.get('execution_method')!='MODE1_C2_SERVO'
            or c['command_sha256']!=w['command_sha256']
            or c['command_sha256']!=hashlib.sha256(inputs[2].read_bytes()).hexdigest()):
        raise ValueError('Require a complete virtual capture matching the exact input table')
    target=np.asarray(table['q_rad']);target_t=np.asarray(table['t_s'])
    q=np.asarray(c['q_rad']);qd=np.asarray(c['target_qd_rad_s']);t=np.asarray(c['t_s'])
    absolute=np.array([r['controller_timestamp_us']/1e6 for r in c['raw_controller_telemetry']])
    sends=np.array([s['sent_s'] for s in w['sends']])
    if len(sends)!=len(target) or np.any(np.diff(t)<=0):
        raise ValueError('Invalid send table or native timestamps')
    distance,index=cKDTree(target).query(q)
    repeated=np.max(abs(np.diff(q,axis=0)),axis=1)==0
    kin=Kinematics('mjcf')
    p=np.array([kin.fk(row)[:3,3] for row in q])
    pt=np.array([kin.fk(row)[:3,3] for row in target])
    native_v=np.array([kin.jacobian(a)[:3]@b for a,b in zip(q,qd)])
    tv,raw_v,ta,raw_a=derivatives(t,p)
    raw_speed=np.linalg.norm(raw_v,axis=1);peak=int(np.argmax(raw_speed))
    first,last=int(index[peak]),int(index[peak+1])
    if last<=first:
        raise RuntimeError('Peak cannot be matched to an advancing input segment')
    segment_delta=pt[last]-pt[first]
    segment_speed=float(np.linalg.norm(segment_delta)/(target_t[last]-target_t[first]))
    raw_peak=float(raw_speed[peak]);segment_mm=float(np.linalg.norm(segment_delta)*1000)
    # Re-encode the observed target IDs from the original command table, without
    # any derivative smoothing. This tests whether table publication accounts
    # for the original steps, including their float32 rounding residual.
    _,decoded_v,_,decoded_a=derivatives(t,pt[index])
    # An independent counterfactual publishes those same targets using actual
    # send timestamps plus only ONE fitted offset. Another removes send jitter.
    mask=(t>.05*t[-1])&(t<.95*t[-1])
    lag,predicted,match=align_target_clock(absolute,sends,index,mask)
    _,pred_v,_,pred_a=derivatives(t,pt[predicted])
    uniform=sends[0]+target_t
    ideal_lag,ideal_index,ideal_match=align_target_clock(absolute,uniform,index,mask)
    _,ideal_v,_,ideal_a=derivatives(t,pt[ideal_index])
    planned=np.load(inputs[3]);planned_v=np.array([kin.jacobian(a)[:3]@b for a,b in zip(planned['q'],planned['qd'])])
    planned_peak=float(np.linalg.norm(planned_v,axis=1).max())
    ratio=raw_peak/segment_speed
    result=dict(source='OFFLINE_TCP_TARGET_PUBLICATION_ATTRIBUTION',physical_motion=False,hardware_qualified=False,
        source_capture_sha256=hashlib.sha256(inputs[0].read_bytes()).hexdigest(),
        samples=len(t),repeated_position_intervals=int(repeated.sum()),
        repeated_position_interval_fraction=float(repeated.mean()),
        native_interval_median_ms=float(np.median(np.diff(t))*1000),
        command_interval_nominal_ms=float(np.median(np.diff(target_t))*1000),
        target_table_match_max_euclidean_error_rad=float(distance.max()),
        raw_finite_difference_peak_cm_s=raw_peak*100,
        reported_joint_velocity_mapped_tcp_peak_cm_s=float(np.linalg.norm(native_v,axis=1).max()*100),
        planned_tcp_peak_cm_s=planned_peak*100,
        peak_example=dict(native_time_s=float(tv[peak]),input_indices=[first,last],
            displacement_mm=segment_mm,native_interval_ms=float((t[peak+1]-t[peak])*1000),
            planned_target_interval_ms=float((target_t[last]-target_t[first])*1000),
            actual_send_interval_ms=float((sends[last]-sends[first])*1000),
            target_segment_speed_cm_s=segment_speed*100,
            native_report_tcp_speed_before_after_cm_s=(np.linalg.norm(native_v[peak:peak+2],axis=1)*100).tolist(),
            raw_graph_inflation_factor=ratio,
            apparent_peak_inflation_cm_s=(raw_peak-segment_speed)*100,
            fraction_of_raw_peak_height_above_target_segment_speed=float(1.-segment_speed/raw_peak)),
        decoded_target_ids=dict(speed_peak_cm_s=float(np.linalg.norm(decoded_v,axis=1).max()*100),
            acceleration_peak_m_s2=float(np.linalg.norm(decoded_a,axis=1).max()),
            maximum_position_residual_m=float(np.linalg.norm(pt[index]-p,axis=1).max())),
        actual_send_hold_counterfactual=dict(single_fitted_offset_s=lag,interior_target_id_match_fraction=match,
            speed_peak_cm_s=float(np.linalg.norm(pred_v,axis=1).max()*100),
            acceleration_peak_m_s2=float(np.linalg.norm(pred_a,axis=1).max())),
        uniform_send_hold_counterfactual=dict(single_fitted_offset_s=ideal_lag,interior_target_id_match_fraction=ideal_match,
            speed_peak_cm_s=float(np.linalg.norm(ideal_v,axis=1).max()*100),
            acceleration_peak_m_s2=float(np.linalg.norm(ideal_a,axis=1).max())),
        raw_acceleration_peak_m_s2=float(np.linalg.norm(raw_a,axis=1).max()),
        remaining_reported_joint_peak_rad_s=float(abs(qd).max()),
        remaining_reported_joint_acceleration_peak_rad_s2=float(abs(np.asarray(c['target_qdd_rad_s2'])).max()),
        physical_tcp_speed_estimated=False,docker_only_physical_error_percentage_estimated=False,
        limitations=['The quantified inflation concerns derivatives of published target positions, not actual motor speed.',
            'A constant-offset counterfactual is diagnostic, not physical validation; fitting is reported explicitly.',
            'The observed-ID reconstruction is tied to observed target identification, not an independent timing prediction.',
            'The setup includes Docker, a Linux VM, SDK timing, controller simulation and the graph calculation; their separate physical errors are not identifiable here.',
            'Reported target velocity is independently supplied by the virtual controller but is not a physical sensor.',
            'Joint target spikes and the failed strict-timing repeat remain unresolved and are not waived.'])
    args.output.mkdir(parents=True,exist_ok=False)
    write_new(args.output/'sampling-attribution.json',result)
    figure=Figure(figsize=(12,8),layout='constrained');FigureCanvasAgg(figure)
    axes=figure.subplots(2,1)
    axes[0].plot(tv,raw_speed*100,color='#9074aa',linewidth=.5,alpha=.65,label='Diferencas finitas das posicoes publicadas')
    axes[0].plot(t,np.linalg.norm(native_v,axis=1)*100,color='#d87408',linewidth=1.7,label='J(q) vezes velocidade articular reportada')
    axes[0].axhline(50,color='#b32635',linestyle='--',label='Teto 50 cm/s')
    axes[0].set(xlabel='Tempo nativo (s)',ylabel='TCP (cm/s)',ylim=(0,raw_peak*105))
    axes[0].legend(fontsize=9);axes[0].grid(alpha=.2)
    # Project the local TCP displacement onto the peak step direction, so its
    # size is readable without fitting or smoothing the measured staircase.
    direction=segment_delta/np.linalg.norm(segment_delta)
    local=(t>=tv[peak]-.035)&(t<=tv[peak]+.035)
    projection=(p-p[peak])@direction*1000
    axes[1].plot(t[local],projection[local],'o-',color='#7352a3',label='Posicao TCP publicada, amostras brutas')
    axes[1].annotate(f'{segment_mm:.3f} mm / {(t[peak+1]-t[peak])*1000:.3f} ms = {raw_peak*100:.1f} cm/s',
        xy=(t[peak+1],projection[peak+1]),xytext=(tv[peak]-.03,projection[peak+1]+4),
        arrowprops=dict(arrowstyle='->'),fontsize=10)
    axes[1].set(xlabel='Tempo nativo (s)',ylabel='Deslocamento local projetado (mm)',
        title=f'Mesmo passo na tabela: {segment_mm:.3f} mm / {(target_t[last]-target_t[first])*1000:.3f} ms = {segment_speed*100:.1f} cm/s')
    axes[1].legend(fontsize=9);axes[1].grid(alpha=.2)
    figure.suptitle('Quanto do pico vem da publicacao em degraus? | alvos virtuais, sem medicao fisica')
    figure.savefig(args.output/'sampling-attribution.png',dpi=160)
    write_new(args.output/'manifest.json',dict(source=result['source'],
        inputs={p.resolve().relative_to(LAB).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs},
        code_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in args.output.iterdir() if p.is_file()}))
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
