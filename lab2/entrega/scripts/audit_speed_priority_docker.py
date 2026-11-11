"""Audit exact new swing tables against saved Docker telemetry, including spikes."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg
LAB=Path(__file__).resolve().parents[1];sys.path.insert(0,str(LAB))
from lite6lab.core.kinematics import Kinematics
from lite6lab.analysis.positive_acceleration import tangential_acceleration,assess_positive_acceleration
from lite6lab.io import write_new

def polyline_match(q,points,index,t):
    distances=np.full(len(q),np.inf);phase=np.zeros(len(q))
    for offset in (-1,0):
        segment=np.clip(index+offset,0,len(points)-2);a=points[segment];delta=points[segment+1]-a
        fraction=np.clip(np.sum((q-a)*delta,axis=1)/np.maximum(np.sum(delta*delta,axis=1),1e-20),0,1)
        d=np.linalg.norm(q-a-fraction[:,None]*delta,axis=1);better=d<distances
        distances[better]=d[better];phase[better]=(t[segment]+fraction*(t[segment+1]-t[segment]))[better]
    return distances,phase

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trial',required=True,type=Path);parser.add_argument('--candidate',required=True,type=Path)
    parser.add_argument('--report-stem',default='acceleration-audit')
    args=parser.parse_args();raw=(args.candidate/'servo-targets.json').read_bytes();table=json.loads(raw)
    worker=json.loads((args.trial/'worker-result.json').read_bytes())
    if worker['command_sha256']!=hashlib.sha256(raw).hexdigest():raise ValueError('Trial does not use the exact saved candidate')
    if worker.get('physical_motion') is not False or worker.get('environment')!='docker_virtual':raise ValueError('Virtual evidence required')
    rows=worker['raw_controller_telemetry'];sends=worker['sends'];target=np.asarray(table['q_rad']);planned_t=np.asarray(table['t_s'])
    q=np.array([r['target_q_rad'] for r in rows]);qd=np.array([r['target_qd_rad_s'] for r in rows]);qdd=np.array([r['target_qdd_rad_s2'] for r in rows])
    stamp=np.array([r['controller_timestamp_us'] for r in rows])/1e6
    distance,index=cKDTree(target).query(q);kin=Kinematics('mjcf')
    curve_distance,phase_t=polyline_match(q,target,index,planned_t)
    speed=np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a,b in zip(q,qd)])
    at=tangential_acceleration(kin,q,qd,qdd)
    top,impact=[table['phase_times_s'][n] for n in ('top','passage')]
    down=(phase_t>=top)&(phase_t<=impact)&(np.array([r['mode'] for r in rows])==1)
    floor=table['minimum_allowed_downswing_acceleration_m_s2']
    native_phase=dict(passed=bool(down.sum()>=20 and np.all(at[down]>=floor)),minimum_allowed_m_s2=floor,minimum_reported_m_s2=float(at[down].min()) if down.any() else None,criterion='Bounded smooth braking; no positive acceleration requirement')
    send_t=np.array([s['sent_s'] for s in sends]);gaps=np.diff(send_t)
    pp=np.array([kin.fk(a)[:3,3] for a in q]);raw_v=np.linalg.norm(np.diff(pp,axis=0),axis=1)/np.diff(stamp)
    delta=float(np.max(np.maximum.accumulate(speed[down])-speed[down])) if down.any() else None
    result=dict(source='EXACT_SPEED_PRIORITY_TABLE_DOCKER_AUDIT',candidate=str(args.candidate),
        command_sha256=worker['command_sha256'],controller_execution_complete=worker['capture_complete'],failure=worker['failure'],
        expected_targets=len(target),sent_targets=len(sends),native_samples=len(rows),
        diagnostic_cadence=worker.get('diagnostic_cadence',False),timing_qualification_passed=worker.get('timing_qualification_passed',False),
        planned_duration_s=table['duration_s'],actual_first_to_last_send_s=float(send_t[-1]-send_t[0]) if len(sends)>1 else None,
        minimum_send_gap_ms=float(gaps.min()*1000) if len(gaps) else None,maximum_send_gap_ms=float(gaps.max()*1000) if len(gaps) else None,
        maximum_send_lateness_ms=max((s['lateness_s'] for s in sends),default=0)*1000,
        maximum_sdk_call_ms=max((s['completed_s']-s['sent_s'] for s in sends),default=0)*1000,
        maximum_target_table_joint_error_rad=float(distance.max()),
        nearest_commanded_node_distance_rad=float(distance.max()),
        maximum_target_polyline_distance_rad=float(curve_distance.max()),
        targets_match_saved_geometry=bool(curve_distance.max()<=.01),
        geometry_distance_definition='Projection to adjacent input path segments; native interpolation need not equal a discrete input node',
        native_reported_tcp_peak_cm_s=float(speed.max()*100),
        native_reported_joint_speed_rad_s=float(abs(qd).max()),native_reported_joint_acceleration_rad_s2=float(abs(qdd).max()),
        raw_position_difference_tcp_peak_cm_s=float(raw_v.max()*100),
        identical_adjacent_position_fraction=float(np.mean(np.max(abs(np.diff(q,axis=0)),axis=1)==0)),
        downswing_raw_reported_speed_drop_cm_s=None if delta is None else delta*100,
        native_smooth_braking=native_phase,
        native_dynamic_checks=dict(joint_speed=bool(abs(qd).max()<=table['limits']['joint_speed']+.001),
            joint_acceleration=bool(abs(qdd).max()<=table['limits']['acceleration']+.001),tcp_speed=bool(speed.max()<=.501)),
        physical_execution_ready=False,hardware_qualified=False,filtered=False,
        interpretation='Virtual target delivery/timing and reported native derivatives are separate results. Held targets inflate position-difference derivatives; no raw spike is discarded or treated as physical motor feedback.')
    result['native_dynamic_review_passed']=bool(worker['capture_complete'] and not worker.get('diagnostic_cadence') and all(result['native_dynamic_checks'].values()) and native_phase['passed'])
    write_new(args.trial/(args.report_stem+'.json'),result)
    origin=stamp[0];x=stamp-origin
    # Align display by one host-clock offset; keep the native controller time axis.
    start=next((r['controller_timestamp_us']/1e6-origin for r in rows if r['host_receive_perf_counter_s']>=send_t[0]),0.) if len(sends) else 0.
    planned=np.genfromtxt(args.candidate/'speed-and-acceleration.csv',delimiter=',',names=True)
    fig=Figure(figsize=(11,7),layout='constrained');FigureCanvasAgg(fig);axes=fig.subplots(2,1,sharex=True)
    axes[0].plot(planned['t_s']+start,planned['tcp_speed_m_s']*100,label='Planned analytic TCP')
    axes[0].plot(x,speed*100,label='Docker reported target velocity',alpha=.7)
    axes[0].axhline(50,color='red',ls='--',label='50 cm/s TCP ceiling');axes[0].set_ylabel('Speed (cm/s)')
    axes[1].plot(planned['t_s']+start,planned['tangential_acceleration_m_s2'],label='Planned analytic acceleration')
    axes[1].plot(x,at,label='Docker reported target acceleration, unfiltered',alpha=.7)
    axes[1].set(xlabel='Native controller time (s)',ylabel='Tangential acceleration (m/s^2)')
    for ax in axes:ax.axvspan(top+start,impact+start,color='green',alpha=.1);ax.grid(alpha=.2);ax.legend()
    fig.suptitle('UF ACTORY Docker: '+str(round(table['duration_s'],2))+' s table; no physical qualification')
    fig.savefig(args.trial/(args.report_stem+'.png'),dpi=150)
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
