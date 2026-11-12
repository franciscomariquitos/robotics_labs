"""Linux PREEMPT_RT option: exact-table simulation review and guarded physical servo.

Physical execution is conditional on a fresh same-controller simulation review,
current operator/configuration checks, actual feedback and qualified local timing.
No connection occurs on Windows or an unqualified Linux host.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial import cKDTree

LAB=(Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0,str(LAB))
from lite6lab.robot.golf_candidate import load,DEFAULT,require_candidate_limits
from lite6lab.robot import diagnostics as diag
from lite6lab.robot.continuous_swing import physical_fast_feedback
from lite6lab.robot.fast_swing import validate_fast_config,live_preflight,build_plan
from lite6lab.robot.hardware import preflight,checked
from lite6lab.robot.telemetry import ControllerTelemetry
from lite6lab.robot.linux_golf_servo import stream
from lite6lab.robot.session import Journal
from lite6lab.io import write_new
from scripts.qualify_servo_timing import environment,summarize
from scripts.studio_standby import prepare,return_to_address


def qualify():
    env=environment()
    if not env['preempt_rt'] or not env['fifo_priority_at_least_40']:
        raise RuntimeError('Linux PREEMPT_RT and SCHED_FIFO priority >=40 required before connection')
    stamps=[];late=[];origin=time.perf_counter()+.05
    for i in range(501):
        due=origin+i*.01;remaining=due-time.perf_counter()
        if remaining>.0003:time.sleep(remaining-.0003)
        while time.perf_counter()<due:pass
        now=time.perf_counter();stamps.append(now);late.append(now-due)
    report=summarize(env,stamps,late)
    if not report['local_clock_qualified']:raise RuntimeError('Local servo timing failed: '+str(report['failures']))
    return report


def summarize_review(rows,table,curve,physical):
    prefix='actual' if physical else 'target'
    if len(rows)<20:
        return dict(passed=False,checks=dict(native_sample_coverage=False),samples=len(rows),
            quantity=prefix,physical_execution_ready=False)
    q=np.asarray([r[prefix+'_q_rad'] for r in rows]);qd=np.asarray([r[prefix+'_qd_rad_s'] for r in rows])
    qdd=np.asarray([r[prefix+'_qdd_rad_s2'] for r in rows]);stamp=np.array([r['controller_timestamp_us'] for r in rows])/1e6
    distance,index=cKDTree(np.asarray(table['q_rad'])).query(q)
    source=curve.parameter_at(np.asarray(table['t_s'])[index])
    original=curve.path;top=original.times[original.phase_indices['top']];impact=original.times[original.phase_indices['passage']]
    from lite6lab.core.kinematics import Kinematics
    kin=Kinematics('mjcf');speed=np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a,b in zip(q,qd)])
    down=(source>=top)&(source<=impact)
    drops=float(np.max(np.maximum.accumulate(speed[down])-speed[down])) if down.any() else float('inf')
    limits=table['limits']
    checks=dict(native_format=True,phase_coverage=int(down.sum())>=20,downswing_drop=drops<=.002,
        downswing_not_standing_still=bool(down.any() and speed[down].min()>=.005),
        joint_speed=bool(abs(qd).max()<=limits['joint_speed']+.001),
        joint_acceleration=bool(abs(qdd).max()<=limits['acceleration']+.002),
        tcp_speed=bool(speed.max()<=limits['tcp_speed']+.001),
        path_tube=bool(distance.max()<=.01),native_sample_gap=bool(0<np.diff(stamp).min() and np.diff(stamp).max()<=.02),
        endpoint=bool(np.max(abs(q[-1]-table['final_rad']))<=.001))
    minimum=table.get('minimum_downswing_acceleration_m_s2');positive_acceleration=None
    if minimum and down.sum()>=2:
        from lite6lab.analysis.positive_acceleration import tangential_acceleration,assess_positive_acceleration
        positive_acceleration=assess_positive_acceleration(tangential_acceleration(kin,q,qd,qdd)[down],minimum*.5)
        checks['positive_downswing_acceleration']=positive_acceleration['passed']
    smooth_braking=None
    floor=table.get('minimum_allowed_downswing_acceleration_m_s2') if table.get('timing_profile')=='speed_priority_smooth_braking' else None
    if floor is not None:
        from lite6lab.analysis.positive_acceleration import tangential_acceleration
        at=tangential_acceleration(kin,q,qd,qdd)
        checks.pop('downswing_drop')
        smooth_braking=dict(passed=bool(down.sum()>=20 and np.all(at[down]>=floor)),minimum_allowed_m_s2=floor,minimum_reported_m_s2=float(at[down].min()) if down.any() else None)
        checks['smooth_downswing_braking']=smooth_braking['passed']
    return dict(passed=all(checks.values()),checks=checks,positive_acceleration=positive_acceleration,smooth_braking=smooth_braking,maximum_downswing_drop_m_s=drops,
        maximum_tcp_speed_m_s=float(speed.max()),maximum_curve_distance_rad=float(distance.max()),
        quantity=prefix,physical_execution_ready=False,scope='Reported virtual targets or actual motor feedback; explicitly distinguished')


def execute_approach(arm,config,swing,curve,journal):
    current=physical_fast_feedback(arm,config,diag.snapshot(arm))['q_measured_rad']
    if np.max(abs(np.asarray(current)-curve.at(0)))<=.001:return
    plan=build_plan(current,25.,30.,.15,.3,.125,reference=(swing,curve.path),nodes=5)
    if plan['approach_audit']['failures']:raise ValueError('Physical approach rejected: '+str(plan['approach_audit']['failures']))
    expected=np.asarray(current)
    for row in [r for r in plan['segments'] if r['stage']=='approach']:
        live_preflight(arm,config,expected,row['speed_rad_s'],row['tcp_speed_bound_m_s'],nominal_joint_limits=True)
        target=np.asarray(row['target_rad']);active=True
        try:
            checked(arm.set_servo_angle(angle=target.tolist(),is_radian=True,relative=False,
                speed=row['speed_rad_s'],mvacc=row['acceleration_rad_s2'],radius=-1,wait=False),'audited physical approach')
            deadline=time.perf_counter()+max(10.,row['ideal_duration_s']+5.);settled=0
            while settled<2:
                info=diag.snapshot(arm)
                actual=np.asarray(diag.read_value(arm,'get_servo_angle',is_radian=True,is_real=True)[:6])
                if (info['mode']!=0 or info['state'] not in (1,2) or info['error_code'] or info['warning_code']
                        or np.any(actual<np.minimum(expected,target)-.005) or np.any(actual>np.maximum(expected,target)+.005)):
                    raise RuntimeError('Actual approach left its reviewed envelope or controller state')
                settled=settled+1 if info['state']==2 and np.max(abs(actual-target))<=.001 and diag.read_value(arm,'get_cmdnum')==0 else 0
                if time.perf_counter()>deadline:raise TimeoutError('Approach exceeded its audited budget')
                journal.write('physical_approach_feedback',q_actual_rad=actual.tolist(),state=info['state'])
                time.sleep(.02)
            active=False;expected=target
        finally:
            if active:checked(arm.set_state(4),'stop failed physical approach')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=('record-sim','run'))
    p.add_argument('--ip',required=True);p.add_argument('--connect',action='store_true');p.add_argument('--execute',action='store_true')
    p.add_argument('--config',type=Path,required=True);p.add_argument('--candidate',type=Path,default=DEFAULT)
    p.add_argument('--review',type=Path);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    if not args.connect or not args.execute:p.error('Requires --connect --execute and typed confirmation')
    if args.action=='run' and not args.review:p.error('Physical run requires the exact same-table Linux servo simulation review')
    if args.output.exists():raise FileExistsError(args.output)
    config=json.loads(args.config.read_text(encoding='utf-8-sig'));validate_fast_config(config,nominal_joint_limits=True)
    if config['robot_ip']!=args.ip:raise ValueError('Confirmed IP differs from measured configuration')
    swing,curve,identity=load(args.candidate)
    target_raw=(args.candidate/'servo-targets.json').read_bytes();table=require_candidate_limits(args.candidate,config)
    digest=hashlib.sha256(target_raw).hexdigest()
    config_digest=hashlib.sha256(args.config.read_bytes()).hexdigest()
    if args.action=='run':
        review=json.loads(args.review.read_bytes())
        if (review.get('source')!='ASSIGNED_LINUX_SERVO_SIMULATION' or not review.get('capture_complete')
                or not review.get('audit',{}).get('passed') or review.get('target_sha256')!=digest
                or review.get('configuration_sha256')!=config_digest
                or review.get('robot_serial')!=config['robot_serial'] or review.get('firmware_version')!=config['firmware_version']):
            raise ValueError('Linux servo review is incomplete, failed or does not match this controller/table/configuration')
    runtime=qualify()  # On Windows/unqualified Linux this fails BEFORE any socket.
    arm=None;telemetry=None;sends=[];complete=False;failure=None;motion_start=None;physical_requested=False
    if args.output.with_suffix('.jsonl').exists():raise FileExistsError(args.output.with_suffix('.jsonl'))
    journal=Journal(args.output.with_suffix('.jsonl'),'linux_golf_'+args.action,'LINUX_RT_GOLF')
    try:
        arm=diag.connect_readonly(args.ip);preflight(arm,config);info=diag.inspect(arm)
        physical=args.action=='run'
        if info['simulation_robot']==physical:raise RuntimeError('Select the requested Simulate/Real mode manually before this command')
        if info['mode']!=0 or info['state']!=2 or info['error_code'] or info['warning_code'] or diag.read_value(arm,'get_cmdnum')!=0:
            raise RuntimeError('Fault-free stationary mode 0 with empty queue required')
        rtt=[]
        for _ in range(12):
            t=time.perf_counter();diag.read_value(arm,'get_state');rtt.append(time.perf_counter()-t)
        if max(rtt)>.002:raise RuntimeError('Read-only SDK round trip exceeds the 2 ms sender budget')
        telemetry=ControllerTelemetry(arm).start()
        if physical:
            actual=np.asarray(physical_fast_feedback(arm,config,diag.snapshot(arm))['q_measured_rad'])
            if np.max(abs(actual-np.asarray(telemetry.rows[-1]['actual_q_rad'])))>.001:
                raise RuntimeError('Port-30000 actual joints disagree with explicit SDK actual feedback')
        phrase=('MOVE SERVO ' if physical else 'SIMULATE SERVO ')+info['robot_serial']
        if input('Reviewed scene, TCP, limits and current identity. Type '+phrase+': ')!=phrase:raise RuntimeError('Confirmation declined')
        if physical:
            physical_requested=True
            execute_approach(arm,config,swing,curve,journal)
            from lite6lab.core.kinematics import Kinematics
            kin=Kinematics('mjcf');sample=np.load(args.candidate/'trajectory.npz')
            active_tcp=bool(np.linalg.norm(np.asarray(config['T_flange_tcp'])[:3,3])>1e-6)
            required_tcp=max(max(np.linalg.norm(kin.jacobian(q)[:3]@v),np.linalg.norm(kin.jacobian(q,tcp=active_tcp)[:3]@v))
                             for q,v in zip(sample['q'],sample['qd']))
            live_preflight(arm,config,curve.at(0),float(abs(sample['qd']).max()),float(required_tcp),nominal_joint_limits=True)
        else:
            prepare(arm,config,journal)
            return_to_address(arm,config,journal,curve.at(0),speed=.05,acceleration=.1)
        motion_start=time.perf_counter()
        sends=stream(arm,config,table,telemetry,physical)
        complete=True
    except BaseException as exc:
        failure=str(exc)
        sends=getattr(exc,'servo_sends',sends)
        raise
    finally:
        rows=list(telemetry.rows) if telemetry is not None else []
        if telemetry is not None:telemetry.close()
        if arm is not None:arm.disconnect()
        result=dict(source='ASSIGNED_LINUX_SERVO_SIMULATION' if args.action=='record-sim' else 'PHYSICAL_LINUX_SERVO_FEEDBACK',
            capture_complete=complete,physical_motion_requested=physical_requested,hardware_qualified=False,
            target_sha256=digest,configuration_sha256=config_digest,robot_serial=config['robot_serial'],firmware_version=config['firmware_version'],
            runtime=runtime,sends=sends,raw_controller_telemetry=rows,failure=failure,physical_execution_ready=False)
        if complete:
            audit_rows=[r for r in rows if r['host_receive_perf_counter_s']>=motion_start and r['mode']==1]
            try:
                result['audit']=summarize_review(audit_rows,table,curve,args.action=='run')
            except Exception as exc:
                result['audit']=dict(passed=False,error=str(exc),physical_execution_ready=False)
        write_new(args.output,result);journal.close()
    if not result['audit']['passed']:raise RuntimeError('Native Linux servo review failed: '+str(result['audit']))
    print(json.dumps(dict(output=str(args.output),audit=result['audit']),indent=2))


if __name__=='__main__':main()
