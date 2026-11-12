"""One read-only bench probe: identity, limits, frames, actual joints and port 30000.

No motion, mode/state change, motor enable, simulation toggle or fault clear.
The IP must be supplied explicitly. Merely importing this file opens no socket.
"""
import argparse
import ipaddress
import json
from pathlib import Path
import platform
import re
import sys
import time

import numpy as np

LAB=(Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0,str(LAB))
from lite6lab.robot import diagnostics as diag
from lite6lab.robot.telemetry import ControllerTelemetry
from lite6lab.robot.sdk_guard import motors_ready
from lite6lab.robot.hardware import from_sdk_pose
from lite6lab.core.kinematics import Kinematics,pose_error
from lite6lab.io import write_new


def runtime_info():
    marker=Path('/sys/kernel/realtime')
    realtime=platform.system()=='Linux' and marker.is_file() and marker.read_text().strip()=='1'
    return dict(os=platform.system(),kernel=platform.release(),python=sys.version.split()[0],
                linux_preempt_rt_marker=bool(realtime),servo_timing_qualified=False,
                interpretation='Kernel identity alone is not a timing qualification; actual send/network deadlines need validation')


def collect(arm,config=None,seconds=.6):
    before=diag.inspect(arm)
    report=dict(source='LAB_READ_ONLY_SESSION_PROBE',physical_motion=False,
                controller_before=before,runtime=runtime_info(),configuration_changed=False,
                physical_execution_ready=False,operator_confirmations_not_modified=True)
    reduced=diag.read_value(arm,'get_reduced_states',is_radian=True)
    report['reduced_states']=reduced
    queue=diag.read_value(arm,'get_cmdnum')
    report['queue_count']=queue
    report['motors_already_ready']=motors_ready(arm)
    match=re.search(r'(\d+)\.(\d+)\.(\d+)',before['firmware_version'])
    actual_supported=bool(match and tuple(map(int,match.groups()))>=(1,9,110))
    actual=None
    if actual_supported:
        actual=diag.read_value(arm,'get_servo_angle',is_radian=True,is_real=True)[:6]
    report['sdk_actual_joint_read_supported']=actual_supported
    report['sdk_actual_joint_rad']=actual
    durations=[]
    for _ in range(12):
        began=time.perf_counter();diag.read_value(arm,'get_state')
        durations.append(time.perf_counter()-began)
    report['read_only_sdk_rtt_s']=dict(minimum=min(durations),median=float(np.median(durations)),maximum=max(durations),samples=len(durations))
    telemetry=None
    try:
        telemetry=ControllerTelemetry(arm).start()
        time.sleep(seconds)
        if telemetry.error:raise RuntimeError(telemetry.error)
        rows=list(telemetry.rows)
        if len(rows)<3:raise RuntimeError('Too few telemetry samples')
        times=np.array([r['controller_timestamp_us'] for r in rows])/1e6
        actual_error=(float(np.max(abs(np.asarray(rows[-1]['actual_q_rad'])-actual)))
                      if actual is not None and not before['simulation_robot'] else None)
        report['telemetry']=dict(format_supported=True,samples=len(rows),
            maximum_controller_sample_gap_s=float(np.diff(times).max()),
            median_controller_sample_gap_s=float(np.median(np.diff(times))),
            actual_field_vs_sdk_actual_max_error_rad=actual_error,
            actual_field_comparison_applicable=not before['simulation_robot'],
            raw_rows=rows,scope='Stationary format/identity probe, not dynamic sensor validation')
    except Exception as exc:
        report['telemetry']=dict(format_supported=False,error=str(exc),
            interpretation='Do not assume a 784-byte layout from the firmware string. Basic diagnostics/IK remain possible.')
    finally:
        if telemetry is not None:telemetry.close()
    after=diag.inspect(arm);report['controller_after']=after
    checks=dict(lite6=before['axis']==6 and before['device_type']==9,
        no_faults=not before['error_code'] and not before['warning_code'],
        stationary_empty_queue=before['state']==2 and queue==0,
        diagnostic_pose_unchanged=bool(np.max(abs(np.asarray(before['q_measured_rad'])-after['q_measured_rad']))<=.001),
        joint_cap_supports_candidate=before['joint_speed_limit_rad_s'][1]>=.64,
        acceleration_cap_supports_candidate=before['joint_acc_limit_rad_s2'][1]>=1.)
    if config is not None:
        checks.update(identity_matches_config=before['robot_serial']==config['robot_serial']
            and before['firmware_version']==config['firmware_version'],
            tcp_matches_config=bool(np.allclose(from_sdk_pose(before['tcp_offset_mm_rad']),config['T_flange_tcp'],atol=1e-6,rtol=0)),
            payload_matches_config=bool(abs(before['payload'][0]-config['payload_kg'])<1e-4
                and np.allclose(before['payload'][1],config['payload_cog_mm'],atol=.1,rtol=0)),
            world_matches_config=bool(np.allclose(before['world_offset_mm_rad'],config['controller_world_offset_mm_rad'],atol=1e-6,rtol=0)))
        report['pending_operator_checks']=[k for k in ('mounting_reviewed','workspace_reviewed','estop_verified','reduced_mode_verified') if config.get(k) is not True]
    active=from_sdk_pose(before['tcp_offset_mm_rad'])
    predicted=Kinematics('nominal').fk(actual if actual is not None and not before['simulation_robot'] else before['q_measured_rad'],tcp=False)@active
    error=pose_error(from_sdk_pose(before['tcp_measured_mm_rad']),predicted)
    report['stationary_nominal_frame_error']=dict(position_mm=float(np.linalg.norm(error[:3])*1000),orientation_deg=float(np.rad2deg(np.linalg.norm(error[3:]))))
    report['checks']=checks
    report['inspection_passed']=all(checks.values())
    report['next_step']='Review current tool/TCP, payload, limits and the matching native execution. This report authorizes no motion.'
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ip',required=True)
    p.add_argument('--connect',action='store_true')
    p.add_argument('--config',type=Path)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    if not args.connect:p.error('--connect is required for the explicitly supplied controller IP')
    if ipaddress.ip_address(args.ip).version!=4:p.error('Confirmed IPv4 required')
    if args.output.exists():raise FileExistsError(args.output)
    config=json.loads(args.config.read_text(encoding='utf-8-sig')) if args.config else None
    if config and config['robot_ip']!=args.ip:raise ValueError('Confirmed IP differs from configuration')
    arm=None
    try:
        arm=diag.connect_readonly(args.ip)
        result=collect(arm,config)
        write_new(args.output,result)
        print(json.dumps(dict(output=str(args.output),inspection_passed=result['inspection_passed'],
            telemetry_supported=result['telemetry']['format_supported'],simulation_robot=result['controller_before']['simulation_robot'],
            physical_execution_ready=False),indent=2))
        return 0 if result['inspection_passed'] else 2
    finally:
        if arm is not None:arm.disconnect()


if __name__=='__main__':raise SystemExit(main())
