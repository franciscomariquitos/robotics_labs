"""Test exact accelerating-profile tables in isolated local Docker only."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import uuid

import numpy as np
import mujoco

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from lite6lab.io import write_new
from lite6lab.robot.docker_controller import connect_docker, prove_docker, docker_command
from lite6lab.robot.fast_swing import _audit_segment
from lite6lab.robot.session import Journal
from lite6lab.core.kinematics import Kinematics
from lite6lab.simulation.simulation import make_model, CollisionAudit
from scripts.studio_standby import return_to_address, prepare
from scripts.docker_accelerating_worker import validate_targets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--targets', type=Path, required=True)
    parser.add_argument('--approach-plan', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--recover-stop', action='store_true', help='Explicit Docker-only STOP recovery before approach')
    parser.add_argument('--diagnostic-cadence',action='store_true',help='Virtual delivery diagnostic with measured clock stretch; NEVER timing-qualified')
    parser.add_argument('--finalize-existing', action='store_true', help='Finalize a saved successful worker trial; no new motion')
    args = parser.parse_args()
    if args.finalize_existing:
        if args.execute:
            parser.error('--finalize-existing must not include --execute')
        proof=prove_docker()
        plan=json.loads(args.targets.read_bytes())
        validate_targets(plan)
        finalize(args.output,plan,proof,hashlib.sha256(args.targets.read_bytes()).hexdigest())
        return
    if not args.execute:
        parser.error('The Docker-only motion experiment requires --execute')
    raw = args.targets.read_bytes(); plan = json.loads(raw); validate_targets(plan)
    approach = json.loads(args.approach_plan.read_bytes())
    if (approach.get('environment') != 'docker_virtual'
            or not np.allclose(approach['address_rad'], plan['address_rad'], atol=1e-10, rtol=0)
            or approach.get('reference',{}).get('reference_sha256') != plan['reference']['reference_sha256']):
        raise ValueError('Approach must use the same approved Docker path')
    args.output.mkdir(parents=True, exist_ok=False)
    write_new(args.output/'targets.json', plan)
    model=make_model(plan['ball_m']); data=mujoco.MjData(model)
    kin, collision=Kinematics('mjcf'), CollisionAudit(model)
    points=np.asarray(plan['q_rad']); t=np.asarray(plan['t_s'])
    tcp=np.array([kin.fk(q)[:3,3] for q in points])
    tcp_step=np.max(np.linalg.norm(np.diff(tcp,axis=0),axis=1))
    if tcp_step > .005 or np.max(np.linalg.norm(np.diff(tcp,axis=0),axis=1)/np.diff(t)) > .5:
        raise RuntimeError('Streaming targets exceed TCP step/speed limit')
    digest=hashlib.sha256(raw).hexdigest()
    capture_plan=dict(mode='MODE1_C2_SERVO', command_profile='continuous_retimed_servo',
        command_sha256=digest, digest_basis='SHA256 of exact servo-targets.json bytes',
        ball_m=plan['ball_m'], address_rad=plan['address_rad'], final_rad=plan['final_rad'],
        commands=[dict(target_rad=q, source_time_s=stamp) for q,stamp in zip(plan['q_rad'],plan['t_s'])],
        target_swing_duration_s=plan['duration_s'], hardware_qualified=False,
        maximum_sampled_tcp_step_m=float(tcp_step), execution_ready=False)
    write_new(args.output/'plan.json',capture_plan)
    with connect_docker() as session:
        proof=session.proof
        write_new(args.output/'docker-proof.json',proof)
        current=np.asarray(session.verify()['q_measured_rad'])
        at_address=np.max(abs(current-plan['address_rad'])) <= .001
        segments=[] if at_address else approach['approach_segments']
        if not at_address and np.max(abs(current-approach['start_rad'])) > .001:
            # A timed abort can stop midway. Rebuild only the slow, audited
            # virtual approach instead of asking the operator to position it.
            from lite6lab.swing.approved_swing import load_approved
            from lite6lab.robot.fast_swing import build_plan
            reference,_=load_approved()
            recovery=build_plan(current,duration=25.,total_budget=30.,speed=.15,
                acceleration=.3,tcp_speed=.125,reference=reference,nodes=5,scene=(model,data,collision,kin))
            if recovery['approach_audit']['failures']:
                raise RuntimeError('Automatic virtual return failed audit: '+str(recovery['approach_audit']['failures']))
            segments=[r for r in recovery['segments'] if r['stage']=='approach']
            write_new(args.output/'automatic-approach-plan.json',recovery)
        audits=[]; previous=current
        for row in segments:
            target=np.asarray(row['target_rad'])
            audit=_audit_segment(previous,target,model,data,collision,kin,.15,.3,.125)
            if audit['failures']:
                raise RuntimeError('Virtual approach failed: '+str(audit['failures']))
            audits.append(audit); previous=target
        if np.max(abs(previous-plan['address_rad'])) > .001:
            raise RuntimeError('Approach does not end at the continuous path start')
        write_new(args.output/'approach-audit.json',dict(audits=audits,physical_approach_approved=False))
        session.reconnect_before_motion(current)
        journal=Journal(args.output/'approach.jsonl','docker_c2_approach','DOCKER_VIRTUAL_MOTION')
        try:
            prepare(session.arm,session.config,journal,recover_stop=args.recover_stop)
            for row,audit in zip(segments,audits):
                return_to_address(session.arm,session.config,journal,row['target_rad'],
                                  speed=audit['speed_rad_s'],acceleration=.3)
            session.authorize_capture(session.arm,session.config)
        finally:
            journal.close()
    # Execute the bounded stream on Linux beside the controller, avoiding the
    # Windows host scheduler. No packages are installed and no mounts are added.
    import xarm
    folder='/tmp/lite6-c2-'+uuid.uuid4().hex
    docker_command('exec','uf_software','mkdir','-m','700',folder)
    docker_command('cp',str(Path(xarm.__file__).parent),'uf_software:'+folder+'/xarm')
    (args.output/'worker-at-capture.py').write_bytes((LAB/'scripts/docker_accelerating_worker.py').read_bytes())
    docker_command('cp',str(LAB/'scripts/docker_accelerating_worker.py'),'uf_software:'+folder+'/worker.py')
    docker_command('cp',str(args.targets.resolve()),'uf_software:'+folder+'/servo-targets.json')
    fresh=prove_docker()
    if any(fresh[k] != proof[k] for k in ('container_id','image_id','ports')):
        raise RuntimeError('Docker endpoint changed before continuous trial')
    result=subprocess.run(['docker','exec','uf_software','python3',folder+'/worker.py',folder]+(['--diagnostic-cadence'] if args.diagnostic_cadence else []),
                          capture_output=True,text=True,encoding='utf-8',timeout=60)
    (args.output/'worker.log').write_text(result.stdout+'\n'+result.stderr,encoding='utf-8')
    docker_command('cp','uf_software:'+folder+'/worker-result.json',str((args.output/'worker-result.json').resolve()))
    worker=json.loads((args.output/'worker-result.json').read_bytes())
    if result.returncode or not worker['capture_complete']:
        raise RuntimeError('Virtual servo trial failed; see worker-result.json and worker.log')
    finalize(args.output,plan,proof,digest)


def finalize(output,plan,proof,target_sha256):
    """Export a completed saved trial without changing any native samples.

    Mode 1 can retain a small endpoint residual. Use the same 0.001 rad final
    tolerance already required by the worker; do not demand mode-0 exact targets.
    The last-send time determines the end window, independently of this error.
    """
    worker=json.loads((output/'worker-result.json').read_bytes())
    capture_plan=json.loads((output/'plan.json').read_bytes())
    digest=capture_plan['command_sha256']
    if (not worker['capture_complete'] or worker.get('failure')
            or worker['command_sha256'] != digest or target_sha256 != digest):
        raise ValueError('Cannot finalize a failed or mismatched worker trial')
    rows=worker['raw_controller_telemetry']
    first=next(i for i,r in enumerate(rows) if max(abs(a-b) for a,b in zip(r['target_q_rad'],plan['address_rad']))>2e-6)-1
    if first < 0:
        raise RuntimeError('Native telemetry missed stationary start')
    final=next((i for i in range(first+1,len(rows)) if
                max(abs(a-b) for a,b in zip(rows[i]['target_q_rad'],plan['final_rad']))<=.001
                and rows[i]['host_receive_perf_counter_s']>=worker['sends'][-1]['completed_s']),None)
    if final is None:
        raise RuntimeError('Native telemetry missed final target')
    rows=rows[first:final+1]; origin=rows[0]['controller_timestamp_us']
    capture=dict(source='UFACTORY_DOCKER_VIRTUAL_FEEDBACK',environment='docker_virtual',
        execution_method='MODE1_C2_SERVO',capture_complete=True,physical_motion=False,hardware_qualified=False,
        command_sha256=digest,docker_proof=proof,
        timestamp_basis='Raw controller microsecond counter, port 30000; no resampling',
        joint_quantity='Controller target joints, not measured physical joints',
        t_s=[(r['controller_timestamp_us']-origin)/1e6 for r in rows],
        q_rad=[r['target_q_rad'] for r in rows],
        target_qd_rad_s=[r['target_qd_rad_s'] for r in rows],
        target_qdd_rad_s2=[r['target_qdd_rad_s2'] for r in rows],
        raw_controller_telemetry=rows,hard_real_time_qualified=False,
        scope='Virtual mode-1 experiment; existing mode-0 physical execution guards remain separate',
        docker_proof_observed_at='During finalization; saved worker trace is not modified')
    capture.update(diagnostic_cadence=worker.get('diagnostic_cadence',False),
        timing_qualification_passed=worker.get('timing_qualification_passed',False))
    capture.update(endpoint_tolerance_rad=.001,
                   endpoint_error_rad=max(abs(a-b) for a,b in zip(rows[-1]['target_q_rad'],plan['final_rad'])),
                   end_window='First native report after the acknowledged final send within the existing 0.001 rad endpoint tolerance')
    write_new(output/'capture.json',capture)
    sends=worker['sends']; gaps=np.diff([s['sent_s'] for s in sends])
    summary=dict(planned_duration_s=plan['duration_s'],native_duration_s=capture['t_s'][-1],
        sent_commands=len(sends),maximum_send_gap_s=float(gaps.max()),
        maximum_send_lateness_s=max(s['lateness_s'] for s in sends),
        maximum_sdk_call_s=max(s['completed_s']-s['sent_s'] for s in sends),
        execution_complete=True,hardware_qualified=False,physical_execution_ready=False)
    summary.update(diagnostic_cadence=worker.get('diagnostic_cadence',False),
        timing_qualification_passed=worker.get('timing_qualification_passed',False),
        first_to_last_send_s=sends[-1]['sent_s']-sends[0]['sent_s'])
    with connect_docker() as session:
        write_new(output/'final-state.json',session.verify())
    write_new(output/'summary.json',summary)
    print(json.dumps(summary,indent=2))


if __name__ == '__main__':
    main()
