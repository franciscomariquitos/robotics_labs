"""Fast offline lab-day readiness: hashes, installed dependencies and saved audits.

No new dynamics, IK acquisition, robot connection or operator confirmation.
"""
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import sys
from unittest.mock import patch
import contextlib
import io

LAB=(Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0,str(LAB))
from lite6lab.io import write_new
from scripts.lab_session_probe import runtime_info


def verify_manifest(path,base,groups):
    value=json.loads(path.read_bytes());count=0
    for group in groups:
        for name,expected in value.get(group,{}).items():
            target=(base/name).resolve()
            if not target.is_relative_to(LAB.resolve()):raise ValueError('Manifest leaves Lab 2: '+name)
            if not target.is_file() or hashlib.sha256(target.read_bytes()).hexdigest()!=expected:
                raise ValueError('Manifest mismatch: '+name)
            count+=1
    return value,count


def main():
    p=argparse.ArgumentParser(description=__doc__)
    from lite6lab.robot.selected_swing import DEFAULT
    p.add_argument('--candidate',type=Path,default=DEFAULT)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    if args.output.exists():raise FileExistsError(args.output)
    report=dict(source='FAST_OFFLINE_LAB_DAY_READINESS',physical_execution_ready=False,
        new_robot_connection=False,new_ik_queries=0,new_dynamics_steps=0,checks={},packages={},failures=[],
        runtime=runtime_info(),candidate=str(args.candidate.resolve().relative_to(LAB)),
        execution_options=dict(windows='Mode 0 buffered queue; native timing/downswing review required',
            linux_rt='Mode 1 servo; runtime qualification and matching assigned-controller review required'))
    failures=report['failures']
    if sys.version_info[:2]!=(3,12):failures.append('Expected Python 3.12')
    if sys.prefix==sys.base_prefix:failures.append('Use the existing validated virtual environment')
    for line in (LAB/'requirements-lock.txt').read_text().splitlines():
        if '==' not in line or line.startswith('#'):continue
        name,expected=line.strip().split('==',1)
        try:
            actual=importlib.metadata.version(name);report['packages'][name]=actual
            if actual!=expected:failures.append(f'{name}: expected {expected}, got {actual}')
        except importlib.metadata.PackageNotFoundError:failures.append('Missing '+name)
    try:
        with patch('socket.socket',side_effect=AssertionError('Offline readiness opened a socket')),contextlib.redirect_stdout(io.StringIO()):
            from xarm.wrapper import XArmAPI
            from lite6lab.robot.sdk_guard import require_sdk_version
            require_sdk_version();arm=XArmAPI(is_radian=True,do_not_open=True)
            if arm.connected:raise RuntimeError('Unexpected SDK connection')
        report['checks']['disconnected_sdk_constructor']=True
        _,count=verify_manifest(LAB/'trajectories/selected/geometry/manifest.json',LAB,['files'])
        report['checks']['selected_geometry_hashes']=count
        candidate,count=verify_manifest(args.candidate/'manifest.json',args.candidate,['files'])
        for name,expected in candidate.get('code',{}).items():
            if hashlib.sha256((LAB/name).read_bytes()).hexdigest()!=expected:raise ValueError('Candidate code changed: '+name)
        report['checks']['candidate_file_hashes']=count
        realism=json.loads((args.candidate/'realism-audit.json').read_bytes())
        simulation=json.loads((args.candidate/'simulation-metrics.json').read_bytes())
        report['checks']['downswing_no_deceleration']=realism['passed']
        minimum=realism.get('minimum_required_downswing_acceleration_m_s2',0.)
        positive=minimum>0 and realism['minimum_downswing_tangential_acceleration_m_s2']>=minimum-2e-5
        report['checks']['positive_downswing_acceleration']=positive
        floor=realism.get('minimum_allowed_downswing_acceleration_m_s2')
        if floor is not None:
            report['checks']['reference_downswing_criterion']=report['checks'].pop('downswing_no_deceleration')
            del report['checks']['positive_downswing_acceleration']
            positive=bool(floor<0 and realism['minimum_downswing_tangential_acceleration_m_s2']>=floor-2e-5)
            report['checks']['bounded_downswing_braking']=positive
        if not positive:failures.append('Candidate fails its declared downswing acceleration/braking criterion')
        report['checks']['saved_dynamics_passed']=simulation['passed']
        if not realism['passed']:failures.append('Candidate fails golf realism')
        if not simulation['passed']:failures.append('Candidate fails saved dynamics')
        report['candidate_results']=dict(duration_s=simulation['duration_s'],
            maximum_tcp_speed_m_s=simulation['max_tcp_speed_m_s'],
            impact_tcp_speed_cm_s=realism['impact_tcp_speed_cm_s'],
            minimum_downswing_tangential_acceleration_m_s2=realism['minimum_downswing_tangential_acceleration_m_s2'])
    except Exception as exc:failures.append(str(exc))
    local=LAB/'config/fast_session_config.local.json'
    if local.is_file():
        config=json.loads(local.read_text(encoding='utf-8-sig'))
        from lite6lab.robot.fast_swing import OPERATOR_CHECKS
        report['pending_operator_confirmations']=[name for name in (*OPERATOR_CHECKS,'reduced_mode_verified') if config.get(name) is not True]
        report['saved_limits']={key:config.get(key) for key in
            ('joint_speed_limit_rad_s','joint_acc_limit_rad_s2','tcp_speed_limit_m_s')}
        report['operator_confirmations_modified']=False
    report['on_site_remaining']=['Fresh assigned-controller identity, TCP/tool, payload, limits and actual scene',
        'Qualified native execution of the chosen backend with the same targets and phase criterion',
        'Measured downswing speed and command deadlines on the real robot; saved simulation is not physical approval']
    report['offline_ready']=not failures
    write_new(args.output,report)
    print(json.dumps(report,indent=2))
    return 0 if report['offline_ready'] else 2


if __name__=='__main__':raise SystemExit(main())
