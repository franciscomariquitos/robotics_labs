"""Audit diagnostic controller measurements offline without approving physical motion."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

LAB = (Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0, str(LAB))

import mujoco
import numpy as np
from lite6lab.core.kinematics import Kinematics, LIMITS
from lite6lab.robot.continuous_swing import command_digest, project_trace, assess_fluidity, native_swing_budget
from lite6lab.simulation.simulation import CollisionAudit, make_model, set_configuration


def audit(record, plan, config):
    t, q = np.asarray(record['t_s']), np.asarray(record['q_rad'])
    if (t.ndim != 1 or len(t) < 3 or q.shape != (len(t), 6)
            or not np.isfinite(t).all() or not np.isfinite(q).all() or np.any(np.diff(t) <= 0)):
        raise ValueError('Finite, strictly increasing measured times and six joints required')
    dt = np.diff(t)
    velocity = np.diff(q, axis=0)/dt[:, None]
    acceleration = np.diff(velocity, axis=0)/((dt[1:]+dt[:-1])/2)[:, None]
    points = np.array([plan['address_rad'], *[row['target_rad'] for row in plan['commands']]])
    distance, progress = project_trace(q, points)
    model = make_model(plan['ball_m'])
    data = mujoco.MjData(model)
    collision = CollisionAudit(model)
    kin = Kinematics('mjcf')
    clearance, contacts, tcp, configurations = .5, 0, 0., 0
    for index, (first, last) in enumerate(zip(q[:-1], q[1:])):
        count = max(2, int(np.ceil(abs(last-first).max()/.002))+1)
        for qi in np.linspace(first, last, count):
            set_configuration(model, data, qi)
            gap, _, bad = collision.measure(data)
            clearance = min(clearance, gap)
            contacts += len(bad)
            tcp = max(tcp, float(np.linalg.norm(kin.jacobian(qi)[:3]@velocity[index])))
            configurations += 1
    margin = float(np.minimum(q-LIMITS[:, 0], LIMITS[:, 1]-q).min())
    endpoint_error = float(max(abs(q[0]-plan['address_rad']).max(), abs(q[-1]-plan['final_rad']).max()))
    fluidity = assess_fluidity(t, q)
    checks = dict(
        command_digest=(record['command_sha256'] == plan['command_sha256'] == command_digest(plan)),
        controller_identity=(record['robot_serial'] == config['robot_serial'] and
                             record['firmware_version'] == config['firmware_version']),
        capture_complete=record.get('capture_complete') is True,
        sample_coverage=len(t) >= 101,
        sample_gaps=bool(dt.max() <= .02+1e-9),
        fluidity=fluidity['passed'],
        duration=bool(t[-1]-t[0] <= native_swing_budget(plan)),
        endpoints=endpoint_error <= .001,
        path_tube=bool(distance.max() <= .01),
        path_order=bool(np.diff(progress).min() >= -.01),
        joint_speed=bool(abs(velocity).max() <= config['joint_speed_limit_rad_s']+1e-3),
        joint_acceleration=bool(abs(acceleration).max() <= config['joint_acc_limit_rad_s2']+1e-3),
        model_clearance=bool(clearance >= .008), no_model_contacts=contacts == 0,
        joint_margin=bool(margin >= np.deg2rad(5)),
        model_tcp_speed=bool(tcp <= config['tcp_speed_limit_m_s']+1e-3))
    return dict(source='OFFLINE_DIAGNOSTIC_TRIAL_AUDIT', hardware_qualified=False,
        evaluated_limits=dict(tcp_speed_m_s=float(config['tcp_speed_limit_m_s']),
            joint_speed_rad_s=float(config['joint_speed_limit_rad_s']),
            joint_acceleration_rad_s2=float(config['joint_acc_limit_rad_s2'])),
        native_review_passed=False, checks=checks,
        failed_checks=[name for name, passed in checks.items() if not passed],
        measured_duration_s=float(t[-1]-t[0]), native_swing_budget_s=native_swing_budget(plan),
        maximum_sample_gap_s=float(dt.max()),
        sampled_joint_speed_rad_s=float(abs(velocity).max()),
        raw_finite_difference_acceleration_rad_s2=float(abs(acceleration).max()),
        maximum_polyline_deviation_rad=float(distance.max()), endpoint_error_rad=endpoint_error,
        minimum_model_clearance_m=float(clearance), model_contact_count=contacts,
        minimum_joint_margin_deg=float(np.rad2deg(margin)), model_tcp_speed_m_s=float(tcp),
        configurations_checked=configurations, fluidity=fluidity,
        limitations=['Geometry applies only to the pinned model, not an independently verified physical scene/tool.',
                     'Host receive timestamps and repeated/stale controller samples can distort finite-difference derivatives.',
                     'Interpolants cannot establish unobserved controller motion during sampling gaps.',
                     'Diagnostic evidence is not promoted to a physical execution review.'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for flag in ('record', 'plan', 'config', 'output'):
        parser.add_argument('--'+flag, type=Path, required=True)
    args = parser.parse_args()
    read = lambda path: json.loads(path.read_text(encoding='utf-8-sig'))
    if args.output.exists():
        raise FileExistsError(args.output)
    print('Offline model and measured-trace audit; no controller connection.', flush=True)
    result = audit(read(args.record), read(args.plan), read(args.config))
    result['record_sha256'] = hashlib.sha256(args.record.read_bytes()).hexdigest()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
