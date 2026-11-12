"""Compare saved mathematical/MuJoCo evidence with actual Docker feedback offline.

Cartesian controller paths are reconstructed from measured joints, not physical
metrology. Time errors and path errors are kept separate; no dynamics are rerun.
"""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from ..core.kinematics import Kinematics, pose_error
from ..io import write_new
from ..paths import LAB
from ..robot.continuous_swing import command_digest, project_trace
from ..swing.path_geometry import load_geometry


def stats(values):
    values = np.asarray(values)
    return dict(mean=float(np.mean(values)), median=float(np.median(values)),
                p95=float(np.percentile(values, 95)), max=float(np.max(values)))


def reference_plan_comparison(plan):
    old = json.loads((LAB.parent/'research/legacy/experiments-layout/simulation/offline-plan.json').read_text(encoding='utf-8'))
    keys = ('startup_hold_s', 'preload_strategy', 'preload_timeout_s')
    return dict(reference_file='../research/legacy/experiments-layout/simulation/offline-plan.json',
                commands_identical=plan['commands'] == old['commands'],
                address_identical=plan['address_rad'] == old['address_rad'],
                duration_identical=plan['target_swing_duration_s'] == old['target_swing_duration_s'],
                saved_digest=old['command_sha256'], current_digest=plan['command_sha256'],
                preload_metadata_differences={k: dict(saved=old.get(k), current=plan.get(k))
                                             for k in keys if old.get(k) != plan.get(k)},
                interpretation='The saved reference predates the current existing non-motion hold protocol. '
                               'Commands are compared directly, not inferred from a legacy digest.')


def export_ik_continuity(record, output):
    """Show actual SDK branch selection, without unwrapping or reseeding it."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    rows = [r for r in record['records'] if r.get('q_rad') is not None]
    t = np.array([r['t_s'] for r in rows])
    q = np.array([r['q_rad'] for r in rows])
    reference = np.array([r['q_reference_rad'] for r in rows])
    jumps = []
    for i, delta in enumerate(np.diff(q, axis=0), 1):
        if np.max(abs(delta)) > .3:
            wrapped = (delta+np.pi) % (2*np.pi)-np.pi
            jumps.append(dict(index=rows[i]['index'], reference_t_s=float(t[i]),
                              delta_deg=np.rad2deg(delta).tolist(),
                              maximum_wrapped_delta_deg=float(np.rad2deg(abs(wrapped).max())),
                              periodic_wrap_only=bool(abs(wrapped).max() <= .3)))
    result = dict(source=record['source'], jumps=jumps, hardware_qualified=False,
                  options=record['ik_options'],
                  interpretation='Independent IK queries need not choose a continuous joint branch. '
                                 'These answers are analysis evidence and are not used to command the swing.')
    write_new(Path(output)/'continuity.json', result)
    fig = Figure(figsize=(10, 8), layout='constrained')
    FigureCanvasAgg(fig)
    for j, ax in enumerate(fig.subplots(3, 2).flat):
        if rows:
            ax.plot(t, np.rad2deg(reference[:, j]), label='Selected reference')
            ax.plot(t, np.rad2deg(q[:, j]), '.', markersize=2, label='Docker IK')
        else:
            ax.text(.5, .5, 'No valid SDK IK solutions', ha='center', transform=ax.transAxes)
        ax.set(xlabel='Reference time (s)', ylabel=f'J{j+1} (deg)')
    if rows:
        fig.axes[0].legend()
    fig.suptitle('Actual Docker IK: default branch selection; no motion')
    fig.savefig(Path(output)/'joints.png', dpi=160)
    return result


def export_comparison(directory, output):
    directory, output = Path(directory), Path(output)
    record_path = directory/'capture.json'
    if not record_path.is_file():
        record_path = directory/'capture.partial.json'
    record = json.loads(record_path.read_text(encoding='utf-8'))
    if record.get('source') != 'UFACTORY_DOCKER_VIRTUAL_FEEDBACK' or record.get('environment') != 'docker_virtual':
        raise ValueError('Only explicitly identified Docker feedback is accepted here')
    plan = json.loads((directory/'plan.json').read_text(encoding='utf-8'))
    diagnostic = json.loads((directory/'diagnostic.json').read_text(encoding='utf-8'))
    if record['command_sha256'] != plan['command_sha256'] or command_digest(plan) != plan['command_sha256']:
        raise ValueError('Measured Docker feedback and audited command plan differ')
    (_, curve), identity = load_geometry()
    if plan['reference'] != identity:
        raise ValueError('The capture must belong to the current selected swing')
    output.mkdir(parents=True, exist_ok=False)
    from scripts.audit_studio_trial import audit
    audit_result = audit(record, plan, diagnostic['configuration'])
    audit_result.update(source='UFACTORY_DOCKER_VIRTUAL_OFFLINE_AUDIT', physical_motion=False)
    write_new(output/'audit.json', audit_result)
    t, q = np.asarray(record['t_s']), np.asarray(record['q_rad'])
    if len(t) < 3 or q.shape != (len(t), 6) or not np.isfinite(q).all() or np.any(np.diff(t) <= 0):
        raise ValueError('At least three finite, increasing measured samples are required')
    points = np.asarray([plan['address_rad'], *[r['target_rad'] for r in plan['commands']]])
    distance, progress = project_trace(q, points)
    source_times = np.r_[0., [r['source_time_s'] for r in plan['commands']]]
    phase_s = np.interp(progress, np.linspace(0., 1., len(points)), source_times)
    duration = plan['target_swing_duration_s']
    ref_t = np.clip(t, 0., duration)/duration*curve.duration
    phase_t = phase_s/duration*curve.duration
    q_time, q_phase = curve.at(ref_t), curve.at(phase_t)
    kin = Kinematics('mjcf')
    poses = np.array([kin.fk(row) for row in q])
    error_time = np.array([pose_error(a, kin.fk(b)) for a, b in zip(poses, q_time)])
    error_phase = np.array([pose_error(a, kin.fk(b)) for a, b in zip(poses, q_phase)])
    with np.load(LAB.parent/'research/archive/geometric-construction/motion.npz') as saved:
        mj_t, mj_q, mj_qd, mj_qref = (saved[k].copy() for k in ('t', 'q', 'qd', 'q_ref'))
        mj_error = saved['tcp_error'].copy()
    if not np.allclose(curve.at(mj_t), mj_qref, atol=1e-12, rtol=0):
        raise ValueError('Saved MuJoCo evidence differs from the selected mathematical reference')
    mj_phase = np.column_stack([np.interp(phase_t, mj_t, mj_q[:, j]) for j in range(6)])
    mj_poses = np.array([kin.fk(row) for row in mj_q])
    ref_poses = np.array([kin.fk(row) for row in mj_qref])
    mj_vel = np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a, b in zip(mj_q, mj_qd)])
    dt = np.diff(t)
    velocity = np.diff(q, axis=0)/dt[:, None]
    host_tcp_velocity = np.linalg.norm(np.diff(poses[:, :3, 3], axis=0)/dt[:, None], axis=1)
    events = [json.loads(line) for line in (directory/'swing.jsonl').read_text(encoding='utf-8').splitlines() if line]
    feedback = [r for r in events if r.get('outcome') == 'studio_native_feedback']
    speeds = [r for r in feedback if r.get('controller_speed_report_available')]
    reference_audit = plan['reference_audit']
    result = dict(source='THREE_ENVIRONMENT_COMPARISON', reference=identity,
        input_sha256=hashlib.sha256(record_path.read_bytes()).hexdigest(),
        hardware_qualified=False, physical_motion=False, dynamics_reruns=0,
        mathematical=dict(source='SELECTED_MATHEMATICAL_REFERENCE', duration_s=curve.duration,
            controller_scaled_duration_s=duration,
            scaled_peak_joint_speed_rad_s=reference_audit['max_joint_speed_rad_s'],
            scaled_peak_tcp_speed_m_s=reference_audit['max_tcp_speed_m_s']),
        mujoco=dict(source='SAVED_MUJOCO_SIMULATION_ONLY', duration_s=float(mj_t[-1]),
            samples=len(mj_t), peak_joint_speed_rad_s=float(abs(mj_qd).max()),
            peak_tcp_speed_m_s=float(mj_vel.max()), tcp_tracking_error_mm=stats(mj_error*1000)),
        docker=dict(source=record['source'], capture_complete=record['capture_complete'], samples=len(t),
            observed_duration_s=float(t[-1]), reference_duration_s=duration,
            observed_to_reference_duration_ratio=float(t[-1]/duration),
            time_aligned_position_error_mm=stats(np.linalg.norm(error_time[:, :3], axis=1)*1000),
            time_aligned_orientation_error_deg=stats(np.rad2deg(np.linalg.norm(error_time[:, 3:], axis=1))),
            phase_aligned_position_error_mm=stats(np.linalg.norm(error_phase[:, :3], axis=1)*1000),
            phase_aligned_orientation_error_deg=stats(np.rad2deg(np.linalg.norm(error_phase[:, 3:], axis=1))),
            joint_polyline_distance_rad=stats(distance),
            phase_aligned_mujoco_joint_difference_rad=stats(np.max(abs(q-mj_phase), axis=1)),
            finite_difference_peak_joint_speed_rad_s=float(abs(velocity).max()),
            finite_difference_peak_tcp_speed_m_s=float(host_tcp_velocity.max()),
            capture_timestamp_basis=record['timestamp_basis'],
            reported_peak_joint_speed_rad_s=max((abs(v) for row in speeds for v in row['reported_joint_speed_rad_s']), default=None),
            reported_peak_tcp_speed_m_s=max((row['reported_tcp_speed_m_s'] for row in speeds), default=None),
            maximum_sample_gap_s=float(dt.max()),
            fault_feedback_count=sum(bool(r['error_code'] or r['warning_code']) for r in feedback)),
        reference_plan=reference_plan_comparison(plan),
        audit_failed_checks=audit_result['failed_checks'],
        maximum_selected_curve_joint_error_rad=float(abs(q-q_phase).max()),
        selected_curve_tube_passed=bool(abs(q-q_phase).max() <= .01),
        limitations=['Controller source_time_s is reference metadata, not a commanded arrival time.',
                     'Phase alignment removes timing differences; it cannot validate the time law.',
                     'Saved MuJoCo uses 11.85 s; the controller reference uses 25 s.',
                     'Cartesian Docker positions use independent FK of measured joints, not external metrology.',
                     'Position derivatives and asynchronous speed reports can disagree; controller target spikes remain visible.',
                     'Docker firmware/timing and this evidence do not qualify a physical controller.'])
    write_new(output/'comparison.json', result)
    if record.get('target_qd_rad_s') is not None:
        reported_v = np.asarray(record['target_qd_rad_s'])
        reported_a = np.asarray(record['target_qdd_rad_s2'])
        raw = record['raw_controller_telemetry']
        model_tcp_v = np.array([np.linalg.norm(kin.jacobian(a)[:3]@v) for a, v in zip(q, reported_v)])
        interior = (progress >= .05) & (progress <= .95)
        info = dict(source=record['source'], joint_quantity=record['joint_quantity'],
                    timestamp_basis=record['timestamp_basis'], samples=len(t),
                    command_profile=plan.get('command_profile', 'reference'),
                    commands=len(plan['commands']), measured_controller_duration_s=float(t[-1]),
                    host_duration_s=float(raw[-1]['host_receive_perf_counter_s']-raw[0]['host_receive_perf_counter_s']),
                    maximum_controller_sample_gap_s=float(np.diff(t).max()),
                    maximum_target_joint_speed_rad_s=float(abs(reported_v).max()),
                    maximum_target_joint_acceleration_rad_s2=float(abs(reported_a).max()),
                    maximum_model_tcp_speed_m_s=float(model_tcp_v.max()),
                    minimum_interior_target_joint_speed_norm_rad_s=float(np.linalg.norm(reported_v[interior], axis=1).min()),
                    intermediate_standby_reports=sum(r['state'] == 2 for r, keep in zip(raw, interior) if keep),
                    phase_aligned_position_error_mm=result['docker']['phase_aligned_position_error_mm'],
                    physical_motion=False, hardware_qualified=False,
                    limitation='Controller target telemetry validates native interpolation in simulation; actual motor feedback is retained separately and is not inferred from targets.')
        write_new(output/'controller-clock-metrics.json', info)
    with (output/'samples.csv').open('x', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['source', 'capture_time_s', 'projected_reference_time_s', 'path_distance_rad',
                         'time_position_error_mm', 'phase_position_error_mm', *[f'q{j+1}_rad' for j in range(6)]])
        for i in range(len(t)):
            writer.writerow([record['source'], t[i], phase_s[i], distance[i],
                             np.linalg.norm(error_time[i, :3])*1000, np.linalg.norm(error_phase[i, :3])*1000, *q[i]])
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig = Figure(figsize=(11, 9), layout='constrained')
    FigureCanvasAgg(fig)
    axes = fig.subplots(3, 2)
    axes[0, 0].plot(t, phase_s, label='Measured Docker path progress')
    axes[0, 0].plot(t, np.clip(t, 0, duration), '--', label='25 s time reference')
    axes[0, 0].set(xlabel='Host elapsed time (s)', ylabel='Reference time reached (s)')
    axes[0, 0].legend()
    axes[0, 1].plot(t, np.linalg.norm(error_time[:, :3], axis=1)*1000, label='Time aligned')
    axes[0, 1].plot(t, np.linalg.norm(error_phase[:, :3], axis=1)*1000, label='Path phase aligned')
    axes[0, 1].set(xlabel='Host elapsed time (s)', ylabel='Reconstructed TCP error (mm)')
    axes[0, 1].legend()
    axes[1, 0].plot(mj_t/curve.duration, mj_error*1000, label='Saved MuJoCo tracking')
    axes[1, 0].plot(phase_s/duration, np.linalg.norm(error_phase[:, :3], axis=1)*1000, label='Docker path error')
    axes[1, 0].set(xlabel='Normalized reference phase', ylabel='TCP error (mm)')
    axes[1, 0].legend()
    axes[1, 1].plot(t[:-1], host_tcp_velocity, label='Docker, position finite differences')
    axes[1, 1].plot(mj_t, mj_vel, label='MuJoCo at 11.85 s')
    axes[1, 1].set(xlabel='Elapsed time (s)', ylabel='Model TCP speed (m/s)')
    axes[1, 1].legend()
    axes[2, 0].plot(t, distance*1000)
    axes[2, 0].set(xlabel='Host elapsed time (s)', ylabel='Joint path deviation (mrad)')
    axes[2, 1].plot(t[1:], dt*1000)
    axes[2, 1].axhline(20, color='red', linestyle='--')
    axes[2, 1].set(xlabel='Host elapsed time (s)', ylabel='Sample gap (ms)')
    fig.suptitle('Selected reference / saved MuJoCo / actual Docker feedback')
    for ax in axes.flat:
        if ax.get_xlabel() == 'Host elapsed time (s)':
            ax.set_xlabel('Elapsed time in capture clock (s)')
    fig.savefig(output/'comparison.png', dpi=160)
    path = Figure(figsize=(9, 7), layout='constrained')
    FigureCanvasAgg(path)
    ax = path.add_subplot(111, projection='3d')
    for positions, label in ((ref_poses, 'Mathematical reference'), (mj_poses, 'Saved MuJoCo'), (poses, 'Docker feedback FK')):
        xyz = positions[:, :3, 3]*1000
        ax.plot(*xyz.T, label=label)
    ax.set(xlabel='x (mm)', ylabel='y (mm)', zlabel='z (mm)')
    ax.legend()
    path.savefig(output/'paths.png', dpi=160)
    tex = ['% Sources remain separate; capture clock identified in comparison.json; no physical qualification.',
           '\\begin{tabular}{lrr}', 'Source & Duration (s) & Peak joint speed (rad/s) \\\\', '\\hline',
           f'Mathematical controller reference & {duration:.3f} & {reference_audit["max_joint_speed_rad_s"]:.6f} \\\\',
           f'Saved MuJoCo & {mj_t[-1]:.3f} & {abs(mj_qd).max():.6f} \\\\',
           f'Docker controller capture & {t[-1]:.3f} & {abs(velocity).max():.6f} \\\\', '\\end{tabular}']
    (output/'comparison.tex').write_text('\n'.join(tex)+'\n', encoding='utf-8')
    return result
