"""Offline refinement of accepted preview B; frozen and live plans stay unchanged."""
from dataclasses import asdict
import numpy as np
from .fluidity_preview import build_comparison, Continuous, PreviewLimits
from .kinematics import Kinematics, scaled_singular_values


def build_variants():
    swing, _, baseline = build_comparison(25.)
    points = baseline.points.copy()
    # Reduce forearm/tool roll. Keep the negative wrist-bend branch and
    # preserve the original address and passage; do not flip the wrist.
    points[:, 3] *= .3
    points[:, 5] *= .3
    u = np.clip((baseline.times-baseline.times[8])
                /(baseline.duration-baseline.times[8]), 0., 1.)
    weight = u**3*(10-15*u+6*u*u)
    finish = np.deg2rad([150., 5., 105., 7.5, -48., 6.6])
    points += weight[:, None]*(finish-points[-1])
    # Allocate time by phase rather than uniformly speeding the entire path.
    # The extended follow-through travels farther than B's 105-degree finish.
    times = np.interp(baseline.times,
        [0., baseline.times[4], baseline.times[8], baseline.duration],
        [0., 11.8, 16.75, 25.6])
    current_limits = Continuous(times, points)
    faster_study = Continuous(times*.8, points)
    return swing, [
        dict(name='B', label='B - aceite | 25.00s', plan=baseline,
             limits=PreviewLimits(), physical_speed_limits_changed=False),
        dict(name='C', label='C - pulso/final | limites atuais | 25.60s', plan=current_limits,
             limits=PreviewLimits(), physical_speed_limits_changed=False),
        dict(name='D', label='D - mais rapido | SO SIMULACAO | 20.48s', plan=faster_study,
             limits=PreviewLimits(joint_speed=.85, tcp_speed=.32),
             physical_speed_limits_changed=True)]


def motion_metrics(plan):
    kin = Kinematics('mjcf')
    times = np.linspace(0., plan.duration, 1201)
    q, qd = plan.at(times), plan.at(times, 1)
    speed = np.array([np.linalg.norm(kin.jacobian(qi)[:3]@vi) for qi, vi in zip(q, qd)])
    forward = np.array([np.cos(.2), np.sin(.2), 0.])
    finish = kin.fk(q[-1])[:3, 3]
    travel = np.sum(abs(np.diff(q, axis=0)), axis=0)
    phases = getattr(plan, 'phase_indices', dict(top=4, passage=8, exit=9))
    top, passage = plan.times[phases['top']], plan.times[phases['passage']]
    back_peak = float(speed[times <= top].max())
    down_peak = float(speed[(times >= top) & (times <= passage)].max())
    sigma = min(scaled_singular_values(kin.jacobian(qi))[-1] for qi in q[::4])
    return dict(duration_s=plan.duration, top_time_s=float(top), passage_time_s=float(passage),
        downswing_duration_s=float(passage-top),
        backswing_peak_tcp_m_s=back_peak, downswing_peak_tcp_m_s=down_peak,
        downswing_to_backswing_speed_ratio=down_peak/back_peak,
        finish_joints_deg=np.rad2deg(q[-1]).tolist(), finish_tcp_m=finish.tolist(),
        finish_behind_address_plane_m=float(-finish@forward),
        finish_behind_definition='Negative projection onto the horizontal address direction from the robot base; no physical human head is modelled.',
        wrist_roll_J4_J6_total_travel_deg=float(np.rad2deg(travel[[3, 5]].sum())),
        all_joint_travel_deg=np.rad2deg(travel).tolist(),
        minimum_scaled_singular_value=float(sigma),
        intended_controller_mode=0, hardware_ready=False,
        transfer_scope='Six-axis targets fit joint limits. Native queued blending, its actual path/timing and the approach still require controller validation. No Windows servo streaming is enabled.')


def specification(case):
    return dict(name=case['name'], label=case['label'],
                times_s=case['plan'].times.tolist(),
                joint_points_deg=np.rad2deg(case['plan'].points).tolist(),
                offline_limits=asdict(case['limits']),
                requires_new_physical_speed_review=case['physical_speed_limits_changed'],
                hardware_ready=False)
