"""Offline quarter-turn of the gripper face and a lower, folded follow-through.

The quarter-turn is defined about local tool Z (J6), not a base Euler angle.
Its exact value is an authored task requirement, not a measured human angle.
"""
import numpy as np
from .fluidity_preview import PreviewLimits
from .golf_release import build_release_variants, HEAD_REFERENCE
from .kinematics import Kinematics, so3_log


def transition(t, start, end, derivative=0):
    """Quintic step with zero velocity/acceleration at both boundaries."""
    if derivative not in range(4):
        raise ValueError('Use derivatives 0..3')
    t = np.asarray(t)
    u = np.clip((t-start)/(end-start), 0., 1.)
    coefficients = ((0, 0, 0, 10, -15, 6), (0, 0, 30, -60, 30),
                    (0, 60, -180, 120), (60, -360, 360))
    value = np.polynomial.polynomial.polyval(u, coefficients[derivative])/(end-start)**derivative
    if derivative:
        value = np.where((t > start) & (t < end), value, 0.)
    return value


class ClubfacePlan:
    """Analytic C2 offsets; exact quarter-turn throughout downswing and exit.

    Adding offsets to the evaluated curve avoids a global spline refit moving
    the ball-region position or introducing small unintended roll ripples.
    """
    def __init__(self, source, time_scale=1.):
        self.source = source
        self.time_scale = time_scale
        self.times = source.times*time_scale
        self.duration = source.duration*time_scale
        self.top_time = float(self.times[4])
        self.fold_time = float(self.times[9])
        self.roll = np.deg2rad(-90.)
        self.finish = np.deg2rad([215., -42., 65., 155., -39., 10.])
        self.fold_delta = np.r_[self.finish[:5]-source.points[-1, :5], 0.]
        self.points = self.at(self.times)

    def at(self, t, derivative=0):
        t = np.asarray(t)
        result = self.source.at(t/self.time_scale, derivative)/self.time_scale**derivative
        result = np.array(result, copy=True)
        result[..., 5] += self.roll*transition(t, 0., self.top_time, derivative)
        result += transition(t, self.fold_time, self.duration, derivative)[..., None]*self.fold_delta
        return result


def build_clubface_variants():
    swing, previous = build_release_variants()
    source = previous[1]['plan']
    return swing, [previous[2],
        dict(name='G', label='G - garra 90 deg + final dobrado | 26.50s',
             plan=ClubfacePlan(source), limits=PreviewLimits(),
             physical_speed_limits_changed=False),
        dict(name='H', label='H - garra 90 deg + final dobrado | SIM | 21.73s',
             plan=ClubfacePlan(source, .82),
             limits=PreviewLimits(joint_speed=.85, tcp_speed=.32),
             physical_speed_limits_changed=True)]


def elbow_angle(state):
    upper = state.origins[2]-state.origins[0]
    forearm = state.origins[3]-state.origins[2]
    cosine = upper@forearm/(np.linalg.norm(upper)*np.linalg.norm(forearm))
    return float(np.rad2deg(np.arccos(np.clip(cosine, -1., 1.))))


def clubface_metrics(plan):
    kin = Kinematics('mjcf')
    sample = np.linspace(plan.top_time, plan.fold_time, 301)
    old = kin.fk(plan.source.at(plan.source.times[8]))
    actual = kin.fk(plan.at(plan.times[8]))
    relative = old[:3, :3].T@actual[:3, :3]
    roll_error = []
    position_error = []
    from .kinematics import rz
    for t in sample:
        a = kin.fk(plan.source.at(t/plan.time_scale))
        b = kin.fk(plan.at(t))
        roll_error.append(np.linalg.norm(so3_log((a[:3, :3]@rz(plan.roll)).T@b[:3, :3])))
        position_error.append(np.linalg.norm(a[:3, 3]-b[:3, 3]))
    before = kin.state(plan.source.at(plan.source.duration))
    after = kin.state(plan.at(plan.duration))
    forward = np.array([np.cos(.2), np.sin(.2), 0.])
    return dict(roll_axis='Local tool Z / J6; negative quarter-turn, not base yaw',
        requested_roll_offset_deg=-90.,
        passage_relative_rotation_vector_deg=np.rad2deg(so3_log(relative)).tolist(),
        downswing_max_orientation_target_error_deg=float(np.rad2deg(max(roll_error))),
        downswing_max_tcp_position_change_m=float(max(position_error)),
        finish_elbow_height_before_m=float(before.origins[2, 2]),
        finish_elbow_height_after_m=float(after.origins[2, 2]),
        finish_elbow_bend_before_deg=elbow_angle(before),
        finish_elbow_bend_after_deg=elbow_angle(after),
        finish_tcp_m=after.tcp[:3, 3].tolist(),
        finish_behind_head_plane_m=float(-(after.tcp[:3, 3]-HEAD_REFERENCE)@forward),
        finish_roll_offset_deg=float(np.rad2deg(plan.at(plan.duration)[5]-plan.source.points[-1, 5])),
        scope='Authored robot gesture inspired by instruction, not an anatomical reconstruction or hardware qualification.')
