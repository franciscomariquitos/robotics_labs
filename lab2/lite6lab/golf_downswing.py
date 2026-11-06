"""Progressive downswing roll and forearm-led finish; offline authored motion."""
import numpy as np
from scipy.interpolate import BPoly
from .golf_clubface import build_clubface_variants, transition
from .golf_release import HEAD_REFERENCE
from .fluidity_preview import Continuous, PreviewLimits
from .kinematics import Kinematics, rz, so3_log


class DownswingPlan:
    """C2 joint curve with an additional quarter-turn made during descent.

    H's first photographed pose (t=6s), top and passage positions are retained.
    The two nearly identical top knots are removed to avoid a slow shelf.
    Finish points distribute the wrap to J3-J6 rather than continuing J1.
    """
    phase_indices = dict(top=4, passage=6, exit=7)

    def __init__(self, previous, time_scale=1.):
        self.previous = previous
        self.time_scale = float(time_scale)
        self.times = np.array([0., 2.00153672, 4.00307344, 6., 7.5, 10.6,
                               13.7, 15.2, 18.7, 20.2, 22.4])*time_scale
        points = previous.points[[0, 1, 2, 3, 4, 7, 8, 9, 10, 11, 12]].copy()
        points[3] = previous.at(6.)
        # Neutral J6 here retains the old orientation; the progressive roll
        # below adds -90 degrees only between the top and the passage.
        points[7:] = np.deg2rad([
            [45, 12, 30, 55, -35, -135],
            [110, -10, 68, 155, -35, -20],
            [124, -20, 72, 205, -35, 10],
            [128, -27, 73, 225, -40, 10]])
        self.neutral = Continuous(self.times, points)
        # Start and settle with zero acceleration as well as zero speed. A
        # clamped cubic's nonzero initial acceleration excites the model servo.
        zero = np.zeros(6)
        a, b = self.times[0], self.times[1]
        self.start = BPoly.from_derivatives([a, b],
            [[points[0], zero, zero],
             [points[1], self.neutral.at(b, 1), self.neutral.at(b, 2)]])
        a, b = self.times[-2], self.times[-1]
        self.settle = BPoly.from_derivatives([a, b],
            [[points[-2], self.neutral.at(a, 1), self.neutral.at(a, 2)],
             [points[-1], zero, zero]])
        self.duration = float(self.times[-1])
        self.top_time = float(self.times[4])
        self.passage_time = float(self.times[6])
        self.points = self.at(self.times)

    def roll_offset(self, t, derivative=0):
        return -np.pi/2*transition(t, self.top_time, self.passage_time, derivative)

    def at(self, t, derivative=0):
        t = np.asarray(t)
        result = np.array(self.neutral.at(t, derivative), copy=True)
        result = np.where((t <= self.times[1])[..., None], self.start(t, nu=derivative), result)
        result = np.where((t >= self.times[-2])[..., None], self.settle(t, nu=derivative), result)
        result[..., 5] += self.roll_offset(t, derivative)
        return result


def build_downswing_variants():
    swing, earlier = build_clubface_variants()
    previous = dict(earlier[-1], label='H - anterior | 21.73s')
    old = previous['plan']
    return swing, [previous,
        dict(name='I', label='I - torcao na descida + menos base | 28.00s',
             plan=DownswingPlan(old, 1.25), limits=PreviewLimits(),
             physical_speed_limits_changed=False),
        dict(name='J', label='J - torcao na descida + menos base | SIM | 23.74s',
             plan=DownswingPlan(old, 1.06), limits=PreviewLimits(joint_speed=.85, tcp_speed=.32),
             physical_speed_limits_changed=True)]


def downswing_metrics(plan):
    kin = Kinematics('mjcf')
    old = plan.previous
    t = np.linspace(plan.top_time, plan.passage_time, 801)
    q, v = plan.at(t), plan.at(t, 1)
    speed = np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a, b in zip(q, v)])
    old_t = np.linspace(old.top_time, old.times[8], 801)
    old_speed = np.array([np.linalg.norm(kin.jacobian(a)[:3]@b)
        for a, b in zip(old.at(old_t), old.at(old_t, 1))])
    finish_t = np.linspace(plan.passage_time, plan.duration, 1001)
    finish_q = plan.at(finish_t)
    old_finish_q = old.at(np.linspace(old.times[8], old.duration, 1001))
    end = kin.fk(plan.at(plan.duration))
    before = kin.fk(old.points[8])
    passage = kin.fk(plan.points[6])
    target = before[:3, :3]@rz(-np.pi/2)
    def slow_fraction(values):
        # Trapezoidal occupancy: no extra full time-step for either endpoint.
        return float(np.trapezoid((values < .03).astype(float), dx=1/(len(values)-1)))
    return dict(additional_roll_top_deg=float(np.rad2deg(plan.roll_offset(plan.top_time))),
        additional_roll_passage_deg=float(np.rad2deg(plan.roll_offset(plan.passage_time))),
        additional_roll_midpoint_deg=float(np.rad2deg(plan.roll_offset((plan.top_time+plan.passage_time)/2))),
        roll_definition='Additional negative local-Z roll relative to H; applied during downswing, held through finish.',
        first_photo_pose_error_rad=float(abs(plan.at(6.*plan.time_scale)-old.at(6.)).max()),
        top_pose_error_rad=float(abs(plan.points[4]-old.points[4]).max()),
        passage_tcp_position_change_m=float(np.linalg.norm(passage[:3, 3]-before[:3, 3])),
        passage_orientation_target_error_deg=float(np.rad2deg(np.linalg.norm(so3_log(target.T@passage[:3, :3])))),
        downswing_slow_tcp_fraction=slow_fraction(speed),
        previous_downswing_slow_tcp_fraction=slow_fraction(old_speed),
        slow_tcp_threshold_m_s=.03,
        minimum_downswing_tcp_speed_m_s=float(speed.min()),
        finish_base_deg=float(np.rad2deg(finish_q[-1, 0])),
        previous_finish_base_deg=float(np.rad2deg(old_finish_q[-1, 0])),
        max_base_after_passage_deg=float(np.rad2deg(finish_q[:, 0].max())),
        after_passage_joint_travel_deg=np.rad2deg(abs(np.diff(finish_q, axis=0)).sum(axis=0)).tolist(),
        previous_after_passage_joint_travel_deg=np.rad2deg(abs(np.diff(old_finish_q, axis=0)).sum(axis=0)).tolist(),
        finish_tcp_m=end[:3, 3].tolist(), head_reference_m=HEAD_REFERENCE.tolist(),
        scope='Finite offline samples; visually authored gesture, not motion capture or a qualified controller path.')
