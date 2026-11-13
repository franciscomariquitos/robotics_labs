"""Construct and time-parameterize the selected Lite 6 golf-swing trajectory.

Builds a continuous joint-space trajectory from predefined poses, refines the
ball passage and follow-through, and coordinates the motion of all six joints.
Applies time reparameterization to control the swing speed while preserving
the geometric path. Provides joint positions, velocities, accelerations and
jerk for subsequent validation and execution. SI units.
"""
from core.kinematics import Kinematics, LAB, LIMITS
from scipy.interpolate import BPoly
from scipy.interpolate import CubicSpline
from types import SimpleNamespace
import copy
import hashlib
import json
import numpy as np

# Path to the selected swing configuration and reference data.
DATA = LAB / "data"

# Final time law: evaluate the same geometric path through a strictly increasing clock.
class RetimedPath:
    """t(s) is the integral of a positive C2 cubic slowness p(s)=dt/ds."""

    # Build t(s) by integrating the positive slowness dt/ds.
    def __init__(self, path, nodes, slowness):
        self.path = path
        self.slowness = CubicSpline(nodes, slowness, bc_type="natural")
        self.clock = self.slowness.antiderivative()
        self.origin = float(self.clock(0.0))
        self.duration = float(self.clock(path.duration) - self.origin)
        self.times = self.clock(path.times) - self.origin
        # Sample the clock to initialize numerical inversion and reject time reversal.
        self.inverse_s = np.linspace(0.0, path.duration, 4097)
        self.inverse_t = self.clock(self.inverse_s) - self.origin
        if np.any(np.diff(self.inverse_t) <= 0):
            raise ValueError("Nonmonotonic time change")
        critical = self.slowness.derivative().roots(extrapolate=False)
        candidates = np.r_[nodes, critical]
        if np.min(self.slowness(candidates)) <= 0:
            raise ValueError("Slowness must be positive everywhere")

    # Invert t(s) using interpolation followed by four Newton corrections.
    def parameter_at(self, t):
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all() or np.any(t < -1e-10) or np.any(t > self.duration + 1e-10):
            raise ValueError("Time outside retimed path")
        t = np.clip(t, 0.0, self.duration)
        s = np.interp(t, self.inverse_t, self.inverse_s)
        for _ in range(4):
            s = np.clip(
                s - (self.clock(s) - self.origin - t) / self.slowness(s), 0.0, self.path.duration
            )
        return s

    # Apply the chain rule to compute q, qdot, qddot or jerk after retiming.
    def at_parameter(self, s, derivative=0):
        if derivative == 0:
            return self.path.at(s)
        p = self.slowness(s)[..., None]
        a, b = (self.path.at(s, 1), self.path.at(s, 2))
        if derivative == 1:
            return a / p
        dp = self.slowness(s, 1)[..., None]
        if derivative == 2:
            return b / p**2 - a * dp / p**3
        if derivative == 3:
            ddp = self.slowness(s, 2)[..., None]
            return (
                self.path.at(s, 3) / p**3
                - 3 * b * dp / p**4
                - a * ddp / p**4
                + 3 * a * dp**2 / p**5
            )
        raise ValueError("Use derivatives 0..3")

    # Evaluate the final trajectory at physical time t.
    def at(self, t, derivative=0):
        return self.at_parameter(self.parameter_at(t), derivative)


# Cubic joint interpolation with zero endpoint velocity.
class Continuous:

    # Interpolate six joint angles with zero velocity at both endpoints.
    def __init__(self, times, points):
        self.times = np.asarray(times)
        self.points = np.asarray(points)
        self.duration = float(times[-1])
        self.spline = CubicSpline(
            times, points, axis=0, bc_type=((1, np.zeros(6)), (1, np.zeros(6)))
        )

    def at(self, t, derivative=0):
        return self.spline(t, nu=derivative)


# Extend the follow-through while retaining the authored ball passage.
class ContinuousFollowThrough:
    """Carry the arm left through the old stop and settle every joint at the end.

    The ball pose and +90-degree downswing remain authored. J6 rolls continuously
    after the ball instead of stopping before the other five axes finish. Its
    intermediate knot has nonzero velocity; it is not a rest waypoint."""

    def __init__(
        self,
        path,
        finish_deg=(208.0, -55.0, -55.0, 130.0),
        base_delta_deg=18.0,
        shoulder_delta_deg=-8.0,
        start_s=16.0,
        roll_bridge_deg=102.0,
        roll_bridge_speed_deg_s=4.0,
        elbow_arc_deg=0.0,
        shoulder_arc_deg=0.0,
    ):
        self.path = path
        self.duration = float(path.duration)
        self.phase_indices = path.phase_indices.copy()
        self.start_s = float(path.times[self.phase_indices["exit"]] if start_s is None else start_s)
        self.ball_time = float(path.ball_time)
        self.roll_bridge_s = float(path.brake_start)
        self.old_cutoff_s = float(path.anchor)
        self.anchor = self.start_s
        values = np.r_[
            finish_deg,
            base_delta_deg,
            shoulder_delta_deg,
            self.start_s,
            roll_bridge_deg,
            roll_bridge_speed_deg_s,
            elbow_arc_deg,
            shoulder_arc_deg,
        ]
        if (
            np.asarray(finish_deg).shape != (4,)
            or not np.isfinite(values).all()
            or (not self.ball_time < self.start_s < self.roll_bridge_s < self.duration)
            or (roll_bridge_speed_deg_s <= 0)
        ):
            raise ValueError("Invalid continuous finish or timing")
        # Define the final joint configuration and preserve a 5-degree joint margin.
        target = path.at(self.old_cutoff_s).copy()
        target[0] += np.deg2rad(base_delta_deg)
        target[1] += np.deg2rad(shoulder_delta_deg)
        target[2:] = np.deg2rad(finish_deg)
        if np.any(target < LIMITS[:, 0] + np.deg2rad(5)) or np.any(
            target > LIMITS[:, 1] - np.deg2rad(5)
        ):
            raise ValueError("Finish outside joint margin")
        self.target = target
        # Use a degree-nine Bezier polynomial to join the first five joints smoothly.
        span, degree = (self.duration - self.start_s, 9)
        p, v, a = [path.at(self.start_s, d)[:5] for d in range(3)]
        coefficients = np.empty((degree + 1, 5))
        coefficients[0] = p
        coefficients[1] = p + span * v / degree
        coefficients[2] = p + 2 * span * v / degree + span**2 * a / (degree * (degree - 1))
        for index in range(3, degree - 2):
            fraction = (index - 2) / (degree - 4)
            coefficients[index] = coefficients[2] + fraction * (target[:5] - coefficients[2])
        coefficients[-3:] = target[:5]
        coefficients[3:-3, 2] += np.deg2rad(elbow_arc_deg) / (420.0 / 512.0)
        coefficients[3:-3, 1] += np.deg2rad(shoulder_arc_deg) / (420.0 / 512.0)
        # Construct a separate continuous wrist-roll polynomial for J6.
        self.arm = BPoly(coefficients[:, None, :], [self.start_s, self.duration])
        self.roll = BPoly.from_derivatives(
            [self.ball_time, self.roll_bridge_s, self.duration],
            [
                [path.at(self.ball_time, d)[5] for d in range(3)],
                [np.deg2rad(roll_bridge_deg), np.deg2rad(roll_bridge_speed_deg_s), 0.0],
                [target[5], 0.0, 0.0],
            ],
        )
        self.times = np.array(path.times, copy=True)
        self.points = self.at(self.times)

    # Switch to the extended finish only after its respective start point.
    def at(self, t, derivative=0):
        if derivative not in range(4):
            raise ValueError("Use derivatives 0..3")
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all():
            raise ValueError("Times must be finite")
        result = np.array(self.path.at(t, derivative), copy=True)
        result[..., :5] = np.where(
            (t >= self.start_s)[..., None],
            self.arm(np.clip(t, self.start_s, self.duration), nu=derivative),
            result[..., :5],
        )
        result[..., 5] = np.where(
            t >= self.ball_time,
            self.roll(np.clip(t, self.ball_time, self.duration), nu=derivative),
            result[..., 5],
        )
        if derivative:
            result = np.where((t >= self.duration)[..., None], 0.0, result)
        return result


# Coordinate wrist rotation after phase timing has been applied.
class CoordinatedRoll:
    """Keep the top/ball/final angles and join them with continuous PVA.

    Construct this *after* the path clock: accelerating a low-translation part
    of the path must not concentrate the whole wrist release into that part.
    The incoming top velocity/acceleration are preserved. The ball is a moving
    crossing and only the terminal pose is at rest."""

    def __init__(self, path, passage_speed_deg_s=15.0):
        self.path = path
        self.duration = float(path.duration)
        self.phase_indices = path.phase_indices.copy()
        self.times = np.array(path.times, copy=True)
        self.top = float(self.times[self.phase_indices["top"]])
        self.ball_time = float(self.times[self.phase_indices["passage"]])
        speed = float(np.deg2rad(passage_speed_deg_s))
        if (
            not np.isfinite(speed)
            or speed <= 0
            or (not 0 < self.top < self.ball_time < self.duration)
        ):
            raise ValueError("Positive finite roll speed and ordered phases required")
        # Prescribe wrist position, velocity and acceleration at top, ball and finish.
        self.roll = BPoly.from_derivatives(
            [self.top, self.ball_time, self.duration],
            [
                [path.at(self.top, d)[5] for d in range(3)],
                [path.at(self.ball_time)[5], speed, 0.0],
                [path.at(self.duration)[5], 0.0, 0.0],
            ],
        )
        # Reject wrist profiles that reverse their rotation.
        probe = np.linspace(self.top, self.duration, 4001)
        if self.roll(probe, nu=1).min() < -1e-09:
            raise ValueError("Roll timing reverses before reaching the finish")
        for name in ["anchor", "core_time", "expected_core_tcp_speed"]:
            if hasattr(path, name):
                setattr(self, name, getattr(path, name))
        self.points = self.at(self.times)

    # Replace J6 only after the top; keep all other joints unchanged.
    def at(self, t, derivative=0):
        if derivative not in range(4):
            raise ValueError("Use derivatives 0..3")
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all():
            raise ValueError("Times must be finite")
        result = np.array(self.path.at(t, derivative), copy=True)
        result[..., 5] = np.where(
            t >= self.top,
            self.roll(np.clip(t, self.top, self.duration), nu=derivative),
            result[..., 5],
        )
        if derivative:
            result = np.where((t >= self.duration)[..., None], 0.0, result)
        return result


# Validate finish settings, time ordering and joint margins.
def validate_controls(c):
    validate_profile(c["source_profile"])
    values = [
        c[k]
        for k in (
            "anchor_s",
            "brake_s",
            "duration_s",
            "end_j3_deg",
            "end_j4_deg",
            "post_wrist_turn_deg",
        )
    ]
    if not np.isfinite(values).all():
        raise ValueError("Os ajustes devem ser numeros finitos")
    if not 0 < c["brake_s"] < c["anchor_s"] < c["duration_s"] <= 60:
        raise ValueError("Tempos invalidos para travagem e final")
    if c["anchor_s"] > c["source_profile"]["duration_s"]:
        raise ValueError("A imagem tem de estar dentro do movimento de referencia")
    for index, key in [(2, "end_j3_deg"), (3, "end_j4_deg")]:
        lo, hi = np.rad2deg(LIMITS[index]) + np.array([5, -5])
        if not lo <= c[key] <= hi:
            raise ValueError(f"{key} fora do limite articular com margem")
    if not 10 <= c["post_wrist_turn_deg"] <= 40:
        raise ValueError("Rotacao da garra depois da bola: entre 10 e 40 graus")

# Build a polynomial segment from endpoint position/velocity/acceleration data.
def segment(start, end, first, last):
    return BPoly.from_derivatives([start, end], [first, last])

# Polynomial endpoint conditions determine the folded finish.
class LockedFinish:
    phase_indices = dict(top=4, passage=6, exit=7)

    # Modify the reference swing to obtain a controlled initial finish.
    def __init__(self, controls):
        validate_controls(controls)
        self.controls = copy.deepcopy(controls)
        self.source = TunedSwing(controls["source_profile"])
        self.phase_indices = self.source.phase_indices.copy()
        self.anchor = float(controls["anchor_s"])
        self.brake_start = self.anchor - float(controls["brake_s"])
        self.duration = float(controls["duration_s"])
        # Locate the transition to braking and the final anchor pose.
        self.anchor_q = self.source.at(self.anchor)
        self.brakes = {}
        # Brake J1, J2, J4 and J5 smoothly to the anchor configuration.
        for joint in [0, 1, 3, 4]:
            self.brakes[joint] = segment(
                self.brake_start,
                self.anchor,
                [self.source.at(self.brake_start, d)[joint] for d in range(3)],
                [self.anchor_q[joint], 0.0, 0.0],
            )
        # Continue J3 and J4 to their target finish angles.
        self.elbow = segment(
            self.anchor,
            self.duration,
            [self.source.at(self.anchor, d)[2] for d in range(3)],
            [np.deg2rad(controls["end_j3_deg"]), 0.0, 0.0],
        )
        self.forearm = segment(
            self.anchor,
            self.duration,
            [self.anchor_q[3], 0.0, 0.0],
            [np.deg2rad(controls["end_j4_deg"]), 0.0, 0.0],
        )
        # Set the ball passage time and build the post-ball J6 rotation.
        self.ball_time = float(self.source.times[self.phase_indices["passage"]])
        initial = [self.source.at(self.ball_time, d)[5] for d in range(3)]
        if initial[1] <= 0:
            raise ValueError("O pulso de referencia tem de rodar no sentido positivo na bola")
        turn = np.deg2rad(controls["post_wrist_turn_deg"])
        self.wrist_stop = self.ball_time + 2 * turn / initial[1]
        if self.wrist_stop > self.anchor:
            raise ValueError("A rotacao do pulso pedida so terminaria depois da imagem")
        self.wrist_end = initial[0] + turn
        self.wrist = segment(self.ball_time, self.wrist_stop, initial, [self.wrist_end, 0.0, 0.0])
        self.times = np.r_[
            self.source.times[:8], self.anchor, (self.anchor + self.duration) / 2, self.duration
        ]
        if self.brake_start < self.times[7]:
            raise ValueError("A travagem deve comecar depois da pose de saida")
        self.points = self.at(self.times)

    # Evaluate the original swing and substitute the modified finish segments.
    def at(self, t, derivative=0):
        t = np.asarray(t)
        result = np.array(self.source.at(np.minimum(t, self.anchor), derivative), copy=True)
        for joint, brake in self.brakes.items():
            result[..., joint] = np.where(
                t >= self.brake_start, brake(t, nu=derivative), result[..., joint]
            )
            if joint != 3:
                held = self.anchor_q[joint] if derivative == 0 else 0.0
                result[..., joint] = np.where(t >= self.anchor, held, result[..., joint])
        result[..., 2] = np.where(t >= self.anchor, self.elbow(t, nu=derivative), result[..., 2])
        result[..., 3] = np.where(t >= self.anchor, self.forearm(t, nu=derivative), result[..., 3])
        result[..., 5] = np.where(t >= self.ball_time, self.wrist(t, nu=derivative), result[..., 5])
        held_wrist = self.wrist_end if derivative == 0 else 0.0
        result[..., 5] = np.where(t >= self.wrist_stop, held_wrist, result[..., 5])
        return result

# Hermite segments join position, velocity and acceleration around passage.
# Smooth the Cartesian gripper passage using local position IK.
class SmoothedPassage:
    def __init__(
        self,
        path,
        start_s=9.0,
        ball_velocity=(-0.006, 0.09, 0.0),
        ball_acceleration=(0.0, 0.0, 0.035),
        end_s=None,
    ):
        end_s = path.brake_start if end_s is None else end_s
        start, end, ball = (float(start_s), float(end_s), float(path.ball_time))
        velocity = np.asarray(ball_velocity, dtype=float)
        acceleration = np.asarray(ball_acceleration, dtype=float)
        if (
            not np.isfinite([start, end, ball, path.duration]).all()
            or not 0 <= start < ball < end <= path.duration
            or velocity.shape != (3,)
            or (acceleration.shape != (3,))
            or (not np.isfinite(velocity).all())
            or (not np.isfinite(acceleration).all())
            or (np.linalg.norm(velocity) < 1e-08)
        ):
            raise ValueError("Invalid smoothing window or ball derivatives")
        self.path = path
        self.duration = float(path.duration)
        self.start_s, self.end_s = (start, end)
        self.ball_velocity, self.ball_acceleration = (velocity.copy(), acceleration.copy())
        self.phase_indices = path.phase_indices.copy()
        for name in ["anchor", "brake_start", "ball_time", "wrist_stop"]:
            if hasattr(path, name):
                setattr(self, name, float(getattr(path, name)))
        # Use the MJCF kinematics to preserve the gripper path during smoothing
        kin = Kinematics("mjcf")

        # Approximate the time derivative of the translational Jacobian
        def jacobian_rate(q, qd):
            h = 0.0001
            return (kin.jacobian(q + h * qd)[:3] - kin.jacobian(q - h * qd)[:3]) / (2 * h)

        # Compute Cartesian position, velocity and acceleration from joint PVA
        def cartesian_pva(t):
            q, qd, qdd = [path.at(t, d) for d in range(3)]
            jac = kin.jacobian(q)[:3]
            return [kin.fk(q)[:3, 3], jac @ qd, jac @ qdd + jacobian_rate(q, qd) @ qd]

        # Preserve the ball position while specifying passage velocity/acceleration
        ball_position = kin.fk(path.at(ball))[:3, 3]
        self.cartesian = BPoly.from_derivatives(
            [start, ball, end],
            [cartesian_pva(start), [ball_position, velocity, acceleration], cartesian_pva(end)],
        )
        # Sample the passage densely, including phase knots and ball crossing
        knots = np.asarray(path.times)
        knots = knots[(knots >= start) & (knots <= end)]
        grid = np.unique(
            np.r_[np.linspace(start, end, int(np.ceil((end - start) / 0.01)) + 1), knots, ball]
        )
        grid = grid[np.r_[True, np.diff(grid) > 1e-10]]
        original = path.at(grid)
        conditions, errors, singular_values = ([], [], [])
        seed = path.at(start)[:3].copy()
        solved = []
        # Solve position IK for J1-J3 using clipped Newton steps and singularity checks
        for i, t in enumerate(grid):
            q = original[i].copy()
            q[:3] = seed
            target = self.cartesian(t)
            for _ in range(15):
                error = target - kin.fk(q)[:3, 3]
                if np.linalg.norm(error) < 1e-11:
                    break
                jac = kin.jacobian(q)[:3, :3]
                if np.linalg.svd(jac, compute_uv=False)[-1] < 0.02:
                    raise ValueError("Position IK approaches a singular branch")
                q[:3] += np.clip(np.linalg.solve(jac, error), -0.2, 0.2)
            error_norm = np.linalg.norm(target - kin.fk(q)[:3, 3])
            if error_norm > 1e-09:
                raise ValueError("Cartesian passage is not reachable on this IK branch")
            if t in (start, ball, end):
                q[:3] = original[i, :3]
            if np.any(q < LIMITS[:, 0] + np.deg2rad(5)) or np.any(q > LIMITS[:, 1] - np.deg2rad(5)):
                raise ValueError("Smoothed passage exceeds the joint margin")
            jac = kin.jacobian(q)[:3]
            singular_values.append(np.linalg.svd(jac[:, :3], compute_uv=False)[-1])
            # Recover joint velocities and accelerations from Cartesian derivatives
            qd, qdd = (path.at(t, 1).copy(), path.at(t, 2).copy())
            qd[:3] = np.linalg.solve(jac[:, :3], self.cartesian(t, nu=1) - jac[:, 3:] @ qd[3:])
            qdd[:3] = np.linalg.solve(
                jac[:, :3],
                self.cartesian(t, nu=2) - jac[:, 3:] @ qdd[3:] - jacobian_rate(q, qd) @ qd,
            )
            if t in (start, end):
                qd[:3], qdd[:3] = (path.at(t, 1)[:3], path.at(t, 2)[:3])
            conditions.append([q[:3].copy(), qd[:3].copy(), qdd[:3].copy()])
            solved.append(q.copy())
            errors.append(float(error_norm))
            seed = q[:3].copy()
        # Check the maximum joint modification and record IK residuals.
        solved = np.array(solved)
        self.max_joint_change_deg = np.rad2deg(abs(solved - original).max(axis=0))
        if self.max_joint_change_deg[:3].max() > 10.0:
            raise ValueError("Smoothed passage changes an authored arm joint by over 10 degrees")
        self.max_ik_error_m = max(errors)
        self.minimum_position_jacobian_singular_value = float(min(singular_values))
        self.smoothing_knots = grid
        # Interpolate the corrected J1-J3 joint PVA across the passage.
        self.curve = BPoly.from_derivatives(grid, conditions)
        self.times = np.array(path.times, copy=True)
        self.points = self.at(self.times)

    # Use the corrected joints only inside the smoothing interval.
    def at(self, t, derivative=0):
        if derivative not in range(4):
            raise ValueError("Use derivatives 0..3")
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all():
            raise ValueError("Times must be finite")
        result = np.array(self.path.at(t, derivative), copy=True)
        inside = (t > self.start_s) & (t < self.end_s)
        result[..., :3] = np.where(inside[..., None], self.curve(t, nu=derivative), result[..., :3])
        return result

# Base class for evaluating a joint path under a nonlinear phase clock.
class RetimedSwing:
    """Shared inverse-clock evaluation and chain-rule derivatives for the selected phase clock."""
    # Map the original path parameter s to the phase-adjusted clock t.
    def path_time_to_time(self, s):
        s = np.asarray(s, dtype=float)
        if not np.isfinite(s).all():
            raise ValueError("Path times must be finite")
        return self._forward(np.clip(s, 0.0, self.path.duration))

    # Compute the inverse phase clock and its time derivatives.
    def source_time(self, t, derivative=0):
        if derivative not in range(4):
            raise ValueError("Use derivatives 0..3")
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all():
            raise ValueError("Clock times must be finite")
        value = self._inverse(np.clip(t, 0.0, self.duration), derivative)
        if derivative:
            value = np.where((t < 0) | (t > self.duration), 0.0, value)
        return value

    # Apply the chain rule to preserve correct velocities and accelerations.
    def at(self, t, derivative=0):
        if derivative not in range(4):
            raise ValueError("Use derivatives 0..3")
        s = self.source_time(t)
        if derivative == 0:
            return self.path.at(s)
        first = self.source_time(t, 1)[..., None]
        path_first = self.path.at(s, 1)
        if derivative == 1:
            return path_first * first
        second = self.source_time(t, 2)[..., None]
        path_second = self.path.at(s, 2)
        if derivative == 2:
            return path_second * first**2 + path_first * second
        third = self.source_time(t, 3)[..., None]
        return (
            self.path.at(s, 3) * first**3 + 3.0 * path_second * first * second + path_first * third
        )

# Phase timing maps the geometric parameter to the reference clock.
# Redistribute time across swing phases without changing the joint path.
class PhaseClock(RetimedSwing):
    """Keep the authored joint path and distribute time by swing phase."""

    def __init__(self, path, duration, density_knots, source_core=(9.8, 18.0)):
        knots = np.asarray(density_knots, dtype=float)
        core = np.asarray(source_core, dtype=float)
        if (
            not np.isfinite(duration)
            or duration <= 0
            or knots.ndim != 2
            or (knots.shape[1] != 2)
            or (len(knots) < 3)
            or (not np.isfinite(knots).all())
            or (knots[0, 0] != 0)
            or (knots[-1, 0] != path.duration)
            or np.any(np.diff(knots[:, 0]) <= 0)
            or (knots[:, 1].min() <= 0)
            or (core.shape != (2,))
            or (not np.isfinite(core).all())
            or (not 0 < core[0] < core[1] < path.duration)
        ):
            raise ValueError("Ordered finite phase knots with positive time density required")
        self.path, self.duration = (path, float(duration))
        self.phase_indices = path.phase_indices.copy()
        self.core_start_s, self.core_end_s = map(float, core)
        # Interpolate a positive time-density profile over the original path.
        density = CubicSpline(knots[:, 0], knots[:, 1], bc_type=((1, 0.0), (1, 0.0)))
        grid = np.unique(
            np.r_[
                np.linspace(0, path.duration, int(np.ceil(path.duration / 0.005)) + 1),
                knots[:, 0],
                path.times,
            ]
        )
        grid = grid[np.r_[True, np.diff(grid) > 1e-10]]
        if density(np.unique(np.r_[grid, (grid[:-1] + grid[1:]) / 2])).min() <= 1e-08:
            raise ValueError("Interpolated phase density must remain positive")
        # Integrate and normalize the time law to the specified duration.
        integral = density.antiderivative()
        times = integral(grid) - integral(0.0)
        times *= self.duration / times[-1]
        times[0], times[-1] = (0.0, self.duration)
        if np.any(np.diff(times) <= 0):
            raise ValueError("Phase clock must remain increasing")
        # Build forward/inverse clock splines, checking monotonicity.
        self._forward = CubicSpline(grid, times)
        self._inverse = CubicSpline(times, grid)
        if self._inverse(np.unique(np.r_[times, (times[:-1] + times[1:]) / 2]), 1).min() <= 0:
            raise ValueError("Inverse phase clock must remain increasing")
        self.core_time = tuple((float(self.path_time_to_time(s)) for s in core))
        self.times = self.path_time_to_time(path.times)
        if hasattr(path, "anchor"):
            self.anchor = float(self.path_time_to_time(path.anchor))
        self.points = self.at(self.times)


# Check the authored swing poses, phase ordering and waypoint joint margins.
def validate_profile(profile):
    duration = float(profile["duration_s"])
    poses = profile["poses"]
    fractions = np.array([p["percent"] for p in poses], dtype=float)
    points = np.array([p["joints_deg"] for p in poses], dtype=float)
    ids = [p["id"] for p in poses]
    if not np.isfinite(duration) or not 5 <= duration <= 120:
        raise ValueError("duration_s deve estar entre 5 e 120 segundos")
    if len(poses) < 5 or len(set(ids)) != len(ids) or (not {"top", "ball", "exit"} <= set(ids)):
        raise ValueError("Poses precisam de IDs unicos e de top, ball e exit")
    if points.shape != (len(poses), 6) or not np.isfinite(points).all():
        raise ValueError("Cada pose precisa de seis angulos finitos em graus")
    if (
        not np.isfinite(fractions).all()
        or fractions[0] != 0
        or fractions[-1] != 100
        or np.any(np.diff(fractions) <= 0)
    ):
        raise ValueError("percent deve crescer estritamente de 0 a 100")
    if not ids.index("top") < ids.index("ball") < ids.index("exit"):
        raise ValueError("A ordem deve ser top, ball, exit")
    q = np.deg2rad(points)
    if np.any(q < LIMITS[:, 0] + np.deg2rad(5)) or np.any(q > LIMITS[:, 1] - np.deg2rad(5)):
        raise ValueError("Angulo fora do limite articular com margem de 5 graus")


# Create the initial joint-space swing from editable key poses.
class TunedSwing:
    """Actual joint angles at every editable pose, with C2 interpolation.

    J6 has no hidden offset: raising its value makes positive joint rotation.
    Start and finish have both zero velocity and zero acceleration."""

    def __init__(self, profile):
        validate_profile(profile)
        self.profile = copy.deepcopy(profile)
        self.duration = float(profile["duration_s"])
        # Convert pose percentages to times and angles from degrees to radians.
        self.times = np.array([p["percent"] for p in profile["poses"]]) * self.duration / 100
        self.points = np.deg2rad([p["joints_deg"] for p in profile["poses"]])
        ids = [p["id"] for p in profile["poses"]]
        self.phase_indices = dict(
            top=ids.index("top"), passage=ids.index("ball"), exit=ids.index("exit")
        )
        # Interpolate the authored poses with a cubic spline.
        self.curve = Continuous(self.times, self.points)
        zero = np.zeros(6)
        # Enforce zero initial position derivatives (velocity and acceleration).
        self.start = BPoly.from_derivatives(
            self.times[:2],
            [
                [self.points[0], zero, zero],
                [self.points[1], self.curve.at(self.times[1], 1), self.curve.at(self.times[1], 2)],
            ],
        )
        # Enforce zero final velocity and acceleration.
        self.settle = BPoly.from_derivatives(
            self.times[-2:],
            [
                [
                    self.points[-2],
                    self.curve.at(self.times[-2], 1),
                    self.curve.at(self.times[-2], 2),
                ],
                [self.points[-1], zero, zero],
            ],
        )

    # Use special endpoint polynomials and cubic interpolation elsewhere.
    def at(self, t, derivative=0):
        t = np.asarray(t)
        result = self.curve.at(t, derivative)
        result = np.where((t <= self.times[1])[..., None], self.start(t, nu=derivative), result)
        return np.where((t >= self.times[-2])[..., None], self.settle(t, nu=derivative), result)

# Verify SHA-256 hashes of the selected submission files.
def package():
    metadata = json.loads((DATA / "package.json").read_bytes())
    for name, expected in metadata["files"].items():
        path = (LAB / name).resolve()
        if (
            not path.is_relative_to(LAB.resolve())
            or hashlib.sha256(path.read_bytes()).hexdigest() != expected
        ):
            raise ValueError("Selected submission file changed: " + name)
    return metadata

# Reconstruct only the selected geometry; alternate studies are outside the submission.
# Compose the selected geometric swing through successive refinements
def load_geometry():
    metadata = package()
    config = json.loads((DATA / "swing_reference.json").read_bytes())
    # 1. Build the initial swing with a controlled finish
    path = LockedFinish(config["base_controls"])
    # 2. Smooth the Cartesian ball passage
    path = SmoothedPassage(path, **config["passage"])
    # 3. Extend the follow-through to the final joint configuration
    path = ContinuousFollowThrough(path, **config["continuous_finish"])
    # 4. Smooth the transition into the extended finish.
    path = SmoothedPassage(path, **config["transition_bridge"])
    # 5. Distribute time among swing phases
    path = PhaseClock(path, config["duration_s"], **config["phase_clock"])
    # 6. Coordinate the wrist roll after phase retiming
    path = CoordinatedRoll(path, **config["coordinated_roll"])
    # Load the selected ball location from the controller plan
    plan = json.loads((DATA / "controller_plan.json").read_bytes())
    swing = SimpleNamespace(
        duration=path.duration,
        knots=np.asarray(path.times),
        ball=np.asarray(plan["ball_m"]),
        approach_wrist_first=True,
    )
    return ((swing, path), dict(metadata["geometry_identity"]))

# Return the refined geometric path and its integrity identifier
def selected_geometry(folder=None):
    (_, path), identity = load_geometry()
    identity["golf_candidate_manifest_sha256"] = package()["trajectory_manifest_sha256"]
    return (path, identity)

# Geometry and fast_retiming.json together define the single delivered trajectory
# Apply the final slowness-based retiming to the selected geometry
def load(folder=None):
    geometry, identity = selected_geometry()
    recipe = json.loads((DATA / "fast_retiming.json").read_bytes())
    curve = RetimedPath(geometry, recipe["nodes"], recipe["slowness"])
    plan = json.loads((DATA / "controller_plan.json").read_bytes())
    swing = SimpleNamespace(
        duration=curve.duration,
        knots=curve.times,
        ball=np.asarray(plan["ball_m"]),
        approach_wrist_first=True,
    )
    return (swing, curve, identity)

# Expose the final reference with its duration and manifest identifier
def selected_reference():
    swing, curve, identity = load()
    identity.update(
        trajectory_manifest_sha256=identity["golf_candidate_manifest_sha256"],
        trajectory_duration_s=curve.duration,
    )
    return ((swing, curve), identity)
