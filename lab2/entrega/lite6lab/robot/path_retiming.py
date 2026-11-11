"""Offline C2 time change of an existing path, with joint/TCP/jerk bounds.

Geometry is evaluated on the original path. This is NOT a mode-0 command queue:
the native point planner does not preserve supplied sample arrival times.
"""
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize


@dataclass(frozen=True)
class RetimingLimits:
    joint_speed: float = .64
    acceleration: float = 1.
    tcp_speed: float = .5
    jerk: float = 20.

    def __post_init__(self):
        if not np.isfinite(list(vars(self).values())).all() or min(vars(self).values()) <= 0:
            raise ValueError('Retiming limits must be finite and positive')
        if self.tcp_speed > .5:
            raise ValueError('Lite6 TCP ceiling is 0.5 m/s')


class RetimedPath:
    """t(s) is the integral of a positive C2 cubic slowness p(s)=dt/ds."""
    def __init__(self, path, nodes, slowness):
        self.path = path
        self.slowness = CubicSpline(nodes, slowness, bc_type='natural')
        self.clock = self.slowness.antiderivative()
        self.origin = float(self.clock(0.))
        self.duration = float(self.clock(path.duration)-self.origin)
        self.times = self.clock(path.times)-self.origin
        self.inverse_s = np.linspace(0., path.duration, 4097)
        self.inverse_t = self.clock(self.inverse_s)-self.origin
        if np.any(np.diff(self.inverse_t) <= 0):
            raise ValueError('Nonmonotonic time change')
        # Test the actual minimum of each polynomial, including its extrema.
        critical = self.slowness.derivative().roots(extrapolate=False)
        candidates = np.r_[nodes, critical]
        if np.min(self.slowness(candidates)) <= 0:
            raise ValueError('Slowness must be positive everywhere')

    def parameter_at(self, t):
        t = np.asarray(t, dtype=float)
        if not np.isfinite(t).all() or np.any(t < -1e-10) or np.any(t > self.duration+1e-10):
            raise ValueError('Time outside retimed path')
        t = np.clip(t, 0., self.duration)
        s = np.interp(t, self.inverse_t, self.inverse_s)
        for _ in range(4):
            s = np.clip(s-(self.clock(s)-self.origin-t)/self.slowness(s), 0., self.path.duration)
        return s

    def at_parameter(self, s, derivative=0):
        if derivative == 0:
            return self.path.at(s)
        p = self.slowness(s)[..., None]
        a, b = self.path.at(s, 1), self.path.at(s, 2)
        if derivative == 1:
            return a/p
        dp = self.slowness(s, 1)[..., None]
        if derivative == 2:
            return b/p**2-a*dp/p**3
        if derivative == 3:
            ddp = self.slowness(s, 2)[..., None]
            return self.path.at(s, 3)/p**3-3*b*dp/p**4-a*ddp/p**4+3*a*dp**2/p**5
        raise ValueError('Use derivatives 0..3')

    def at(self, t, derivative=0):
        return self.at_parameter(self.parameter_at(t), derivative)


def optimize(path, tcp_gain, limits=None, grid_size=1201):
    """Minimize duration over a cubic slowness family, then independently refine.

    tcp_gain(s) returns ||J(q(s)) q'(s)|| in m per original second. Optimization
    is numerical and local; it is not a proof of global time optimality.
    """
    limits = limits or RetimingLimits()
    nodes = np.unique(np.r_[np.linspace(0, path.duration, 25), path.times])
    grid = np.unique(np.r_[np.linspace(0, path.duration, grid_size), nodes])
    # Basis matrices make the many constraint evaluations independent of FK.
    basis = CubicSpline(nodes, np.eye(len(nodes)), axis=0, bc_type='natural')
    b0, b1, b2 = (basis(grid, i) for i in (0, 1, 2))
    weights = basis.integrate(0., path.duration)
    q1, q2, q3 = (path.at(grid, i) for i in (1, 2, 3))
    gain = np.asarray(tcp_gain(grid))
    reserve = .98
    velocity_floor = np.maximum(np.max(abs(q1), axis=1)/(limits.joint_speed*reserve),
                                gain/(limits.tcp_speed*reserve))

    def constraints(x):
        p, dp, ddp = (b@x for b in (b0, b1, b2))
        pc, dpc, ddpc = p[:, None], dp[:, None], ddp[:, None]
        acceleration = q2/pc**2-q1*dpc/pc**3
        jerk = q3/pc**3-3*q2*dpc/pc**4-q1*ddpc/pc**4+3*q1*dpc**2/pc**5
        return np.r_[p-velocity_floor, p-.1,
                     (1.-abs(acceleration)/(limits.acceleration*reserve)).ravel(),
                     (1.-abs(jerk)/(limits.jerk*reserve)).ravel()]

    uniform = max(float(velocity_floor.max()),
                  np.sqrt(abs(q2).max()/(limits.acceleration*reserve)),
                  np.cbrt(abs(q3).max()/(limits.jerk*reserve)), .2)*1.02
    result = minimize(lambda x: weights@x, np.full(len(nodes), uniform), jac=lambda x: weights,
                      bounds=[(.1, 15.)]*len(nodes), method='SLSQP',
                      constraints=[dict(type='ineq', fun=constraints)],
                      options=dict(maxiter=160, ftol=1e-8))
    if not result.success or constraints(result.x).min() < -1e-5:
        raise RuntimeError('Retiming optimization did not converge: '+str(result.message))
    # Independent, much denser validation, without clipping measured extrema.
    dense = np.unique(np.r_[np.linspace(0, path.duration, 12001), nodes])
    dense_gain = np.asarray(tcp_gain(dense))
    candidate = RetimedPath(path, nodes, result.x)
    def ratios(curve):
        return np.array([np.max(abs(curve.at_parameter(dense, 1)))/limits.joint_speed,
                         np.max(abs(curve.at_parameter(dense, 2)))/limits.acceleration,
                         np.max(abs(curve.at_parameter(dense, 3)))/limits.jerk,
                         np.max(dense_gain/curve.slowness(dense))/limits.tcp_speed])
    violation = ratios(candidate)
    scale = max(1., violation[0], np.sqrt(violation[1]), np.cbrt(violation[2]), violation[3])
    if scale > 1.:
        candidate = RetimedPath(path, nodes, result.x*scale*1.001)
    final = ratios(candidate)
    if not np.isfinite(final).all() or np.max(final) > 1.+1e-8:
        raise RuntimeError('Independent retiming validation failed')
    metrics = dict(duration_s=candidate.duration, limits=vars(limits),
                   max_joint_speed_rad_s=float(final[0]*limits.joint_speed),
                   max_joint_acceleration_rad_s2=float(final[1]*limits.acceleration),
                   max_joint_jerk_rad_s3=float(final[2]*limits.jerk),
                   max_tcp_speed_m_s=float(final[3]*limits.tcp_speed),
                   samples=len(dense), optimization_iterations=int(result.nit),
                   optimization_success=bool(result.success), dense_validation_passed=True,
                   geometry='Identical original path q(s), strictly monotonic time change',
                   interior_command_stops=0, time_optimality_proven=False,
                   hardware_qualified=False, native_controller_verified=False)
    return candidate, metrics
