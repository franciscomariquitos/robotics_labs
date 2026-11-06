"""Choose continuous, pose-equivalent Lite6 IK branches without robot commands.

Returned joints still require full path, geometry and live preflight checks.
Original controller measurements must be retained separately.
"""
from itertools import product
import numpy as np
from .kinematics import Kinematics, LIMITS, joint_vector


def equivalent_solutions(q, model="nominal"):
    """Enumerate full turns and spherical-wrist flips; verify FK equivalence.

    The Lite6 wrist admits (q4+pi, -q5, q6+pi). Equal TCP poses do not
    imply equal intermediate link geometry or collision clearance.
    """
    q = joint_vector(q)
    kin = Kinematics(model)
    target = kin.fk(q)
    roots = [q.copy()]
    flipped = q.copy()
    flipped[3] += np.pi
    flipped[4] *= -1
    flipped[5] += np.pi
    roots.append(flipped)
    result = []
    for root in roots:
        # Recenter only axes with a full revolution on either side of zero.
        root = root.copy()
        root[[0, 3, 5]] = (root[[0, 3, 5]]+np.pi) % (2*np.pi)-np.pi
        for turns in product((-1, 0, 1), repeat=3):
            candidate = root.copy()
            candidate[[0, 3, 5]] += 2*np.pi*np.array(turns)
            if np.any(candidate < LIMITS[:, 0]) or np.any(candidate > LIMITS[:, 1]):
                continue
            if not np.allclose(kin.fk(candidate), target, atol=1e-10, rtol=0):
                continue
            if not any(np.max(abs(candidate-old)) < 1e-10 for old in result):
                result.append(candidate)
    if not result:
        raise ValueError("No pose-equivalent IK solution within joint limits")
    return np.array(result)


def continuous_solutions(q, initial, max_step=.15, model="nominal"):
    """Select equivalent branches nearest the preceding joint configuration.

    max_step applies from the second sample onwards. `initial` selects the
    first branch; it is not an approach trajectory or the measured start.
    A bounded numerical rebranch handles alternate shoulder solutions when
    full turns and wrist flips are insufficient. It must preserve the input
    pose and satisfy the same step bound. Actual pose jumps are rejected.
    """
    rows = np.asarray(q, dtype=float)
    previous = joint_vector(initial).copy()
    if rows.ndim != 2 or rows.shape[1] != 6 or not len(rows) or not np.isfinite(rows).all():
        raise ValueError("Expected a nonempty finite Nx6 IK sequence")
    if not np.isfinite(max_step) or max_step <= 0:
        raise ValueError("Positive finite continuity bound required")
    kin = Kinematics(model)
    selected = []
    for i, row in enumerate(rows):
        candidates = equivalent_solutions(row, model)
        if i:
            candidates = candidates[np.max(abs(candidates-previous), axis=1) <= max_step]
            if not len(candidates):
                from .trajectory import solve_ik
                root = solve_ik(kin, kin.fk(row), previous, margin=0., max_nfev=90)
                if not root.success or np.max(abs(root.q-previous)) > max_step:
                    raise ValueError(f"No continuous equivalent IK branch at sample {i}")
                candidates = root.q[None, :]
        previous = candidates[np.argmin(np.sum((candidates-previous)**2, axis=1))].copy()
        selected.append(previous)
    return np.array(selected)
