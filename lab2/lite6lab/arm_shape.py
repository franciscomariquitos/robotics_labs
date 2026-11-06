"""Physical segment geometry, rather than interpreting a joint encoder angle."""
import numpy as np
from .kinematics import Kinematics


def elbow_bend_deg(q, kin=None):
    """Angle between shoulder->elbow and elbow->wrist; zero is straight.

    Joint 3 has a link offset in the Lite6. Its encoder value and the angle
    between joint axes are therefore not the physical elbow bend.
    """
    state = (kin or Kinematics('mjcf')).state(q)
    upper = state.origins[2]-state.origins[1]
    forearm = state.origins[4]-state.origins[2]
    lengths = np.linalg.norm(upper)*np.linalg.norm(forearm)
    if lengths <= 1e-12:
        raise ValueError('Degenerate arm segments')
    return float(np.rad2deg(np.arccos(np.clip(upper@forearm/lengths, -1., 1.))))
