"""Bounded final-pose alternatives; the accepted swing through 19.05 s is fixed."""
import copy
import numpy as np
from .locked_finish import LockedFinish
from .kinematics import Kinematics

SOURCES = [
    'https://www.titleist.com/videos/instruction/how-to-finish-your-swing',
    'https://www.titleist.com/videos/instruction/step-drill-for-athletic-swing',
]


def build_variants(controls):
    """Change only J3/J4 endpoints, retaining duration, wrist and base locks."""
    cases = [dict(name='old', label='Anterior - recuo excessivo',
                  controls=copy.deepcopy(controls))]
    for name, j3, j4 in [('A', 175., 0.), ('B', 180., -20.),
                         ('C', 175., -20.), ('D', 185., -35.)]:
        candidate = copy.deepcopy(controls)
        candidate.update(end_j3_deg=j3, end_j4_deg=j4)
        candidate['description'] = f'Final {name}: menos recuo, passagem lateral; J1/J2 fixas.'
        cases.append(dict(name=name, label=f'{name} - J3 {j3:.0f} / J4 {j4:.0f} deg',
                          controls=candidate))
    for case in cases:
        case['plan'] = LockedFinish(case['controls'])
    return cases


def endpoint_geometry(plan):
    """Report tool-tip coordinates in a fixed horizontal frame, not human angles.

    +forward is the horizontal heading of J1 at the locked instant; +lateral is
    its left-hand perpendicular. Rearward reach is minus forward projection.
    The virtual head is only a visual reference and is not a human body model.
    """
    q = plan.at(plan.duration)
    point = Kinematics('mjcf').fk(q)[:3, 3]
    heading = plan.at(plan.anchor)[0]
    forward = np.array([np.cos(heading), np.sin(heading), 0.])
    lateral = np.array([-forward[1], forward[0], 0.])
    return dict(tcp_base_m=point.tolist(), rearward_m=float(-point@forward),
                lateral_m=float(point@lateral), height_m=float(point[2]),
                frame_heading_deg=float(np.rad2deg(heading)))
