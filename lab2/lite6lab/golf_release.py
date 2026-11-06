"""Phased wrist release and a folded finish behind a visible head reference.

Inspired by the observed instructional sequence, not human motion capture.
All geometry and angles are authored for the Lite6 and remain offline.
"""
import numpy as np
from scipy.optimize import least_squares
from .fluidity_preview import build_comparison, Continuous, PreviewLimits
from .golf_refinement import build_variants
from .kinematics import Kinematics, LIMITS

HEAD_REFERENCE = np.array([0., 0., .55])
SOURCES = [
    dict(title='Dr Greg Rose: Wrist Sequence for a Powerful Release',
         page='https://www.titleist.com/videos/instruction/wrist-action-sequence',
         video='https://www.youtube.com/watch?v=Ef7zhkSmg0g',
         observed='Flex, unhinge, rotate: separate actions demonstrated with a club; local video frames inspected.'),
    dict(title='Jennifer Hudson: How to Finish Your Swing',
         page='https://www.titleist.com/videos/instruction/how-to-finish-your-swing',
         video='https://www.youtube.com/watch?v=F09dPSisW_M',
         observed='Release followed by a turned, folded high finish; local video frames inspected.')]


def build_release_variants():
    swing, _, baseline = build_comparison(25.)
    _, previous = build_variants()
    points = baseline.points.copy()
    times = np.interp(baseline.times,
        [0., baseline.times[4], baseline.times[8], baseline.duration],
        [0., 9., 14.5, 25.])*1.06
    progress = np.clip((times-times[8])/(times[-1]-times[8]), 0, 1)
    blend = progress**3*(10-15*progress+6*progress**2)
    # This posture lowers the TCP below the wrist centre after wrapping past
    # the back of the base. It does more than rotate J1 at the previous height.
    finish = np.deg2rad([205.93016398733548, -20., 90., 150., -55., 100.])
    points[:, :3] += blend[:, None]*(finish[:3]-points[-1, :3])
    points[:, 3:] = np.deg2rad([
        [0, -35, 0], [-8, -36, 15], [-22, -40, 35], [-35, -43, 60],
        [-45, -44, 75], [-45.1, -44.2, 74.8], [-44.5, -43.9, 73.7], [-10, -36, 30],
        [25, -35, -20], [55, -35, -45], [110, -35, 90], [150, -55, 100]])
    # Preserve the ball-region TCP position while deliberately changing its
    # orientation. This is a position-only design solve, not redundant 6D IK.
    kin = Kinematics('mjcf')
    passage = kin.fk(baseline.points[8])[:3, 3]
    wrist = points[8, 3:].copy()
    solution = least_squares(lambda q: kin.fk(np.r_[q, wrist])[:3, 3]-passage,
        points[8, :3], bounds=(LIMITS[:3, 0]+np.deg2rad(5), LIMITS[:3, 1]-np.deg2rad(5)),
        xtol=1e-12, ftol=1e-12, gtol=1e-12)
    if not solution.success or np.linalg.norm(solution.fun) > 1e-8:
        raise ValueError('Could not preserve the ball-region passage position')
    points[8, :3] = solution.x
    # Complete roll before the final rehinge. Simultaneous full wrist bend
    # and roll cut the link4/link6 nominal gap below the 8 mm project gate.
    preliminary = Continuous(times, points)
    final_rehinge = preliminary.at(24.5)
    final_rehinge[4:] = np.deg2rad([-35, 100])
    points = np.insert(points, -1, final_rehinge, axis=0)
    times = np.insert(times, -1, 24.5)
    normal = Continuous(times, points)
    faster = Continuous(times*.82, points)
    return swing, [previous[2],
        dict(name='E', label='E - pulso por fases + final recolhido | 26.50s',
             plan=normal, limits=PreviewLimits(), physical_speed_limits_changed=False),
        dict(name='F', label='F - mesmo gesto rapido | SO SIMULACAO | 21.73s',
             plan=faster, limits=PreviewLimits(joint_speed=.85, tcp_speed=.32),
             physical_speed_limits_changed=True)]


def release_metrics(plan):
    kin = Kinematics('mjcf')
    phases = getattr(plan, 'phase_indices', dict(top=4, passage=8, exit=9))
    top = plan.points[phases['top']]
    passage = plan.points[phases['passage']]
    exit_pose = plan.points[phases['exit']]
    end = plan.at(plan.duration)
    state = kin.state(end)
    tcp = state.tcp[:3, 3]
    forward = np.array([np.cos(.2), np.sin(.2), 0.])
    behind = float(-(tcp-HEAD_REFERENCE)@forward)
    vertical = float(tcp[2]-HEAD_REFERENCE[2])
    drop = float(state.origins[5, 2]-tcp[2])
    return dict(top_wrist_deg=np.rad2deg(top[3:]).tolist(),
        passage_wrist_deg=np.rad2deg(passage[3:]).tolist(),
        exit_wrist_deg=np.rad2deg(exit_pose[3:]).tolist(),
        finish_wrist_deg=np.rad2deg(end[3:]).tolist(),
        finish_behind_head_m=behind, finish_relative_head_height_m=vertical,
        tcp_below_wrist_centre_m=drop,
        folded_finish=bool(behind>.15 and abs(vertical)<.07 and drop>.025),
        head_reference_m=HEAD_REFERENCE.tolist(),
        head_reference_scope='Visual task reference only; no physical head, obstacle or anatomical equivalence is claimed.')
