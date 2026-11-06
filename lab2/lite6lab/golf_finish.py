"""Compare rotated, raised golf finishes with the previous shoulder-only finish.

Human instructional frames motivate the gesture; joint angles are authored
for this robot, not measured human angles. The optional shaft is visual only.
"""
import copy
import numpy as np
from .swing_tuning import TunedSwing
from .kinematics import Kinematics
from .golf_release import HEAD_REFERENCE

SOURCES = [
    dict(page='https://www.titleist.com/videos/instruction/how-to-finish-your-swing',
         video='https://www.youtube.com/watch?v=F09dPSisW_M',
         inspected='Local frames 55-78s: rotated body, hands high, shaft wraps behind the neck/shoulders.'),
    dict(page='https://www.titleist.com/videos/instruction/step-drill-for-athletic-swing',
         video='https://www.youtube.com/watch?v=D6zQpaZezhI',
         inspected='Body/arm sequencing instruction; local reference frames inspected separately.')]


def build_finish_variants(baseline):
    """Retain the photographed poses and positive downswing wrist sequence."""
    cases = [dict(name='K', label='K - anterior: ombro para tras', profile=copy.deepcopy(baseline))]
    for name, finish in [('L', [120, -45.5, 63.5, 254, -41.5, 200]),
                         ('M', [130, -39, 75, 229, -42, 200]),
                         ('N', [143, -40, 73, 200, -36, 200])]:
        profile = copy.deepcopy(baseline)
        old_duration = float(profile['duration_s'])
        profile['duration_s'] = 26.
        # Keep the actual event times up through the ball and exit.
        for pose in profile['poses']:
            pose['percent'] *= old_duration/26.
        by_id = {pose['id']: pose for pose in profile['poses']}
        for pose_id, seconds in [('wrap', 20.5), ('fold', 23.5), ('finish', 26.)]:
            by_id[pose_id]['percent'] = seconds/26.*100
        by_id['wrap']['joints_deg'] = [finish[0]*.77, -25, 85, finish[3]*.62, -35, 165]
        by_id['fold']['joints_deg'] = [finish[0]*.965, finish[1]+3, finish[2]+5, finish[3]*.90, -35, 190]
        by_id['finish']['joints_deg'] = finish
        by_id['wrap']['name'] = 'Subir e rodar'
        by_id['fold']['name'] = 'Dobrar para tras'
        by_id['finish']['name'] = 'Final de golfe'
        profile['description'] = f'OFFLINE {name}: tronco roda, braco sobe e dobra; garra/taco para tras da cabeca.'
        cases.append(dict(name=name, label=f'{name} - tronco {finish[0]} deg + final alto', profile=profile))
    for case in cases:
        case['plan'] = TunedSwing(case['profile'])
    return cases


def finish_metrics(plan):
    kin = Kinematics('mjcf')
    end = kin.state(plan.at(plan.duration))
    hand, direction = end.tcp[:3, 3], end.tcp[:3, 2]
    shaft_tip = hand+.22*direction
    forward = np.array([np.cos(.2), np.sin(.2), 0.])
    behind = float(-(hand-HEAD_REFERENCE)@forward)
    tip_behind = float(-(shaft_tip-HEAD_REFERENCE)@forward)
    high = float(hand[2]-HEAD_REFERENCE[2])
    elbow_height = float(end.origins[2, 2])
    return dict(base_finish_deg=float(np.rad2deg(plan.at(plan.duration)[0])),
        gripper_behind_head_plane_m=behind, gripper_relative_head_height_m=high,
        elbow_height_m=elbow_height, gripper_position_m=hand.tolist(),
        tool_direction=direction.tolist(), visual_shaft_tip_m=shaft_tip.tolist(),
        visual_shaft_tip_behind_m=tip_behind,
        raised_wrapped_finish=bool(behind>.10 and abs(high)<.08 and elbow_height>.30
            and tip_behind>.22 and direction@forward<-.20 and -.80<direction[2]<.15),
        shaft_scope='0.22 m annotation along tool Z, not a simulated object or collision/impact validation.')
