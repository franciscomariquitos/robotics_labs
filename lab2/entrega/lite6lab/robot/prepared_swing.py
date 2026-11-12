"""Reconstruct a verified joint path, time law and saved native command queue.

The package's original provenance fields are immutable evidence. Operational
selection is defined by selected_swing.DEFAULT, not by historical variant names.
"""
import copy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from ..paths import LAB
from ..swing.approved_swing import load_approved
from .path_retiming import RetimedPath

SOURCE='EXPERIMENTAL_FASTER_GOLF_PREPARATION'


def verified(folder):
    folder=Path(folder).resolve();manifest=json.loads((folder/'manifest.json').read_bytes())
    if manifest.get('source')!=SOURCE:raise ValueError('Unsupported prepared trajectory package')
    for name,digest in manifest['files'].items():
        file=(folder/name).resolve()
        if not file.is_relative_to(folder) or hashlib.sha256(file.read_bytes()).hexdigest()!=digest:
            raise ValueError('Prepared trajectory package changed: '+name)
    for name in ('analytic-audit.json','simulation-metrics.json'):
        if not json.loads((folder/name).read_bytes()).get('passed'):
            raise ValueError('Prepared trajectory audit failed: '+name)
    return folder,manifest


def selected_geometry(folder):
    folder,manifest=verified(folder)
    (_,original),identity=load_approved()
    if manifest['reference']['reference_sha256']!=identity['reference_sha256']:
        raise ValueError('Experimental geometry belongs to another base reference')
    geometry=original
    if manifest['variant']=='golfer':
        from ..swing.golfer_variant import GolferVariant
        geometry=GolferVariant(original,manifest['geometry_strength'])
    elif manifest['variant']!='same-geometry':raise ValueError('Unknown geometry variant')
    identity=dict(identity,golf_candidate_manifest_sha256=hashlib.sha256((folder/'manifest.json').read_bytes()).hexdigest())
    return geometry,identity


def load(folder):
    folder,manifest=verified(folder)
    geometry,identity=selected_geometry(folder)
    recipe=json.loads((folder/'retiming.json').read_bytes())
    curve=RetimedPath(geometry,recipe['nodes'],recipe['slowness'])
    swing=SimpleNamespace(duration=curve.duration,knots=curve.times,ball=np.asarray(json.loads((folder/'native-plan.json').read_bytes())['ball_m']),approach_wrist_first=True)
    return swing,curve,identity


def require_limits(folder,config):
    folder,_=verified(folder)
    plan=json.loads((folder/'native-plan.json').read_bytes())
    from .session_limits import command_joint_speed
    if (max(row['speed_rad_s'] for row in plan['commands'])>command_joint_speed(config)+1e-8 or
            max(row['acceleration_rad_s2'] for row in plan['commands'])>config['joint_acc_limit_rad_s2']+1e-8 or
            config['tcp_speed_limit_m_s']>.5):
        raise ValueError('Prepared commands exceed configured command limits')
    return dict(limits=dict(joint_speed=command_joint_speed(config),acceleration=config['joint_acc_limit_rad_s2'],tcp_speed=config['tcp_speed_limit_m_s']))


def native_plan(start,duration,total_budget,speed,acceleration,tcp_speed,folder,minimum_clearance_m):
    folder,manifest=verified(folder)
    if duration!=20.:raise ValueError('Prepared queue uses a fixed 20 s sampling frame; native timing is measured separately')
    from .continuous_swing import build_plan,command_digest
    swing,curve,identity=load(folder)
    plan=copy.deepcopy(json.loads((folder/'native-plan.json').read_bytes()))
    if command_digest(plan)!=plan['command_sha256']:raise ValueError('Prepared command digest mismatch')
    if max(row['speed_rad_s'] for row in plan['commands'])>speed+1e-8 or max(row['acceleration_rad_s2'] for row in plan['commands'])>acceleration+1e-8:
        raise ValueError('Prepared commands exceed requested speed or acceleration')
    if tcp_speed<.5-1e-8:raise ValueError('Prepared queue requires independently verified 0.5 m/s TCP cap')
    fresh=build_plan(start,20.,total_budget,.64,1.,tcp_speed,reference=(swing,curve),
        command_profile='continuous_fast_adaptive',blend_mm=50.,minimum_clearance_m=minimum_clearance_m)
    for key in ('start_rad','approach_segments','approach_audit','approach_route','direct_approach_audit',
                'hard_execution_budget_s','ideal_total_duration_s','passed','failures'):
        plan[key]=fresh[key]
    plan.update(identity,native_tcp_offset_m=[0.,0.,0.],experimental_candidate_folder=str(folder))
    plan['command_sha256']=command_digest(plan)
    return plan
