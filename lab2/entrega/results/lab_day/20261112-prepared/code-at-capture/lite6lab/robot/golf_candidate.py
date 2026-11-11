"""Integrity-checked golf timing candidate, kept separate from frozen geometry."""
import hashlib
import json
from pathlib import Path
import numpy as np
from ..paths import LAB
from ..swing.approved_swing import load_approved
from .path_retiming import RetimedPath

DEFAULT=LAB/'experiments/docker_virtual/20261111-golf-downswing'


def load(folder=DEFAULT):
    folder=Path(folder).resolve()
    manifest=json.loads((folder/'manifest.json').read_bytes())
    if manifest.get('source')!='GOLF_REALISTIC_TIMING_CANDIDATE':raise ValueError('Unsupported golf candidate')
    for name,expected in manifest['files'].items():
        p=(folder/name).resolve()
        if not p.is_relative_to(folder) or hashlib.sha256(p.read_bytes()).hexdigest()!=expected:
            raise ValueError('Golf candidate file changed: '+name)
    for name,expected in manifest.get('code',{}).items():
        p=(LAB/name).resolve()
        if not p.is_relative_to(LAB.resolve()) or hashlib.sha256(p.read_bytes()).hexdigest()!=expected:
            raise ValueError('Golf timing constructor changed: '+name)
    (swing,original),identity=load_approved()
    if manifest['reference']['reference_sha256']!=identity['reference_sha256']:
        raise ValueError('Golf timing belongs to another geometry')
    realism=json.loads((folder/'realism-audit.json').read_bytes())
    simulation=json.loads((folder/'simulation-metrics.json').read_bytes())
    if not realism.get('passed') or not simulation.get('passed'):
        raise ValueError('Golf candidate must pass realism and saved dynamics')
    recipe=json.loads((folder/'retiming.json').read_bytes())
    curve=RetimedPath(original,recipe['nodes'],recipe['slowness'])
    if abs(curve.duration-simulation['duration_s'])>1e-8:raise ValueError('Timing duration differs from dynamics evidence')
    return swing,curve,dict(**identity,golf_candidate_manifest_sha256=hashlib.sha256((folder/'manifest.json').read_bytes()).hexdigest())


def native_plan(start,duration=25.,total_budget=45.,speed=.64,acceleration=1.,tcp_speed=.5,folder=DEFAULT):
    """Prepare mode-0 commands from the same path; native timing is unproven.

    The local mean joint speed carries the golf phase rhythm into the queue.
    Fillets still alter its timing; the matching native phase audit is mandatory.
    """
    from .continuous_swing import build_plan,command_digest
    swing,curve,identity=load(folder)
    plan=build_plan(start,duration,total_budget,min(speed,.64),min(acceleration,1.),min(tcp_speed,.5),
                    reference=(swing,curve),command_profile='continuous_fast_adaptive',blend_mm=50.)
    previous=np.asarray(plan['address_rad']);last_t=0.
    for row in plan['commands']:
        target=np.asarray(row['target_rad']);dt=row['source_time_s']-last_t
        row['speed_rad_s']=min(row['speed_rad_s'],float(np.max(abs(target-previous))/dt))
        if row['speed_rad_s']<.001:raise ValueError('Golf native speed would be clamped below controller minimum')
        row['original_source_s']=float(curve.parameter_at(row['source_time_s']*curve.duration/duration))
        previous=target;last_t=row['source_time_s']
    plan.update(identity)
    plan.update(timing_profile='golf_no_downswing_braking',realism_required=True,
        native_phase_criteria=dict(top_original_s=float(curve.path.times[curve.path.phase_indices['top']]),
            passage_original_s=float(curve.path.times[curve.path.phase_indices['passage']]),
            maximum_tcp_drop_m_s=.002,minimum_tcp_speed_m_s=.005),
        timing_policy='Audited positive-radius queue with local mean speeds of the golf clock; controller timing requires native proof',
        exact_controller_time_law=False,physical_execution_ready=False)
    plan['command_sha256']=command_digest(plan)
    return plan


def native_realism(review,plan,q):
    """Raw reported velocity criterion; never differentiate held target positions."""
    from .continuous_swing import project_trace
    from ..core.kinematics import Kinematics
    criteria=plan['native_phase_criteria'];physical=review.get('source')=='PHYSICAL_CONTROLLER_FEEDBACK'
    key='actual_qd_rad_s' if physical else 'target_qd_rad_s'
    if key not in review:raise ValueError('Golf native review requires explicit '+key)
    qd=np.asarray(review[key]);q=np.asarray(q);t=np.asarray(review['t_s'])
    if qd.shape!=q.shape or not np.isfinite(qd).all():raise ValueError('Invalid golf native velocities')
    points=np.array([plan['address_rad'],*[r['target_rad'] for r in plan['commands']]])
    _,progress=project_trace(q,points)
    source=np.r_[0.,[r['original_source_s'] for r in plan['commands']]]
    phase=np.interp(progress,np.linspace(0,1,len(source)),source)
    down=(phase>=criteria['top_original_s'])&(phase<=criteria['passage_original_s'])
    if down.sum()<20:raise ValueError('Insufficient native downswing coverage')
    kin=Kinematics('mjcf');speed=np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a,b in zip(q,qd)])
    values=speed[down];drop=float(np.max(np.maximum.accumulate(values)-values))
    passed=bool(drop<=criteria['maximum_tcp_drop_m_s'] and values.min()>=criteria['minimum_tcp_speed_m_s'])
    result=dict(passed=passed,quantity=key,source='NATIVE_GOLF_DOWNSWING_CRITERION',
        maximum_raw_downswing_drop_m_s=drop,allowed_drop_m_s=criteria['maximum_tcp_drop_m_s'],
        minimum_downswing_speed_m_s=float(values.min()),samples=int(down.sum()),
        raw_velocities_filtered=False,scope='Reported target or actual velocity, explicitly distinguished; not standalone physical approval')
    if not passed:raise ValueError('Native golf downswing decelerates or stands still: '+str(result))
    return result
