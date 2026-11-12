"""Load and plan the single selected swing used by the report and execution CLI.

The geometric construction and time law together define this trajectory.
Legacy manifest field names remain intact to preserve the recorded identity.
"""
import hashlib
import json
from pathlib import Path
import numpy as np
from ..paths import LAB
from ..swing.approved_swing import load_approved
from .path_retiming import RetimedPath

DEFAULT=LAB/'trajectories/selected'
DEFAULT_CONFIG=LAB/'config/selected.local.json'


def selected_reference():
    """Return the selected curve and its identity for FK, simulation and IK."""
    swing,curve,identity=load()
    return (swing,curve),dict(identity,trajectory_manifest_sha256=identity['golf_candidate_manifest_sha256'],
                            trajectory_duration_s=curve.duration)


def require_limits(folder,config):
    """Reject unsupported tables before connecting or preparing any pose."""
    from . import prepared_swing
    if (Path(folder)/'manifest.json').is_file() and json.loads((Path(folder)/'manifest.json').read_bytes()).get('source')==prepared_swing.SOURCE:
        return prepared_swing.require_limits(folder,config)
    table=json.loads((Path(folder)/'servo-targets.json').read_bytes())
    required=dict(table['limits'])
    recipe=Path(folder)/'retiming.json'
    if recipe.is_file():
        metrics=json.loads(recipe.read_bytes()).get('metrics',{})
        for key,name in [('joint_speed','maximum_joint_speed_rad_s'),('acceleration','maximum_joint_acceleration_rad_s2'),('tcp_speed','maximum_tcp_speed_m_s')]:
            if name in metrics:required[key]=metrics[name]
    simulation=Path(folder)/'simulation-metrics.json'
    if simulation.is_file():
        metrics=json.loads(simulation.read_bytes())
        for key,name in [('joint_speed','max_joint_speed_rad_s'),('acceleration','sampled_joint_acceleration_rad_s2'),('tcp_speed','max_tcp_speed_m_s')]:
            if name in metrics:required[key]=max(required[key],metrics[name])
    for key,field in [('joint_speed','joint_speed_limit_rad_s'),('acceleration','joint_acc_limit_rad_s2'),('tcp_speed','tcp_speed_limit_m_s')]:
        if required[key]>config[field]+1e-8:
            raise ValueError('Trajectory requires '+field+' >= '+str(required[key])+
                '; measured configuration has '+str(config[field])+'. No controller limits are changed automatically.')
    return table


def load(folder=DEFAULT):
    folder=Path(folder).resolve()
    manifest=json.loads((folder/'manifest.json').read_bytes())
    from . import prepared_swing
    if manifest.get('source')==prepared_swing.SOURCE:return prepared_swing.load(folder)
    if manifest.get('source')!='GOLF_REALISTIC_TIMING_CANDIDATE':raise ValueError('Unsupported trajectory package')
    for name,expected in manifest['files'].items():
        p=(folder/name).resolve()
        if not p.is_relative_to(folder) or hashlib.sha256(p.read_bytes()).hexdigest()!=expected:
            raise ValueError('Trajectory package file changed: '+name)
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
        raise ValueError('Trajectory must pass realism and saved dynamics')
    recipe=json.loads((folder/'retiming.json').read_bytes())
    curve=RetimedPath(original,recipe['nodes'],recipe['slowness'])
    if abs(curve.duration-simulation['duration_s'])>1e-8:raise ValueError('Timing duration differs from dynamics evidence')
    return swing,curve,dict(**identity,golf_candidate_manifest_sha256=hashlib.sha256((folder/'manifest.json').read_bytes()).hexdigest())


def native_plan(start,duration=20.,total_budget=120.,speed=np.pi,acceleration=12.,tcp_speed=.5,folder=DEFAULT,*,minimum_clearance_m=.008):
    """Prepare the selected mode-0 queue and rebuild its initial approach.

    The local mean joint speed carries the golf phase rhythm into the queue.
    Fillets determine native timing; the matching saved review is checked
    separately before physical execution.
    """
    from . import prepared_swing
    if (Path(folder)/'manifest.json').is_file() and json.loads((Path(folder)/'manifest.json').read_bytes()).get('source')==prepared_swing.SOURCE:
        return prepared_swing.native_plan(start,duration,total_budget,speed,acceleration,tcp_speed,folder,minimum_clearance_m)
    from .continuous_swing import build_plan,command_digest
    swing,curve,identity=load(folder)
    plan=build_plan(start,duration,total_budget,min(speed,.64),min(acceleration,1.),min(tcp_speed,.5),
                    reference=(swing,curve),command_profile='continuous_fast_adaptive',blend_mm=50.,
                    minimum_clearance_m=minimum_clearance_m)
    table=json.loads((Path(folder)/'servo-targets.json').read_bytes())
    native_scale=curve.duration/duration if (table.get('minimum_downswing_acceleration_m_s2') or table.get('timing_profile')=='speed_priority_smooth_braking') else 1.
    previous=np.asarray(plan['address_rad']);last_t=0.
    for row in plan['commands']:
        target=np.asarray(row['target_rad']);dt=(row['source_time_s']-last_t)*native_scale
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
    if table.get('minimum_downswing_acceleration_m_s2'):
        reference_floor=table['minimum_downswing_acceleration_m_s2']
        plan['native_clock_reference_duration_s']=curve.duration
        plan['native_phase_criteria']['reference_minimum_tangential_acceleration_m_s2']=reference_floor
        plan['native_phase_criteria']['minimum_tangential_acceleration_m_s2']=reference_floor*.5
        plan['native_phase_criteria']['measured_acceleration_floor_fraction']=.5
        plan['timing_profile']='positive_downswing_acceleration'
    if table.get('timing_profile')=='speed_priority_smooth_braking':
        plan['native_clock_reference_duration_s']=curve.duration
        plan['native_phase_criteria']['minimum_allowed_tangential_acceleration_m_s2']=table['minimum_allowed_downswing_acceleration_m_s2']
        plan['timing_profile']='speed_priority_smooth_braking'
    plan['command_sha256']=command_digest(plan)
    return plan


def native_realism(review,plan,q,*,target_acceleration_diagnostic=False,downswing_deceleration_diagnostic=False):
    """Raw reported velocity criterion; never differentiate held target positions."""
    from .continuous_swing import project_trace
    from ..core.kinematics import Kinematics
    criteria=plan['native_phase_criteria'];physical=review.get('source')=='PHYSICAL_CONTROLLER_FEEDBACK'
    acceleration_diagnostic = (target_acceleration_diagnostic and
        review.get('source') == 'UFACTORY_STUDIO_SIMULATION')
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
    offset=plan.get('native_tcp_offset_m')
    if offset is not None and offset!=[0.,0.,0.]:raise ValueError('Unsupported experimental native TCP')
    kin=Kinematics('mjcf',tcp_offset=offset) if offset is not None else Kinematics('mjcf')
    speed=np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a,b in zip(q,qd)])
    values=speed[down];drop=float(np.max(np.maximum.accumulate(values)-values))
    braking_floor=criteria.get('minimum_allowed_tangential_acceleration_m_s2')
    passed=bool((braking_floor is not None or drop<=criteria['maximum_tcp_drop_m_s']) and values.min()>=criteria['minimum_tcp_speed_m_s'])
    result=dict(passed=passed,quantity=key,source='NATIVE_GOLF_DOWNSWING_CRITERION',
        maximum_raw_downswing_drop_m_s=drop,allowed_drop_m_s=criteria['maximum_tcp_drop_m_s'] if braking_floor is None else None,
        running_peak_drop_is_acceptance_criterion=braking_floor is None,
        minimum_downswing_speed_m_s=float(values.min()),samples=int(down.sum()),
        raw_velocities_filtered=False,scope='Reported target or actual velocity, explicitly distinguished; not standalone physical approval')
    if values.min()<criteria['minimum_tcp_speed_m_s']:
        raise ValueError('Native golf downswing stands still: '+str(result))
    result['deceleration_diagnostic_only']=bool(downswing_deceleration_diagnostic)
    if not passed and not downswing_deceleration_diagnostic:
        raise ValueError('Native golf downswing decelerates or stands still: '+str(result))
    minimum=criteria.get('minimum_tangential_acceleration_m_s2')
    if minimum or braking_floor is not None:
        from ..analysis.positive_acceleration import tangential_acceleration,assess_positive_acceleration
        acceleration_key='actual_qdd_rad_s2' if physical else 'target_qdd_rad_s2'
        acceleration=review.get(acceleration_key)
        if acceleration is None:
            raw=review.get('raw_controller_telemetry',[])
            if len(raw)!=len(q) or any(acceleration_key not in r for r in raw):
                raise ValueError('Native acceleration review requires explicit '+acceleration_key)
            acceleration=[r[acceleration_key] for r in raw]
        at=tangential_acceleration(kin,q,qd,acceleration)
        if braking_floor is not None:
            result['smooth_braking']=dict(passed=bool(np.all(at[down]>=braking_floor)),minimum_allowed_m_s2=braking_floor,minimum_measured_m_s2=float(at[down].min()))
            result['smooth_braking']['diagnostic_only'] = acceleration_diagnostic or downswing_deceleration_diagnostic
            if not result['smooth_braking']['passed'] and not (acceleration_diagnostic or downswing_deceleration_diagnostic):raise ValueError('Native downswing braking exceeds reviewed bound: '+str(result['smooth_braking']))
        else:
            result['positive_acceleration']=assess_positive_acceleration(at[down],minimum)
            result['positive_acceleration']['diagnostic_only'] = acceleration_diagnostic or downswing_deceleration_diagnostic
            if not result['positive_acceleration']['passed'] and not (acceleration_diagnostic or downswing_deceleration_diagnostic):
                raise ValueError('Native downswing fails positive acceleration: '+str(result['positive_acceleration']))
    return result
