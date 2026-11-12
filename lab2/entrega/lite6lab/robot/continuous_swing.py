r"""
Controller-buffered joint blending: no intermediate target-settling loop.

All swing commands are acknowledged while our own pause is active, then the
whole queue is resumed. Native interpolation must be reviewed from controller
samples; the continuous MuJoCo curve does not establish the blended geometry.

Notas de leitura (PT)
Executor contínuo mode 0: aproximação auditada, pausa própria estacionária, admissão da fila
completa e uma única retoma. Não recupera pausas/falhas preexistentes. Exige revisão nativa da
mesma fila; o movimento matemático de MuJoCo não prova a interpolação do firmware.
"""
import hashlib
import json
import re
import time

import mujoco
import numpy as np

from . import diagnostics as diag, fast_swing
from ..simulation.fluidity_preview import PreviewLimits, audit_reference
from .hardware import checked, sdk_joints
from ..core.kinematics import Kinematics, LIMITS, joint_vector, pose_error
from .sdk_guard import motors_ready
from . import queue_admission
from ..simulation.simulation import CollisionAudit, make_model, set_configuration

MAX_QUEUE = 384
BLEND_MM = .5
TUBE_RAD = .01
MAX_DWELL_S = .15


def native_swing_budget(plan):
    """Separate reference phase time from the bounded native execution window.

    The total motion budget already includes approach; reserve one second for
    completion checks. Startup hold remains separately accounted by the executor.
    Legacy minimal fixtures retain their reference-plus-one-second budget.
    """
    if 'hard_execution_budget_s' not in plan:
        return float(plan['target_swing_duration_s'])+1.
    approach = float(plan['approach_audit']['ideal_duration_s'])
    budget = float(plan['hard_execution_budget_s'])-approach-1.
    if not np.isfinite([approach, budget]).all() or approach < 0 or budget <= 0:
        raise ValueError('Invalid native execution budget after approach reservation')
    return budget


def physical_fast_feedback(arm, config, value):
    """New physical fast profiles monitor actual joints, keeping targets distinct.

    SDK is_real=True silently falls back on old firmware; reject that firmware
    explicitly. Simulated native reviews continue to use controller targets.
    """
    match = re.search(r'(\d+)\.(\d+)\.(\d+)', config.get('firmware_version', ''))
    if match is None or tuple(map(int, match.groups())) < (1, 9, 110):
        raise ValueError('Fast physical monitoring requires firmware >=1.9.110 for actual joint reads')
    actual = sdk_joints(diag.read_value(arm, 'get_servo_angle', is_radian=True, is_real=True))
    return {**value, 'q_controller_target_rad': value['q_measured_rad'],
            'q_measured_rad': actual.tolist(), 'joint_quantity': 'ACTUAL_JOINT_READ_IS_REAL_TRUE'}


def require_native_firmware(config):
    r"""
    Old SDK dispatch falls back to stopped MoveJoint: reject it explicitly.

    Notas de leitura (PT)
    Rejeita firmware inferior ao suporte de blending nativo inspecionado. Evita que o SDK
    substitua silenciosamente a fila contínua por movimentos parados.
    """
    match = re.search(r'(\d+)\.(\d+)\.(\d+)', config.get('firmware_version', ''))
    if match is None or tuple(map(int, match.groups())) < (1, 5, 20):
        raise ValueError('Native joint blending requires firmware >=1.5.20; stopped fallback is forbidden')


class ScaledReference:
    r"""
    Notas de leitura (PT)
    Escala uniformemente o tempo da mesma curva. Cada derivada de ordem n é multiplicada pelo
    fator temporal elevado a n; a geometria e ordem das poses mantêm-se.
    """
    def __init__(self, reference, duration):
        r"""
        Notas de leitura (PT)
        Inicializa ScaledReference.

                Escala uniformemente o tempo da mesma curva. Cada derivada de ordem n é
        multiplicada pelo fator temporal elevado a n; a geometria e ordem das poses mantêm-se.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        self.path = reference
        self.duration = float(duration)
        self.scale = reference.duration/self.duration
        self.times = np.asarray(reference.times)/self.scale

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia q(t·escala) e multiplica a derivada de ordem n por escala^n. Mantém a geometria
        da curva original ao trocar apenas a duração.
        """
        return self.path.at(np.asarray(t)*self.scale, derivative)*self.scale**derivative


def curve_distance_upper_bound(curve, q):
    """Distance to actual curve points; avoids a chord's inaccurate time phase."""
    from scipy.spatial import cKDTree
    curve_points=curve.at(np.unique(np.r_[curve.times,np.linspace(0,curve.duration,20001)]))
    return float(cKDTree(curve_points).query(q,p=np.inf)[0].max())


def command_digest(plan):
    r"""
    Notas de leitura (PT)
    Produz SHA-256 canónico dos alvos, tempos, limites, raios, address, duração e bola. A
    revisão Studio tem de pertencer exatamente a esta fila; a aproximação pode variar sem
    alterar a fila do swing.
    """
    packet = dict(address_rad=plan['address_rad'], commands=plan['commands'],
                  ball_m=plan['ball_m'], duration_s=plan['target_swing_duration_s'],
                  startup_hold_s=plan.get('startup_hold_s'),
                  preload_strategy=plan.get('preload_strategy'))
    if 'native_phase_criteria' in plan:
        packet['native_phase_criteria']=plan['native_phase_criteria']
    return hashlib.sha256(json.dumps(packet, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def adaptive_path_times(curve, kin):
    """Keep phase knots; refine only where a joint line loses the selected shape.

    Sampled chord criteria: 0.006 rad per joint, 2 mm at the virtual TCP,
    0.5 degrees orientation. Every accepted line is collision-audited afterwards.
    """
    pending = list(zip(curve.times[:-1], curve.times[1:]))
    accepted = []
    maxima = np.zeros(3)
    while pending:
        first, last = pending.pop()
        fractions = np.linspace(.125, .875, 7)
        t = first+(last-first)*fractions
        wanted = curve.at(t)
        line = curve.at(first)[None, :]*(1-fractions[:, None])+curve.at(last)[None, :]*fractions[:, None]
        errors = np.array([pose_error(kin.fk(a), kin.fk(b)) for a, b in zip(line, wanted)])
        values = np.column_stack((np.max(abs(line-wanted), axis=1),
                                  np.linalg.norm(errors[:, :3], axis=1),
                                  np.linalg.norm(errors[:, 3:], axis=1)))
        score = np.max(values/np.array([.006, .002, np.deg2rad(.5)]), axis=1)
        if score.max() > 1.:
            if len(pending)+len(accepted) >= 255:
                raise ValueError('Adaptive geometry refinement exceeds the command budget')
            middle = t[int(np.argmax(score))]
            pending.extend(((first, middle), (middle, last)))
        else:
            accepted.append((first, last))
            maxima = np.maximum(maxima, values.max(axis=0))
    times = np.unique(np.asarray(accepted).ravel())
    return times, dict(maximum_sampled_joint_chord_error_rad=float(maxima[0]),
                       maximum_sampled_tcp_chord_error_mm=float(maxima[1]*1000),
                       maximum_sampled_orientation_chord_error_deg=float(np.rad2deg(maxima[2])),
                       criteria='Seven interior samples per accepted chord, then full nominal segment collision audit')


def build_plan(start, duration=25., total_budget=45., speed=.65, acceleration=1., tcp_speed=fast_swing.TCP_SPEED,
               reference=None, scene=None, sampling_nodes=257, command_profile='reference', blend_mm=.5,
               minimum_clearance_m=fast_swing.CLEARANCE):
    r"""
    Audit a time-scaled copy of the approved curve and prepare native commands.

        'passed' concerns the reference and approach. 'execution_ready' additionally
        needs a matching native-controller trace; no stopped swing is substituted.

    Notas de leitura (PT)
    Constrói, sem hardware, a aproximação e a fila contínua da curva selecionada.

        Escala uniformemente a referência para 20-30 s, conserva fases e 257 tempos de base,
    remove alvos exatamente repetidos e calcula raios intermédios em mm. O alvo final pára.
    passed refere-se ao modelo; execution_ready só é acrescentado com revisão nativa
    correspondente.
    """
    if reference is None:
        from ..swing.approved_swing import load_approved
        reference, _ = load_approved()
    swing, original = reference
    if command_profile not in ('reference', 'continuous_fast', 'continuous_fast_adaptive', 'continuous_smooth_adaptive'):
        raise ValueError('Unknown continuous command profile')
    if not np.isfinite(blend_mm) or not .1 <= blend_mm <= 50.:
        raise ValueError('Blending radius cap must be within 0.1..50 mm; every radius is also bounded by adjacent tracks')
    if command_profile == 'reference' and blend_mm != BLEND_MM:
        raise ValueError('The preserved reference profile uses its original 0.5 mm blend cap')
    if isinstance(sampling_nodes, bool) or not isinstance(sampling_nodes, int) or not 33 <= sampling_nodes <= 257:
        raise ValueError('Sampling nodes must be an integer within 33..257')
    if not np.isfinite([duration, total_budget]).all() or not 20 <= duration <= 30 or not 20 <= total_budget <= 120:
        raise ValueError('Continuous swing duration must be 20..30 s; total motion budget 20..120 s')
    # Reuse the proven approach audit, including the optional wrist preparation.
    # Its old swing segments are not executed or used as a continuous-motion audit.
    approach_plan = fast_swing.build_plan(start, duration, min(total_budget, 30.), speed,
        acceleration, tcp_speed, nodes=5, reference=reference, scene=scene, minimum_clearance_m=minimum_clearance_m)
    approach = [row for row in approach_plan['segments'] if row['stage'] == 'approach']
    approach_time = approach_plan['approach_audit']['ideal_duration_s']
    # Keep native commands identical between runs from different initial poses.
    # Do not shorten the swing to squeeze in an approach: review hashes and the
    # phase rhythm must remain valid. Reject an insufficient explicit budget.
    target = float(duration)
    failures = [failure for failure in approach_plan['failures'] if failure.startswith('approach:')]
    if approach_time+target+1. > total_budget:
        failures.append('duration_budget')
    curve = ScaledReference(original, max(target, .001))
    criteria = PreviewLimits(joint_speed=speed, acceleration=acceleration,
                             tcp_speed=tcp_speed, jerk=20., model_acceleration=6.)
    metrics = audit_reference(curve, swing.ball, period=.01, limits=criteria)
    failures.extend('reference:'+name for name in metrics['failures'])
    times = np.unique(np.r_[np.linspace(0., curve.duration, sampling_nodes), curve.times])
    chord_metrics = None
    if command_profile in ('continuous_fast_adaptive', 'continuous_smooth_adaptive'):
        times, chord_metrics = adaptive_path_times(curve, Kinematics('mjcf'))
    q = curve.at(times)
    # Exact duplicate targets can create pointless commands and zero-length arcs.
    keep = np.r_[True, np.max(abs(np.diff(q, axis=0)), axis=1) > 1e-8]
    times, q = times[keep], q[keep]
    kin = Kinematics('mjcf')
    tcp = np.array([kin.fk(qi)[:3, 3] for qi in q])
    commands = []
    polyline_audit = []
    if command_profile != 'reference':
        model = make_model(swing.ball); data = mujoco.MjData(model); collision = CollisionAudit(model)
    for index in range(1, len(times)):
        sample = np.linspace(times[index-1], times[index], 9)
        peak = float(abs(curve.at(sample, 1)).max())
        # radius is in mm even when joint positions/speeds are in radians.
        radius = -1.
        if index < len(times)-1:
            adjacent = min(np.linalg.norm(tcp[index]-tcp[index-1]),
                           np.linalg.norm(tcp[index+1]-tcp[index]))*1000
            radius = min(blend_mm, adjacent*(.45 if command_profile != 'reference' else .25))
            if radius <= 1e-6:
                failures.append('degenerate_blend_track')
        command_speed = min(speed, max(.01, peak))
        if command_profile != 'reference':
            audit = fast_swing._audit_segment(q[index-1], q[index], model, data, collision,
                                              kin, speed, acceleration, tcp_speed, minimum_clearance_m)
            polyline_audit.append(audit)
            failures.extend('polyline:'+name for name in audit['failures'])
            # A command speed is a local velocity ceiling, not a requested
            # arrival time. Do not slow each via point to the old time-law derivative.
            command_speed = audit['speed_rad_s']
        commands.append(dict(target_rad=q[index].tolist(), source_time_s=float(times[index]),
            speed_rad_s=command_speed, acceleration_rad_s2=float(acceleration),
            radius_mm=float(radius)))
    if command_profile == 'continuous_smooth_adaptive':
        # Wider native arcs reduce the 5 mm profile's repeated braking. Reserve
        # speed below each line ceiling: measured blending can exceed the line
        # estimate. This reserve is not a substitute for native trace review.
        for row in commands:
            row['speed_rad_s'] *= .6
            row['acceleration_rad_s2'] *= .6
    if not 2 <= len(commands) <= MAX_QUEUE:
        failures.append('queue_capacity')
    result = dict(schema_version=1, mode='MODE0_BUFFERED_CONTINUOUS_SWING', connected=False,
        source='APPROVED_SIMULATION_REFERENCE', passed=not failures, failures=sorted(set(failures)),
        execution_ready=False, native_geometry_verified=False, fluidity_required=True,
        start_rad=joint_vector(start).tolist(), address_rad=q[0].tolist(), final_rad=q[-1].tolist(),
        ball_m=np.asarray(swing.ball).tolist(), approach_segments=approach,
        approach_audit=approach_plan['approach_audit'], approach_route=approach_plan['approach_route'],
        direct_approach_audit=approach_plan['direct_approach_audit'], commands=commands,
        requested_swing_duration_s=float(duration), target_swing_duration_s=curve.duration,
        ideal_total_duration_s=approach_time+curve.duration, hard_execution_budget_s=float(total_budget),
        reference_audit=metrics, queue_capacity=MAX_QUEUE, fully_preloaded_before_start=True,
        intermediate_settling_waits=0, intermediate_stop_commands=0,
        exact_controller_time_law=False, hardware_qualified=False,
        preload_timeout_s=queue_admission.PRELOAD_TIMEOUT_S,
        startup_hold_s=queue_admission.STARTUP_HOLD_S,
        preload_strategy=queue_admission.PRELOAD_STRATEGY,
        execution_budget_excludes_stationary_preload=True,
        scope='Native positive-radius joint blending. Controller timing and blended geometry differ '
              'from the mathematical reference; a matching controller trace is required before hardware use.')
    if command_profile != 'reference':
        result.update(command_profile=command_profile, blend_cap_mm=float(blend_mm),
                      sampling_nodes=sampling_nodes,
                      nominal_polyline_audit=polyline_audit,
                      adaptive_chord_metrics=chord_metrics,
                      timing_policy='Local reviewed joint/TCP velocity ceilings; native acceleration-limited timing. '
                                    'source_time_s retains path phase only; no intermediate stop commands.')
    if command_profile == 'continuous_smooth_adaptive':
        result.update(smooth_speed_policy=dict(local_velocity_fraction=.6,
                      local_acceleration_fraction=.6,
                      blend_fraction_of_adjacent_tcp_tracks=.45,
                      scope='Reduced local joint/TCP ceilings; native motion must be independently reviewed'),
                      timing_policy='60 percent of each audited line velocity and acceleration ceiling, with native positive-radius '
                                    'blending. source_time_s retains phase only; measured speed ripple and dynamics '
                                    'must be reviewed separately from standstill detection.')
    result['command_sha256'] = command_digest(result)
    return result


def project_trace(q, points):
    r"""
    Distance and monotone path coordinate on a six-dimensional polyline.

    Notas de leitura (PT)
    Projeta amostras de juntas sobre os segmentos de uma polilinha 6D. Devolve distância
    geométrica e progresso, em blocos para limitar memória; não presume que o tempo do
    controlador coincide com o da referência.
    """
    points, q = np.asarray(points), np.atleast_2d(q)
    delta = np.diff(points, axis=0)
    lengths = np.sum(delta*delta, axis=1)
    distances, progress = [], []
    for chunk in np.array_split(q, max(1, int(np.ceil(len(q)/128)))):
        offset = chunk[:, None, :]-points[None, :-1, :]
        fraction = np.clip(np.sum(offset*delta, axis=2)/np.maximum(lengths, 1e-20), 0, 1)
        residual = offset-fraction[..., None]*delta
        square = np.sum(residual*residual, axis=2)
        best = np.argmin(square, axis=1)
        rows = np.arange(len(chunk))
        distances.extend(np.sqrt(square[rows, best]))
        progress.extend((best+fraction[rows, best])/(len(points)-1))
    return np.array(distances), np.array(progress)


def check_feedback_against_review(value, points, reviewed_q, review_source, *, actual_path_diagnostic=False):
    """Compare like quantities; actual path distance can be diagnostic with live geometry."""
    measured = joint_vector(value['q_measured_rad'])
    distance, progress = project_trace(measured, points)
    if distance[0] > TUBE_RAD and not actual_path_diagnostic:
        raise RuntimeError('Measured motion left the reviewed reference tube')
    compare = measured
    quantity = 'q_measured_rad'
    if (review_source == 'UFACTORY_STUDIO_SIMULATION' and
            value.get('joint_quantity') == 'ACTUAL_JOINT_READ_IS_REAL_TRUE'):
        compare = joint_vector(value.get('q_controller_target_rad'))
        quantity = 'q_controller_target_rad'
    review_distance, _ = project_trace(compare, reviewed_q)
    if review_distance[0] > .002:
        raise RuntimeError('Native interpolation mismatch for '+quantity+
                           ': '+str(float(review_distance[0]))+' rad')
    return dict(path_progress=float(progress[0]), actual_reference_distance_rad=float(distance[0]),
                actual_reference_tube_passed=bool(distance[0] <= TUBE_RAD),
                actual_reference_tube_diagnostic_only=actual_path_diagnostic,
                native_comparison_quantity=quantity, native_reference_distance_rad=float(review_distance[0]))


def check_actual_geometry(first, last, scene, minimum_clearance_m):
    """Check observed actual positions and swept interpolants independently of targets."""
    from .session_limits import clearance_margin
    minimum_clearance_m = clearance_margin(minimum_clearance_m)
    model, data, collision = scene
    first, last = joint_vector(first), joint_vector(last)
    gap = .5
    for qi in np.linspace(first, last, max(2, int(np.ceil(abs(last-first).max()/.002))+1)):
        if np.minimum(qi-LIMITS[:,0], LIMITS[:,1]-qi).min() < np.deg2rad(5):
            raise RuntimeError('Actual joints violate the reviewed joint margin')
        set_configuration(model, data, qi)
        current, _, contacts = collision.measure(data)
        gap = min(gap, float(current))
        if current < minimum_clearance_m or contacts:
            raise RuntimeError('Actual motion fails model clearance/contact checks')
    return gap


def assess_fluidity(t, q):
    r"""
    Reject sustained interior standstill; endpoint ramps are excluded.

        This sampled acceptance check does not prove continuous-time behavior.
        A velocity reversal with no dwell is permitted.

    Notas de leitura (PT)
    Estima velocidades entre amostras e rejeita repouso interior prolongado ou gaps de feedback
    excessivos. Exclui rampas nos 5% iniciais/finais e permite inversões instantâneas sem dwell.
    """
    t, q = np.asarray(t, dtype=float), np.asarray(q, dtype=float)
    if (t.ndim != 1 or q.shape != (len(t), 6) or len(t) < 3 or
            not np.isfinite(t).all() or not np.isfinite(q).all() or np.any(np.diff(t) <= 0)):
        raise ValueError('Fluidity requires finite, strictly increasing timestamps and six measured joints')
    dt = np.diff(t)
    pace = np.linalg.norm(np.diff(q, axis=0)/dt[:, None], axis=1)
    elapsed = t[-1]-t[0]
    midpoint = (t[1:]+t[:-1])/2-t[0]
    interior = (midpoint >= .05*elapsed) & (midpoint <= .95*elapsed)
    longest = running = 0.
    for step, slow in zip(dt, (pace < .005) & interior):
        running = running+step if slow else 0.
        longest = max(longest, running)
    return dict(passed=bool(longest < MAX_DWELL_S and dt.max() <= .1),
                maximum_interior_dwell_s=float(longest), maximum_sample_gap_s=float(dt.max()),
                dwell_limit_s=MAX_DWELL_S, joint_speed_norm_threshold_rad_s=.005,
                scope='Sampled standstill detection; excludes the first/last 5 percent and permits instantaneous reversals')


def load_review(path, plan, config):
    r"""
    Validate the actual native interpolation, not another interpolating model.

        The caller supplies a controller/Studio export with t_s and q_rad. This
        function cannot authenticate a hand-labelled file; provenance is recorded.

    Notas de leitura (PT)
    Valida uma captura nativa da mesma fila, robô e firmware. Audita extremos, ordem, derivações
    temporais, velocidades/acelerações, margem e folgas, incluindo interpolantes entre amostras;
    não aceita arrays MuJoCo como medição nativa.
    """
    from pathlib import Path
    if config:
        require_native_firmware(config)
    raw = Path(path).read_bytes()
    review = json.loads(raw)
    from .target_acceleration import diagnostic_only
    acceleration_diagnostic = diagnostic_only(review, config or {})
    from .transient_speed import virtual_policy, assess as assess_transient_speed
    transient_targets = virtual_policy(review, config or {})
    from .active_tcp import review_binding
    binding = review_binding(config) if config else None
    if binding is not None and review.get('active_tcp_binding') != binding:
        raise ValueError('Native review must bind the current TCP, payload, frames and speed limits')
    if review.get('source') not in ('UFACTORY_STUDIO_SIMULATION', 'PHYSICAL_CONTROLLER_FEEDBACK'):
        raise ValueError('A native controller/Studio trace is required; MuJoCo is not native blending evidence')
    if review.get('command_sha256') != plan['command_sha256']:
        raise ValueError('Native trace belongs to different commands, timing or blending radii')
    if (not config or review.get('robot_serial') != config['robot_serial'] or
            review.get('firmware_version') != config['firmware_version']):
        raise ValueError('Native trace identity/firmware must match the reviewed controller configuration')
    t, q = np.asarray(review['t_s'], dtype=float), np.asarray(review['q_rad'], dtype=float)
    fluidity = assess_fluidity(t, q)
    if len(t) < 101 or np.diff(t).max() > .02+1e-9 or not fluidity['passed']:
        raise ValueError('Native trace has insufficient coverage or intermediate standstill')
    if t[-1]-t[0] > native_swing_budget(plan):
        raise ValueError('Measured native duration does not fit the execution budget')
    if max(abs(q[0]-plan['address_rad']).max(), abs(q[-1]-plan['final_rad']).max()) > .001:
        raise ValueError('Native trace does not cover both swing endpoints')
    raw_active_peak = 0.
    if binding is not None:
        from .active_tcp import review_kinematics
        prefix = 'actual' if review['source'] == 'PHYSICAL_CONTROLLER_FEEDBACK' else 'target'
        qd = np.asarray(review.get(prefix+'_qd_rad_s', []), dtype=float)
        qdd = np.asarray(review.get(prefix+'_qdd_rad_s2', []), dtype=float)
        if (qd.shape != q.shape or qdd.shape != q.shape or
                not np.isfinite(qd).all() or not np.isfinite(qdd).all()):
            raise ValueError('Active TCP review requires complete unfiltered native velocities and accelerations')
        kin_active = review_kinematics(config)
        raw_active_peak = max(float(np.linalg.norm(kin_active.jacobian(x)[:3]@v)) for x,v in zip(q,qd))
        if (abs(qd).max() > config['joint_speed_limit_rad_s']+1e-3 or
                (not acceleration_diagnostic and abs(qdd).max() > config['joint_acc_limit_rad_s2']+1e-3) or
                (not transient_targets and raw_active_peak > config['tcp_speed_limit_m_s']+1e-3)):
            raise ValueError('Unfiltered native feedback exceeds active TCP or joint limits')
    points = np.array([plan['address_rad'], *[row['target_rad'] for row in plan['commands']]])
    distance, progress = project_trace(q, points)
    if distance.max() > TUBE_RAD or np.diff(progress).min() < -.01:
        raise ValueError('Native blending leaves the reviewed reference path or reverses its order')
    if plan.get('command_profile', 'reference') != 'reference':
        from ..swing.approved_swing import load_approved
        (_, selected), identity = load_approved()
        if plan.get('experimental_candidate_folder'):
            from .prepared_swing import selected_geometry
            selected, identity = selected_geometry(plan['experimental_candidate_folder'])
            if identity['golf_candidate_manifest_sha256'] != plan.get('golf_candidate_manifest_sha256'):
                raise ValueError('Experimental geometry package does not match reviewed plan')
        reference_hash = plan.get('reference_sha256', plan.get('reference', {}).get('reference_sha256'))
        if reference_hash != identity['reference_sha256']:
            raise ValueError('Fast native review must identify the selected mathematical curve')
        phase_key='original_source_s' if plan.get('realism_required') else 'source_time_s'
        phase_times = np.r_[0., [row[phase_key] for row in plan['commands']]]
        phase = np.interp(progress, np.linspace(0., 1., len(points)), phase_times)
        selected_q = selected.at(phase if plan.get('realism_required') else phase/plan['target_swing_duration_s']*selected.duration)
        curve_deviation = float(abs(q-selected_q).max())
        if plan.get('experimental_candidate_folder'):
            # A chord projection is not a time parameter on a curved spline.
            # Each nearest sample is an actual point of the verified curve;
            # its distance is a conservative upper bound on distance to it.
            curve_deviation = curve_distance_upper_bound(selected,q)
        if curve_deviation > TUBE_RAD:
            raise ValueError('Fast native interpolation leaves the original selected-curve tube')
    golf_review=None
    if plan.get('realism_required'):
        from .selected_swing import native_realism
        braking_policy=config.get('experimental_downswing_braking_policy','enforce')
        if braking_policy not in ('enforce','diagnostic_only'):
            raise ValueError('Unknown experimental downswing braking policy')
        golf_review=native_realism(review,plan,q,target_acceleration_diagnostic=acceleration_diagnostic,
            downswing_deceleration_diagnostic=bool(plan.get('experimental') and braking_policy=='diagnostic_only'))
    dt = np.diff(t)
    velocity = np.diff(q, axis=0)/dt[:, None]
    acceleration = np.diff(velocity, axis=0)/((dt[1:]+dt[:-1])/2)[:, None]
    if abs(velocity).max() > config['joint_speed_limit_rad_s']+1e-3:
        raise ValueError('Native trace joint speed '+str(float(abs(velocity).max()))+
                         ' rad/s exceeds configured '+str(config['joint_speed_limit_rad_s'])+' rad/s')
    if not acceleration_diagnostic and abs(acceleration).max() > config['joint_acc_limit_rad_s2']+1e-3:
        raise ValueError('Native trace exceeds configured joint acceleration')
    m = make_model(plan['ball_m']); d = mujoco.MjData(m); audit = CollisionAudit(m)
    from .active_tcp import review_kinematics
    kin = review_kinematics(config)
    if plan.get('experimental_candidate_folder'):
        from .active_tcp import validate_frame
        if not np.allclose(validate_frame(config),np.eye(4),atol=1e-8,rtol=0):
            raise ValueError('Experimental zero-TCP plan requires the matching configured zero TCP')
        kin=Kinematics('mjcf',tcp_offset=[0.,0.,0.])
    gap, contacts, tcp = .5, 0, raw_active_peak
    interval_tcp = []
    # Include between-record joint interpolants at <=0.002 rad increments.
    for index, (first, last) in enumerate(zip(q[:-1], q[1:])):
        count = max(2, int(np.ceil(abs(last-first).max()/.002))+1)
        current_tcp = 0.
        for qi in np.linspace(first, last, count):
            set_configuration(m, d, qi)
            current, _, bad = audit.measure(d)
            gap, contacts = min(gap, current), contacts+len(bad)
            current_tcp = max(current_tcp, float(np.linalg.norm(kin.jacobian(qi)[:3]@velocity[index])))
        interval_tcp.append(current_tcp)
        tcp = max(tcp,current_tcp)
    transient_report = None
    if transient_targets:
        raw_qd=np.asarray(review.get('target_qd_rad_s'),dtype=float)
        if raw_qd.shape!=q.shape or not np.isfinite(raw_qd).all():raise ValueError('Complete raw target velocities required')
        raw_tcp=np.array([np.linalg.norm(kin.jacobian(qi)[:3]@v) for qi,v in zip(q,raw_qd)])
        transient_report=dict(raw_targets=assess_transient_speed(t,raw_tcp,config['tcp_speed_limit_m_s']),
            position_derived=assess_transient_speed(t[:-1],np.asarray(interval_tcp),config['tcp_speed_limit_m_s']))
        if not all(row['passed'] for row in transient_report.values()):
            raise ValueError('Sustained virtual TCP speed excess: '+str(transient_report))
    margin = float(np.minimum(q-LIMITS[:, 0], LIMITS[:, 1]-q).min())
    from .session_limits import clearance_margin
    required_clearance = clearance_margin(config.get('minimum_clearance_m', .008))
    if gap < required_clearance or contacts or margin < np.deg2rad(5) or (not transient_targets and tcp > config['tcp_speed_limit_m_s']+1e-3):
        raise ValueError('Native trace fails clearance, contact, joint margin or TCP speed checks')
    return dict(source=review['source'], sha256=hashlib.sha256(raw).hexdigest(),
                command_sha256=plan['command_sha256'], native_geometry_verified=True,
                simulation_target_acceleration_diagnostic_only=acceleration_diagnostic,
                physical_acceleration_verified=review['source']=='PHYSICAL_CONTROLLER_FEEDBACK',
                clearance_criterion_m=required_clearance,
                joint_speed_acceptance_limit_rad_s=config['joint_speed_limit_rad_s'],
                virtual_target_tcp_transients=transient_report,
                required_controller_tcp_cap_m_s=(config['tcp_speed_limit_m_s'] if transient_report is not None else tcp),
                max_position_derived_joint_acceleration_rad_s2=float(abs(acceleration).max()),
                fluidity=fluidity, golf_realism=golf_review, minimum_clearance_m=float(gap), max_tcp_speed_m_s=tcp,
                max_reference_deviation_rad=float(distance.max()), samples=len(t)), (t, q)


def check_terminal_feedback(value, queue, final, elapsed, settle_since):
    """Allow one second for actual joints after an empty queue reaches its final target."""
    error = float(abs(joint_vector(value['q_measured_rad'])-joint_vector(final)).max())
    if value['state'] != 2 or error <= .001:
        return settle_since
    target = value.get('q_controller_target_rad')
    if queue == 0 and target is not None and abs(joint_vector(target)-joint_vector(final)).max() <= .001:
        settle_since = elapsed if settle_since is None else settle_since
        if elapsed-settle_since >= 1.:
            raise RuntimeError('Final actual joints did not settle within 1 s: maximum error '+str(error)+' rad')
        return settle_since
    if elapsed > .1:
        raise RuntimeError('Intermediate standstill: mandatory continuous swing was not achieved')
    if queue == 0:
        raise RuntimeError('Swing queue drained before the final pose')
    return settle_since


def authorize_motion(serial, journal, input_fn=input, confirm_motion=True):
    """An explicit CLI execution request can replace the interactive phrase."""
    if confirm_motion:
        if input_fn('Workspace clear, E-stop accessible. Type MOVE '+serial+': ') != 'MOVE '+serial:
            raise RuntimeError('Motion confirmation declined')
        journal.write('motion_authorized', robot_serial=serial, authorization='interactive_phrase')
    else:
        journal.write('motion_authorized', robot_serial=serial, authorization='explicit_cli_connect_execute')


def execute(arm, config, journal, duration=25., total_budget=45., enable=False,
            input_fn=input, clock=time.perf_counter, sleep=time.sleep,
            reference=None, reference_metadata=None, review_path=None,
            command_profile='reference', blend_mm=.5, sampling_nodes=257,trajectory_folder=None,
            confirm_motion=True):
    r"""
    Approach, pause while stationary, preload, verify the full queue, resume once.

        State 0 is used only to resume this invocation's own deliberate pause after
        a fault-free recheck. An existing pause/stop/fault is never recovered.

    Notas de leitura (PT)
    Aproximação -> address parado -> pausa própria -> preload completo -> uma retoma ->
    monitorização/aceitação.

        Antes da primeira transmissão exige plano/revisão correspondentes, preflight e
    autorização interativa ou explícita do CLI. Durante o movimento verifica deadline,
    fila, geometria real e falhas.
    No abort pede state 4; uma falha desse pedido exige E-stop físico. Nunca recupera uma pausa
    ou erro preexistente.
    """
    fast_swing.validate_fast_config(config)
    require_native_firmware(config)
    core = getattr(arm, 'arm', None)
    if core is not None and (core._check_is_pause or core._check_cmdnum_limit):
        raise ValueError('Use the guarded nonblocking SDK connector for paused-queue admission')
    if review_path is None:
        raise ValueError('Continuous execution requires --review with the matching native-controller trace')
    initial = diag.snapshot(arm)
    if command_profile != 'reference':
        initial = physical_fast_feedback(arm, config, initial)
    profile_options = (dict(command_profile=command_profile, blend_mm=blend_mm, sampling_nodes=sampling_nodes)
                       if command_profile != 'reference' or blend_mm != .5 or sampling_nodes != 257 else {})
    if trajectory_folder is not None:
        from .selected_swing import native_plan
        from .active_tcp import planning_tcp_cap
        from .session_limits import command_joint_speed
        plan=native_plan(initial['q_measured_rad'],duration,total_budget,
            command_joint_speed(config),config['joint_acc_limit_rad_s2'],
            planning_tcp_cap(config),folder=trajectory_folder,
            minimum_clearance_m=config.get('minimum_clearance_m', .008))
    else:
        from .active_tcp import planning_tcp_cap
        from .session_limits import command_joint_speed
        plan = build_plan(initial['q_measured_rad'], duration, total_budget,
            command_joint_speed(config), config['joint_acc_limit_rad_s2'],
            planning_tcp_cap(config), reference=reference,
            minimum_clearance_m=config.get('minimum_clearance_m', .008), **profile_options)
    if reference_metadata:
        plan.update(reference_metadata)
    journal.write('continuous_plan', plan=plan)
    if not plan['passed']:
        raise ValueError('Continuous plan rejected: '+', '.join(plan['failures']))
    native_review, trace = load_review(review_path, plan, config)
    plan.update(execution_ready=True, native_geometry_verified=True, native_review=native_review)
    maximum_speed = max(row['speed_rad_s'] for row in [*plan['approach_segments'], *plan['commands']])
    maximum_tcp = max(plan['reference_audit']['max_tcp_speed_m_s'],
                      plan['approach_audit']['tcp_speed_bound_m_s'],
                      native_review.get('required_controller_tcp_cap_m_s', native_review['max_tcp_speed_m_s']))
    info = fast_swing.live_preflight(arm, config, plan['start_rad'], maximum_speed, maximum_tcp)
    journal.base['firmware_version'] = info['firmware_version']
    actual_scene = None
    if command_profile != 'reference':
        actual_model = make_model(plan['ball_m'])
        actual_scene = (actual_model, mujoco.MjData(actual_model), CollisionAudit(actual_model))
    actual_path_policy = config.get('actual_path_tube_policy', 'enforce')
    if actual_path_policy not in ('enforce', 'diagnostic_with_live_geometry'):
        raise ValueError('Unknown actual path tube policy')
    actual_path_diagnostic = actual_path_policy == 'diagnostic_with_live_geometry'
    if actual_path_diagnostic and actual_scene is None:
        raise ValueError('Diagnostic actual path distance requires live actual geometry checks')
    print(json.dumps(dict(robot=info['robot_serial'], mode='CONTINUOUS BUFFERED JOINT BLENDING',
        approach_route=plan['approach_route'], approach_targets_deg=[np.rad2deg(row['target_rad']).tolist()
            for row in plan['approach_segments']], preloaded_swing_commands=len(plan['commands']),
        intermediate_settling_waits=0, native_review_sha256=native_review['sha256']), indent=2))
    authorize_motion(info['robot_serial'], journal, input_fn, confirm_motion)
    fast_swing.live_preflight(arm, config, plan['start_rad'], maximum_speed, maximum_tcp)
    active = completed = False
    began = clock(); deadline = began+total_budget

    def state(expected_states):
        r"""
        Notas de leitura (PT)
        Guarda de feedback do executor: verifica deadline, ligação recente, modo, estados
        permitidos e códigos de falha. Uma condição inesperada propaga-se para o caminho de
        abort; não recupera o controlador automaticamente.
        """
        if clock() >= deadline:
            raise TimeoutError('Continuous swing execution budget exceeded')
        value = diag.snapshot(arm)
        if command_profile != 'reference':
            value = physical_fast_feedback(arm, config, value)
        if (value['mode'] != 0 or value['state'] not in expected_states or
                value['error_code'] or value['warning_code']):
            journal.write('controller_state_rejected', **value, expected_states=list(expected_states))
            raise RuntimeError('Fault or unexpected controller feedback: '
                f"mode={value['mode']}, state={value['state']}, error={value['error_code']}, "
                f"warning={value['warning_code']}, expected_states={expected_states}; no automatic recovery")
        return value

    def at_pose(value, target):
        r"""
        Notas de leitura (PT)
        Compara as seis juntas medidas com o alvo dentro da tolerância articular. Esta condição
        é usada juntamente com estado e fila, nunca como prova isolada de conclusão segura.
        """
        return np.max(abs(np.array(value['q_measured_rad'])-target)) <= .001

    try:
        if enable:
            active = True
            checked(arm.motion_enable(enable=True), 'motion_enable')
        if not motors_ready(arm):
            raise RuntimeError('Motors must already be ready')
        previous = np.array(plan['start_rad'])
        for row in plan['approach_segments']:
            value = state((2,))
            if not at_pose(value, previous) or diag.read_value(arm, 'get_cmdnum') != 0:
                raise RuntimeError('Start or queue changed before approach')
            active = True
            target = np.array(row['target_rad'])
            checked(arm.set_servo_angle(angle=target.tolist(), is_radian=True, relative=False,
                speed=row['speed_rad_s'], mvacc=row['acceleration_rad_s2'], radius=-1,
                wait=False), 'approach')
            settled = 0
            while settled < 2:
                value = state((1, 2)); measured = np.array(value['q_measured_rad'])
                if (np.any(measured < np.minimum(previous, target)-.005) or
                        np.any(measured > np.maximum(previous, target)+.005)):
                    raise RuntimeError('Approach left its audited joint envelope')
                settled = settled+1 if value['state'] == 2 and at_pose(value, target) and diag.read_value(arm, 'get_cmdnum') == 0 else 0
                journal.write('approach_feedback', **value, duration_s=clock()-began)
                sleep(.02)
            previous = target
        value = state((2,))
        if not at_pose(value, plan['address_rad']) or diag.read_value(arm, 'get_cmdnum') != 0:
            raise RuntimeError('Address must be settled before preloading the continuous swing')
        active = True
        preload_began, motion_deadline = clock(), deadline
        deadline = preload_began+plan['preload_timeout_s']
        hold_began = queue_admission.begin(arm, plan, journal, state, clock, sleep)
        # The installed guarded connector has check_is_pause=False and
        # check_cmdnum_limit=False. Our bounded checks replace SDK blocking.
        for index, row in enumerate(plan['commands']):
            value = state((3,))
            if not at_pose(value, plan['address_rad']) or diag.read_value(arm, 'get_cmdnum') != index:
                raise RuntimeError('Controller moved or did not retain the complete paused queue')
            checked(arm.set_servo_angle(angle=row['target_rad'], is_radian=True, relative=False,
                speed=row['speed_rad_s'], mvacc=row['acceleration_rad_s2'], radius=row['radius_mm'],
                wait=False), 'queue blended joint target')
            journal.write('swing_command_buffered', index=index, **row)
        value = state((3,))
        if not at_pose(value, plan['address_rad']) or diag.read_value(arm, 'get_cmdnum') != len(plan['commands']):
            raise RuntimeError('Complete swing queue was not acknowledged; refusing to start')
        journal.write('whole_swing_preloaded', commands=len(plan['commands']))
        preload_duration = clock()-preload_began
        deadline = motion_deadline+plan['startup_hold_s']
        journal.write('stationary_preload_completed', duration_s=preload_duration)
        # Retoma única, após confirmação da fila completa e estado sem falhas.
        queue_admission.check_resume_deadline(hold_began, clock)
        checked(arm.set_state(0), 'resume our fully buffered, fault-free swing')
        queue_admission.wait_for_motion_window(arm, plan, journal, state, hold_began, clock, sleep,
                                              allow_resume_transition=True)
        swing_began = clock()
        samples_t, samples_q = [], []
        settled = 0
        points = np.array([plan['address_rad'], *[row['target_rad'] for row in plan['commands']]])
        previous_actual = np.array(plan['address_rad'])
        final_settle_since = None
        while settled < 2:
            value = state((1, 2)); measured = np.array(value['q_measured_rad'])
            queue = diag.read_value(arm, 'get_cmdnum')
            try:
                actual_gap = None
                if actual_scene is not None:
                    actual_gap = check_actual_geometry(
                        previous_actual, measured, actual_scene, config.get('minimum_clearance_m', .008))
                feedback_checks = check_feedback_against_review(value, points, trace[1], native_review['source'],
                    actual_path_diagnostic=actual_path_diagnostic)
                if actual_gap is not None:
                    feedback_checks['actual_minimum_model_clearance_m'] = actual_gap
            except (ValueError, RuntimeError) as exc:
                journal.write('continuous_feedback_rejected', **value, error=str(exc),
                              swing_time_s=clock()-swing_began, queue_count=queue)
                raise
            previous_actual = measured
            elapsed = clock()-swing_began
            try:
                previous_settle_since = final_settle_since
                final_settle_since = check_terminal_feedback(value, queue, plan['final_rad'], elapsed, final_settle_since)
                if previous_settle_since is None and final_settle_since is not None:
                    journal.write('final_actual_settling', **value, queue_count=queue,
                                  swing_time_s=elapsed, settling_timeout_s=1.)
            except RuntimeError as exc:
                journal.write('continuous_feedback_rejected', **value, error=str(exc),
                              swing_time_s=elapsed, queue_count=queue)
                raise
            samples_t.append(elapsed); samples_q.append(measured)
            journal.write('continuous_feedback', **value, duration_s=clock()-began,
                          swing_time_s=elapsed, queue_count=queue, **feedback_checks)
            settled = settled+1 if value['state'] == 2 and queue == 0 and at_pose(value, plan['final_rad']) else 0
            sleep(.02)
        acceptance = assess_fluidity(samples_t, samples_q)
        journal.write('fluidity_acceptance', **acceptance)
        if not acceptance['passed']:
            raise RuntimeError('Measured swing failed the mandatory fluidity acceptance check')
        completed = True
        plan.update(measured_fluidity=acceptance, measured_swing_duration_s=clock()-swing_began)
        journal.write('completed_continuous_swing', duration_s=clock()-began,
                      final_q_rad=samples_q[-1].tolist(), measured_fluidity=acceptance)
        return plan
    except BaseException as exc:
        journal.write('failed', error=str(exc) or type(exc).__name__, duration_s=clock()-began)
        raise
    finally:
        if active and not completed:
            try:
                # Falha: descartar a fila parcial; nunca tentar recuperar e mover.
                checked(arm.set_state(4), 'abort and discard incomplete queue')
                journal.write('software_stop_requested')
            except BaseException as exc:
                journal.write('STOP_FAILED_USE_PHYSICAL_ESTOP', error=str(exc))
                raise RuntimeError('Software stop failed; use physical E-stop') from exc
