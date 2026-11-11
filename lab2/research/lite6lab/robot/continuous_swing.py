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
from .hardware import checked
from ..core.kinematics import Kinematics, LIMITS, joint_vector
from .sdk_guard import motors_ready
from ..simulation.simulation import CollisionAudit, make_model, set_configuration

MAX_QUEUE = 384
BLEND_MM = .5
TUBE_RAD = .01
MAX_DWELL_S = .15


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


def command_digest(plan):
    r"""
    Notas de leitura (PT)
    Produz SHA-256 canónico dos alvos, tempos, limites, raios, address, duração e bola. A
    revisão Studio tem de pertencer exatamente a esta fila; a aproximação pode variar sem
    alterar a fila do swing.
    """
    packet = dict(address_rad=plan['address_rad'], commands=plan['commands'],
                  ball_m=plan['ball_m'], duration_s=plan['target_swing_duration_s'])
    return hashlib.sha256(json.dumps(packet, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def build_plan(start, duration=25., total_budget=45., speed=.65, acceleration=1., tcp_speed=.25,
               reference=None, scene=None):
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
    if not np.isfinite([duration, total_budget]).all() or not 20 <= duration <= 30 or not 20 <= total_budget <= 120:
        raise ValueError('Continuous swing duration must be 20..30 s; total motion budget 20..120 s')
    # Reuse the proven approach audit, including the optional wrist preparation.
    # Its old swing segments are not executed or used as a continuous-motion audit.
    approach_plan = fast_swing.build_plan(start, duration, min(total_budget, 30.), speed,
        acceleration, tcp_speed, nodes=5, reference=reference, scene=scene)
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
    times = np.unique(np.r_[np.linspace(0., curve.duration, 257), curve.times])
    q = curve.at(times)
    # Exact duplicate targets can create pointless commands and zero-length arcs.
    keep = np.r_[True, np.max(abs(np.diff(q, axis=0)), axis=1) > 1e-8]
    times, q = times[keep], q[keep]
    kin = Kinematics('mjcf')
    tcp = np.array([kin.fk(qi)[:3, 3] for qi in q])
    commands = []
    for index in range(1, len(times)):
        sample = np.linspace(times[index-1], times[index], 9)
        peak = float(abs(curve.at(sample, 1)).max())
        # radius is in mm even when joint positions/speeds are in radians.
        radius = -1.
        if index < len(times)-1:
            adjacent = min(np.linalg.norm(tcp[index]-tcp[index-1]),
                           np.linalg.norm(tcp[index+1]-tcp[index]))*1000
            radius = min(BLEND_MM, adjacent*.25)
            if radius <= 1e-6:
                failures.append('degenerate_blend_track')
        commands.append(dict(target_rad=q[index].tolist(), source_time_s=float(times[index]),
            speed_rad_s=min(speed, max(.01, peak)), acceleration_rad_s2=float(acceleration),
            radius_mm=float(radius)))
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
        preload_timeout_s=10., execution_budget_excludes_stationary_preload=True,
        scope='Native positive-radius joint blending. Controller timing and blended geometry differ '
              'from the mathematical reference; a matching controller trace is required before hardware use.')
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
    if t[-1]-t[0] > plan['target_swing_duration_s']+1.:
        raise ValueError('Measured native duration does not fit the execution budget')
    if max(abs(q[0]-plan['address_rad']).max(), abs(q[-1]-plan['final_rad']).max()) > .001:
        raise ValueError('Native trace does not cover both swing endpoints')
    points = np.array([plan['address_rad'], *[row['target_rad'] for row in plan['commands']]])
    distance, progress = project_trace(q, points)
    if distance.max() > TUBE_RAD or np.diff(progress).min() < -.01:
        raise ValueError('Native blending leaves the reviewed reference path or reverses its order')
    dt = np.diff(t)
    velocity = np.diff(q, axis=0)/dt[:, None]
    acceleration = np.diff(velocity, axis=0)/((dt[1:]+dt[:-1])/2)[:, None]
    if (abs(velocity).max() > config['joint_speed_limit_rad_s']+1e-3 or
            abs(acceleration).max() > config['joint_acc_limit_rad_s2']+1e-3):
        raise ValueError('Native trace exceeds configured joint speed/acceleration')
    m = make_model(plan['ball_m']); d = mujoco.MjData(m); audit = CollisionAudit(m)
    kin = Kinematics('mjcf')
    gap, contacts, tcp = .5, 0, 0.
    # Include between-record joint interpolants at <=0.002 rad increments.
    for index, (first, last) in enumerate(zip(q[:-1], q[1:])):
        count = max(2, int(np.ceil(abs(last-first).max()/.002))+1)
        for qi in np.linspace(first, last, count):
            set_configuration(m, d, qi)
            current, _, bad = audit.measure(d)
            gap, contacts = min(gap, current), contacts+len(bad)
            tcp = max(tcp, float(np.linalg.norm(kin.jacobian(qi)[:3]@velocity[index])))
    margin = float(np.minimum(q-LIMITS[:, 0], LIMITS[:, 1]-q).min())
    if gap < .008 or contacts or margin < np.deg2rad(5) or tcp > config['tcp_speed_limit_m_s']+1e-3:
        raise ValueError('Native trace fails clearance, contact, joint margin or TCP speed checks')
    return dict(source=review['source'], sha256=hashlib.sha256(raw).hexdigest(),
                command_sha256=plan['command_sha256'], native_geometry_verified=True,
                fluidity=fluidity, minimum_clearance_m=float(gap), max_tcp_speed_m_s=tcp,
                max_reference_deviation_rad=float(distance.max()), samples=len(t)), (t, q)


def execute(arm, config, journal, duration=25., total_budget=45., enable=False,
            input_fn=input, clock=time.monotonic, sleep=time.sleep,
            reference=None, reference_metadata=None, review_path=None):
    r"""
    Approach, pause while stationary, preload, verify the full queue, resume once.

        State 0 is used only to resume this invocation's own deliberate pause after
        a fault-free recheck. An existing pause/stop/fault is never recovered.

    Notas de leitura (PT)
    Aproximação -> address parado -> pausa própria -> preload completo -> uma retoma ->
    monitorização/aceitação.

        Antes da primeira transmissão exige plano/revisão correspondentes, preflight e
    confirmação MOVE <serial>. Durante o movimento verifica deadline, fila, trajetória e falhas.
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
    plan = build_plan(initial['q_measured_rad'], duration, total_budget,
        config['joint_speed_limit_rad_s'], config['joint_acc_limit_rad_s2'],
        config['tcp_speed_limit_m_s'], reference=reference)
    if reference_metadata:
        plan.update(reference_metadata)
    journal.write('continuous_plan', plan=plan)
    if not plan['passed']:
        raise ValueError('Continuous plan rejected: '+', '.join(plan['failures']))
    native_review, trace = load_review(review_path, plan, config)
    plan.update(execution_ready=True, native_geometry_verified=True, native_review=native_review)
    maximum_speed = max(row['speed_rad_s'] for row in [*plan['approach_segments'], *plan['commands']])
    maximum_tcp = max(plan['reference_audit']['max_tcp_speed_m_s'],
                      plan['approach_audit']['tcp_speed_bound_m_s'], native_review['max_tcp_speed_m_s'])
    info = fast_swing.live_preflight(arm, config, plan['start_rad'], maximum_speed, maximum_tcp)
    journal.base['firmware_version'] = info['firmware_version']
    print(json.dumps(dict(robot=info['robot_serial'], mode='CONTINUOUS BUFFERED JOINT BLENDING',
        approach_route=plan['approach_route'], approach_targets_deg=[np.rad2deg(row['target_rad']).tolist()
            for row in plan['approach_segments']], preloaded_swing_commands=len(plan['commands']),
        intermediate_settling_waits=0, native_review_sha256=native_review['sha256']), indent=2))
    if input_fn('Workspace clear, E-stop accessible. Type MOVE '+info['robot_serial']+': ') != 'MOVE '+info['robot_serial']:
        raise RuntimeError('Motion confirmation declined')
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
        if (value['mode'] != 0 or value['state'] not in expected_states or
                value['error_code'] or value['warning_code']):
            raise RuntimeError('Fault or unexpected controller mode/state; no automatic resume/recovery')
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
        # Só esta pausa deliberada pode ser retomada por esta execução.
        checked(arm.set_state(3), 'pause stationary controller for preloading')
        preload_began, motion_deadline = clock(), deadline
        deadline = preload_began+plan['preload_timeout_s']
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
        deadline = motion_deadline+preload_duration
        journal.write('stationary_preload_completed', duration_s=preload_duration)
        # Retoma única, após confirmação da fila completa e estado sem falhas.
        checked(arm.set_state(0), 'resume our fully buffered, fault-free swing')
        swing_began = clock()
        samples_t, samples_q = [], []
        settled = 0
        points = np.array([plan['address_rad'], *[row['target_rad'] for row in plan['commands']]])
        while settled < 2:
            value = state((1, 2)); measured = np.array(value['q_measured_rad'])
            queue = diag.read_value(arm, 'get_cmdnum')
            distance, progress = project_trace(measured, points)
            if distance[0] > TUBE_RAD:
                raise RuntimeError('Measured motion left the reviewed reference tube')
            review_distance, _ = project_trace(measured, trace[1])
            if review_distance[0] > .002:
                raise RuntimeError('Measured motion disagrees with the reviewed native interpolation')
            elapsed = clock()-swing_began
            if elapsed > .1 and value['state'] == 2 and not at_pose(value, plan['final_rad']):
                raise RuntimeError('Intermediate standstill: mandatory continuous swing was not achieved')
            if queue == 0 and not at_pose(value, plan['final_rad']):
                raise RuntimeError('Swing queue drained before the final pose')
            samples_t.append(elapsed); samples_q.append(measured)
            journal.write('continuous_feedback', **value, duration_s=clock()-began,
                          swing_time_s=elapsed, queue_count=queue, path_progress=float(progress[0]))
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
