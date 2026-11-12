r"""
Sparse mode-0 swing with a checked approach and a bounded execution window.

Controller joint moves use its own timing, not a Windows servo stream. Ideal
trapezoidal estimates are planning estimates, not measured controller timing.
No blending is used: every sampled nominal joint segment can be audited.

Notas de leitura (PT)
Planeador/executor mode 0 com alvos parados e auditoria da aproximação. O executor contínuo
reutiliza aqui a preparação da aproximação, não os seus segmentos parados como substituto do
swing. Tempos são estimativas; raios, velocidades, limites e feedback exigem revisão física.
"""
import ipaddress
import json
import time
import numpy as np
from . import diagnostics as diag
from .hardware import checked, preflight, sdk_pose, from_sdk_pose
from ..core.kinematics import Kinematics, LIMITS, joint_vector, pose_error, transform, validate_transform
from .session import SDK_VERSION
from .sdk_guard import motors_ready

JOINT_SPEED = 1.0
JOINT_ACC = 1.0
# Lite6 Hardware Manual v2.6.2, PDF pages 2 and 49: 500 mm/s.
TCP_SPEED = .5
CLEARANCE = .008
OPERATOR_CHECKS = ('mounting_reviewed', 'workspace_reviewed', 'estop_verified',
                   'operator_authorized', 'scene_matches_simulation',
                   'gripper_open_verified', 'mode0_interpolation_reviewed')


def move_time(distance, speed, acceleration):
    r"""
    Notas de leitura (PT)
    Estima duração triangular/trapezoidal de um deslocamento com caps de velocidade/aceleração.
    É uma estimativa ideal do planeador, sem reproduzir jerk ou scheduling reais do controlador.
    """
    if distance <= 1e-12:
        return 0.
    return (2*np.sqrt(distance/acceleration) if distance <= speed**2/acceleration
            else distance/speed+speed/acceleration)


def _audit_segment(first, last, model, data, audit, kin, speed, acceleration, tcp_speed, minimum_clearance_m=CLEARANCE):
    r"""
    Notas de leitura (PT)
    Refina o segmento articular até incrementos <=0,002 rad, mede folgas e margens e limita
    velocidade usando o Jacobiano TCP. Devolve causas de rejeição; não elimina silenciosamente
    um contacto.
    """
    from ..simulation.simulation import set_configuration
    from .session_limits import clearance_margin
    minimum_clearance_m = clearance_margin(minimum_clearance_m)
    delta = last-first
    distance = float(np.max(abs(delta)))
    samples = np.linspace(first, last, max(3, int(np.ceil(distance/.002))+1))
    minimum, closest, tcp_gain, contacts = .5, None, 0., 0
    direction = delta/max(distance, 1e-12)
    for q in samples:
        set_configuration(model, data, q)
        gap, pair, bad = audit.measure(data)
        if gap < minimum:
            minimum, closest = float(gap), pair
        contacts += len(bad)
        # Mode-0 synchronized linear interpolation in joint space; validate
        # this controller behavior on site. No arc/blend shortcuts are used.
        tcp_gain = max(tcp_gain, float(np.linalg.norm(kin.jacobian(q)[:3]@direction)))
    speed = min(speed, tcp_speed/max(tcp_gain, 1e-12))
    margin = float(np.min(np.minimum(samples-LIMITS[:, 0], LIMITS[:, 1]-samples)))
    failures = []
    if margin < np.deg2rad(5):
        failures.append('joint_margin')
    if minimum < minimum_clearance_m:
        failures.append('clearance')
    if contacts:
        failures.append('forbidden_contact')
    return dict(target_rad=last.tolist(), speed_rad_s=float(speed), acceleration_rad_s2=float(acceleration),
                ideal_duration_s=float(move_time(distance, speed, acceleration)),
                minimum_clearance_m=minimum, closest_pair=closest, sample_count=len(samples),
                tcp_speed_bound_m_s=float(speed*tcp_gain), failures=failures)


def build_plan(start, duration=25., total_budget=30., speed=.65, acceleration=1., tcp_speed=TCP_SPEED,
               nodes=9, reference=None, scene=None, minimum_clearance_m=CLEARANCE):
    r"""
    Plan approach -> address -> swing; fail closed if either path is invalid.

        `duration` is the desired swing duration; approach shares `total_budget`.
        The swing target may shorten to 20 s to leave room for the approach.
        Nothing is sent to hardware. Caller must use fresh feedback for `start`.

    Notas de leitura (PT)
    Planeia a aproximação e segmentos mode 0 a partir das juntas dadas, sem ligação. Audita toda
    a rota, testa a preparação de pulso quando aplicável e estima o orçamento temporal com os
    caps revistos; devolve todas as causas de rejeição.
    """
    from ..simulation.simulation import make_model, CollisionAudit
    import mujoco
    start = joint_vector(start)
    values = [duration, total_budget, speed, acceleration, tcp_speed]
    if not np.isfinite(values).all() or not 20 <= duration <= 30 or not 20 <= total_budget <= 30:
        raise ValueError('Swing target and total execution budget must be 20..30 seconds')
    if not 0 < speed <= JOINT_SPEED or not 0 < acceleration <= JOINT_ACC or not 0 < tcp_speed <= TCP_SPEED:
        raise ValueError('Fast profile exceeds project speed/acceleration bounds')
    if not isinstance(nodes, int) or not 5 <= nodes <= 65:
        raise ValueError('Use 5..65 reference nodes')
    if reference is None:
        from ..analysis.evidence import load_final
        reference = load_final()
    swing, original = reference
    times = np.unique(np.r_[np.linspace(0, swing.duration, nodes), swing.knots])
    q = original.at(times)
    q = q[np.r_[True, np.max(abs(np.diff(q, axis=0)), axis=1) > 1e-8]]
    if scene is None:
        model = make_model(swing.ball)
        data = mujoco.MjData(model)
        audit = CollisionAudit(model)
        kin = Kinematics('mjcf')
    else:
        model, data, audit, kin = scene
    segments = []
    approach = _audit_segment(start, q[0], model, data, audit, kin,
                              min(speed, .35), acceleration, min(tcp_speed, .125), minimum_clearance_m)
    approach['stage'] = 'approach'
    direct_approach = approach.copy()
    approach_route = 'direct'
    approach_rows = [approach]
    # The selected folded finish can lose wrist clearance on a simultaneous
    # straight return. Try one explicit wrist-only preparation, then re-audit
    # both complete segments. This is enabled only by the selected reference;
    # a failed candidate never replaces the original rejection.
    if (getattr(swing, 'approach_wrist_first', False) and approach['failures'] == ['clearance']
            and abs(start[4]-q[0, 4]) > .002):
        waypoint = start.copy()
        waypoint[4] = (start[4]+q[0, 4])/2
        candidate = [_audit_segment(a, b, model, data, audit, kin,
                     min(speed, .35), acceleration, min(tcp_speed, .125), minimum_clearance_m)
                     for a, b in ((start, waypoint), (waypoint, q[0]))]
        if all(not row['failures'] for row in candidate):
            for row in candidate:
                row['stage'] = 'approach'
            approach_rows = candidate
            approach_route = 'wrist_first'
            closest = min(candidate, key=lambda row: row['minimum_clearance_m'])
            approach = dict(closest, target_rad=q[0].tolist(),
                ideal_duration_s=sum(row['ideal_duration_s'] for row in candidate),
                sample_count=sum(row['sample_count'] for row in candidate),
                speed_rad_s=max(row['speed_rad_s'] for row in candidate),
                tcp_speed_bound_m_s=max(row['tcp_speed_bound_m_s'] for row in candidate))
    if np.max(abs(start-q[0])) > 1e-8:
        segments.extend(approach_rows)
    swing_segments = []
    for first, last in zip(q[:-1], q[1:]):
        segment = _audit_segment(first, last, model, data, audit, kin, speed, acceleration, tcp_speed, minimum_clearance_m)
        segment['stage'] = 'swing'
        swing_segments.append(segment)
    fastest = sum(row['ideal_duration_s'] for row in swing_segments)
    approach_time = approach['ideal_duration_s']
    # Reserve one second for command handling and final settling. Controller
    # jerk limits and dwell may still make the real execution take longer.
    available = total_budget-approach_time-1.
    target = min(duration, available)
    failures = []
    if target < 20 or fastest > target:
        failures.append('duration_budget')
    scale = max(1., target/max(fastest, 1e-12))
    for segment in swing_segments:
        segment['speed_rad_s'] /= scale
        segment['acceleration_rad_s2'] /= scale**2
        segment['tcp_speed_bound_m_s'] /= scale
        segment['ideal_duration_s'] *= scale
    segments.extend(swing_segments)
    for row in [approach, *swing_segments]:
        failures.extend(f"{row['stage']}:{failure}" for failure in row['failures'])
    if not segments:
        failures.append('empty_motion')
    return dict(schema_version=1, mode='MODE0_FAST_SWING', source='FROZEN_JOINT_REFERENCE',
                passed=not failures, failures=sorted(set(failures)), connected=False,
                start_rad=start.tolist(), address_rad=q[0].tolist(), final_rad=q[-1].tolist(),
                automatic_approach=True, approach_audit=approach, segments=segments,
                approach_route=approach_route, direct_approach_audit=direct_approach,
                requested_swing_duration_s=float(duration), target_swing_duration_s=float(max(0., target)),
                fastest_ideal_swing_duration_s=float(fastest),
                ideal_total_duration_s=float(approach_time+sum(row['ideal_duration_s'] for row in swing_segments)),
                hard_execution_budget_s=float(total_budget),
                duration_measured_on_hardware=False, baseline_time_law_preserved=False,
                frame='Joint commands; active SDK TCP is used only for feedback comparison',
                scope='Sparse approximation with controller-timed stopped joint moves; nominal sampled geometry, not a continuous collision certificate.')


def validate_fast_config(c,nominal_joint_limits=False):
    r"""
    Validate joint-motion facts without requiring a supervisor or IK record IDs.

        This profile commands joint angles directly in the robot base frame. It
        does not consume a user-calibrated external world frame or controller IK.
        Active TCP/identity/payload readback and FK consistency are still checked
        against the real arm in live_preflight(). Legacy session rules are unchanged.

    Notas de leitura (PT)
    Verifica identidade, frames, geometria, autorização e limites do perfil mode0_fast_swing.
    Payload zero pode ser válido; as leituras têm de concordar com a configuração medida.
    """
    from importlib.metadata import version
    if not isinstance(c, dict):
        raise ValueError('A controller configuration is required')
    if c.get('environment') == 'docker_virtual':
        raise ValueError('Docker profiles cannot authorize physical motion')
    for key in ('robot_ip', 'robot_serial', 'firmware_version'):
        if not isinstance(c.get(key), str) or not c[key].strip() or 'REQUIRED' in c[key]:
            raise ValueError('Missing controller identity: '+key)
    ipaddress.ip_address(c['robot_ip'])
    validate_transform(c.get('T_world_base'))
    validate_transform(c.get('T_flange_tcp'))
    offset = np.asarray(c.get('controller_world_offset_mm_rad'), dtype=float)
    if offset.shape != (6,) or not np.isfinite(offset).all() or np.linalg.norm(offset) > 1e-10:
        raise ValueError('Record a verified zero controller world offset; it is never reset automatically')
    if c.get('gripper_variant') != 'narrow':
        raise ValueError('Revalidate geometry for the actual gripper')
    mass = c.get('payload_kg')
    center = np.asarray(c.get('payload_cog_mm'), dtype=float)
    if not isinstance(mass, (int, float)) or not np.isfinite(mass) or not 0 <= mass <= .6:
        raise ValueError('Record the reviewed payload')
    if center.shape != (3,) or not np.isfinite(center).all():
        raise ValueError('Record the payload centre of gravity')
    if c.get('motion_profile') != 'mode0_fast_swing':
        raise ValueError('Fast swing requires a reviewed motion_profile=mode0_fast_swing configuration')
    if c.get('sdk_version') != SDK_VERSION or version('xarm-python-sdk') != SDK_VERSION:
        raise ValueError('SDK version differs from inspected version')
    for key in OPERATOR_CHECKS:
        if c.get(key) is not True:
            raise ValueError('Operator confirmation missing: '+key)
    if c.get('reference_frame') != 'robot_base' or not np.allclose(c['T_world_base'], np.eye(4), atol=1e-8, rtol=0):
        raise ValueError('Scene base frame requires revalidation')
    # The active SDK TCP can be flange or the nominal tool point. Neither
    # choice changes the geometry of the mounted original gripper.
    from .active_tcp import validate_frame
    validate_frame(c)
    # Only the separately qualified Linux golf adapter opts into manufacturer
    # ranges. Legacy mode-0 defaults remain unchanged; live readback is still
    # required and this function never changes a controller setting.
    from .session_limits import joint_acceptance_cap, command_joint_speed, clearance_margin
    speed_cap=joint_acceptance_cap(c, nominal_joint_limits)
    if c.get('joint_speed_acceptance_policy') == 'manufacturer_180_deg_s':
        command_joint_speed(c)
    clearance_margin(c.get('minimum_clearance_m', CLEARANCE))
    acceleration_cap=np.deg2rad(1145.) if nominal_joint_limits or c.get('command_limits_policy')=='nominal_lite6' else JOINT_ACC
    for key, cap in (('joint_speed_limit_rad_s', speed_cap),
                     ('joint_acc_limit_rad_s2', acceleration_cap), ('tcp_speed_limit_m_s', TCP_SPEED)):
        value = c.get(key)
        if not isinstance(value, (int, float)) or not np.isfinite(value) or not 0 < value <= cap:
            raise ValueError('Invalid fast profile limit: '+key)
    return c


def confirm_execution(info, plan, input_fn=input):
    r"""
    Present the specific motion to its operator; no second person is required.

    Notas de leitura (PT)
    Mostra a identidade e os alvos e pede a frase exata com o serial. Uma recusa não habilita
    motores nem envia alvos; a confirmação não substitui os preflights.
    """
    print(json.dumps(dict(robot=info['robot_serial'], firmware=info['firmware_version'],
                          mode='Mode 0: automatic approach followed by sparse swing',
                          start_deg=np.rad2deg(plan['start_rad']).tolist(),
                          address_deg=np.rad2deg(plan['address_rad']).tolist(),
                          approach_route=plan.get('approach_route', 'direct'),
                          approach_targets_deg=[np.rad2deg(row['target_rad']).tolist()
                                                for row in plan['segments'] if row['stage'] == 'approach'],
                          command_count=len(plan['segments']),
                          ideal_total_duration_s=plan['ideal_total_duration_s']), indent=2))
    phrase = 'MOVE '+info['robot_serial']
    if input_fn('Operator authorized, workspace clear, physical E-stop accessible. Type '+phrase+': ') != phrase:
        raise RuntimeError('Motion confirmation declined')


def live_preflight(arm, config, expected_start, required_joint_speed=0., required_tcp_speed=0.,nominal_joint_limits=False):
    r"""
    Notas de leitura (PT)
    Lê hardware fresco e compara identidade, versão, estado, frames, payload, pose, fila e
    reduced-mode readback. Rejeita caps incompatíveis ou clamping que invalidem o planeamento;
    não altera a configuração para passar.
    """
    validate_fast_config(config,nominal_joint_limits=nominal_joint_limits)
    info = diag.inspect(arm)
    preflight(arm, config)
    if info['axis'] != 6 or info['device_type'] != 9 or info['simulation_robot']:
        raise RuntimeError('A physical Lite6 is required')
    if info['mode'] != 0 or info['state'] != 2 or info['error_code'] or info['warning_code']:
        raise RuntimeError('Fault-free, ready mode 0 required; no automatic recovery '
                           f"(mode={info['mode']}, state={info['state']}, "
                           f"error={info['error_code']}, warning={info['warning_code']})")
    if diag.read_value(arm, 'get_cmdnum') != 0:
        raise RuntimeError('Controller queue must be empty before starting')
    if np.max(abs(np.array(info['q_measured_rad'])-expected_start)) > .002:
        raise RuntimeError('Measured start changed: rebuild the automatic approach')
    reduced = diag.read_value(arm, 'get_reduced_states', is_radian=True)
    from .active_tcp import POLICY, validate_reduced_caps
    if config.get('active_tcp_policy') == POLICY or config.get('reviewed_controller_reduced_caps') is not None:
        validate_reduced_caps(config, reduced)
    elif len(reduced) < 4 or reduced[0] != 1 or not 0 < reduced[2] <= config['tcp_speed_limit_m_s']*1000 or not 0 < reduced[3] <= config['joint_speed_limit_rad_s']:
        raise RuntimeError('Reduced mode and reviewed speed limits must be configured on the controller')
    if reduced[3]+1e-6 < required_joint_speed or reduced[2]/1000+1e-6 < required_tcp_speed:
        raise RuntimeError('Controller reduced limits would slow the plan beyond its estimated timing; re-plan at those limits')
    for key, field in (('joint_speed_limit_rad_s', 'joint_speed_limit_rad_s'),
                       ('joint_acc_limit_rad_s2', 'joint_acc_limit_rad_s2')):
        bounds = np.array(info[field])
        if bounds.shape != (2,) or not bounds[0] <= config[key] <= bounds[1]:
            raise RuntimeError('Controller would clamp the requested limit: '+key)
    predicted = Kinematics('nominal').fk(info['q_measured_rad'], tcp=False)@np.array(config['T_flange_tcp'])
    error = pose_error(from_sdk_pose(info['tcp_measured_mm_rad']), predicted)
    if np.linalg.norm(error[:3]) > .005 or np.linalg.norm(error[3:]) > np.deg2rad(2):
        raise RuntimeError('Measured pose disagrees with the reviewed kinematic frame')
    info['reduced_states'] = reduced
    return info


def execute(arm, config, journal, duration=25., total_budget=30., enable=False,
            input_fn=input, clock=time.monotonic, sleep=time.sleep,
            reference=None, reference_metadata=None, nodes=9):
    r"""
    Read fresh pose, audit approach and swing, then execute approach first.

        There is no home/reset, fault clearance, blending or servo mode. The
        approach must settle before any swing command is queued. Interrupts,
        deadline failures, report loss and nonzero SDK returns request a stop.

    Notas de leitura (PT)
    Executa apenas depois de validar configuração, plano, leitura atual e confirmação
    deliberada. Observa cada segmento até estabilizar; interrupção, erro SDK, perda de feedback
    ou deadline conduzem ao pedido de stop e diário de falha.
    """
    validate_fast_config(config)
    initial = diag.snapshot(arm)
    reference_options = dict(reference=reference, nodes=nodes) if reference is not None else {}
    from .active_tcp import planning_tcp_cap
    from .session_limits import command_joint_speed
    plan = build_plan(initial['q_measured_rad'], duration, total_budget,
                      command_joint_speed(config), config['joint_acc_limit_rad_s2'],
                      planning_tcp_cap(config), minimum_clearance_m=config.get('minimum_clearance_m', CLEARANCE), **reference_options)
    if reference_metadata:
        plan.update(reference_metadata)
    journal.write('fast_plan', plan=plan)
    if not plan['passed']:
        raise ValueError('Automatic approach/swing rejected: '+', '.join(plan['failures']))
    required_joint_speed = max(row['speed_rad_s'] for row in plan['segments'])
    required_tcp_speed = max(row['tcp_speed_bound_m_s'] for row in plan['segments'])
    info = live_preflight(arm, config, plan['start_rad'], required_joint_speed, required_tcp_speed)
    journal.base['firmware_version'] = info['firmware_version']
    confirm_execution(info, plan, input_fn)
    live_preflight(arm, config, plan['start_rad'], required_joint_speed, required_tcp_speed)
    active = False
    completed = False
    began = clock()
    previous = np.array(plan['start_rad'])

    def feedback_until(target, first, deadline):
        r"""
        Notas de leitura (PT)
        Acompanha o alvo até estabilizar, com deadline, estado/falhas e envelope articular
        revistos. Falta de progresso ou erro propaga-se para a paragem; não há um retry
        automático do comando.
        """
        settled = 0
        while True:
            if clock() >= deadline:
                raise TimeoutError(f'{total_budget:g}-second execution budget exceeded; stopping instead of extending the movement')
            state = diag.snapshot(arm)
            if state['mode'] != 0 or state['state'] not in (1, 2) or state['error_code'] or state['warning_code']:
                raise RuntimeError('Fault or unexpected controller mode/state during fast swing')
            measured = np.array(state['q_measured_rad'])
            if np.any(measured < np.minimum(first, target)-.005) or np.any(measured > np.maximum(first, target)+.005):
                raise RuntimeError('Measured joints left the audited segment envelope')
            journal.write('feedback', **state, duration_s=clock()-began)
            near = np.max(abs(measured-target)) <= .001
            settled = settled+1 if near and state['state'] == 2 and diag.read_value(arm, 'get_cmdnum') == 0 else 0
            if settled >= 2:
                return
            sleep(.02)

    try:
        if enable:
            active = True
            checked(arm.motion_enable(enable=True), 'motion_enable')
        if not motors_ready(arm):
            raise RuntimeError('Motors must be ready; no automatic stop recovery')
        deadline = began+total_budget
        # Only a small number of controller-planned segments are used. We
        # retain one outstanding command to observe the audited envelope;
        # there are no hundreds of one-degree stopped rehearsal steps.
        for row in plan['segments']:
            if clock() >= deadline:
                raise TimeoutError('Execution budget exceeded before next command')
            state = diag.snapshot(arm)
            if state['mode'] != 0 or state['state'] != 2 or state['error_code'] or state['warning_code']:
                raise RuntimeError('Controller changed before the next segment')
            if np.max(abs(np.array(state['q_measured_rad'])-previous)) > .002:
                raise RuntimeError('Unexpected pose change before next segment')
            target = np.array(row['target_rad'])
            journal.write('command_planned', stage=row['stage'], q_command_rad=target.tolist(),
                          tcp_command_mm_rad=sdk_pose(Kinematics('nominal').fk(target, tcp=False)@np.array(config['T_flange_tcp'])))
            active = True
            checked(arm.set_servo_angle(angle=target.tolist(), is_radian=True,
                    speed=row['speed_rad_s'], mvacc=row['acceleration_rad_s2'],
                    radius=-1, relative=False, wait=False), 'set_servo_angle')
            feedback_until(target, previous, deadline)
            journal.write('segment_completed', stage=row['stage'], duration_s=clock()-began)
            previous = target
        journal.write('completed', duration_s=clock()-began, final_q_rad=previous.tolist())
        # Every target, including the last, has already settled in state 2
        # with an empty queue. Keep that ready state for a separately
        # confirmed run; state 4 here would unnecessarily latch a stop.
        completed = True
        return plan
    except BaseException as exc:
        journal.write('failed', error=str(exc) or type(exc).__name__, duration_s=clock()-began)
        raise
    finally:
        if active and not completed:
            try:
                checked(arm.set_state(4), 'software stop')
                journal.write('software_stop_requested')
            except BaseException as exc:
                journal.write('STOP_FAILED_USE_PHYSICAL_ESTOP', error=str(exc))
                raise RuntimeError('Software stop failed; use physical E-stop') from exc
