r"""
Capture native blending only with Studio's simulated-robot flag active.

Never toggles simulation, enables motors or changes configuration. This is a
controller experiment with simulated motion, not a MuJoCo-generated review.

Notas de leitura (PT)
Gravação da interpolação nativa exclusivamente com o controlador em Simulate Robot. Verifica a
flag antes e durante a fila; não a seleciona automaticamente. Os timestamps são estimativas de
receção no host e o resultado pode ser rejeitado mesmo que o JSON tenha sido gravado.
"""
import json
import copy
from pathlib import Path
import time

import numpy as np

from . import diagnostics as diag
from . import queue_admission
from .continuous_swing import command_digest, load_review, require_native_firmware, native_swing_budget
from .fast_swing import validate_fast_config
from .hardware import checked, preflight
from ..core.kinematics import joint_vector

DIAGNOSTIC_SOURCE = 'UFACTORY_STUDIO_SIMULATION_DIAGNOSTIC'
PARTIAL_SOURCE = 'UFACTORY_STUDIO_SIMULATION_PARTIAL'


def reported_speeds(arm):
    """Optional cached rich-report speeds; not synchronized controller timestamps."""
    joints = getattr(arm, 'realtime_joint_speeds', None)
    tcp = getattr(arm, 'realtime_tcp_speed', None)
    if (not isinstance(joints, (list, tuple)) or len(joints) < 6
            or not isinstance(tcp, (int, float))):
        return dict(controller_speed_report_available=False)
    values = np.asarray([*joints[:6], tcp], dtype=float)
    if not np.isfinite(values).all():
        return dict(controller_speed_report_available=False)
    return dict(controller_speed_report_available=True,
                reported_joint_speed_rad_s=values[:6].tolist(),
                reported_tcp_speed_m_s=float(values[6]/1000.),
                speed_timestamp_basis='Cached asynchronous rich report; not atomic with joint-position read')


def scale_diagnostic_speeds(plan, scale, cap):
    """Build a distinct unqualified Sim experiment, preserving geometry/acceleration."""
    if not np.isfinite([scale, cap]).all() or not 1. <= scale <= 1.5 or cap <= 0:
        raise ValueError('Invalid simulation speed scale or cap')
    result = copy.deepcopy(plan)
    for row in result['commands']:
        if row['speed_rad_s'] > cap:
            raise ValueError('Original command exceeds configured cap')
        row['speed_rad_s'] = min(cap, row['speed_rad_s']*scale)
    result.update(diagnostic_speed_scale=scale, execution_ready=False,
                  native_geometry_verified=False)
    result['command_sha256'] = command_digest(result)
    return result


def fluidity_diagnostic_plan(plan):
    """Sim-only blending experiment at the limits of the stopped physical trial.

    Stopped-segment audits bound nominal joint polylines only. This function does
    not claim that positive-radius native interpolation has the same geometry.
    """
    import mujoco
    from . import fast_swing
    from ..core.kinematics import Kinematics
    from ..simulation.simulation import make_model, CollisionAudit
    result = copy.deepcopy(plan)
    model = make_model(plan['ball_m'])
    data = mujoco.MjData(model)
    collision, kin = CollisionAudit(model), Kinematics('mjcf')
    previous = joint_vector(plan['address_rad'])
    for index, row in enumerate(result['commands']):
        if index < len(result['commands'])-1 and row['radius_mm'] <= 0:
            raise ValueError('Fluidity trial requires positive intermediate native radii')
        if index == len(result['commands'])-1 and row['radius_mm'] >= 0:
            raise ValueError('Final target must stop')
        target = joint_vector(row['target_rad'])
        audit = fast_swing._audit_segment(previous, target, model, data, collision, kin,
                                          .1, .1, .05)
        if audit['failures']:
            raise ValueError('Nominal fluidity segment audit failed: '+str(audit['failures']))
        row.update(speed_rad_s=audit['speed_rad_s'], acceleration_rad_s2=.1)
        previous = target
    result.update(diagnostic_fluidity=True, execution_ready=False,
                  native_geometry_verified=False, hardware_qualified=False,
                  scope='Sim-only native blending trial: <=0.1 rad/s, 0.1 rad/s2; '
                        'nominal polyline TCP bound 0.05 m/s. Native geometry and dynamics unqualified.')
    result['command_sha256'] = command_digest(result)
    return result


def write_record(path, record):
    """Save a new measured record without overwriting earlier evidence."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as stream:
        json.dump(record, stream, allow_nan=False)
        stream.write('\n')


def confirm_drained_endpoint(arm, target):
    """Recheck the endpoint through a synchronous SDK read, at the same tolerance.

    The rich-report position and SDK state/queue reads are not atomic. This
    never sends motion or widens the endpoint tolerance.
    """
    fresh = joint_vector(diag.read_value(arm, 'get_servo_angle', is_radian=True)[:6])
    if np.max(abs(fresh-joint_vector(target))) > .001:
        raise RuntimeError('Studio queue drained before the final pose')
    return fresh


def capture(arm, config, plan, output, journal, input_fn=input,
            clock=time.perf_counter, sleep=time.sleep, diagnostic=False, capture_timeout_s=None,
            docker_session=None, controller_clock=False, confirm_simulation=True):
    r"""
    Notas de leitura (PT)
    Grava a fila exata apenas em Simulate Robot, depois de rever início, identidade e
    confirmação SIMULATE. Regista amostras e incerteza de receção, valida o trace e aborta se
    perder a flag de simulação.
    """
    if (plan.get('diagnostic_speed_scale') is not None or plan.get('diagnostic_fluidity')) and not diagnostic:
        raise ValueError('Scaled command speeds require simulation-only diagnostic mode')
    if capture_timeout_s is not None and not diagnostic:
        raise ValueError('A custom capture timeout requires simulation-only diagnostic mode')
    budget = (90. if capture_timeout_s is None else capture_timeout_s) if diagnostic else native_swing_budget(plan)
    if not isinstance(budget, (int, float)) or not np.isfinite(budget) or not 1. <= budget <= 180.:
        raise ValueError('Diagnostic capture timeout must be finite and within 1..180 seconds')
    if docker_session is None:
        validate_fast_config(config)
    else:
        from .docker_controller import DockerSession
        if not isinstance(docker_session, DockerSession) or not diagnostic:
            raise ValueError('Docker capture requires a verified Docker session and diagnostic provenance')
        docker_session.authorize_capture(arm, config)
    require_native_firmware(config)
    core = getattr(arm, 'arm', None)
    if core is not None and (core._check_is_pause or core._check_cmdnum_limit):
        raise ValueError('Use the guarded nonblocking SDK connector')
    output = Path(output)
    if output.exists():
        raise FileExistsError(output)
    if not plan['passed'] or command_digest(plan) != plan['command_sha256']:
        raise ValueError('Only a passing, unmodified continuous plan may be captured')
    info = diag.inspect(arm)
    if not info['simulation_robot'] or info['axis'] != 6 or info['device_type'] != 9:
        raise RuntimeError('record-studio requires a simulated Lite6; physical motion is forbidden here')
    preflight(arm, config)
    if info['mode'] != 0 or info['state'] != 2 or info['error_code'] or info['warning_code']:
        raise RuntimeError('Prepare a fault-free, ready mode-0 Studio simulation manually')
    if diag.read_value(arm, 'get_cmdnum') != 0 or np.max(abs(joint_vector(info['q_measured_rad'])-plan['address_rad'])) > .001:
        raise RuntimeError('Studio simulation must already be at the approved address with an empty queue')
    print(json.dumps(dict(mode='STUDIO SIMULATED ROBOT ONLY', robot=info['robot_serial'],
        address_deg=np.rad2deg(plan['address_rad']).tolist(), commands=len(plan['commands']),
        command_sha256=plan['command_sha256'], diagnostic=diagnostic,
        capture_budget_s=budget), indent=2))
    phrase = 'SIMULATE '+info['robot_serial']
    if confirm_simulation and input_fn('Studio simulation selected. Type '+phrase+': ') != phrase:
        raise RuntimeError('Simulation confirmation declined')
    if not confirm_simulation:
        journal.write('simulation_authorization', reason='explicit_cli_connect_execute', simulation_robot=True)
    active = completed = False
    motion_completed = False
    failure = None
    stop_error = None
    queued_commands = 0
    t, q = [], []
    telemetry = None
    deadline = clock()+plan['preload_timeout_s']
    clock_info = time.get_clock_info('perf_counter') if clock is time.perf_counter else None

    def record(source, complete):
        from .active_tcp import review_binding
        if docker_session is not None:
            source = 'UFACTORY_DOCKER_VIRTUAL_FEEDBACK'
        return dict(schema_version=1, source=source,
            environment='docker_virtual' if docker_session is not None else 'controller_studio',
            docker_proof=docker_session.proof if docker_session is not None else None,
            robot_serial=info['robot_serial'], firmware_version=info['firmware_version'],
            sdk_version='1.18.4', command_sha256=plan['command_sha256'],
            active_tcp_binding=review_binding(config),
            startup_hold_s=plan['startup_hold_s'], preload_strategy=plan['preload_strategy'],
            reference_duration_s=plan['target_swing_duration_s'], capture_budget_s=budget,
            capture_complete=complete, diagnostic=diagnostic,
            clock_implementation=clock_info.implementation if clock_info else 'injected clock',
            clock_resolution_s=clock_info.resolution if clock_info else None,
            timestamp_basis='High-resolution monotonic host-clock midpoint of synchronous feedback reads; receive windows in companion journal',
            t_s=t, q_rad=q, physical_motion=False, hardware_qualified=False)

    def state(allowed):
        r"""
        Notas de leitura (PT)
        Guarda de feedback do executor: verifica deadline, ligação recente, modo, estados
        permitidos e códigos de falha. Uma condição inesperada propaga-se para o caminho de
        abort; não recupera o controlador automaticamente.
        """
        if clock() >= deadline:
            raise TimeoutError('Native simulation/capture deadline exceeded')
        if not arm.is_simulation_robot:
            journal.write('studio_state_rejected', simulation_robot=False,
                          expected_states=list(allowed), queued_commands=queued_commands)
            raise RuntimeError('Simulation flag lost; refusing physical motion')
        value = diag.snapshot(arm)
        if (not arm.is_simulation_robot or value['mode'] != 0 or value['state'] not in allowed or
                value['error_code'] or value['warning_code']):
            simulation = bool(arm.is_simulation_robot)
            journal.write('studio_state_rejected', **value, simulation_robot=simulation,
                          expected_states=list(allowed), queued_commands=queued_commands)
            raise RuntimeError('Studio simulation state/fault changed: '
                f"simulation={simulation}, mode={value['mode']}, state={value['state']}, "
                f"expected={allowed}, error={value['error_code']}, "
                f"warning={value['warning_code']}, queued={queued_commands}")
        return value

    try:
        if controller_clock:
            from .telemetry import ControllerTelemetry
            telemetry = ControllerTelemetry(arm).start()
        journal.write('native_capture_plan', command_sha256=plan['command_sha256'],
                      diagnostic=diagnostic, capture_budget_s=budget,
                      reference_duration_s=plan['target_swing_duration_s'],
                      clock_implementation=clock_info.implementation if clock_info else 'injected clock',
                      clock_resolution_s=clock_info.resolution if clock_info else None)
        preflight(arm, config)
        value = state((2,))
        if diag.read_value(arm, 'get_cmdnum') != 0 or np.max(abs(joint_vector(value['q_measured_rad'])-plan['address_rad'])) > .001:
            raise RuntimeError('Studio start changed during confirmation')
        active = True
        hold_began = queue_admission.begin(arm, plan, journal, state, clock, sleep)
        journal.write('studio_pause_requested', requested_state=3)
        for index, row in enumerate(plan['commands']):
            value = state((3,))
            queue = diag.read_value(arm, 'get_cmdnum')
            pose_error = float(np.max(abs(joint_vector(value['q_measured_rad'])-plan['address_rad'])))
            if queue != index or pose_error > .001:
                journal.write('studio_queue_rejected', **value,
                    simulation_robot=bool(arm.is_simulation_robot), queue_count=queue,
                    expected_queue_count=index, queued_commands=queued_commands,
                    pose_error_rad=pose_error, pose_tolerance_rad=.001)
                raise RuntimeError('Studio did not retain the stationary native queue: '
                    f'expected={index}, observed={queue}, acknowledged={queued_commands}, '
                    f'pose_error_rad={pose_error:.9f}. '
                    'SDK success alone does not verify paused buffering; refusing resume')
            checked(arm.set_servo_angle(angle=row['target_rad'], is_radian=True, relative=False,
                speed=row['speed_rad_s'], mvacc=row['acceleration_rad_s2'], radius=row['radius_mm'],
                wait=False), 'queue simulated blended target')
            queued_commands += 1
        value = state((3,))
        queue = diag.read_value(arm, 'get_cmdnum')
        if queue != len(plan['commands']):
            journal.write('studio_queue_rejected', **value, queue_count=queue,
                expected_queue_count=len(plan['commands']), queued_commands=queued_commands)
            raise RuntimeError('Incomplete Studio queue; refusing to start: '
                               f"expected={len(plan['commands'])}, observed={queue}")
        queue_admission.check_resume_deadline(hold_began, clock)
        checked(arm.set_state(0), 'resume our simulated queue')
        deadline = hold_began+plan['startup_hold_s']+budget
        queue_admission.wait_for_motion_window(arm, plan, journal, state, hold_began, clock, sleep,
                                               allow_resume_transition=True)
        sample_before = clock()
        initial_sample = state((1, 2))
        began = (sample_before+clock())/2
        t.append(0.); q.append(initial_sample['q_measured_rad'])
        settled = 0
        while settled < 2:
            before = clock(); value = state((1, 2)); after = clock()
            # Timestamp uncertainty is retained. No controller timestamp is
            # invented; load_review may reject gaps/noise/limit violations.
            measured = value['q_measured_rad']; stamp = (before+after)/2-began
            if stamp > t[-1]:
                t.append(stamp); q.append(measured)
            queue = diag.read_value(arm, 'get_cmdnum')
            journal.write('studio_native_feedback', **value, swing_time_s=stamp,
                          receive_window_s=after-before, queue_count=queue, **reported_speeds(arm))
            final = np.max(abs(joint_vector(measured)-plan['final_rad'])) <= .001
            # get_cmdnum counts cached commands, not the currently executing one.
            if queue == 0 and value['state'] == 2 and not final:
                fresh = confirm_drained_endpoint(arm, plan['final_rad'])
                fresh_stamp = clock()-began
                if fresh_stamp > t[-1]:
                    t.append(fresh_stamp); q.append(fresh.tolist())
                journal.write('studio_endpoint_synchronous_confirmation',
                    q_measured_rad=fresh.tolist(), swing_time_s=fresh_stamp,
                    tolerance_rad=.001, quantity='SDK_TARGET_JOINT_READ')
                final = True
            settled = settled+1 if final and value['state'] == 2 and queue == 0 else 0
            sleep(.005)
        motion_completed = True
        result = record(DIAGNOSTIC_SOURCE if diagnostic else 'UFACTORY_STUDIO_SIMULATION', True)
        if telemetry is not None:
            telemetry.close()
            result.update(telemetry.trace(plan, began))
            telemetry = None
            t, q = result['t_s'], result['q_rad']
        write_record(output, result)
        if diagnostic:
            completed = True
            summary = dict(record=str(output), capture_complete=True,
                           native_review_passed=False, hardware_qualified=False,
                           measured_duration_s=t[-1]-t[0], samples=len(t))
            journal.write('diagnostic_capture_complete', **summary)
            return summary
        review, _ = load_review(output, plan, config)
        journal.write('native_review_passed', review=review)
        completed = True
        return review
    except BaseException as exc:
        failure = dict(type=type(exc).__name__, message=str(exc) or type(exc).__name__)
        journal.write('failed', error=str(exc) or type(exc).__name__, samples=len(t))
        raise
    finally:
        try:
            if active and not completed:
                try:
                    checked(arm.set_state(4), 'abort simulated queue')
                    journal.write('software_stop_requested')
                except BaseException as exc:
                    stop_error = str(exc)
                    journal.write('STOP_FAILED_USE_PHYSICAL_ESTOP', error=stop_error)
                    raise RuntimeError('Software stop failed; use physical E-stop') from exc
        finally:
            if telemetry is not None:
                telemetry.close()
            # Stopping takes precedence over serializing a potentially large trace.
            if failure and t:
                partial = record(PARTIAL_SOURCE, motion_completed)
                partial.update(failure=failure, stop_error=stop_error, native_review_passed=False)
                partial_path = output.with_suffix('.partial.json')
                try:
                    write_record(partial_path, partial)
                    journal.write('partial_capture_saved', record=str(partial_path), samples=len(t))
                except Exception as exc:
                    journal.write('partial_capture_save_failed', error=str(exc))
