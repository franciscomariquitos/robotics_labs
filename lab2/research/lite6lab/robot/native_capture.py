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
from pathlib import Path
import time

import numpy as np

from . import diagnostics as diag
from .continuous_swing import command_digest, load_review, require_native_firmware
from .fast_swing import validate_fast_config
from .hardware import checked, preflight
from ..core.kinematics import joint_vector


def capture(arm, config, plan, output, journal, input_fn=input,
            clock=time.monotonic, sleep=time.sleep):
    r"""
    Notas de leitura (PT)
    Grava a fila exata apenas em Simulate Robot, depois de rever início, identidade e
    confirmação SIMULATE. Regista amostras e incerteza de receção, valida o trace e aborta se
    perder a flag de simulação.
    """
    validate_fast_config(config)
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
        command_sha256=plan['command_sha256']), indent=2))
    phrase = 'SIMULATE '+info['robot_serial']
    if input_fn('Studio simulation selected. Type '+phrase+': ') != phrase:
        raise RuntimeError('Simulation confirmation declined')
    active = completed = False
    t, q = [], []
    deadline = clock()+plan['preload_timeout_s']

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
            raise RuntimeError('Simulation flag lost; refusing physical motion')
        value = diag.snapshot(arm)
        if (not arm.is_simulation_robot or value['mode'] != 0 or value['state'] not in allowed or
                value['error_code'] or value['warning_code']):
            raise RuntimeError('Studio simulation state/fault changed')
        return value

    try:
        preflight(arm, config)
        value = state((2,))
        if diag.read_value(arm, 'get_cmdnum') != 0 or np.max(abs(joint_vector(value['q_measured_rad'])-plan['address_rad'])) > .001:
            raise RuntimeError('Studio start changed during confirmation')
        active = True
        checked(arm.set_state(3), 'pause simulated controller')
        for index, row in enumerate(plan['commands']):
            value = state((3,))
            if (diag.read_value(arm, 'get_cmdnum') != index or
                    np.max(abs(joint_vector(value['q_measured_rad'])-plan['address_rad'])) > .001):
                raise RuntimeError('Studio did not retain the stationary native queue')
            checked(arm.set_servo_angle(angle=row['target_rad'], is_radian=True, relative=False,
                speed=row['speed_rad_s'], mvacc=row['acceleration_rad_s2'], radius=row['radius_mm'],
                wait=False), 'queue simulated blended target')
        state((3,))
        if diag.read_value(arm, 'get_cmdnum') != len(plan['commands']):
            raise RuntimeError('Incomplete Studio queue; refusing to start')
        began = clock()
        t.append(0.); q.append(plan['address_rad'])
        checked(arm.set_state(0), 'resume our simulated queue')
        deadline = began+plan['target_swing_duration_s']+1.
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
                          receive_window_s=after-before, queue_count=queue)
            final = np.max(abs(joint_vector(measured)-plan['final_rad'])) <= .001
            if queue == 0 and not final:
                raise RuntimeError('Studio queue drained before the final pose')
            settled = settled+1 if final and value['state'] == 2 and queue == 0 else 0
            sleep(.005)
        result = dict(schema_version=1, source='UFACTORY_STUDIO_SIMULATION',
            robot_serial=info['robot_serial'], firmware_version=info['firmware_version'],
            sdk_version='1.18.4', command_sha256=plan['command_sha256'],
            timestamp_basis='Host monotonic midpoint of each synchronous feedback read; receive windows in companion journal',
            t_s=t, q_rad=q, physical_motion=False, hardware_qualified=False)
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open('x', encoding='utf-8') as file:
            json.dump(result, file, allow_nan=False)
            file.write('\n')
        review, _ = load_review(output, plan, config)
        journal.write('native_review_passed', review=review)
        completed = True
        return review
    except BaseException as exc:
        journal.write('failed', error=str(exc) or type(exc).__name__, samples=len(t))
        raise
    finally:
        if active and not completed:
            try:
                checked(arm.set_state(4), 'abort simulated queue')
                journal.write('software_stop_requested')
            except BaseException as exc:
                journal.write('STOP_FAILED_USE_PHYSICAL_ESTOP', error=str(exc))
                raise RuntimeError('Software stop failed; use physical E-stop') from exc
