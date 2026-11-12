"""Pedido manual de standby exclusivamente no simulador do controlador.

Não seleciona simulação nem habilita motores. Só envia um alvo com --address. Recusa filas,
falhas e pausas preexistentes. Recuperar STOP simulado exige --recover-stop.
--probe-pause testa apenas a pausa de uma fila vazia e termina em STOP.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from lite6lab.robot import diagnostics as diag
from lite6lab.robot.hardware import checked, preflight
from lite6lab.robot.session import Journal
from lite6lab.robot.sdk_guard import motors_ready
from lite6lab.core.kinematics import joint_vector
from lite6lab.robot.selected_swing import selected_reference


def return_to_address(arm, config, journal, address, clock=time.perf_counter, sleep=time.sleep,
                      speed=.15, acceleration=.3):
    """One slow joint move exclusively in Sim; never use this as a physical approach."""
    target = joint_vector(address)
    if not (math.isfinite(speed) and math.isfinite(acceleration) and
            0 < speed <= .15 and 0 < acceleration <= .3):
        raise ValueError('Sim address limits require speed <=0.15 rad/s and acceleration <=0.3 rad/s2')
    initial = verify(arm, config)
    if initial['state'] != 2:
        raise RuntimeError('Address requer standby confirmado')
    if max(abs(joint_vector(initial['q_measured_rad'])-target)) <= .001:
        journal.write('studio_address_already_reached', **initial)
        return initial
    active = False
    try:
        verify(arm, config)
        active = True
        checked(arm.set_servo_angle(angle=target.tolist(), is_radian=True, relative=False,
                speed=speed, mvacc=acceleration, radius=-1, wait=False), 'reposicao Sim address')
        began = clock()
        settled = 0
        while True:
            info = diag.inspect(arm)
            queue = diag.read_value(arm, 'get_cmdnum')
            journal.write('studio_address_feedback', **info, queue_count=queue)
            if (not info['simulation_robot'] or info['mode'] != 0 or
                    info['state'] not in (0, 1, 2) or info['error_code'] or info['warning_code']):
                raise RuntimeError('Estado/falha mudou durante reposicao Sim')
            if info['state'] == 0 and clock()-began > .5:
                raise RuntimeError('Transicao de arranque Sim excedeu 0.5 s')
            reached = max(abs(joint_vector(info['q_measured_rad'])-target)) <= .001
            settled = settled+1 if reached and info['state'] == 2 and queue == 0 else 0
            if settled >= 2:
                verify(arm, config)
                journal.write('studio_address_reached', **info)
                active = False
                return info
            if clock()-began >= 90.:
                raise TimeoutError('Reposicao Sim excedeu 90 s')
            sleep(.05)
    finally:
        if active:
            checked(arm.set_state(4), 'paragem apos falha na reposicao Sim')
            journal.write('software_stop_requested')


def verify(arm, config, allow_stopped=False):
    """Verifica novamente o simulador, identidade, motores, falhas e fila vazia."""
    info = diag.inspect(arm)
    if not info['simulation_robot'] or info['axis'] != 6 or info['device_type'] != 9:
        raise RuntimeError('Requer Sim selecionado num Lite6; recuso preparar o robo real')
    allowed = (2, 4, 5) if allow_stopped else (2, 5)
    if info['mode'] != 0 or info['state'] not in allowed:
        raise RuntimeError(f"Requer mode 0 e state em {allowed}; "
                           f"observado mode={info['mode']}, state={info['state']}")
    if info['error_code'] or info['warning_code']:
        raise RuntimeError('Existem falhas; nao serao limpas')
    preflight(arm, config)
    if not motors_ready(arm):
        raise RuntimeError('Motores nao preparados; nao serao habilitados')
    if diag.read_value(arm, 'get_cmdnum') != 0:
        raise RuntimeError('Fila nao esta vazia; recuso retomar comandos')
    return info


def prepare(arm, config, journal, clock=time.monotonic, sleep=time.sleep, recover_stop=False):
    """Faz um único pedido de standby após duas verificações; sem retries."""
    journal.write('studio_standby_before', **verify(arm, config, allow_stopped=recover_stop))
    info = verify(arm, config, allow_stopped=recover_stop)
    if info['state'] == 5 or (recover_stop and info['state'] == 4):
        checked(arm.set_state(0), 'standby simulado')
    deadline = clock() + 2.
    while True:
        # The acknowledged standby can still briefly report the previous STOP.
        # Only an explicitly requested simulated STOP recovery may wait through it.
        info = verify(arm, config, allow_stopped=recover_stop)
        if info['state'] == 2:
            journal.write('studio_standby_ready', **info)
            return info
        if clock() >= deadline:
            raise TimeoutError('Simulador nao confirmou state 2; nao repetir automaticamente')
        sleep(.05)


def probe_pause(arm, config, journal, sleep=time.sleep):
    """Observa uma pausa simulada vazia; nunca envia alvos ou retoma a pausa."""
    initial = verify(arm, config)
    if initial['state'] != 2:
        raise RuntimeError('Probe requer state 2 previamente confirmado')
    samples = []
    active = False
    try:
        active = True
        checked(arm.set_state(3), 'probe: pausa simulada vazia')
        for _ in range(12):
            info = diag.inspect(arm)
            queue = diag.read_value(arm, 'get_cmdnum')
            journal.write('studio_pause_probe', **info, queue_count=queue)
            samples.append(info['state'])
            moved = max(abs(a-b) for a, b in zip(
                info['q_measured_rad'], initial['q_measured_rad'])) > .001
            if (not info['simulation_robot'] or info['mode'] != 0
                    or info['state'] not in (2, 3) or info['error_code']
                    or info['warning_code'] or queue != 0 or moved):
                raise RuntimeError('Probe rejeitado; consultar studio_pause_probe no JSONL: '
                    f"sim={info['simulation_robot']}, mode={info['mode']}, "
                    f"state={info['state']}, error={info['error_code']}, "
                    f"warning={info['warning_code']}, queue={queue}, moved={moved}")
            sleep(.05)
        summary = dict(operation='EMPTY_SIMULATED_QUEUE_PAUSE_PROBE', states=samples,
                       pause_confirmed=all(state == 3 for state in samples[-3:]),
                       motion_targets_sent=0, native_queue_admission_tested=False)
        journal.write('studio_pause_probe_complete', **summary)
        return summary
    finally:
        if active:
            try:
                checked(arm.set_state(4), 'probe: paragem simulada final')
                journal.write('software_stop_requested')
            except BaseException as exc:
                journal.write('STOP_FAILED_USE_PHYSICAL_ESTOP', error=str(exc))
                raise RuntimeError('Software stop failed; use physical E-stop') from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=LAB/'config/fast_session_config.local.json')
    parser.add_argument('--prepare', action='store_true', help='Autoriza um pedido de standby simulado')
    parser.add_argument('--recover-stop', action='store_true', help='Autoriza explicitamente sair de STOP apenas em Sim')
    parser.add_argument('--probe-pause', action='store_true', help='Observa pausa sem alvos e termina em STOP')
    parser.add_argument('--address', action='store_true', help='Repoe automaticamente a pose inicial aprovada, exclusivamente em Sim')
    parser.add_argument('--output', type=Path, required=True, help='Ficheiro JSONL novo')
    args = parser.parse_args()
    if args.address and args.probe_pause:
        parser.error('--address nao combina com --probe-pause')
    if not args.prepare:
        parser.error('Requer --prepare explicito; nao foi aberta qualquer ligacao')
    config = json.loads(args.config.read_text(encoding='utf-8-sig'))
    journal = Journal(args.output, 'studio-standby', 'SIMULATED_CONTROLLER')
    arm = None
    try:
        arm = diag.connect_readonly(config['robot_ip'])
        ready = prepare(arm, config, journal, recover_stop=args.recover_stop)
        if args.address:
            reference, _ = selected_reference()
            print('Reposicao da pose inicial em Sim a 0.15 rad/s; aguarda ate 90 s.', flush=True)
            ready = return_to_address(arm, config, journal, reference[1].at(0))
        result = probe_pause(arm, config, journal) if args.probe_pause else ready
        print(json.dumps(result, indent=2))
    except BaseException as exc:
        journal.write('failed', error=str(exc) or type(exc).__name__)
        raise
    finally:
        try:
            if arm is not None:
                arm.disconnect()
        finally:
            journal.close()


if __name__ == '__main__':
    main()
