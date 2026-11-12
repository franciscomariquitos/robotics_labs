"""Bounded physical commissioning: J1 +0.5 degree and back, no swing or approach.

Defaults to a read-only plan. --prepare explicitly permits standby from state 5.
Motion requires --execute and a typed serial confirmation.
Never enables motors, clears faults, selects Real, or recovers stopped/paused queues.
"""
import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import time

LAB = (Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0, str(LAB))
import mujoco
import numpy as np
from lite6lab.core.kinematics import Kinematics, joint_vector
from lite6lab.robot import diagnostics as diag, fast_swing
from lite6lab.robot.hardware import checked, preflight
from lite6lab.robot.sdk_guard import motors_ready
from lite6lab.robot.session import Journal
from lite6lab.simulation.simulation import make_model, CollisionAudit
from lite6lab.swing.approved_swing import load_approved

SPEED = .03
ACCELERATION = .05
STEP = np.deg2rad(.5)


def prepare_standby(arm, config, journal, clock=time.perf_counter, sleep=time.sleep):
    """One explicit standby from configuration state 5; never resume a paused queue."""
    fast_swing.validate_fast_config(config)
    def inspect_empty(allowed):
        info = diag.inspect(arm)
        if (info['simulation_robot'] or info['axis'] != 6 or info['device_type'] != 9
                or info['mode'] != 0 or info['state'] not in allowed
                or info['error_code'] or info['warning_code']):
            raise RuntimeError('Standby requires fault-free physical Lite6 in mode 0, state 2 or 5')
        preflight(arm, config)
        if not motors_ready(arm) or diag.read_value(arm, 'get_cmdnum') != 0:
            raise RuntimeError('Standby requires ready motors and an empty queue')
        reduced = diag.read_value(arm, 'get_reduced_states', is_radian=True)
        if (len(reduced) < 4 or reduced[0] != 1
                or not 20. <= reduced[2] <= config['tcp_speed_limit_m_s']*1000
                or not SPEED <= reduced[3] <= config['joint_speed_limit_rad_s']):
            raise RuntimeError('Reduced limits do not match reviewed commissioning configuration')
        return info
    initial = inspect_empty((2, 5))
    journal.write('physical_standby_before', **initial)
    if initial['state'] == 2:
        return initial
    current = inspect_empty((2, 5))
    if np.max(abs(joint_vector(current['q_measured_rad'])-initial['q_measured_rad'])) > .001:
        raise RuntimeError('Pose changed before standby')
    requested = False
    try:
        requested = True
        checked(arm.set_state(0), 'explicit physical standby from configuration state 5')
        deadline = clock()+2.
        while True:
            info = inspect_empty((0, 2, 5))
            if np.max(abs(joint_vector(info['q_measured_rad'])-initial['q_measured_rad'])) > .001:
                raise RuntimeError('Pose changed during non-motion standby')
            if info['state'] == 2:
                journal.write('physical_standby_ready', **info)
                requested = False
                return info
            if clock() >= deadline:
                raise TimeoutError('Standby not confirmed within 2 seconds')
            sleep(.05)
    finally:
        if requested:
            checked(arm.set_state(4), 'abort failed physical standby')
            journal.write('software_stop_requested')


def plan_test(start, ball):
    start = joint_vector(start)
    target = start.copy()
    target[0] += STEP
    model = make_model(ball)
    data = mujoco.MjData(model)
    collision, kin = CollisionAudit(model), Kinematics('mjcf')
    rows = [fast_swing._audit_segment(first, last, model, data, collision, kin,
                                    SPEED, ACCELERATION, .02)
            for first, last in ((start, target), (target, start))]
    if any(row['failures'] for row in rows):
        raise ValueError('Percurso J1 rejeitado pela auditoria: '+str([r['failures'] for r in rows]))
    return dict(test='PHYSICAL_J1_HALF_DEGREE_RETURN', start_rad=start.tolist(),
                targets=rows, swing_qualified=False)


def execute_test(arm, config, plan, journal, input_fn=input,
                 clock=time.perf_counter, sleep=time.sleep):
    start = joint_vector(plan['start_rad'])
    if len(plan['targets']) != 2:
        raise ValueError('Exactly two small commissioning moves required')
    delta = np.zeros(6); delta[0] = STEP
    expected = [start+delta, start]
    for row, target in zip(plan['targets'], expected):
        if (not np.allclose(row['target_rad'], target, atol=1e-10, rtol=0)
                or not 0 < row['speed_rad_s'] <= SPEED
                or row['acceleration_rad_s2'] != ACCELERATION or row['failures']):
            raise ValueError('Unreviewed commissioning target or limits')
    info = fast_swing.live_preflight(arm, config, start, SPEED, .02)
    print(json.dumps(dict(robot=info['robot_serial'], test=plan['test'],
        start_deg=np.rad2deg(start).tolist(), excursion_deg=.5,
        maximum_speed_deg_s=float(np.rad2deg(SPEED)), targets=plan['targets']), indent=2), flush=True)
    phrase = 'TEST J1 '+info['robot_serial']
    if input_fn('Type '+phrase+': ') != phrase:
        raise RuntimeError('Test confirmation declined')
    fast_swing.live_preflight(arm, config, start, SPEED, .02)
    active = False
    previous = start
    try:
        for row in plan['targets']:
            fast_swing.live_preflight(arm, config, previous, SPEED, .02)
            target = joint_vector(row['target_rad'])
            active = True
            checked(arm.set_servo_angle(angle=target.tolist(), is_radian=True, relative=False,
                speed=row['speed_rad_s'], mvacc=ACCELERATION, radius=-1, wait=False), 'small physical J1 test')
            began, settled = clock(), 0
            while settled < 3:
                value = diag.snapshot(arm)
                queue = diag.read_value(arm, 'get_cmdnum')
                journal.write('physical_j1_feedback', **value, queue_count=queue)
                measured = joint_vector(value['q_measured_rad'])
                if (arm.is_simulation_robot or value['mode'] != 0 or value['state'] not in (0, 1, 2)
                        or value['error_code'] or value['warning_code'] or queue not in (0, 1)):
                    raise RuntimeError('Controller state/fault/queue changed')
                if value['state'] == 0 and clock()-began > .5:
                    raise RuntimeError('Startup transition exceeded 0.5 s')
                if np.any(measured < np.minimum(previous, target)-.002) or np.any(measured > np.maximum(previous, target)+.002):
                    raise RuntimeError('Motion left the small audited envelope')
                settled = settled+1 if value['state'] == 2 and queue == 0 and max(abs(measured-target)) <= .001 else 0
                if clock()-began > 10.:
                    raise TimeoutError('Small J1 motion exceeded 10 seconds')
                sleep(.02)
            previous = target
        fast_swing.live_preflight(arm, config, start, SPEED, .02)
        journal.write('physical_j1_test_complete', swing_qualified=False)
        active = False
    finally:
        if active:
            checked(arm.set_state(4), 'abort physical commissioning test')
            journal.write('software_stop_requested')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=LAB/'config/physical_j1_test.local.json')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--prepare', action='store_true', help='Explicit standby from physical state 5 with an empty queue')
    args = parser.parse_args()
    config = json.loads(args.config.read_text(encoding='utf-8-sig'))
    fast_swing.validate_fast_config(config)
    reference, _ = load_approved()
    output = LAB/'results/physical'/datetime.now().strftime('%Y%m%d-%H%M%S-%f')/'physical-j1.jsonl'
    journal = Journal(output, 'physical-j1-commissioning', 'HARDWARE_MOTION')
    arm = None
    try:
        arm = diag.connect_readonly(config['robot_ip'])
        if args.prepare:
            prepare_standby(arm, config, journal)
        info = diag.inspect(arm)
        fast_swing.live_preflight(arm, config, joint_vector(info['q_measured_rad']), SPEED, .02)
        plan = plan_test(info['q_measured_rad'], reference[0].ball)
        journal.write('physical_j1_plan', plan=plan)
        if args.execute:
            execute_test(arm, config, plan, journal)
            print('Teste J1 completo: avancou 0.5 grau e regressou. Swing ainda nao qualificado.')
        else:
            print(json.dumps(plan, indent=2))
            print('Read-only plan; no motion sent.')
        print('Log: '+str(output))
        return 0
    except BaseException as exc:
        journal.write('failed', error=str(exc) or type(exc).__name__)
        raise
    finally:
        if arm is not None:
            arm.disconnect()
        journal.close()


if __name__ == '__main__':
    sys.exit(main())
