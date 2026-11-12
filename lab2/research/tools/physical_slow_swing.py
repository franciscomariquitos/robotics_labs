"""Slow stopped-point physical commissioning of the approved swing path.

This is a separate commissioning procedure, not the continuous blended executor.
Starts only at address. No automatic approach, enabling, fault recovery or homing.
Without --execute, connects read-only and prints the audited plan.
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
from lite6lab.robot.continuous_swing import ScaledReference, project_trace
from lite6lab.robot.hardware import checked
from lite6lab.robot.session import Journal
from lite6lab.simulation.simulation import make_model, set_configuration, CollisionAudit
from lite6lab.swing.approved_swing import load_approved

SPEED, ACCELERATION, TCP_SPEED = .1, .1, .05


def build_trial(start, reference):
    swing, original = reference
    curve = ScaledReference(original, 25.)
    start = joint_vector(start)
    if np.max(abs(start-curve.at(0))) > .001:
        raise ValueError('Physical arm must already be at approved address; no automatic approach')
    times = np.unique(np.r_[np.linspace(0., 25., 65), curve.times])
    q = curve.at(times)
    q = q[np.r_[True, np.max(abs(np.diff(q, axis=0)), axis=1) > 1e-8]]
    model = make_model(swing.ball)
    data = mujoco.MjData(model)
    collision, kin = CollisionAudit(model), Kinematics('mjcf')
    points = [start, *q[1:]]
    rows = [fast_swing._audit_segment(a, b, model, data, collision, kin,
                                    SPEED, ACCELERATION, TCP_SPEED)
            for a, b in zip(points, points[1:])]
    failures = [(i, row['failures']) for i, row in enumerate(rows) if row['failures']]
    if failures:
        raise ValueError('Stopped commissioning path rejected: '+str(failures))
    return dict(test='PHYSICAL_SLOW_STOPPED_SWING_PATH', start_rad=start.tolist(),
                final_rad=q[-1].tolist(), ball_m=np.asarray(swing.ball).tolist(), segments=rows,
                ideal_duration_s=sum(row['ideal_duration_s'] for row in rows),
                minimum_model_clearance_m=min(row['minimum_clearance_m'] for row in rows),
                continuous_blending_qualified=False)


def execute_trial(arm, config, plan, journal, input_fn=input,
                  clock=time.perf_counter, sleep=time.sleep):
    if not plan['segments'] or len(plan['segments']) > 80:
        raise ValueError('Invalid commissioning segment count')
    for row in plan['segments']:
        if (row['failures'] or not 0 < row['speed_rad_s'] <= SPEED or
                row['acceleration_rad_s2'] != ACCELERATION or row['tcp_speed_bound_m_s'] > TCP_SPEED+1e-9):
            raise ValueError('Unreviewed commissioning segment or limits')
    start = joint_vector(plan['start_rad'])
    info = fast_swing.live_preflight(arm, config, start, SPEED, TCP_SPEED)
    print(json.dumps(dict(robot=info['robot_serial'], test=plan['test'],
        points=len(plan['segments']), maximum_joint_speed_deg_s=float(np.rad2deg(SPEED)),
        maximum_tcp_speed_mm_s=TCP_SPEED*1000, ideal_duration_s=plan['ideal_duration_s'],
        minimum_model_clearance_mm=plan['minimum_model_clearance_m']*1000,
        intermediate_stops=True), indent=2), flush=True)
    phrase = 'SLOW PATH '+info['robot_serial']
    if input_fn('Type '+phrase+': ') != phrase:
        raise RuntimeError('Slow physical path confirmation declined')
    fast_swing.live_preflight(arm, config, start, SPEED, TCP_SPEED)
    model = make_model(plan['ball_m'])
    data = mujoco.MjData(model)
    collision = CollisionAudit(model)
    active = False
    previous = start
    began = clock()
    try:
        for index, row in enumerate(plan['segments']):
            if clock()-began >= 480.:
                raise TimeoutError('Stopped path exceeded its 480-second commissioning budget')
            fast_swing.live_preflight(arm, config, previous, SPEED, TCP_SPEED)
            target = joint_vector(row['target_rad'])
            active = True
            checked(arm.set_servo_angle(angle=target.tolist(), is_radian=True, relative=False,
                speed=row['speed_rad_s'], mvacc=ACCELERATION, radius=-1, wait=False), 'slow stopped path target')
            segment_began, settled = clock(), 0
            while settled < 3:
                value = diag.snapshot(arm)
                queue = diag.read_value(arm, 'get_cmdnum')
                measured = joint_vector(value['q_measured_rad'])
                journal.write('physical_stopped_path_feedback', **value,
                              queue_count=queue, segment_index=index, elapsed_s=clock()-began)
                if (arm.is_simulation_robot or value['mode'] != 0 or value['state'] not in (0, 1, 2)
                        or value['error_code'] or value['warning_code'] or queue not in (0, 1)):
                    raise RuntimeError('Controller mode/state/fault/queue changed')
                if value['state'] == 0 and clock()-segment_began > .5:
                    raise RuntimeError('Startup transition exceeded 0.5 s')
                distance, _ = project_trace(measured, np.array([previous, target]))
                if distance[0] > .002:
                    raise RuntimeError('Physical stopped motion left its audited segment')
                set_configuration(model, data, measured)
                clearance, _, contacts = collision.measure(data)
                if clearance < .008 or contacts:
                    raise RuntimeError('Measured configuration failed model collision/clearance check')
                elapsed = clock()-segment_began
                if clock()-began >= 480. or elapsed > max(10., 3*row['ideal_duration_s']+2.):
                    raise TimeoutError('Stopped commissioning target deadline exceeded')
                reached = max(abs(measured-target)) <= .001
                settled = settled+1 if elapsed >= .1 and reached and value['state'] == 2 and queue == 0 else 0
                sleep(.02)
            journal.write('physical_stopped_target_reached', segment_index=index, target_rad=target.tolist())
            if index == 0 or (index+1) % 10 == 0 or index+1 == len(plan['segments']):
                print(f"Ponto {index+1}/{len(plan['segments'])}", flush=True)
            previous = target
        fast_swing.live_preflight(arm, config, joint_vector(plan['final_rad']), SPEED, TCP_SPEED)
        journal.write('physical_stopped_path_complete', elapsed_s=clock()-began,
                      continuous_blending_qualified=False)
        active = False
    finally:
        if active:
            checked(arm.set_state(4), 'abort physical stopped path')
            journal.write('software_stop_requested')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=LAB/'config/physical_j1_test.local.json')
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args()
    config = json.loads(args.config.read_text(encoding='utf-8-sig'))
    fast_swing.validate_fast_config(config)
    reference, metadata = load_approved()
    output = LAB/'results/physical'/datetime.now().strftime('%Y%m%d-%H%M%S-%f')/'physical-stopped-path.jsonl'
    journal = Journal(output, 'physical-stopped-path', 'HARDWARE_MOTION')
    arm = None
    try:
        arm = diag.connect_readonly(config['robot_ip'])
        info = diag.inspect(arm)
        fast_swing.live_preflight(arm, config, joint_vector(info['q_measured_rad']), SPEED, TCP_SPEED)
        plan = build_trial(info['q_measured_rad'], reference)
        plan['reference'] = metadata
        journal.write('physical_stopped_path_plan', plan=plan)
        if args.execute:
            execute_trial(arm, config, plan, journal)
            print('Percurso lento por pontos concluido. Swing continuo rapido continua por validar.')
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
