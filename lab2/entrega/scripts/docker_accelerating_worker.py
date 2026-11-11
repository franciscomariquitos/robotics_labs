"""Docker-internal accelerating-profile experiment; simulation only.

Adapted from docker_servo_worker.py with nominal joint ranges for the virtual
study. Container/loopback-only identity gates remain mandatory. Strict timing
is the default; explicit diagnostic pacing can never qualify timing or hardware.

Not an executor for physical hardware. Only runs inside a container and connects
to its own loopback controller. Parent must prove Docker isolation beforehand.
"""
import hashlib
import json
import math
from pathlib import Path
import socket
import struct
import sys
import threading
import time


def checked(code, name):
    if code != 0:
        raise RuntimeError(name+': SDK code '+str(code))


def validate_targets(plan):
    t, q = plan['t_s'], plan['q_rad']
    if (plan.get('source') != 'OFFLINE_C2_PATH_RETIMING' or plan.get('hardware_qualified') is not False
            or len(t) != len(q) or len(t) < 3 or t[0] != 0 or t[-1] > 30):
        raise ValueError('Expected bounded offline continuous targets')
    limits = plan['limits']
    if not (0 < limits['joint_speed'] <= math.pi and 0 < limits['acceleration'] <= math.radians(1145.)
            and 0 < limits['tcp_speed'] <= .5):
        raise ValueError('Virtual experiment exceeds manufacturer joint/TCP ceilings')
    for i, (stamp, row) in enumerate(zip(t, q)):
        if len(row) != 6 or not all(math.isfinite(v) for v in [stamp, *row]):
            raise ValueError('Nonfinite or malformed targets')
        if i:
            dt = stamp-t[i-1]
            if not .005 <= dt <= .02:
                raise ValueError('Streaming frequency outside 50..200 Hz')
            if max(abs(a-b)/dt for a, b in zip(row, q[i-1])) > limits['joint_speed']:
                raise ValueError('Target step exceeds joint speed cap')


def validate_send_deadline(before, due, previous=None):
    if before-due > .01:
        raise RuntimeError('Streaming deadline exceeded; no catch-up burst permitted')
    if previous is not None and not .005 <= before-previous <= .02:
        raise RuntimeError('Streaming interval outside 5..20 ms; no catch-up burst permitted')


def next_send_due(planned,previous=None):
    # If the preceding send was late, wait BEFORE sending again rather than
    # producing an interval shorter than the existing 5 ms lower bound.
    return planned if previous is None else max(planned,previous+.0051)


def main(folder,diagnostic_cadence=False):
    if not Path('/.dockerenv').exists() or not str(folder).startswith('/tmp/lite6-c2-'):
        raise RuntimeError('This experiment only runs inside the isolated Docker controller')
    from xarm.wrapper import XArmAPI
    from xarm.version import __version__
    if __version__ != '1.18.4':
        raise RuntimeError('Only inspected SDK 1.18.4 is supported')
    folder = Path(folder)
    raw = (folder/'servo-targets.json').read_bytes()
    plan = json.loads(raw)
    validate_targets(plan)
    rows, sends = [], []
    errors = []
    stopping = threading.Event()
    health = dict(reported=False, updated=0.)
    arm = XArmAPI('127.0.0.1', is_radian=True, do_not_open=True, report_type='rich',
                   check_is_pause=False, check_cmdnum_limit=False, timed_comm=False,
                   enable_heartbeat=False, timeout=1.)
    arm.arm.clean_warn = lambda *a, **k: 2
    arm.arm.clean_error = lambda *a, **k: 1
    arm.register_connect_changed_callback(lambda d: health.update(reported=bool(d.get('reported'))))
    arm.register_report_callback(lambda d: health.update(updated=time.monotonic()))
    arm.connect()
    deadline = time.monotonic()+5
    while not health['reported'] or not health['updated']:
        if time.monotonic() > deadline:
            raise RuntimeError('No fresh rich report')
        time.sleep(.02)

    def verify(mode):
        if (not arm.connected or not health['reported'] or time.monotonic()-health['updated'] > 1.
                or not arm.is_simulation_robot or arm.axis != 6 or arm.device_type != 9
                or arm.error_code or arm.warn_code or arm.mode != mode
                or not all(arm.motor_enable_states[:6]) or not all(arm.motor_brake_states[:6])):
            raise RuntimeError('Virtual controller identity, simulation flag, mode or health changed')

    def read(name, **kwargs):
        code, value = getattr(arm, name)(**kwargs)
        checked(code, name)
        return value

    sock = None
    thread = None
    changed = complete = False
    failure = None
    try:
        verify(0)
        # The image's version string contains a short placeholder serial. Read
        # the actual (empty) virtual serial as the normal diagnostic connector
        # does, before SDK range checking tries to parse the placeholder.
        read('get_robot_sn')
        if read('get_state') != 2 or read('get_cmdnum') != 0:
            raise RuntimeError('Expected stationary mode 0 with empty queue')
        start = read('get_servo_angle', is_radian=True)[:6]
        if max(abs(a-b) for a,b in zip(start, plan['address_rad'])) > .001:
            raise RuntimeError('Virtual approach has not reached the reviewed address')
        sock = socket.create_connection(('127.0.0.1', 30000), timeout=1.)
        sock.settimeout(.2)
        def receive():
            buffer = bytearray()
            try:
                while not stopping.is_set():
                    chunk = sock.recv(8192)
                    if not chunk:
                        raise EOFError('Telemetry disconnected')
                    buffer.extend(chunk)
                    while len(buffer) >= 4:
                        size = struct.unpack('>I', buffer[:4])[0]
                        if size != 784:
                            raise ValueError('Uninspected telemetry format')
                        if len(buffer) < size:
                            break
                        p = bytes(buffer[:size]); del buffer[:size]
                        row = dict(controller_timestamp_us=struct.unpack('>Q', p[4:12])[0],
                                   mode=p[12] >> 4, state=p[12] & 15,
                                   queue_count=struct.unpack('>H', p[13:15])[0],
                                   host_receive_perf_counter_s=time.perf_counter())
                        for name, offset in [('target_q_rad',32), ('target_qd_rad_s',60),
                                             ('target_qdd_rad_s2',88), ('actual_q_rad',116)]:
                            row[name] = list(struct.unpack('<7f',p[offset:offset+28])[:6])
                            if not all(math.isfinite(v) for v in row[name]):
                                raise ValueError('Nonfinite telemetry')
                        if rows and row['controller_timestamp_us'] <= rows[-1]['controller_timestamp_us']:
                            raise ValueError('Nonmonotonic controller clock')
                        rows.append(row)
            except Exception as exc:
                if not stopping.is_set(): errors.append(str(exc))
        thread = threading.Thread(target=receive, daemon=True); thread.start()
        time.sleep(.08)
        if errors or not rows:
            raise RuntimeError('No native telemetry before mode change')
        changed = True
        checked(arm.set_mode(1), 'enter simulated servo mode')
        checked(arm.set_state(0), 'start simulated servo mode')
        deadline = time.monotonic()+2.
        while arm.mode != 1:
            if time.monotonic() > deadline:
                raise RuntimeError('Servo mode acknowledgement missing')
            time.sleep(.005)
        verify(1)
        origin = time.perf_counter()+.05
        for index, (stamp, target) in enumerate(zip(plan['t_s'], plan['q_rad'])):
            planned_due=origin+stamp
            if diagnostic_cadence:
                # Explicit virtual diagnostic: retain every target and never
                # catch up. Actual timestamps reveal all accumulated delay.
                period=stamp-plan['t_s'][index-1] if index else 0.
                due=max(planned_due,sends[-1]['sent_s']+period) if sends else planned_due
            else:
                due=next_send_due(planned_due,sends[-1]['sent_s'] if sends else None)
            remaining = due-time.perf_counter()
            if remaining > .0003:
                time.sleep(remaining-.0003)
            while time.perf_counter() < due:
                pass
            before = time.perf_counter()
            if diagnostic_cadence:
                if before-origin>plan['duration_s']+10. or (sends and before-sends[-1]['sent_s']>.15):
                    raise RuntimeError('Virtual diagnostic exceeded bounded delay budget')
            else:
                validate_send_deadline(before,planned_due,sends[-1]['sent_s'] if sends else None)
            verify(1)
            if errors or arm.state not in (0,1,2):
                raise RuntimeError('Telemetry failed or unexpected servo state')
            checked(arm.set_servo_angle_j(target, is_radian=True), 'virtual servoj')
            sends.append(dict(index=index, planned_s=stamp, sent_s=before,
                              completed_s=time.perf_counter(), lateness_s=before-planned_due))
        time.sleep(.15)
        verify(1)
        final = read('get_servo_angle', is_radian=True)[:6]
        if max(abs(a-b) for a,b in zip(final,plan['final_rad'])) > .001 or errors:
            raise RuntimeError('Final target or telemetry validation failed')
        complete = True
    except BaseException as exc:
        failure = str(exc)
        raise
    finally:
        try:
            if changed:
                if not complete:
                    checked(arm.set_state(4), 'stop failed virtual servo trial')
                checked(arm.set_mode(0), 'restore virtual mode 0')
                if complete:
                    checked(arm.set_state(0), 'restore virtual standby')
                    time.sleep(.1)
        finally:
            stopping.set()
            if sock:
                sock.close()
            if thread:
                thread.join(timeout=.5)
            arm.disconnect()
            result = dict(source='UFACTORY_DOCKER_C2_SERVO_EXPERIMENT', environment='docker_virtual',
                          capture_complete=complete, physical_motion=False, hardware_qualified=False,
                          streaming_host='Linux inside the verified isolated Docker controller',
                          hard_real_time_qualified=False, command_sha256=hashlib.sha256(raw).hexdigest(),
                          diagnostic_cadence=diagnostic_cadence,
                          timing_qualification_passed=bool(complete and not diagnostic_cadence),
                          failure=failure, telemetry_errors=errors, sends=sends, raw_controller_telemetry=rows)
            with (folder/'worker-result.json').open('x') as stream:
                json.dump(result, stream, allow_nan=False)
    print(json.dumps(dict(capture_complete=complete, sends=len(sends), telemetry=len(rows))))


if __name__ == '__main__':
    main(sys.argv[1],len(sys.argv)>2 and sys.argv[2]=='--diagnostic-cadence')
