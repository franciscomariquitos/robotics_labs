"""Read-only port 30000 telemetry with controller timestamps. No motion APIs.

The observed 784-byte packet uses the manufacturer's documented offsets. Target
and actual quantities remain distinct: simulation actual fields may stay zero.
"""
import ipaddress
import socket
import struct
import threading
import time

import numpy as np


def decode_packet(packet):
    if len(packet) != 784 or struct.unpack('>I', packet[:4])[0] != 784:
        raise ValueError('Only the inspected 784-byte port 30000 layout is supported')
    result = dict(controller_timestamp_us=struct.unpack('>Q', packet[4:12])[0],
                  state=packet[12] & 15, mode=packet[12] >> 4,
                  queue_count=struct.unpack('>H', packet[13:15])[0])
    for name, offset, count in (
        ('target_q_rad', 32, 7), ('target_qd_rad_s', 60, 7), ('target_qdd_rad_s2', 88, 7),
        ('actual_q_rad', 116, 7), ('actual_qd_rad_s', 144, 7), ('actual_qdd_rad_s2', 172, 7),
        ('target_tcp_mm_rad', 424, 6), ('target_tcp_speed_mm_rad_s', 448, 6)):
        values = struct.unpack('<'+str(count)+'f', packet[offset:offset+count*4])
        if not np.isfinite(values).all():
            raise ValueError('Non-finite controller telemetry: '+name)
        result[name] = list(values[:6])
    if result['controller_timestamp_us'] <= 0 or result['state'] > 5:
        raise ValueError('Invalid controller timestamp/state')
    return result


class ControllerTelemetry:
    def __init__(self, arm):
        self.arm = arm
        self.rows, self.error = [], None
        self.read_timeouts = 0
        self.stopping = threading.Event()
        self.ready = threading.Event()

    def start(self):
        host = self.arm.arm._port
        ipaddress.IPv4Address(host)
        if not self.arm.connected:
            raise RuntimeError('Existing verified SDK connection required before telemetry')
        self.socket = socket.create_connection((host, 30000), timeout=2.)
        self.socket.settimeout(.5)
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        if not self.ready.wait(2.) or self.error:
            self.close()
            raise RuntimeError('Controller telemetry unavailable: '+str(self.error))
        # Before commanding anything, prove that this packet layout agrees with
        # the SDK's stationary target joints, rather than assuming offsets.
        code, q = self.arm.get_servo_angle(is_radian=True)
        if code or np.max(abs(np.asarray(self.rows[-1]['target_q_rad'])-np.asarray(q[:6]))) > .001:
            self.close()
            raise RuntimeError('Port 30000 target joints disagree with the verified SDK connection')
        return self

    def _read(self):
        buffer = bytearray()
        try:
            while not self.stopping.is_set():
                try:
                    chunk = self.socket.recv(8192)
                except socket.timeout:
                    # A read timeout is not EOF. Keep the recorded gap; callers
                    # enforce freshness during motion and audits reject gaps.
                    self.read_timeouts += 1
                    continue
                stamp = time.perf_counter()
                if not chunk:
                    raise EOFError('Controller telemetry socket closed')
                buffer.extend(chunk)
                while len(buffer) >= 4:
                    size = struct.unpack('>I', buffer[:4])[0]
                    if size != 784:
                        raise ValueError('Uninspected controller telemetry packet size: '+str(size))
                    if len(buffer) < size:
                        break
                    row = decode_packet(buffer[:size])
                    del buffer[:size]
                    row['host_receive_perf_counter_s'] = stamp
                    if self.rows and row['controller_timestamp_us'] <= self.rows[-1]['controller_timestamp_us']:
                        raise ValueError('Controller telemetry clock is not strictly increasing')
                    if len(self.rows) >= 100000:
                        raise RuntimeError('Controller telemetry capture capacity exceeded')
                    self.rows.append(row)
                    self.ready.set()
        except Exception as exc:
            if not self.stopping.is_set():
                self.error = str(exc)
            self.ready.set()

    def close(self):
        self.stopping.set()
        try:
            self.socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.socket.close()
        self.thread.join(timeout=1.)

    def trace(self, plan, not_before_host_s):
        if self.error:
            raise RuntimeError('Controller telemetry failed: '+self.error)
        rows = [r for r in self.rows if r['host_receive_perf_counter_s'] >= not_before_host_s-.5]
        address = np.asarray(plan['address_rad'])
        moving = next((i for i, r in enumerate(rows)
                       if np.max(abs(np.asarray(r['target_q_rad'])-address)) > 2e-6), None)
        if moving is None or moving == 0:
            raise ValueError('Controller telemetry did not cover the stationary swing start')
        rows = rows[moving-1:]
        first = rows[0]['controller_timestamp_us']
        return dict(timestamp_basis='Raw port 30000 controller timestamp in microseconds; no resampling',
                    clock_implementation='Controller-provided microsecond counter, port 30000',
                    clock_resolution_s=None, timestamp_units='microseconds',
                    joint_quantity='Controller target joints: native interpolation, not measured physical joints',
                    t_s=[(r['controller_timestamp_us']-first)/1e6 for r in rows],
                    q_rad=[r['target_q_rad'] for r in rows],
                    target_qd_rad_s=[r['target_qd_rad_s'] for r in rows],
                    target_qdd_rad_s2=[r['target_qdd_rad_s2'] for r in rows],
                    target_tcp_speed_mm_rad_s=[r['target_tcp_speed_mm_rad_s'] for r in rows],
                    raw_controller_telemetry=rows)
