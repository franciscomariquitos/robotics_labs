"""Protocol, quantity and timestamp gates for high-rate read-only telemetry."""
import struct
from types import SimpleNamespace
import unittest

from lite6lab.robot.telemetry import decode_packet, ControllerTelemetry


class TelemetryTests(unittest.TestCase):
    def packet(self):
        packet = bytearray(784)
        struct.pack_into('>I', packet, 0, 784)
        struct.pack_into('>Q', packet, 4, 1000000)
        packet[12] = 1
        struct.pack_into('>H', packet, 13, 73)
        for offset, value in ((32, .2), (60, .3), (88, .4), (116, .5), (144, .6), (172, .7)):
            struct.pack_into('<7f', packet, offset, *([value]*7))
        return packet

    def test_distinguishes_target_and_actual_fields_and_endianness(self):
        row = decode_packet(self.packet())
        self.assertEqual(row['controller_timestamp_us'], 1000000)
        self.assertEqual(row['queue_count'], 73)
        self.assertAlmostEqual(row['target_q_rad'][0], .2)
        self.assertAlmostEqual(row['actual_q_rad'][0], .5)
        self.assertAlmostEqual(row['target_qdd_rad_s2'][0], .4)

    def test_rejects_changed_layout_nonfinite_data_and_clock(self):
        for kind in ('size', 'nan', 'clock'):
            packet = self.packet()
            if kind == 'size': struct.pack_into('>I', packet, 0, 785)
            if kind == 'nan': struct.pack_into('<f', packet, 32, float('nan'))
            if kind == 'clock': struct.pack_into('>Q', packet, 4, 0)
            with self.assertRaises(ValueError): decode_packet(packet)

    def test_uses_raw_controller_time_without_resampling_or_inventing_measurements(self):
        reader = ControllerTelemetry(SimpleNamespace())
        for i, (host, timestamp, q) in enumerate(((10., 1000000, 0.), (10.4, 1004000, 0.), (10.401, 1008000, .01), (10.42, 1012000, .02))):
            row = decode_packet(self.packet())
            row.update(host_receive_perf_counter_s=host, controller_timestamp_us=timestamp, target_q_rad=[q]*6)
            reader.rows.append(row)
        trace = reader.trace(dict(address_rad=[0.]*6), 10.4)
        self.assertEqual(trace['t_s'], [0., .004, .008])
        self.assertEqual(trace['q_rad'], [[0.]*6, [.01]*6, [.02]*6])
        self.assertIn('not measured physical joints', trace['joint_quantity'])

    def test_missing_start_or_failed_reader_cannot_produce_a_review(self):
        reader = ControllerTelemetry(SimpleNamespace())
        with self.assertRaises(ValueError): reader.trace(dict(address_rad=[0.]*6), 10.)
        reader.error = 'Lost connection'
        with self.assertRaises(RuntimeError): reader.trace(dict(address_rad=[0.]*6), 10.)
