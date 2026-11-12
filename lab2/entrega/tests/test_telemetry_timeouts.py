import socket,threading,unittest
from unittest.mock import Mock,patch
from lite6lab.robot.telemetry import ControllerTelemetry
class TelemetryTimeoutTests(unittest.TestCase):
 def test_timeout_retains_gap_and_subsequent_packet_without_hiding_eof(self):
  telemetry=ControllerTelemetry(None)
  telemetry.socket=Mock();telemetry.socket.recv.side_effect=[socket.timeout(),(784).to_bytes(4,'big')+bytes(780),b'']
  with patch('lite6lab.robot.telemetry.decode_packet',return_value=dict(controller_timestamp_us=123)):
   telemetry._read()
  self.assertEqual(telemetry.read_timeouts,1);self.assertEqual(len(telemetry.rows),1)
  self.assertEqual(telemetry.error,'Controller telemetry socket closed')
 def test_timeout_does_not_invent_samples_or_move_last_timestamp(self):
  telemetry=ControllerTelemetry(None);telemetry.socket=Mock()
  def timeout(*args):telemetry.stopping.set();raise socket.timeout()
  telemetry.socket.recv.side_effect=timeout;telemetry._read()
  self.assertEqual(telemetry.rows,[]);self.assertEqual(telemetry.read_timeouts,1);self.assertIsNone(telemetry.error)
if __name__=='__main__':unittest.main()

