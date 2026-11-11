"""Invalid streams and host execution fail before connecting to an endpoint."""
import unittest
from unittest.mock import patch
from unittest.mock import MagicMock
from pathlib import Path
import tempfile
import json

from scripts.docker_servo_worker import main, validate_targets, validate_send_deadline
from scripts.docker_continuous_servo import finalize


class DockerServoGuardsTests(unittest.TestCase):
    def plan(self):
        return dict(source='OFFLINE_C2_PATH_RETIMING',hardware_qualified=False,
                    limits=dict(joint_speed=.64,acceleration=1.,tcp_speed=.5),
                    t_s=[0.,.01,.02],q_rad=[[0.]*6,[.005]+[0.]*5,[.01]+[0.]*5])

    def test_host_execution_is_rejected_before_sdk_import(self):
        with patch('scripts.docker_servo_worker.Path.exists',return_value=False):
            with self.assertRaisesRegex(RuntimeError,'inside the isolated Docker'):
                main('/tmp/lite6-c2-unit-test')

    def test_excessive_steps_and_low_frequency_are_rejected(self):
        p=self.plan(); validate_targets(p)
        p['q_rad'][1][0]=.05
        with self.assertRaisesRegex(ValueError,'step'):
            validate_targets(p)
        p=self.plan(); p['t_s']=[0.,.03,.06]
        with self.assertRaisesRegex(ValueError,'frequency'):
            validate_targets(p)

    def test_nonfinite_or_above_rated_targets_are_rejected(self):
        p=self.plan(); p['q_rad'][1][0]=float('nan')
        with self.assertRaisesRegex(ValueError,'Nonfinite'):
            validate_targets(p)
        p=self.plan(); p['limits']['tcp_speed']=.50001
        with self.assertRaisesRegex(ValueError,'caps'):
            validate_targets(p)

    def test_late_short_and_long_send_intervals_abort_before_next_target(self):
        validate_send_deadline(1.01,1.01,1.)
        for before,due,previous in [(1.021,1.01,1.01),(1.002,1.002,1.),(1.021,1.021,1.)]:
            with self.assertRaisesRegex(RuntimeError,'Streaming'):
                validate_send_deadline(before,due,previous)

    def test_finalization_preserves_raw_endpoint_residual_and_requires_exact_targets(self):
        digest='test-digest'
        q=[[0.]*6,[.005]+[0.]*5,[.00992]+[0.]*5]
        rows=[dict(controller_timestamp_us=1000000+i*10000,
                   host_receive_perf_counter_s=1+i*.01,target_q_rad=row,
                   target_qd_rad_s=[0.]*6,target_qdd_rad_s2=[0.]*6)
              for i,row in enumerate(q)]
        worker=dict(capture_complete=True,failure=None,command_sha256=digest,
                    raw_controller_telemetry=rows,
                    sends=[dict(sent_s=1+i*.01,completed_s=1+i*.01,lateness_s=0.) for i in range(3)])
        with tempfile.TemporaryDirectory() as name:
            folder=Path(name)
            for filename,value in [('worker-result.json',worker),('plan.json',dict(command_sha256=digest))]:
                (folder/filename).write_text(json.dumps(value),encoding='utf-8')
            plan=dict(address_rad=q[0],final_rad=[.01]+[0.]*5,duration_s=.02)
            with self.assertRaisesRegex(ValueError,'mismatched'):
                finalize(folder,plan,{},'different-targets')
            session=MagicMock();session.verify.return_value=dict(mode=0)
            with patch('scripts.docker_continuous_servo.connect_docker') as connect:
                connect.return_value.__enter__.return_value=session
                finalize(folder,plan,{},digest)
            result=json.loads((folder/'capture.json').read_bytes())
            self.assertEqual(result['q_rad'],q)
            self.assertAlmostEqual(result['endpoint_error_rad'],.00008)
            self.assertFalse(result['hardware_qualified'])


if __name__ == '__main__':
    unittest.main()
