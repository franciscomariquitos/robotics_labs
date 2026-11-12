import copy,math,unittest
from unittest.mock import patch
from scripts.docker_accelerating_worker import main,validate_targets,validate_send_deadline,next_send_due

class DockerAcceleratingWorkerTests(unittest.TestCase):
    def test_intermediate_native_positions_are_compared_to_segments_not_only_nodes(self):
        import numpy as np
        from scripts.audit_accelerating_docker import polyline_match
        points=np.zeros((3,6));points[:,0]=[0.,.1,.2]
        q=np.zeros((2,6));q[:,0]=[.05,.15]
        distance,phase=polyline_match(q,points,np.array([0,1]),np.array([0.,1.,2.]))
        np.testing.assert_allclose(distance,0.,atol=1e-12)
        np.testing.assert_allclose(phase,[.5,1.5])
    def plan(self):return dict(source='OFFLINE_C2_PATH_RETIMING',hardware_qualified=False,
        limits=dict(joint_speed=math.pi,acceleration=4.,tcp_speed=.5),t_s=[0.,.01,.02],q_rad=[[0.]*6,[.015]+[0.]*5,[.03]+[0.]*5])
    def test_nominal_virtual_table_is_allowed_without_raising_tcp_ceiling(self):
        validate_targets(self.plan())
        for key,value in [('joint_speed',3.2),('acceleration',21.),('tcp_speed',.50001)]:
            p=self.plan();p['limits'][key]=value
            with self.assertRaises(ValueError):validate_targets(p)
    def test_host_cannot_connect_and_excessive_steps_are_rejected(self):
        with patch('scripts.docker_accelerating_worker.Path.exists',return_value=False):
            for diagnostic in (False,True):
                with self.assertRaisesRegex(RuntimeError,'inside the isolated Docker'):
                    main('/tmp/lite6-c2-test',diagnostic_cadence=diagnostic)
        p=self.plan();p['q_rad'][1][0]=.1
        with self.assertRaisesRegex(ValueError,'step'):validate_targets(p)
    def test_timing_guards_still_reject_late_or_compressed_sends(self):
        validate_send_deadline(1.01,1.01,1.)
        for args in [(1.021,1.01,1.01),(1.002,1.002,1.),(1.021,1.021,1.)]:
            with self.assertRaises(RuntimeError):validate_send_deadline(*args)
    def test_late_preceding_send_is_paced_before_another_packet_is_issued(self):
        due=next_send_due(1.01,1.007)
        self.assertGreaterEqual(due-1.007,.005)
        validate_send_deadline(due,1.01,1.007)
        self.assertEqual(next_send_due(1.01,1.),1.01)

if __name__=='__main__':unittest.main()
