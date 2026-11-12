import unittest
from unittest.mock import Mock,patch
from scripts.prepare_empty_controller import prepare


class EmptyControllerTests(unittest.TestCase):
    def info(self,state=4):
        return dict(robot_serial='TEST',firmware_version='2.7.1',simulation_robot=False,
                    mode=0,error_code=0,warning_code=0,state=state)

    def config(self):return dict(robot_serial='TEST',firmware_version='2.7.1')

    def test_empty_stop_to_ready_sends_only_state_request(self):
        arm=Mock();arm.set_state.return_value=0
        with patch('scripts.prepare_empty_controller.preflight'), \
             patch('scripts.prepare_empty_controller.diag.inspect',side_effect=[self.info(),self.info(),self.info(2)]), \
             patch('scripts.prepare_empty_controller.diag.read_value',return_value=0):
            result=prepare(arm,self.config())
        self.assertEqual(result['state'],2)
        self.assertEqual(arm.mock_calls,[unittest.mock.call.set_state(0)])

    def test_queue_fault_sim_and_wrong_identity_never_reset(self):
        for change,queue in [({},1),({'error_code':1},0),({'simulation_robot':True},0),({'robot_serial':'OTHER'},0)]:
            arm=Mock();info=self.info();info.update(change)
            with patch('scripts.prepare_empty_controller.preflight'), \
                 patch('scripts.prepare_empty_controller.diag.inspect',return_value=info), \
                 patch('scripts.prepare_empty_controller.diag.read_value',return_value=queue):
                with self.assertRaises(RuntimeError):prepare(arm,self.config())
            arm.set_state.assert_not_called()

    def test_already_ready_sends_no_state_request(self):
        arm=Mock()
        with patch('scripts.prepare_empty_controller.preflight'), \
             patch('scripts.prepare_empty_controller.diag.inspect',return_value=self.info(2)), \
             patch('scripts.prepare_empty_controller.diag.read_value',return_value=0):
            self.assertFalse(prepare(arm,self.config())['changed'])
        arm.set_state.assert_not_called()
