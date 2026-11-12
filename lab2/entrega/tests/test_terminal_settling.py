import unittest
from lite6lab.robot.continuous_swing import check_terminal_feedback


class TerminalSettlingTests(unittest.TestCase):
    def value(self,error=.007):
        return dict(state=2,q_measured_rad=[error,0,0,0,0,0],q_controller_target_rad=[0.]*6)

    def test_empty_final_target_allows_bounded_actual_settling(self):
        v=self.value();final=[0.]*6
        start=check_terminal_feedback(v,0,final,20.13,None)
        self.assertEqual(start,20.13)
        self.assertEqual(check_terminal_feedback(v,0,final,20.6,start),start)
        v['q_measured_rad']=[.0009,0,0,0,0,0]
        self.assertEqual(check_terminal_feedback(v,0,final,20.7,start),start)

    def test_final_offset_does_not_silently_widen_tolerance(self):
        with self.assertRaisesRegex(RuntimeError,'did not settle'):
            check_terminal_feedback(self.value(),0,[0.]*6,21.14,20.13)

    def test_nonempty_queue_standstill_is_still_rejected(self):
        with self.assertRaisesRegex(RuntimeError,'Intermediate standstill'):
            check_terminal_feedback(self.value(),1,[0.]*6,10.,None)

    def test_wrong_or_missing_target_is_not_a_terminal_settle(self):
        for target in (None,[.1,0,0,0,0,0]):
            v=self.value();v['q_controller_target_rad']=target
            with self.assertRaisesRegex(RuntimeError,'Intermediate standstill'):
                check_terminal_feedback(v,0,[0.]*6,10.,None)

    def test_active_final_command_is_not_mistaken_for_standstill(self):
        v=self.value();v['state']=1
        self.assertIsNone(check_terminal_feedback(v,0,[0.]*6,20.,None))
