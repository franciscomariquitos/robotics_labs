"""Offline protocol tests for both lab-day execution options; no hardware evidence."""
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from lite6lab.robot.continuous_swing import command_digest
from lite6lab.robot.golf_candidate import native_realism
from lite6lab.robot.linux_golf_servo import stream
from scripts.linux_golf_session import qualify,summarize_review


class IdentityKin:
    def __init__(self,*a):pass
    def jacobian(self,*a,**k):return np.column_stack([np.eye(3),np.zeros((3,3))])


class TickClock:
    def __init__(self):self.t=0.
    def __call__(self):self.t+=.00001;return self.t
    def sleep(self,seconds):self.t+=seconds


class ServoArm:
    def __init__(self,clock,slow=False):
        self.clock=clock;self.slow=slow;self.mode=0;self.state=2;self.connected=True
        self.is_simulation_robot=True;self.axis=6;self.error_code=0;self.warn_code=0
        self.motor_enable_states=[1]*6;self.motor_brake_states=[1]*6;self.calls=[]
        self.q=np.array([.2,.23,.5,0.,-.61,0.])
        self._lab_report_health=dict(reported=True,updated=time.monotonic())
    def set_mode(self,mode):self.mode=mode;self.calls.append(('mode',mode));return 0
    def set_state(self,state):self.state=2 if state==0 else state;self.calls.append(('state',state));return 0
    def set_servo_angle_j(self,target,**kw):
        self.q=np.asarray(target);self.calls.append(('target',target))
        if self.slow:self.clock.t+=.004
        return 0


class Telemetry:
    error=None
    def __init__(self,arm,clock):self.arm=arm;self.clock=clock
    @property
    def rows(self):
        row=dict(host_receive_perf_counter_s=self.clock.t)
        for name in ('target','actual'):
            row[name+'_q_rad']=self.arm.q.tolist();row[name+'_qd_rad_s']=[0.]*6;row[name+'_qdd_rad_s2']=[0.]*6
        return [row]


class GolfBackendTests(unittest.TestCase):
    def test_missing_native_servo_samples_cannot_pass_review(self):
        report=summarize_review([],{},None,True)
        self.assertFalse(report['passed'])
        self.assertFalse(report['checks']['native_sample_coverage'])

    def phase_fixture(self):
        t=np.linspace(0,1,101);q=np.zeros((len(t),6));q[:,0]=t
        commands=[dict(target_rad=[float(s),0,0,0,0,0],original_source_s=float(s)) for s in [.25,.5,.75,1.]]
        plan=dict(address_rad=[0.]*6,commands=commands,
            native_phase_criteria=dict(top_original_s=.2,passage_original_s=.8,maximum_tcp_drop_m_s=.002,minimum_tcp_speed_m_s=.005))
        qd=np.zeros_like(q);qd[:,0]=.1+.05*t
        review=dict(source='UFACTORY_STUDIO_SIMULATION',t_s=t.tolist(),target_qd_rad_s=qd.tolist())
        return plan,review,q

    def test_native_phase_gate_accepts_growth_and_rejects_a_raw_dip(self):
        plan,review,q=self.phase_fixture()
        with patch('lite6lab.core.kinematics.Kinematics',IdentityKin):
            self.assertTrue(native_realism(review,plan,q)['passed'])
            review['target_qd_rad_s'][50][0]=.08
            with self.assertRaisesRegex(ValueError,'decelerates'):native_realism(review,plan,q)

    def test_physical_phase_review_cannot_substitute_target_velocity(self):
        plan,review,q=self.phase_fixture();review['source']='PHYSICAL_CONTROLLER_FEEDBACK'
        with self.assertRaisesRegex(ValueError,'actual_qd'):native_realism(review,plan,q)

    def test_golf_drop_tolerance_is_bound_to_the_review_digest(self):
        plan,_,_=self.phase_fixture();plan.update(ball_m=[0.,0.,0.],target_swing_duration_s=20.)
        first=command_digest(plan);plan['native_phase_criteria']['maximum_tcp_drop_m_s']=.1
        self.assertNotEqual(first,command_digest(plan))

    def test_servo_simulation_finishes_and_restores_mode0(self):
        clock=TickClock();arm=ServoArm(clock);q=arm.q.copy()
        table=dict(t_s=[0.,.01,.02],q_rad=[q.tolist(),(q+.0001).tolist(),(q+.0002).tolist()])
        result=stream(arm,dict(T_flange_tcp=np.eye(4).tolist()),table,Telemetry(arm,clock),False,clock,clock.sleep)
        self.assertEqual(len(result),3);self.assertEqual(arm.mode,0)
        self.assertNotIn(('state',4),arm.calls)

    def test_late_sdk_ack_aborts_and_preserves_partial_commands(self):
        clock=TickClock();arm=ServoArm(clock,slow=True);q=arm.q.copy()
        table=dict(t_s=[0.,.01,.02],q_rad=[q.tolist(),q.tolist(),q.tolist()])
        with self.assertRaisesRegex(TimeoutError,'acknowledgement') as caught:
            stream(arm,dict(T_flange_tcp=np.eye(4).tolist()),table,Telemetry(arm,clock),False,clock,clock.sleep)
        self.assertEqual(len(caught.exception.servo_sends),1)
        self.assertIn(('state',4),arm.calls)

    def test_rt_option_refuses_windows_before_network_or_motion(self):
        with patch('scripts.linux_golf_session.environment',return_value=dict(preempt_rt=False,fifo_priority_at_least_40=False)),patch('scripts.linux_golf_session.diag.connect_readonly') as connector:
            with self.assertRaisesRegex(RuntimeError,'PREEMPT_RT'):qualify()
            connector.assert_not_called()

    def test_zero_actual_velocity_is_not_accepted_as_a_physical_downswing(self):
        t=np.linspace(0,1,101);q=np.zeros((len(t),6));q[:,0]=t
        rows=[dict(controller_timestamp_us=int((1+s)*1e6),actual_q_rad=row.tolist(),actual_qd_rad_s=[0.]*6,actual_qdd_rad_s2=[0.]*6) for s,row in zip(t,q)]
        table=dict(t_s=t.tolist(),q_rad=q.tolist(),final_rad=q[-1].tolist(),
                   limits=dict(joint_speed=.64,acceleration=1.,tcp_speed=.5))
        curve=SimpleNamespace(parameter_at=lambda x:x,path=SimpleNamespace(times=[0,.2,.8,1.],phase_indices=dict(top=1,passage=2)))
        with patch('lite6lab.core.kinematics.Kinematics',IdentityKin):
            report=summarize_review(rows,table,curve,True)
        self.assertFalse(report['passed'])
        self.assertFalse(report['checks']['downswing_not_standing_still'])


if __name__=='__main__':unittest.main()
