"""Golf-specific criteria distinguish tangential braking from curved motion."""
import unittest
from unittest.mock import patch
import numpy as np

from lite6lab.analysis.swing_realism import audit_realism
from scripts.qualify_servo_timing import summarize


class CartesianIdentity:
    def __init__(self,*a):pass
    def jacobian(self,q):return np.column_stack([np.eye(3),np.zeros((3,3))])


class CircularPath:
    duration=3.
    times=np.array([0.,1.,2.,3.])
    phase_indices=dict(top=1,passage=2,exit=3)
    def at(self,t,derivative=0):
        t=np.asarray(t);result=np.zeros(t.shape+(6,));r=.1
        result[...,0]=r*np.cos(t+derivative*np.pi/2)
        result[...,1]=r*np.sin(t+derivative*np.pi/2)
        return result


class BrakingPath(CircularPath):
    def at(self,t,derivative=0):
        t=np.asarray(t);result=np.zeros(t.shape+(6,))
        if derivative==0:result[...,0]=.3*t-.04*t*t
        elif derivative==1:result[...,0]=.3-.08*t
        elif derivative==2:result[...,0]=-.08
        return result


class GolfRealismTests(unittest.TestCase):
    def test_centripetal_acceleration_does_not_mean_braking(self):
        with patch('lite6lab.analysis.swing_realism.Kinematics',CartesianIdentity):
            report,_=audit_realism(CircularPath(),period=.01)
        self.assertTrue(report['passed'])
        self.assertAlmostEqual(report['minimum_downswing_tangential_acceleration_m_s2'],0.)
        self.assertFalse(report['physical_execution_ready'])

    def test_smooth_continuous_motion_can_still_fail_downswing(self):
        with patch('lite6lab.analysis.swing_realism.Kinematics',CartesianIdentity):
            report,_=audit_realism(BrakingPath(),period=.01)
        self.assertFalse(report['passed'])
        self.assertIn('downswing_deceleration',report['failures'])
        self.assertGreater(report['maximum_downswing_drop_from_running_peak_cm_s'],7.9)

    def test_windows_timing_is_never_promoted_to_linux_rt(self):
        sends=np.arange(1001)*.01
        report=summarize(dict(preempt_rt=False,fifo_priority_at_least_40=False),sends,[0.]*len(sends))
        self.assertFalse(report['local_clock_qualified'])
        self.assertIn('linux_preempt_rt_required',report['failures'])

    def test_rt_identity_does_not_override_bad_cadence(self):
        sends=np.arange(1001)*.01;sends[500]+=.009
        report=summarize(dict(preempt_rt=True,fifo_priority_at_least_40=True),sends,[0.]*len(sends))
        self.assertFalse(report['local_clock_qualified'])
        self.assertIn('short_send_interval',report['failures'])


if __name__=='__main__':unittest.main()
