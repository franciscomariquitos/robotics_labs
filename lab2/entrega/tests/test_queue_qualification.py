import unittest
import numpy as np
from lite6lab.robot.queue_qualification import dynamic_checks
class NativeQualificationTests(unittest.TestCase):
 def setUp(self):
  self.v=np.zeros((101,6));self.a=np.zeros((101,6));self.tcp=np.full(101,.25);self.flange=np.full(101,.2);self.limits=dict(joint_speed=.64,acceleration=1.,tcp_speed=.5)
 def check(self):return dynamic_checks(self.v,self.a,self.tcp,self.flange,self.limits)
 def test_raw_single_acceleration_spike_cannot_be_approved(self):
  self.a[50,2]=48.4;self.assertFalse(self.check()['joint_acceleration'])
 def test_raw_single_tcp_spike_cannot_be_approved(self):
  self.tcp[50]=.534;self.assertFalse(self.check()['tcp_speed'])
 def test_active_flange_is_also_bounded(self):
  self.flange[50]=.52;self.assertFalse(self.check()['tcp_speed'])
 def test_missing_or_nonfinite_derivatives_are_rejected(self):
  self.a[3,1]=np.nan
  with self.assertRaises(ValueError):self.check()
  with self.assertRaises(ValueError):dynamic_checks(self.v,self.a[:5],self.tcp,self.flange,self.limits)
 def test_unfiltered_bounded_data_passes(self):self.assertTrue(all(self.check().values()))
if __name__=='__main__':unittest.main()
