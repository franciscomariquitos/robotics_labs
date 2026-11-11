import unittest
from unittest.mock import patch
import numpy as np
from tests import test_golf_backends as fixtures
from lite6lab.robot.golf_candidate import native_realism
class SmoothBrakingBackendTests(unittest.TestCase):
 def fixture(self):
  plan,review,q=fixtures.GolfBackendTests().phase_fixture();v=np.zeros_like(q);v[:,0]=.15-.05*np.asarray(review['t_s']);a=np.zeros_like(q);a[:,0]=-.05
  review.update(target_qd_rad_s=v.tolist(),target_qdd_rad_s2=a.tolist());return plan,review,q
 def test_gradual_braking_is_allowed_only_by_explicit_new_policy(self):
  plan,review,q=self.fixture()
  with patch('lite6lab.core.kinematics.Kinematics',fixtures.IdentityKin):
   with self.assertRaises(ValueError):native_realism(review,plan,q)
   plan['native_phase_criteria']['minimum_allowed_tangential_acceleration_m_s2']=-.5
   result=native_realism(review,plan,q);self.assertTrue(result['passed']);self.assertTrue(result['smooth_braking']['passed'])
 def test_single_raw_braking_spike_is_rejected(self):
  plan,review,q=self.fixture();plan['native_phase_criteria']['minimum_allowed_tangential_acceleration_m_s2']=-.5
  review['target_qdd_rad_s2'][50][0]=-.6
  with patch('lite6lab.core.kinematics.Kinematics',fixtures.IdentityKin):
   with self.assertRaisesRegex(ValueError,'braking exceeds'):native_realism(review,plan,q)
 def test_linux_review_uses_same_explicit_smooth_braking_rule(self):
  from types import SimpleNamespace
  from scripts.linux_golf_session import summarize_review
  plan,review,q=self.fixture();t=np.asarray(review['t_s'])
  table=dict(q_rad=q.tolist(),t_s=t.tolist(),final_rad=q[-1].tolist(),limits=dict(joint_speed=.64,acceleration=1.,tcp_speed=.5),timing_profile='speed_priority_smooth_braking',minimum_allowed_downswing_acceleration_m_s2=-.5)
  curve=SimpleNamespace(parameter_at=lambda x:x,path=SimpleNamespace(times=[0.,.2,.8,1.],phase_indices=dict(top=1,passage=2)))
  rows=[dict(target_q_rad=a.tolist(),target_qd_rad_s=v,target_qdd_rad_s2=b,controller_timestamp_us=int(i*10000+1)) for i,(a,v,b) in enumerate(zip(q,review['target_qd_rad_s'],review['target_qdd_rad_s2']))]
  with patch('lite6lab.core.kinematics.Kinematics',fixtures.IdentityKin):
   self.assertTrue(summarize_review(rows,table,curve,False)['passed'])
   rows[50]['target_qdd_rad_s2'][0]=-.6
   self.assertFalse(summarize_review(rows,table,curve,False)['passed'])
 def test_new_native_profile_preserves_candidate_clock(self):
  import json,tempfile
  from pathlib import Path
  from types import SimpleNamespace
  from lite6lab.robot.golf_candidate import native_plan
  curve=SimpleNamespace(duration=10.,parameter_at=lambda x:x,path=SimpleNamespace(times=[0.,2.,6.,10.],phase_indices=dict(top=1,passage=2)))
  plan=dict(address_rad=[0.]*6,ball_m=[0.]*3,target_swing_duration_s=20.,commands=[dict(target_rad=[.1,0,0,0,0,0],source_time_s=10.,speed_rad_s=.64),dict(target_rad=[.3,0,0,0,0,0],source_time_s=20.,speed_rad_s=.64)])
  with tempfile.TemporaryDirectory() as d:
   folder=Path(d);(folder/'servo-targets.json').write_text(json.dumps(dict(timing_profile='speed_priority_smooth_braking',minimum_allowed_downswing_acceleration_m_s2=-.5)))
   with patch('lite6lab.robot.golf_candidate.load',return_value=(None,curve,{})),patch('lite6lab.robot.continuous_swing.build_plan',return_value=plan):actual=native_plan([0.]*6,duration=20.,folder=folder)
  self.assertAlmostEqual(actual['commands'][0]['speed_rad_s'],.02);self.assertAlmostEqual(actual['commands'][1]['speed_rad_s'],.04)
  self.assertEqual(actual['native_clock_reference_duration_s'],10.)
  self.assertEqual(actual['native_phase_criteria']['minimum_allowed_tangential_acceleration_m_s2'],-.5)
if __name__=='__main__':unittest.main()
