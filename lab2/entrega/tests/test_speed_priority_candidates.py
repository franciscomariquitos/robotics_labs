"""Independent regression checks on the archived speed-priority experiments."""
import hashlib,json,unittest
from pathlib import Path
import numpy as np
BASE=Path(__file__).resolve().parents[1]
ARCHIVE=BASE.parent/'research/trajectories'
@unittest.skipUnless(all((ARCHIVE/name/'manifest.json').is_file() for name in [
 '20261111-speed-priority-configured','20261111-speed-priority-nominal',
 '20261111-accelerating-configured-final','20261111-accelerating-nominal-v3']),
 'Optional archived research fixtures are not installed')
class SpeedPriorityCandidates(unittest.TestCase):
 def test_faster_downswings_with_retained_caps(self):
  for kind,old in [('configured','accelerating-configured-final'),('nominal','accelerating-nominal-v3')]:
   with self.subTest(kind=kind):
    folder=ARCHIVE/('20261111-speed-priority-'+kind)
    prior=ARCHIVE/('20261111-'+old)
    m=json.loads((folder/'manifest.json').read_bytes())
    for name,digest in m['files'].items():self.assertEqual(hashlib.sha256((folder/name).read_bytes()).hexdigest(),digest)
    for name,digest in m['code'].items():
     archived=ARCHIVE/Path(name).relative_to('experiments/docker_virtual')
     self.assertEqual(hashlib.sha256(archived.read_bytes()).hexdigest(),digest)
    audit=json.loads((folder/'realism-audit.json').read_bytes());previous=json.loads((prior/'realism-audit.json').read_bytes())
    duration=np.diff(audit['downswing_interval_s'])[0];previous_duration=np.diff(previous['downswing_interval_s'])[0]
    self.assertLess(duration,previous_duration*.7)
    self.assertTrue(audit['passed']);self.assertGreaterEqual(audit['minimum_downswing_tangential_acceleration_m_s2'],-.5)
    metrics=json.loads((folder/'retiming.json').read_bytes())['metrics'];limits=metrics['limits']
    for key,bound in [('maximum_tcp_speed_m_s','tcp_speed'),('maximum_joint_speed_rad_s','joint_speed'),('maximum_joint_acceleration_rad_s2','acceleration'),('maximum_joint_jerk_rad_s3','jerk')]:self.assertLessEqual(metrics[key],limits[bound]+1e-8)
    self.assertLessEqual(limits['tcp_speed'],.5)
    self.assertTrue(json.loads((folder/'simulation-metrics.json').read_bytes())['passed'])
    table=json.loads((folder/'servo-targets.json').read_bytes());q=np.array(table['q_rad']);t=np.array(table['t_s'])
    self.assertLessEqual(float((abs(np.diff(q,axis=0))/np.diff(t)[:,None]).max()),limits['joint_speed'])
    self.assertNotIn('minimum_downswing_acceleration_m_s2',table)
    self.assertFalse(table['physical_execution_ready'])
if __name__=='__main__':unittest.main()
