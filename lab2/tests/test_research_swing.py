import sys,json,hashlib,unittest
from pathlib import Path
from unittest.mock import patch,Mock
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from lite6lab.experiments import RESULTS,FINAL,load_final
from lite6lab.arm_swing import load_swing
from lite6lab.research_swing import ResearchSwing
from lite6lab.kinematics import so3_log,pose_error,validate_transform,Kinematics
from lite6lab.research import motion_metrics,BASELINE
from lite6lab.task4 import prepare_requests,acquire,analyze,synthetic_records
from lite6lab.hardware import run_motion
from lite6lab.validation import evaluate_plan

class ResearchSwingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.s,cls.p=load_final()
    def test_current_schema_and_validation(self):
        s=self.s;self.assertIsInstance(s,ResearchSwing);self.assertEqual(load_swing(s.to_dict()),s)
        for field,value in [('scale',0),('address_deg',[0]*5),('top_velocity',[np.nan]*6),('kind','wrong')]:
            bad=s.to_dict();bad[field]=value
            with self.assertRaises(ValueError):load_swing(bad)
        for t in [-.01,s.duration+.01,np.nan]:
            with self.assertRaises(ValueError):s.reference(t)
    def test_cartesian_velocity_acceleration_and_angular_velocity(self):
        s=self.s;h=1e-5
        for t in np.linspace(.01,s.duration-.01,71):
            T,v,a=s.reference(t);plus=s.reference(t+h);minus=s.reference(t-h);validate_transform(T)
            np.testing.assert_allclose((plus[0][:3,3]-minus[0][:3,3])/(2*h),v[:3],atol=2e-8)
            np.testing.assert_allclose(so3_log(plus[0][:3,:3]@minus[0][:3,:3].T)/(2*h),v[3:],atol=2e-8)
            np.testing.assert_allclose((plus[1][:3]-minus[1][:3])/(2*h),a,atol=2e-8)
    def test_c3_authored_boundaries_without_top_hold(self):
        s=self.s
        for t in s.base_events[1:-1]*s.scale:
            for n in range(4):np.testing.assert_allclose(s.joint_state(t-1e-7,n),s.joint_state(t+1e-7,n),atol=2e-6)
        top=s.knots[2]
        for t in np.linspace(top-.1,top+.1,81):self.assertGreater(np.linalg.norm(s.joint_state(t,1)),.015)
        self.assertGreater(np.linalg.norm(s.reference(s.passage_time)[1][:3]),.17)
        np.testing.assert_allclose(s.joint_state(s.duration,1),0,atol=1e-12)
    def test_complete_ik_reconstruction_and_branch(self):
        kin=Kinematics('mjcf');s=self.s;p=self.p
        t=np.linspace(0,s.duration,601);q=p.at(t)
        self.assertLess(abs(np.diff(q,axis=0)).max(),.08)
        np.testing.assert_allclose(q,s.joint_state(t),atol=2e-6)
        for ti,qi in zip(t[::4],q[::4]):
            err=pose_error(kin.fk(qi),s.reference(ti)[0]);self.assertLess(np.linalg.norm(err[:3]),2e-6);self.assertLess(np.linalg.norm(err[3:]),2e-5)
    def test_new_gates_reject_fast_or_inaccurate_plans(self):
        # Existing collision/IK/speed gates remain active; scaling time down must
        # fail the added acceleration/jerk constraints rather than pass silently.
        from dataclasses import replace
        from lite6lab.trajectory import JointPlan
        fast=replace(self.s,scale=self.s.scale*.1)
        p=JointPlan(self.p.times*.1,self.p.q)
        metrics,_=evaluate_plan(p,fast,dt=.025)
        self.assertFalse(metrics['passed']);self.assertIn('reference_acceleration',metrics['failures'])
        self.assertIn('joint_velocity',metrics['failures']);self.assertIn('reference_jerk',metrics['failures'])
    def test_three_distinct_feasible_candidates_and_selection(self):
        rows=json.loads((RESULTS/'research/candidate_comparison.json').read_text());selection=json.loads((RESULTS/'research/selection.json').read_text())
        good=[r for r in rows if r.get('planning',{}).get('passed') and r.get('simulation',{}).get('passed')]
        self.assertGreaterEqual(len(good),3)
        tops=[r['parameters']['top_deg'] for r in good]
        self.assertGreater(max(v[0] for v in tops)-min(v[0] for v in tops),25)
        self.assertGreater(max(v[1] for v in tops)-min(v[1] for v in tops),10)
        chosen=next(r for r in rows if r['parameters']['name']==self.s.name)
        self.assertTrue(chosen['eligible']);self.assertEqual(chosen['design_failures'],[])
        self.assertEqual(selection['selected']['name'],self.s.name)
        self.assertGreaterEqual(chosen['simulation']['minimum_clearance_m'],.008)
    def test_actual_full_arm_improvement_and_identical_ball(self):
        old=load_swing(json.loads((BASELINE/'parameters.json').read_text()));olddata=np.load(BASELINE/'simulation.npz')
        newdata=np.load(FINAL/'simulation.npz');v=motion_metrics(self.s,self.p,newdata)
        np.testing.assert_allclose(old.ball,self.s.ball,atol=1e-9)
        self.assertGreater(v['top_tcp_height_m'],.60);self.assertGreater(v['finish_tcp_height_m'],.65)
        self.assertGreater(v['joint_excursion_deg'][2],50)
        kin=Kinematics('mjcf');oldq=np.array([np.interp(old.knots[2],olddata['t'],olddata['q'][:,j]) for j in range(6)])
        self.assertGreater(v['top_distal_mean_height_m']-kin.state(oldq).origins[3:,2].mean(),.10)
    def test_task3_task4_updated_and_socket_free(self):
        req=prepare_requests(self.s);fake=Mock(side_effect=AssertionError('SDK construction'))
        with patch('socket.socket',side_effect=AssertionError('Hardware forbidden')):
            d=run_motion(self.p,factory=fake);a=acquire(req,factory=fake)
        fake.assert_not_called();self.assertFalse(d['connected']);self.assertFalse(a['connected'])
        result=analyze(synthetic_records(req,self.p));self.assertTrue(result['hardware_pending'])
        self.assertEqual(result['failed'],[]);self.assertEqual(result['branch_jump_indices'],[])
    def test_archived_diagonal_files_preserved(self):
        archive=RESULTS/'baseline_diagonal';manifest=json.loads((archive/'manifest.json').read_text())
        for path,digest in manifest['files'].items():self.assertEqual(hashlib.sha256((archive/path).read_bytes()).hexdigest(),digest,path)
    def test_saved_final_dynamic_and_uncertainty_evidence(self):
        m=json.loads((FINAL/'simulation_metrics.json').read_text());d=np.load(FINAL/'simulation.npz')
        self.assertTrue(m['passed']);self.assertEqual(m['forbidden_contacts'],[])
        self.assertLessEqual(m['max_joint_acceleration_rad_s2'],3);self.assertLess(m['max_torque_fraction'],.8)
        self.assertAlmostEqual(float(d['position_error'].max()),m['position_error_m']['max'],places=14)
        a=json.loads((FINAL/'research_audit.json').read_text());self.assertTrue(a['passed'])
        self.assertGreaterEqual(a['uncertainty']['gap_after_assumed_surface_erosion_m'],.005)

if __name__=='__main__':unittest.main()
