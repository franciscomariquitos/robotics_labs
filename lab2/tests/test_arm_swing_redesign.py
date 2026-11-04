import sys,json,copy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import unittest
from unittest.mock import Mock,patch
import numpy as np
import mujoco
from lite6lab.arm_swing import ArmSwing,load_swing,plan_arm_swing
from lite6lab.trajectory import reference,JointPlan,Swing
from lite6lab.kinematics import Kinematics,pose_error,so3_log,validate_transform,MODEL
from lite6lab.simulation import make_model,CollisionAudit,set_configuration
from lite6lab.validation import evaluate_plan
from lite6lab.task4 import prepare_requests,synthetic_records,analyze,acquire
from lite6lab.hardware import run_motion
from lite6lab.experiments import RESULTS,FINAL
from lite6lab.redesign import visual_metrics,concepts

class ArmSwingRedesignTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.swing=next(s for s in concepts() if s.name=="diagonal_balanced")
        cls.plan,cls.extra=plan_arm_swing(cls.swing)
    def test_valid_schema_and_positive_parameters(self):
        for kwargs in [dict(radius=-1),dict(downswing_s=0),dict(inclination=np.nan),dict(kind="wrong")]:
            with self.assertRaises(ValueError):ArmSwing(**kwargs)
        self.assertIsInstance(load_swing(Swing().to_dict()),Swing)
        self.assertEqual(load_swing(self.swing.to_dict()),self.swing)
    def test_orthonormal_plane_and_analytic_derivatives(self):
        s=self.swing;u,v,n=s.basis
        np.testing.assert_allclose(np.column_stack([u,v,n]).T@np.column_stack([u,v,n]),np.eye(3),atol=1e-14)
        for t in np.linspace(.02,s.duration-.02,73):
            T,tw,acc=reference(t,s);validate_transform(T);h=1e-5
            plus=reference(t+h,s);minus=reference(t-h,s)
            np.testing.assert_allclose((plus[0][:3,3]-minus[0][:3,3])/(2*h),tw[:3],atol=1e-8)
            np.testing.assert_allclose(so3_log(plus[0][:3,:3]@minus[0][:3,:3].T)/(2*h),tw[3:],atol=1e-8)
            np.testing.assert_allclose((plus[1][:3]-minus[1][:3])/(2*h),acc,atol=1e-7)
            self.assertAlmostEqual(float((T[:3,3]-s.address)@n),0,places=13)
    def test_c2_phase_continuity_and_rotation(self):
        s=self.swing
        for t in s.knots[1:-1]:
            left=s.angle_state(t-1e-7);right=s.angle_state(t+1e-7)
            np.testing.assert_allclose(left,right,atol=3e-6)
            L=reference(t-1e-7,s);R=reference(t+1e-7,s)
            for a,b in zip(L,R):np.testing.assert_allclose(a,b,atol=3e-6)
        for t in self.plan.times[1:-1:5]:
            for derivative in [0,1,2]:
                np.testing.assert_allclose(self.plan.at(t-1e-8,derivative),self.plan.at(t+1e-8,derivative),atol=1e-6)
    def test_phase_direction_and_no_return_stroke(self):
        s=self.swing;k=s.knots
        back=np.array([s.angle_state(t)[1] for t in np.linspace(k[1],k[2],501)])
        onward=np.array([s.angle_state(t)[1] for t in np.linspace(k[3],k[5],1001)])
        self.assertLessEqual(back.max(),1e-12);self.assertGreaterEqual(onward.min(),-1e-12)
        np.testing.assert_allclose(s.angle_state(s.duration),[s.followthrough,0,0],atol=1e-12)
        self.assertGreater(np.linalg.norm(reference(s.duration,s)[0][:3,3]-s.address),.25)
    def test_downswing_accelerates_to_continuous_passage(self):
        s=self.swing;k=s.knots
        ts=np.linspace(k[3],k[4],501);v=np.array([s.angle_state(t)[1] for t in ts])
        self.assertGreater(v[-1],1.);self.assertLess(abs(ts[v.argmax()]-k[4]),.05)
        self.assertGreater(visual_metrics(s,self.plan)["downswing_speed_ratio"],1.4)
        np.testing.assert_allclose(reference(k[4],s)[0][:3,3],s.address,atol=1e-13)
        self.assertGreater(np.linalg.norm(reference(k[4],s)[1][:3]),.2)
    def test_whole_arm_design_and_exact_pose_branch(self):
        m=visual_metrics(self.swing,self.plan)
        self.assertEqual(m["design_failures"],[])
        self.assertTrue(all(a>5 for a in m["quality"]["joint_excursion_deg"]))
        self.assertLess(m["quality"]["wrist_to_arm_travel_ratio"],1.)
        branches=json.loads(str(self.extra["branch_selection_json"]))
        self.assertGreaterEqual(len(branches["branches"]),2)
        kin=Kinematics("mjcf")
        for t in np.linspace(0,self.swing.duration,401):
            err=pose_error(kin.fk(self.plan.at(t)),reference(t,self.swing)[0])
            self.assertLess(np.linalg.norm(err[:3]),2e-6)
            self.assertLess(np.linalg.norm(err[3:]),2e-5)
    def test_full_geometry_no_attachment_and_ball_clearance(self):
        s=self.swing;m=make_model(s.ball);stock=mujoco.MjModel.from_xml_path(str(MODEL))
        self.assertEqual(m.nbody,stock.nbody)
        self.assertEqual(m.ngeom,stock.ngeom+3)
        self.assertEqual(m.njnt,8)
        d=mujoco.MjData(m);audit=CollisionAudit(m)
        for t in np.linspace(0,s.duration,151):
            set_configuration(m,d,self.plan.at(t));gap,pair,bad,details=audit.measure(d,True)
            self.assertGreater(gap,.005);self.assertEqual(bad,[])
            self.assertGreater(details["ball"],.03)
            self.assertGreater(details["environment"],.10)
    def test_full_time_validation_and_stable_end(self):
        m,a=evaluate_plan(self.plan,self.swing,dt=.02)
        self.assertTrue(m["passed"],m["failures"])
        np.testing.assert_allclose(self.plan.at(self.swing.duration,1),0,atol=1e-12)
        self.assertLess(m["max_joint_acceleration_rad_s2"],1.)
    def test_task3_task4_use_new_reference_without_connection(self):
        s=self.swing;req=prepare_requests(s);fake=Mock(side_effect=AssertionError("No hardware"))
        self.assertEqual(req["swing"]["kind"],"arm_swing_v2")
        for t in s.knots:self.assertTrue(any(abs(r["t_s"]-t)<1e-12 for r in req["samples"]))
        with patch("socket.socket",side_effect=AssertionError("No socket")):
            a=acquire(req,factory=fake);d=run_motion(self.plan,factory=fake)
        fake.assert_not_called();self.assertFalse(a["connected"]);self.assertFalse(d["connected"])
        np.testing.assert_allclose(d["last_q_rad"],self.plan.at(s.duration))
        data=synthetic_records(req,self.plan);result=analyze(data)
        self.assertTrue(result["hardware_pending"]);self.assertEqual(result["failed"],[])
        self.assertEqual(result["missing_indices"],[]);self.assertEqual(result["branch_jump_indices"],[])
    def test_task4_reordered_records_and_bad_timestamps(self):
        req=prepare_requests(self.swing);data=synthetic_records(req,self.plan)
        expected=analyze(data);data["records"].reverse();out=analyze(data)
        self.assertEqual(out,expected)
        bad=copy.deepcopy(data);bad["records"][0]["t_s"]+=.1
        with self.assertRaisesRegex(ValueError,"timestamp"):analyze(bad)
    def test_baseline_manifest_intact(self):
        import hashlib
        base=RESULTS/"baseline_previous"
        for item in json.loads((base/"manifest.json").read_text(encoding="utf-8-sig")):
            path=base/item["path"]
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest().upper(),item["sha256"])
    def test_selection_from_all_candidates_and_real_final_data(self):
        # The v2 regression continues checking its original evidence after v3
        # becomes current. All assertions and numerical tolerances are retained.
        FINAL=RESULTS/'baseline_diagonal'/'final'
        rows=json.loads((RESULTS/"redesign"/"candidate_comparison.json").read_text())
        self.assertEqual(len(rows),14)
        valid=[r for r in rows if "score" in r]
        chosen=min(valid,key=lambda r:r["score"])
        self.assertEqual(chosen["parameters"]["name"],self.swing.name)
        metrics=json.loads((FINAL/"simulation_metrics.json").read_text())
        data=np.load(FINAL/"simulation.npz")
        self.assertTrue(metrics["passed"]);self.assertEqual(metrics["source"],"SIMULATION_ONLY")
        self.assertAlmostEqual(float(data["position_error"].max()),metrics["position_error_m"]["max"],places=14)
        self.assertLess(abs(data["qd"][-1]).max(),1e-5)
        self.assertEqual(metrics["forbidden_contacts"],[])
        np.testing.assert_allclose(data["T_ref"][0],reference(0,self.swing)[0],atol=1e-12)
        np.testing.assert_allclose(data["T_ref"][-1],reference(self.swing.duration,self.swing)[0],atol=1e-12)

if __name__=="__main__":unittest.main()
