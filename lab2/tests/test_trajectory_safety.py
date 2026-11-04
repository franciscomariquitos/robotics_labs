import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import unittest
import numpy as np
import mujoco
from lite6lab.kinematics import *
from lite6lab.trajectory import *
from lite6lab.validation import *
from lite6lab.simulation import *

class TrajectorySafetyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.swing=Swing("lower_long",x=.29,z=.16,radius=.12,amplitude=1.10,tilt_gain=.30,duration_scale=1.1)
        cls.plan,cls.extra=plan_swing(cls.swing)

    def test_phase_continuity(self):
        s=self.swing
        for t in s.knots[1:-1]:
            a=angle_state(t-1e-7,s);b=angle_state(t+1e-7,s)
            np.testing.assert_allclose(a,b,atol=2e-6)
        self.assertEqual(angle_state(0,s),(0.,0.,0.))
        np.testing.assert_allclose(angle_state(s.duration,s),[0,0,0],atol=1e-14)

    def test_reference_derivatives_and_orientation(self):
        s=self.swing
        for t in np.linspace(.1,s.duration-.1,31):
            T,v,a=reference(t,s);validate_transform(T);h=1e-5
            plus=reference(t+h,s);minus=reference(t-h,s)
            np.testing.assert_allclose((plus[0][:3,3]-minus[0][:3,3])/(2*h),v[:3],atol=1e-9)
            np.testing.assert_allclose(so3_log(plus[0][:3,:3]@minus[0][:3,:3].T)/(2*h),v[3:],atol=1e-9)
            np.testing.assert_allclose((plus[1][:3]-minus[1][:3])/(2*h),a,atol=1e-8)
        self.assertGreater(np.linalg.norm(so3_log(reference(s.knots[2],s)[0][:3,:3]@reference(s.knots[3],s)[0][:3,:3].T)),.6)

    def test_peak_speed_at_ball_passage(self):
        s=self.swing
        times=np.linspace(s.knots[2],s.knots[3],1001)
        speeds=[np.linalg.norm(reference(t,s)[1][:3]) for t in times]
        self.assertAlmostEqual(times[np.argmax(speeds)],s.passage_time,places=10)

    def test_ik_residual_continuity_and_limits(self):
        p=self.plan;s=self.swing;k=Kinematics("mjcf")
        ts=np.linspace(0,s.duration,501);q=p.at(ts)
        failed,_=check_joint_samples(q,p.at(ts,1));self.assertEqual(failed,[])
        self.assertLess(abs(np.diff(q,axis=0)).max(),.025)
        for t,qi in zip(ts,q):
            err=pose_error(k.fk(qi),reference(t,s)[0])
            self.assertLess(np.linalg.norm(err[:3]),2e-6)
            self.assertLess(np.linalg.norm(err[3:]),2e-5)
        self.assertLess(self.extra["ik_residuals"].max(),2e-7)

    def test_unreachable_ik_is_rejected(self):
        T=transform(p=[3,0,3])
        r=solve_ik(Kinematics("mjcf"),T,self.plan.q[0],max_nfev=30)
        self.assertFalse(r.success)

    def test_limit_and_overspeed_negative(self):
        q=np.tile(self.plan.q[0],(3,1));qd=np.zeros_like(q)
        q[1,2]=LIMITS[2,1]+.1;qd[1,0]=2.
        errors,_=check_joint_samples(q,qd)
        self.assertIn("joint_limit_margin",errors);self.assertIn("joint_velocity",errors)
        with self.assertRaises(ValueError):check_joint_samples(q*np.nan,qd)

    def test_invalid_time_and_plan(self):
        for t in [-1,self.swing.duration+1,np.nan]:
            with self.assertRaises(ValueError):reference(t,self.swing)
        with self.assertRaises(ValueError):JointPlan([0,0,1],np.zeros((3,6)))
        with self.assertRaises(ValueError):self.plan.at(-.001)

    def test_complete_geometry_clearance(self):
        m=make_model(self.swing.ball);d=mujoco.MjData(m);audit=CollisionAudit(m)
        pairs=audit.policy()["forbidden_pairs"]
        self.assertIn(["link5_c","gripper_lite_body_c"],pairs)
        self.assertIn(["gripper_left_finger","gripper_right_finger"],pairs)
        for t in np.linspace(0,self.swing.duration,101):
            set_configuration(m,d,self.plan.at(t));gap,_,bad=audit.measure(d)
            self.assertGreater(gap,CLEARANCE);self.assertEqual(bad,[])

    def test_collision_negative_ball_intersection(self):
        q=self.plan.q[0];m=make_model();d=mujoco.MjData(m);set_configuration(m,d,q)
        ball_position=d.geom("gripper_lite_body_c").xpos.copy()
        m=make_model(ball_position);d=mujoco.MjData(m);set_configuration(m,d,q)
        gap,_,bad=CollisionAudit(m).measure(d)
        self.assertLess(gap,CLEARANCE)
        # Deep containment can return distance zero without a contact manifold.
        # A separate surface-overlap scene must exercise the contact-event gate.
        ball_position=d.geom("gripper_left_finger").xpos.copy()
        m=make_model(ball_position);d=mujoco.MjData(m);set_configuration(m,d,q)
        gap,_,bad=CollisionAudit(m).measure(d)
        self.assertLess(gap,CLEARANCE);self.assertTrue(bad)

    def test_fresh_state_determinism_and_position_actuation(self):
        outputs=[]
        for _ in range(2):
            m=make_model(self.swing.ball);d=mujoco.MjData(m)
            set_configuration(m,d,self.plan.q[0])
            self.assertEqual(m.nu,7)
            np.testing.assert_allclose(m.actuator_gainprm[:6,0],2000)
            np.testing.assert_allclose(m.actuator_biasprm[:6,2],-200)
            for j in range(100):mujoco.mj_step(m,d)
            self.assertFalse(np.any(d.warning.number));outputs.append(d.qpos.copy())
        np.testing.assert_array_equal(outputs[0],outputs[1])

if __name__=="__main__":unittest.main()
