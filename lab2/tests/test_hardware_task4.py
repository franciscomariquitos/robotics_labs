import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import copy
import unittest
from unittest.mock import Mock,patch
import numpy as np
from lite6lab.kinematics import *
from lite6lab.trajectory import *
from lite6lab.hardware import *
from lite6lab.task4 import *

def config():
    c=dict(robot_ip="192.0.2.10",robot_serial="TEST_ONLY",firmware_version="2.7.103",
           calibration_id="TEST_ONLY",frame_validation_id="TEST_ONLY",T_world_base=np.eye(4).tolist(),
           T_flange_tcp=transform(p=TCP_OFFSET).tolist(),ik_pose_frame="flange",ik_frame_verified=True,
           controller_world_offset_mm_rad=[0]*6,gripper_variant="narrow",payload_kg=.29,
           payload_cog_mm=[0,0,25])
    c.update({k:True for k in ["mounting_reviewed","workspace_reviewed","estop_verified","reduced_mode_verified",
                             "low_speed_test_authorized","timing_qualified"]})
    c.update(physical_review_id="TEST_ONLY",timing_validation_id="TEST_ONLY",validated_controller_record_sha256="TEST_ONLY",
             joint_speed_limit_rad_s=.5,tcp_speed_limit_m_s=.125,execution_speed_scale=.25)
    return c

class FakeArm:
    def __init__(self,q,fail=0):
        self.q=q.copy();self.fail=fail;self.connected=True;self.axis=6;self.error_code=0;self.warn_code=0
        self.motor_enable_states=[1]*6+[0,0];self.motor_brake_states=[1]*6+[0,0]
        self.state=2;self.world_offset=[0]*6;self.tcp_offset=sdk_pose(transform(p=TCP_OFFSET))
        self.tcp_load=[.29,[0,0,25]];self.calls=[]
        self.mode=0
    def get_robot_sn(self):return 0,"TEST_ONLY"
    def get_version(self):return 0,"2.7.103"
    def get_servo_angle(self,**kw):return 0,self.q.tolist()
    def get_position(self,**kw):return 0,sdk_pose(Kinematics().fk(self.q))
    def get_state(self):return 0,self.state
    def get_err_warn_code(self):return 0,[self.error_code,self.warn_code]
    def set_mode(self,mode):self.calls.append(("mode",mode));return 0
    def set_state(self,state):self.calls.append(("state",state));return 0
    def set_servo_angle_j(self,q,**kw):self.calls.append(("servo",q));self.q=np.array(q);return self.fail
    def disconnect(self):self.connected=False;self.calls.append(("disconnect",))

class FakeClock:
    def __init__(self,overrun=0):self.t=0.;self.overrun=overrun
    def now(self):return self.t
    def sleep(self,t):self.t+=t+self.overrun

class HardwareTask4Tests(unittest.TestCase):
    def setUp(self):
        self.q=np.array([0,.2,1.2,0,1.,0])
        self.plan=JointPlan([0,.01,.02],np.tile(self.q,(3,1)))

    def test_dry_run_never_constructs_sdk_or_socket(self):
        factory=Mock(side_effect=AssertionError("Must not connect"))
        with patch("socket.socket",side_effect=AssertionError("No sockets allowed")):
            result=run_motion(self.plan,factory=factory)
            acq=acquire(prepare_requests(Swing()),factory=factory)
        factory.assert_not_called()
        self.assertFalse(result["connected"]);self.assertFalse(acq["connected"])

    def test_execute_rejects_missing_configuration_before_connection(self):
        f=Mock()
        with self.assertRaises(ValueError):run_motion(self.plan,execute=True,factory=f)
        f.assert_not_called()

    def test_simulation_records_cannot_authorize_motion(self):
        f=Mock()
        with self.assertRaises(RuntimeError):run_motion(self.plan,config(),True,{"source":SOURCE_SIM},factory=f)
        f.assert_not_called()

    def test_configuration_negative(self):
        for key,value in [("ik_frame_verified",False),("T_flange_tcp",None),("payload_kg",2),
                          ("timing_qualified",False),("execution_speed_scale",1),("robot_ip","bad")]:
            c=config();c[key]=value
            with self.assertRaises((ValueError,TypeError)):validate_config(c,motion=True)

    def test_sdk_pose_roundtrip_and_units(self):
        T=transform(Rotation.from_euler("xyz",[.3,-.7,1.2]).as_matrix(),[.1,.2,.3])
        p=sdk_pose(T);np.testing.assert_allclose(p[:3],[100,200,300])
        np.testing.assert_allclose(from_sdk_pose(p),T,atol=1e-14)

    def test_sdk_joint_shape_validation(self):
        np.testing.assert_equal(sdk_joints([1]*7),np.ones(6))
        for q in [[0]*5,[np.nan]*6,[[0]*6]]:
            with self.assertRaises(ValueError):sdk_joints(q)

    def test_servo_mock_execution_and_stop(self):
        a=FakeArm(self.q);clock=FakeClock()
        log=stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertGreater(len(log),3)
        self.assertEqual(a.calls[-1],("state",4))
        self.assertTrue(all("actual_s" in r for r in log))

    def test_servo_error_stops(self):
        a=FakeArm(self.q,42);clock=FakeClock()
        with self.assertRaisesRegex(RuntimeError,"code 42"):stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertEqual(a.calls[-1],("state",4))

    def test_timing_overrun_aborts_without_burst(self):
        a=FakeArm(self.q);clock=FakeClock(.02)
        with self.assertRaisesRegex(RuntimeError,"deadline"):stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertEqual(sum(c[0]=="servo" for c in a.calls),1)
        self.assertEqual(a.calls[-1],("state",4))

    def test_start_pose_mismatch_sends_no_mode_or_motion(self):
        a=FakeArm(self.q+.1);clock=FakeClock()
        with self.assertRaisesRegex(RuntimeError,"start pose"):stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertEqual(a.calls,[])

    def test_firmware_mismatch(self):
        c=config();c["firmware_version"]="unknown"
        with self.assertRaises(RuntimeError):preflight(FakeArm(self.q),c)

    def test_controller_ik_acquisition_mock_records_failure(self):
        req=prepare_requests(Swing());a=FakeArm(self.q);a.get_inverse_kinematics=Mock(return_value=(31,[]))
        out=acquire(req,config(),True,lambda c:a)
        self.assertEqual(out["source"],SOURCE_REAL)
        self.assertEqual(len(out["records"]),len(req["samples"]))
        self.assertEqual(out["records"][0]["status_code"],31)
        self.assertIsNone(out["records"][0]["q_rad"])
        self.assertFalse(a.connected)
        self.assertEqual(a.calls,[("disconnect",)])

    def test_task4_known_error_metrics(self):
        req=prepare_requests(Swing());kin=Kinematics();T=kin.fk(self.q)
        target=T.copy();target[:3,3]+=[.001,0,0];target[:3,:3]=rx(.01)@T[:3,:3]
        for s in req["samples"]:s["T_world_tcp"]=target.tolist()
        longplan=JointPlan([0,5,11],np.tile(self.q,(3,1)))
        data=synthetic_records(req,longplan);out=analyze(data)
        self.assertTrue(out["hardware_pending"])
        self.assertAlmostEqual(out["position_error_m"]["rms"],.001,places=13)
        self.assertAlmostEqual(out["orientation_error_rad"]["max"],.01,places=13)
        self.assertEqual(out["failed"],[])

    def test_task4_rejects_false_provenance_and_duplicates(self):
        req=prepare_requests(Swing());p=JointPlan([0,5,11],np.tile(self.q,(3,1)))
        data=synthetic_records(req,p);bad=copy.deepcopy(data);bad["source"]="SDK_SYNTHETIC"
        with self.assertRaises(ValueError):analyze(bad)
        data["records"].append(data["records"][0])
        with self.assertRaises(ValueError):analyze(data)

    def test_partial_motion_log_and_original_error_survive_stop_failure(self):
        a=FakeArm(self.q,42);clock=FakeClock()
        original=a.set_state
        a.set_state=lambda state: 99 if state==4 else original(state)
        with self.assertRaisesRegex(RuntimeError,"code 42") as caught:
            stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertEqual(caught.exception.motion_log,[])
        self.assertIn("99",caught.exception.stop_error)

    def test_acquisition_transport_failure_retains_partial_record(self):
        req=prepare_requests(Swing());a=FakeArm(self.q)
        a.get_inverse_kinematics=Mock(side_effect=[(0,self.q.tolist()),RuntimeError("transport lost")])
        with self.assertRaisesRegex(RuntimeError,"transport lost") as caught:
            acquire(req,config(),True,lambda c:a)
        record=caught.exception.acquisition_record
        self.assertFalse(record["complete"]);self.assertEqual(len(record["records"]),1)
        self.assertEqual(record["source"],SOURCE_REAL)
        self.assertFalse(a.connected)

    def test_task4_missing_and_branch_failures_are_reported(self):
        req=prepare_requests(Swing());p=JointPlan([0,5,11],np.tile(self.q,(3,1)))
        data=synthetic_records(req,p);data["records"].pop()
        data["records"][2]["q_rad"][0]+=1.
        out=analyze(data)
        self.assertTrue(out["missing_indices"]);self.assertTrue(out["branch_jump_indices"])

if __name__=="__main__":unittest.main()
