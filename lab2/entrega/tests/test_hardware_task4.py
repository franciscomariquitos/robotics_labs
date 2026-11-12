r"""
Notas de leitura (PT)
Testes offline de hardware task4. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import copy
import unittest
from unittest.mock import Mock,patch
import numpy as np
from lite6lab.core.kinematics import *
from lite6lab.core.trajectory import *
from lite6lab.robot.hardware import *
from lite6lab.analysis.task4 import *

def config():
    r"""
    Notas de leitura (PT)
    Configuração fictícia de teste, com identidade TEST_ONLY e endereços reservados para
    documentação. Os flags true exercitam o protocolo do teste e nunca devem ser copiados como
    verificação de bancada.
    """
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
    r"""
    Notas de leitura (PT)
    Objeto de teste FakeArm: implementa apenas o protocolo necessário à regressão. As respostas
    e o relógio são sintéticos; nenhum método comunica com hardware real.
    """
    def __init__(self,q,fail=0):
        r"""
        Notas de leitura (PT)
        Inicializa o estado sintético de FakeArm, incluindo juntas/relógio/flags que os testes
        podem alterar para simular falhas. Não faz uma ligação ao SDK real.
        """
        self.q=q.copy();self.fail=fail;self.connected=True;self.axis=6;self.error_code=0;self.warn_code=0
        self.motor_enable_states=[1]*6+[0,0];self.motor_brake_states=[1]*6+[0,0]
        self.state=2;self.world_offset=[0]*6;self.tcp_offset=sdk_pose(transform(p=TCP_OFFSET))
        self.tcp_load=[.29,[0,0,25]];self.calls=[]
        self.mode=0
    def get_robot_sn(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_robot_sn. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        return 0,"TEST_ONLY"
    def get_version(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_version. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        return 0,"2.7.103"
    def get_servo_angle(self,**kw):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_servo_angle. Devolve os valores/código usados para exercitar
        o chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        return 0,self.q.tolist()
    def get_position(self,**kw):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_position. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        return 0,sdk_pose(Kinematics().fk(self.q))
    def get_state(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_state. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        return 0,self.state
    def get_err_warn_code(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_err_warn_code. Devolve os valores/código usados para
        exercitar o chamador e, quando aplicável, regista a leitura; não consulta um
        controlador.
        """
        return 0,[self.error_code,self.warn_code]
    def set_mode(self,mode):
        r"""
        Notas de leitura (PT)
        Operação simulada set_mode: regista o pedido e altera apenas o estado do objeto de
        teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha pediria
        stop.
        """
        self.calls.append(("mode",mode));return 0
    def set_state(self,state):
        r"""
        Notas de leitura (PT)
        Operação simulada set_state: regista o pedido e altera apenas o estado do objeto de
        teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha pediria
        stop.
        """
        self.calls.append(("state",state));return 0
    def set_servo_angle_j(self,q,**kw):
        r"""
        Notas de leitura (PT)
        Operação simulada set_servo_angle_j: regista o pedido e altera apenas o estado do objeto
        de teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha
        pediria stop.
        """
        self.calls.append(("servo",q));self.q=np.array(q);return self.fail
    def disconnect(self):
        r"""
        Notas de leitura (PT)
        Operação simulada disconnect: regista o pedido e altera apenas o estado do objeto de
        teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha pediria
        stop.
        """
        self.connected=False;self.calls.append(("disconnect",))

class FakeClock:
    r"""
    Notas de leitura (PT)
    Objeto de teste FakeClock: implementa apenas o protocolo necessário à regressão. As
    respostas e o relógio são sintéticos; nenhum método comunica com hardware real.
    """
    def __init__(self,overrun=0):
        r"""
        Notas de leitura (PT)
        Inicializa o estado sintético de FakeClock, incluindo juntas/relógio/flags que os testes
        podem alterar para simular falhas. Não faz uma ligação ao SDK real.
        """
        self.t=0.;self.overrun=overrun
    def now(self):
        r"""
        Notas de leitura (PT)
        Avança ou consulta o relógio/estado sintético controlado pelo teste. Evita depender de
        esperas físicas e permite reproduzir timeout, playback e pausas de forma determinística.
        """
        return self.t
    def sleep(self,t):
        r"""
        Notas de leitura (PT)
        Avança ou consulta o relógio/estado sintético controlado pelo teste. Evita depender de
        esperas físicas e permite reproduzir timeout, playback e pausas de forma determinística.
        """
        self.t+=t+self.overrun

class HardwareTask4Tests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de hardware task4. Usa modelos/objetos simulados e ficheiros temporários;
    estes resultados não são evidência de um ensaio físico.
    """
    def setUp(self):
        r"""
        Notas de leitura (PT)
        Prepara modelos, curvas e fixtures sintéticos para os ensaios deste módulo. Partilha
        apenas cálculos offline; não cria uma sessão real nem transforma fixtures em evidência
        de controlador.
        """
        self.q=np.array([0,.2,1.2,0,1.,0])
        self.plan=JointPlan([0,.01,.02],np.tile(self.q,(3,1)))

    def test_dry_run_never_constructs_sdk_or_socket(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: dry run never constructs sdk or socket.

                Contrato assertFalse: result['connected'].
                Contrato assertFalse: acq['connected'].
        """
        factory=Mock(side_effect=AssertionError("Must not connect"))
        with patch("socket.socket",side_effect=AssertionError("No sockets allowed")):
            result=run_motion(self.plan,factory=factory)
            acq=acquire(prepare_requests(Swing()),factory=factory)
        factory.assert_not_called()
        self.assertFalse(result["connected"]);self.assertFalse(acq["connected"])

    def test_execute_rejects_missing_configuration_before_connection(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: execute rejects missing configuration before connection.

                Exige rejeição por ValueError.
        """
        f=Mock()
        with self.assertRaises(ValueError):run_motion(self.plan,execute=True,factory=f)
        f.assert_not_called()

    def test_simulation_records_cannot_authorize_motion(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: simulation records cannot authorize motion.

                Exige rejeição por RuntimeError.
        """
        f=Mock()
        with self.assertRaises(RuntimeError):run_motion(self.plan,config(),True,{"source":SOURCE_SIM},factory=f)
        f.assert_not_called()

    def test_configuration_negative(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: configuration negative.

                Exige rejeição por (ValueError, TypeError).
        """
        for key,value in [("ik_frame_verified",False),("T_flange_tcp",None),("payload_kg",2),
                          ("timing_qualified",False),("execution_speed_scale",1),("robot_ip","bad")]:
            c=config();c[key]=value
            with self.assertRaises((ValueError,TypeError)):validate_config(c,motion=True)

    def test_sdk_pose_roundtrip_and_units(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: sdk pose roundtrip and units.

                Contrato assert_allclose: p[:3], [100, 200, 300].
                Compara numericamente p[:3], [100, 200, 300] com as tolerâncias explícitas do
        ensaio.
                Contrato assert_allclose: from_sdk_pose(p), T.
                Compara numericamente from_sdk_pose(p), T com as tolerâncias explícitas do
        ensaio.
        """
        T=transform(Rotation.from_euler("xyz",[.3,-.7,1.2]).as_matrix(),[.1,.2,.3])
        p=sdk_pose(T);np.testing.assert_allclose(p[:3],[100,200,300])
        np.testing.assert_allclose(from_sdk_pose(p),T,atol=1e-14)

    def test_sdk_joint_shape_validation(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: sdk joint shape validation.

                Contrato assert_equal: sdk_joints([1] * 7), np.ones(6).
                Exige rejeição por ValueError.
        """
        np.testing.assert_equal(sdk_joints([1]*7),np.ones(6))
        for q in [[0]*5,[np.nan]*6,[[0]*6]]:
            with self.assertRaises(ValueError):sdk_joints(q)

    def test_servo_mock_execution_and_stop(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: servo mock execution and stop.

                Contrato assertGreater: len(log), 3.
                Compara a.calls[-1] com ('state', 4).
                Contrato assertTrue: all(('actual_s' in r for r in log)).
        """
        a=FakeArm(self.q);clock=FakeClock()
        log=stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertGreater(len(log),3)
        self.assertEqual(a.calls[-1],("state",4))
        self.assertTrue(all("actual_s" in r for r in log))

    def test_servo_error_stops(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: servo error stops.

                Compara a.calls[-1] com ('state', 4).
                Exige rejeição por RuntimeError, 'code 42'.
        """
        a=FakeArm(self.q,42);clock=FakeClock()
        with self.assertRaisesRegex(RuntimeError,"code 42"):stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertEqual(a.calls[-1],("state",4))

    def test_timing_overrun_aborts_without_burst(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: timing overrun aborts without burst.

                Compara sum((c[0] == 'servo' for c in a.calls)) com 1.
                Compara a.calls[-1] com ('state', 4).
                Exige rejeição por RuntimeError, 'deadline'.
        """
        a=FakeArm(self.q);clock=FakeClock(.02)
        with self.assertRaisesRegex(RuntimeError,"deadline"):stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertEqual(sum(c[0]=="servo" for c in a.calls),1)
        self.assertEqual(a.calls[-1],("state",4))

    def test_start_pose_mismatch_sends_no_mode_or_motion(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: start pose mismatch sends no mode or motion.

                Compara a.calls com [].
                Exige rejeição por RuntimeError, 'start pose'.
        """
        a=FakeArm(self.q+.1);clock=FakeClock()
        with self.assertRaisesRegex(RuntimeError,"start pose"):stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertEqual(a.calls,[])

    def test_firmware_mismatch(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: firmware mismatch.

                Exige rejeição por RuntimeError.
        """
        c=config();c["firmware_version"]="unknown"
        with self.assertRaises(RuntimeError):preflight(FakeArm(self.q),c)

    def test_controller_ik_acquisition_mock_records_failure(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: controller ik acquisition mock records failure.

                Compara out['source'] com SOURCE_REAL.
                Compara len(out['records']) com len(req['samples']).
                Compara out['records'][0]['status_code'] com 31.
                Contrato assertIsNone: out['records'][0]['q_rad'].
        """
        req=prepare_requests(Swing());a=FakeArm(self.q);a.get_inverse_kinematics=Mock(return_value=(31,[]))
        out=acquire(req,config(),True,lambda c:a)
        self.assertEqual(out["source"],SOURCE_REAL)
        self.assertEqual(len(out["records"]),len(req["samples"]))
        self.assertEqual(out["records"][0]["status_code"],31)
        self.assertIsNone(out["records"][0]["q_rad"])
        self.assertFalse(a.connected)
        self.assertEqual(a.calls,[("disconnect",)])

    def test_task4_known_error_metrics(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: task4 known error metrics.

                Contrato assertTrue: out['hardware_pending'].
                Contrato assertAlmostEqual: out['position_error_m']['rms'], 0.001.
                Contrato assertAlmostEqual: out['orientation_error_rad']['max'], 0.01.
                Compara out['failed'] com [].
        """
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
        r"""
        Notas de leitura (PT)
        Regressão offline: task4 rejects false provenance and duplicates.

                Exige rejeição por ValueError.
        """
        req=prepare_requests(Swing());p=JointPlan([0,5,11],np.tile(self.q,(3,1)))
        data=synthetic_records(req,p);bad=copy.deepcopy(data);bad["source"]="SDK_SYNTHETIC"
        with self.assertRaises(ValueError):analyze(bad)
        data["records"].append(data["records"][0])
        with self.assertRaises(ValueError):analyze(data)

    def test_partial_motion_log_and_original_error_survive_stop_failure(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: partial motion log and original error survive stop failure.

                Compara caught.exception.motion_log com [].
                Contrato assertIn: '99', caught.exception.stop_error.
                Exige rejeição por RuntimeError, 'code 42'.
        """
        a=FakeArm(self.q,42);clock=FakeClock()
        original=a.set_state
        a.set_state=lambda state: 99 if state==4 else original(state)
        with self.assertRaisesRegex(RuntimeError,"code 42") as caught:
            stream(a,self.plan,config(),clock.now,clock.sleep)
        self.assertEqual(caught.exception.motion_log,[])
        self.assertIn("99",caught.exception.stop_error)

    def test_acquisition_transport_failure_retains_partial_record(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: acquisition transport failure retains partial record.

                Contrato assertFalse: record['complete'].
                Compara len(record['records']) com 1.
                Compara record['source'] com SOURCE_REAL.
                Contrato assertFalse: a.connected.
        """
        req=prepare_requests(Swing());a=FakeArm(self.q)
        a.get_inverse_kinematics=Mock(side_effect=[(0,self.q.tolist()),RuntimeError("transport lost")])
        with self.assertRaisesRegex(RuntimeError,"transport lost") as caught:
            acquire(req,config(),True,lambda c:a)
        record=caught.exception.acquisition_record
        self.assertFalse(record["complete"]);self.assertEqual(len(record["records"]),1)
        self.assertEqual(record["source"],SOURCE_REAL)
        self.assertFalse(a.connected)

    def test_task4_missing_and_branch_failures_are_reported(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: task4 missing and branch failures are reported.

                Contrato assertTrue: out['missing_indices'].
                Contrato assertTrue: out['branch_jump_indices'].
        """
        req=prepare_requests(Swing());p=JointPlan([0,5,11],np.tile(self.q,(3,1)))
        data=synthetic_records(req,p);data["records"].pop()
        data["records"][2]["q_rad"][0]+=1.
        out=analyze(data)
        self.assertTrue(out["missing_indices"]);self.assertTrue(out["branch_jump_indices"])

if __name__=="__main__":unittest.main()
