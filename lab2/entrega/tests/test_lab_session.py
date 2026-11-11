r"""
Safety behavior against strict fakes. None of these tests connects to hardware.

Notas de leitura (PT)
Testes offline de lab session. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch, Mock
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from lite6lab.robot import diagnostics, session
from lite6lab.analysis.evidence import load_final
from lite6lab.core.kinematics import Kinematics, transform
from lite6lab.robot.hardware import sdk_pose
from .test_hardware_task4 import FakeClock, config
from lite6lab.cli import robot as robot_lab


def session_config():
    r"""
    Notas de leitura (PT)
    Configuração fictícia de teste, com identidade TEST_ONLY e endereços reservados para
    documentação. Os flags true exercitam o protocolo do teste e nunca devem ser copiados como
    verificação de bancada.
    """
    c=config()
    c.update({key:True for key in session.CHECKS})
    c.update(sdk_version="1.18.4",firmware_compatibility_review_id="MOCK_ONLY",
             joint_speed_limit_rad_s=.01,joint_acc_limit_rad_s2=.02,
             tcp_speed_limit_m_s=.025,motion_timeout_s=1.)
    return c


class ReadArm:
    r"""
    Contains no motion methods: diagnostic/IK writes fail immediately.

    Notas de leitura (PT)
    Objeto de teste ReadArm: implementa apenas o protocolo necessário à regressão. As respostas
    e o relógio são sintéticos; nenhum método comunica com hardware real.
    """
    def __init__(self):
        r"""
        Notas de leitura (PT)
        Inicializa o estado sintético de ReadArm, incluindo juntas/relógio/flags que os testes
        podem alterar para simular falhas. Não faz uma ligação ao SDK real.
        """
        self.q=load_final()[1].at(0).copy()
        self.connected=True;self.axis=6;self.device_type=9;self.is_simulation_robot=False
        self.mode=0;self.state=2;self.error_code=0;self.warn_code=0
        self.motor_enable_states=[1]*6+[0,0];self.motor_brake_states=[1]*6+[0,0]
        self.tcp_offset=sdk_pose(transform(p=[0,0,.0811]));self.world_offset=[0]*6
        self.tcp_load=[.29,[0,0,25]];self.joint_speed_limit=[.001,3.14];self.joint_acc_limit=[.001,20]
        self.calls=[]
    def get_servo_angle(self,**kw):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_servo_angle. Devolve os valores/código usados para exercitar
        o chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        self.calls.append("get_servo_angle");return 0,self.q.tolist()
    def get_position(self,**kw):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_position. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        self.calls.append("get_position");return 0,sdk_pose(Kinematics().fk(self.q))
    def get_err_warn_code(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_err_warn_code. Devolve os valores/código usados para
        exercitar o chamador e, quando aplicável, regista a leitura; não consulta um
        controlador.
        """
        self.calls.append("get_err_warn_code");return 0,[self.error_code,self.warn_code]
    def get_state(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_state. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        self.calls.append("get_state");return 0,self.state
    def get_robot_sn(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_robot_sn. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        self.calls.append("get_robot_sn");return 0,"TEST_ONLY"
    def get_version(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_version. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        self.calls.append("get_version");return 0,"2.7.103"
    def get_cmdnum(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_cmdnum. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        return 0,0
    def get_reduced_states(self,**kw):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_reduced_states. Devolve os valores/código usados para
        exercitar o chamador e, quando aplicável, regista a leitura; não consulta um
        controlador.
        """
        return 0,[1,[0]*6,25,.01]
    def disconnect(self):
        r"""
        Notas de leitura (PT)
        Operação simulada disconnect: regista o pedido e altera apenas o estado do objeto de
        teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha pediria
        stop.
        """
        self.connected=False;self.calls.append("disconnect")


class MotionArm(ReadArm):
    r"""
    Notas de leitura (PT)
    Objeto de teste MotionArm: implementa apenas o protocolo necessário à regressão. As
    respostas e o relógio são sintéticos; nenhum método comunica com hardware real.
    """
    def __init__(self):
        r"""
        Notas de leitura (PT)
        Inicializa o estado sintético de MotionArm, incluindo juntas/relógio/flags que os testes
        podem alterar para simular falhas. Não faz uma ligação ao SDK real.
        """
        super().__init__();self.command_code=0;self.stall=False;self.after_command=None
    def motion_enable(self,**kw):
        r"""
        Notas de leitura (PT)
        Operação simulada motion_enable: regista o pedido e altera apenas o estado do objeto de
        teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha pediria
        stop.
        """
        self.calls.append("enable");return 0
    def set_servo_angle(self,angle,**kw):
        r"""
        Notas de leitura (PT)
        Operação simulada set_servo_angle: regista o pedido e altera apenas o estado do objeto
        de teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha
        pediria stop.
        """
        self.calls.append(("move",angle,kw))
        if not self.stall:self.q=np.array(angle)
        if self.after_command:self.after_command(self)
        return self.command_code
    def set_state(self,state):
        r"""
        Notas de leitura (PT)
        Operação simulada set_state: regista o pedido e altera apenas o estado do objeto de
        teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha pediria
        stop.
        """
        self.calls.append(("stop",state));self.state=state;return 0


class SessionTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de lab session. Usa modelos/objetos simulados e ficheiros temporários;
    estes resultados não são evidência de um ensaio físico.
    """
    def test_diagnostic_is_readonly_and_disconnects(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: diagnostic is readonly and disconnects.

                Compara result['device_type'] com 9.
                Contrato assertFalse: arm.connected.
                Contrato assertTrue: all((c.startswith('get_') or c == 'disconnect' for c in
        arm.calls)).
        """
        arm=ReadArm()
        result=diagnostics.diagnose("192.0.2.10",True,lambda ip:arm)
        self.assertEqual(result["device_type"],9)
        self.assertFalse(arm.connected)
        self.assertTrue(all(c.startswith("get_") or c=="disconnect" for c in arm.calls))

    def test_diagnostic_failure_disconnects(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: diagnostic failure disconnects.

                Contrato assertFalse: arm.connected.
                Exige rejeição por RuntimeError, 'SDK code 3'.
        """
        arm=ReadArm();arm.get_servo_angle=lambda **kw:(3,[])
        with self.assertRaisesRegex(RuntimeError,"SDK code 3"):
            diagnostics.diagnose("192.0.2.10",True,lambda ip:arm)
        self.assertFalse(arm.connected)

    def test_diagnostics_report_fault_without_clearing(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: diagnostics report fault without clearing.

                Compara (result['error_code'], result['warning_code']) com (31, 11).
        """
        arm=ReadArm();arm.error_code=31;arm.warn_code=11
        result=diagnostics.diagnose("192.0.2.10",True,lambda ip:arm)
        self.assertEqual((result["error_code"],result["warning_code"]),(31,11))

    def test_connection_failure_and_socket_timeout_disconnect(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: connection failure and socket timeout disconnect.

                Contrato assertFalse: arm.connected.
                Exige rejeição por RuntimeError, 'Read-only connection'.
        """
        from xarm.wrapper import XArmAPI
        for failure in (TimeoutError("socket timeout"),OSError("network unreachable"),RuntimeError("controller unavailable")):
            arm=ReadArm()
            arm.arm=Mock()
            arm.register_connect_changed_callback=lambda cb:True
            arm.register_report_callback=lambda cb:True
            arm.connect=Mock(side_effect=failure)
            with patch("xarm.wrapper.XArmAPI",return_value=arm),self.assertRaisesRegex(RuntimeError,"Read-only connection"):
                diagnostics.connect_readonly("192.0.2.10")
            arm.connect.assert_called_once()
            self.assertFalse(arm.connected)

    def test_installed_sdk_connection_cannot_clear_warning(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: installed sdk connection cannot clear warning.

                Compara core._check_version(is_first=True) com 0.
                Compara core._warn_code com 11.
                Compara arm._lab_suppressed_fault_clears['warning'] com 1.
                Compara core.clean_error() com 1.
        """
        from xarm.wrapper import XArmAPI
        from lite6lab.robot.sdk_guard import install_fault_guards
        with patch("socket.socket",side_effect=AssertionError("No sockets")),contextlib.redirect_stdout(io.StringIO()):
            arm=XArmAPI(do_not_open=True,is_radian=True)
            core=arm.arm;core.arm_cmd=Mock();core._warn_code=11
            def version_query():
                r"""
                Notas de leitura (PT)
                Auxiliar do cenário de teste version query. Os argumentos/efeitos são locais à
                fixture; as asserções do teste que o chama especificam o resultado e as
                operações que devem ser recusadas.
                """
                core._version="6,9,TEST,CTRL,v2.7.103"
                return 0,core._version
            core.get_version=version_query
            install_fault_guards(arm)
            self.assertEqual(core._check_version(is_first=True),0)
            self.assertEqual(core._warn_code,11)
            self.assertEqual(arm._lab_suppressed_fault_clears["warning"],1)
            self.assertEqual(core.clean_error(),1)
            self.assertEqual(core.arm_cmd.mock_calls,[])

    def test_version_handshake_loop_has_deadline_and_restores_getter(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: version handshake loop has deadline and restores getter.

                Contrato assertIs: core.get_version, original.
                Compara original.call_count com 3.
                Exige rejeição por TimeoutError, 'handshake'.
        """
        from lite6lab.robot.sdk_guard import bounded_connect
        from types import SimpleNamespace
        original=Mock(return_value=(0,""));core=SimpleNamespace(get_version=original)
        clock=FakeClock()
        def connect():
            r"""
            Notas de leitura (PT)
            Auxiliar do cenário de teste connect. Os argumentos/efeitos são locais à fixture; as
            asserções do teste que o chama especificam o resultado e as operações que devem ser
            recusadas.
            """
            while True:
                core.get_version();clock.sleep(1)
        arm=SimpleNamespace(arm=core,connect=connect)
        with self.assertRaisesRegex(TimeoutError,"handshake"):
            bounded_connect(arm,3,clock.now)
        self.assertIs(core.get_version,original)
        self.assertEqual(original.call_count,3)

    def test_invalid_ip_never_constructs_sdk(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: invalid ip never constructs sdk.

                Exige rejeição por ValueError.
        """
        with patch("xarm.wrapper.XArmAPI",side_effect=AssertionError("Must not construct")):
            for ip in ("invalid", "::1", "192.168.999.1"):
                with self.assertRaises(ValueError):diagnostics.connect_readonly(ip)

    def test_missing_safety_config_and_wrong_ip_block_connection(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: missing safety config and wrong ip block connection.

                Exige rejeição por ValueError.
                Exige rejeição por SystemExit.
        """
        for key in session.CHECKS:
            c=session_config();c[key]=False
            with self.subTest(key=key),self.assertRaises(ValueError):session.validate_session(c)
        with tempfile.TemporaryDirectory() as directory:
            cfg=Path(directory)/"config.json";cfg.write_text(json.dumps(session_config()))
            with patch.object(diagnostics,"connect_readonly",side_effect=AssertionError("Connect")),contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):robot_lab.main(["diagnose","--connect","--config",str(cfg),"--ip","192.0.2.11","--output",str(Path(directory)/"log.jsonl")])

    def test_stale_or_disconnected_report_blocks_feedback(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: stale or disconnected report blocks feedback.

                Exige rejeição por RuntimeError, 'report'.
        """
        arm=ReadArm()
        for health in ({"reported":False,"updated":0},{"reported":True,"updated":None},{"reported":True,"updated":0}):
            arm._lab_report_health=health
            with self.assertRaisesRegex(RuntimeError,"report"):diagnostics.snapshot(arm)

    def test_socket_timeout_during_motion_stops(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: socket timeout during motion stops.

                Compara arm.calls[-1] com ('stop', 4).
                Exige rejeição por TimeoutError, 'socket read timeout'.
        """
        arm=MotionArm()
        def timeout(a):
            r"""
            Notas de leitura (PT)
            Auxiliar do cenário de teste timeout. Os argumentos/efeitos são locais à fixture; as
            asserções do teste que o chama especificam o resultado e as operações que devem ser
            recusadas.
            """
            a.get_servo_angle=Mock(side_effect=TimeoutError("socket read timeout"))
        arm.after_command=timeout
        with self.assertRaisesRegex(TimeoutError,"socket read timeout"):self.run_motion(arm)
        self.assertEqual(arm.calls[-1],("stop",4))

    def test_stop_failure_is_prominent_and_original_fault_logged(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: stop failure is prominent and original fault logged.

                Contrato assertIn: 'STOP_FAILED_USE_PHYSICAL_ESTOP', [r['outcome'] for r in
        self.records].
                Contrato assertTrue: any(('31' in r.get('error', '') for r in self.records)).
                Exige rejeição por RuntimeError, 'Software stop failed'.
        """
        arm=MotionArm();arm.command_code=31;arm.set_state=lambda state:99
        with self.assertRaisesRegex(RuntimeError,"Software stop failed"):self.run_motion(arm)
        self.assertIn("STOP_FAILED_USE_PHYSICAL_ESTOP",[r["outcome"] for r in self.records])
        self.assertTrue(any("31" in r.get("error","") for r in self.records))

    def test_all_default_cli_paths_open_no_sockets(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: all default cli paths open no sockets.

                Contrato assertFalse: diagnostics.diagnose(factory=factory)['connected'].
        """
        with tempfile.TemporaryDirectory() as directory,patch("socket.socket",side_effect=AssertionError("Socket")),contextlib.redirect_stdout(io.StringIO()):
            for args in (["diagnose"],["ik"],["swing","--end-s","2","--output",str(Path(directory)/"plan.json")]):
                robot_lab.main(args)
        factory=Mock(side_effect=AssertionError("Factory"))
        self.assertFalse(diagnostics.diagnose(factory=factory)["connected"])
        factory.assert_not_called()

    def test_execute_requires_connection_flag_before_any_factory(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: execute requires connection flag before any factory.

                Exige rejeição por SystemExit.
        """
        with patch.object(diagnostics,"connect_readonly",side_effect=AssertionError("Connection")),contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):robot_lab.main(["swing","--execute"])

    def test_nominal_jog_sweep_and_reject_bad_limits(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: nominal jog sweep and reject bad limits.

                Contrato assertGreater: audit['sample_count'], 2.
                Contrato assertGreaterEqual: audit['min_gap_m'], 0.008.
                Exige rejeição por ValueError.
        """
        q=ReadArm().q;targets=session.jog_targets(q,[.1,0,0,0,0,0])
        audit=session.audit_path(targets,.01,.02)
        self.assertGreater(audit["sample_count"],2)
        self.assertGreaterEqual(audit["min_gap_m"],.008)
        for delta in ([2,0,0,0,0,0],[1,1,1,0,0,0],[0]*6,[float("nan")]*6):
            with self.assertRaises(ValueError):session.jog_targets(q,delta)
        with self.assertRaises(ValueError):session.audit_path(targets,.1,.02)

    def test_preflight_rejects_identity_state_frame_start_and_queue(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: preflight rejects identity state frame start and queue.

                Exige rejeição por RuntimeError, 'queue'.
                Exige rejeição por RuntimeError, 'Start mismatch'.
                Exige rejeição por RuntimeError, 'TCP'.
                Exige rejeição por RuntimeError.
        """
        for field,value in (("device_type",6),("state",4),("state",3),("mode",1),("error_code",31),
                            ("warn_code",11),("is_simulation_robot",True)):
            arm=ReadArm();setattr(arm,field,value)
            with self.subTest(field=field,value=value),self.assertRaises(RuntimeError):
                session.motion_preflight(arm,session_config(),np.vstack([arm.q,arm.q]))
        arm=ReadArm();arm.get_cmdnum=lambda:(0,2)
        with self.assertRaisesRegex(RuntimeError,"queue"):session.motion_preflight(arm,session_config(),[arm.q,arm.q])
        arm=ReadArm()
        with self.assertRaisesRegex(RuntimeError,"Start mismatch"):
            session.motion_preflight(arm,session_config(),[arm.q+.01,arm.q+.01])
        arm.tcp_offset=[0]*6
        with self.assertRaisesRegex(RuntimeError,"TCP"):
            session.motion_preflight(arm,session_config(),[arm.q,arm.q])

    def test_preflight_rejects_sdk_clamping_and_disabled_reduced_mode(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: preflight rejects sdk clamping and disabled reduced mode.

                Exige rejeição por RuntimeError, 'clamped'.
                Exige rejeição por RuntimeError, 'reduced mode'.
        """
        arm=ReadArm();arm.joint_acc_limit=[.1,20]
        with self.assertRaisesRegex(RuntimeError,"clamped"):
            session.motion_preflight(arm,session_config(),[arm.q,arm.q])
        arm=ReadArm();arm.get_reduced_states=lambda **kw:(0,[0,[0]*6,25,.01])
        with self.assertRaisesRegex(RuntimeError,"reduced mode"):
            session.motion_preflight(arm,session_config(),[arm.q,arm.q])

    def run_motion(self,arm,answer="MOVE TEST_ONLY",enable=False):
        r"""
        Notas de leitura (PT)
        Distingue o plano seco de uma tentativa explicitamente autorizada. Valida a proveniência
        e configuração antes de construir qualquer ligação, e mantém a restrição do executor
        físico não qualificado. Neste ficheiro a implementação é uma fixture de teste, não uma
        chamada física.
        """
        targets=session.jog_targets(arm.q,[.1,0,0,0,0,0]);clock=FakeClock()
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"test.jsonl";log=session.Journal(path,"test","MOCK_ONLY")
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    session.execute_waypoints(arm,session_config(),targets,log,enable,lambda prompt:answer,clock.now,clock.sleep)
            finally:
                log.close()
                self.records=[json.loads(line) for line in path.read_text().splitlines()]

    def test_declined_confirmation_sends_no_write(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: declined confirmation sends no write.

                Contrato assertFalse: any((c == 'enable' or isinstance(c, tuple) for c in
        arm.calls)).
                Exige rejeição por RuntimeError, 'declined'.
        """
        arm=MotionArm()
        with self.assertRaisesRegex(RuntimeError,"declined"):self.run_motion(arm,"no",True)
        self.assertFalse(any(c=="enable" or isinstance(c,tuple) for c in arm.calls))

    def test_success_has_feedback_and_stop_no_return(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: success has feedback and stop no return.

                Compara len([c for c in arm.calls if isinstance(c, tuple) and c[0] == 'move'])
        com 1.
                Compara arm.calls[-1] com ('stop', 4).
                Contrato assertIn: 'completed', [r['outcome'] for r in self.records].
                Contrato assertGreaterEqual: len(feedback), 3.
        """
        arm=MotionArm();self.run_motion(arm,enable=True)
        self.assertEqual(len([c for c in arm.calls if isinstance(c,tuple) and c[0]=="move"]),1)
        self.assertEqual(arm.calls[-1],("stop",4))
        self.assertIn("completed",[r["outcome"] for r in self.records])
        feedback=[r for r in self.records if r["outcome"]=="feedback"]
        self.assertGreaterEqual(len(feedback),3)
        self.assertIsNotNone(feedback[0]["q_command_rad"])

    def test_command_error_is_stopped_without_retry(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: command error is stopped without retry.

                Compara arm.calls[-1] com ('stop', 4).
                Contrato assertIn: 'failed', [r['outcome'] for r in self.records].
                Exige rejeição por RuntimeError, 'SDK code 31'.
        """
        arm=MotionArm();arm.command_code=31
        with self.assertRaisesRegex(RuntimeError,"SDK code 31"):self.run_motion(arm)
        self.assertEqual(arm.calls[-1],("stop",4))
        self.assertIn("failed",[r["outcome"] for r in self.records])

    def test_timeout_is_stopped(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: timeout is stopped.

                Compara arm.calls[-1] com ('stop', 4).
                Exige rejeição por TimeoutError.
        """
        arm=MotionArm();arm.stall=True
        with self.assertRaises(TimeoutError):self.run_motion(arm)
        self.assertEqual(arm.calls[-1],("stop",4))

    def test_loss_fault_warning_pause_and_mode_change_stop(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: loss fault warning pause and mode change stop.

                Compara arm.calls[-1] com ('stop', 4).
                Exige rejeição por RuntimeError.
        """
        for field,value in (("connected",False),("error_code",31),("warn_code",11),("state",3),("mode",1)):
            arm=MotionArm();arm.after_command=lambda a:setattr(a,field,value)
            with self.subTest(field=field),self.assertRaises(RuntimeError):self.run_motion(arm)
            self.assertEqual(arm.calls[-1],("stop",4))

    def test_keyboard_interrupt_requests_stop(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: keyboard interrupt requests stop.

                Compara arm.calls[-1] com ('stop', 4).
                Exige rejeição por KeyboardInterrupt.
        """
        arm=MotionArm()
        def interrupt(a):
            r"""
            Notas de leitura (PT)
            Auxiliar do cenário de teste interrupt. Os argumentos/efeitos são locais à fixture;
            as asserções do teste que o chama especificam o resultado e as operações que devem
            ser recusadas.
            """
            raise KeyboardInterrupt()
        arm.after_command=interrupt
        with self.assertRaises(KeyboardInterrupt):self.run_motion(arm)
        self.assertEqual(arm.calls[-1],("stop",4))

    def test_log_is_exclusive_and_exports_csv(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: log is exclusive and exports csv.

                Compara result['rows'] com 2.
                Exige rejeição por FileExistsError.
        """
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"log.jsonl";log=session.Journal(path,"mock","MOCK_ONLY")
            log.write("sample",q_measured_rad=[0]*6);log.close()
            with self.assertRaises(FileExistsError):session.Journal(path,"mock","MOCK_ONLY")
            result=session.export_log(path,Path(directory)/"data.csv")
            self.assertEqual(result["rows"],2)

    def test_task4_plot_export_includes_failed_rows(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: task4 plot export includes failed rows.

                Compara result['successful'] com len(data['records']) - 1.
                Contrato assertTrue: (out / 'errors.png').is_file().
                Compara len((out / 'errors.csv').read_text().splitlines()) com
        len(data['records']) + 1.
        """
        from lite6lab.analysis.task4 import synthetic_records,prepare_requests,export_analysis
        swing,plan=load_final();data=synthetic_records(prepare_requests(swing),plan)
        data["records"][0]["simulation_valid"]=False
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory)/"analysis";result=export_analysis(data,out)
            self.assertEqual(result["successful"],len(data["records"])-1)
            self.assertTrue((out/"errors.png").is_file())
            self.assertEqual(len((out/"errors.csv").read_text().splitlines()),len(data["records"])+1)


if __name__=="__main__":unittest.main()
