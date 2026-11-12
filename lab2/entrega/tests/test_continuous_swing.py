r"""
Buffered native blending, atomic queue admission and mandatory fluidity.

All controller behavior and review responses below are synthetic protocol
fixtures. No fixture is exported or represented as a real Studio/robot trial.

Notas de leitura (PT)
Testes offline de continuous swing. As fixtures usam identificadores sintéticos e os testes de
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
from unittest.mock import Mock, patch

import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from lite6lab.robot import continuous_swing as continuous
from lite6lab.robot import native_capture
from lite6lab.swing.approved_swing import load_approved
from .test_fast_swing import fast_config
from .test_lab_session import ReadArm
from .test_hardware_task4 import FakeClock
import golf
from lite6lab.cli import robot as robot_lab


class BufferedArm(ReadArm):
    r"""
    A queue that only starts after resume and plays a synthetic reference.

    Notas de leitura (PT)
    Objeto de teste BufferedArm: implementa apenas o protocolo necessário à regressão. As
    respostas e o relógio são sintéticos; nenhum método comunica com hardware real.
    """
    def __init__(self, plan, curve, clock):
        r"""
        Notas de leitura (PT)
        Inicializa o estado sintético de BufferedArm, incluindo juntas/relógio/flags que os
        testes podem alterar para simular falhas. Não faz uma ligação ao SDK real.
        """
        super().__init__()
        self.plan, self.curve, self.clock = plan, curve, clock
        self.q = np.array(plan['address_rad'])
        self.queue = []; self.started = None
        self.reject_at = self.drop_at = None
        self.fault_at = None; self.stop_code = 0
        self.admission_delay = 0.
        self.hold_until = 0.

    def update(self):
        r"""
        Notas de leitura (PT)
        Avança ou consulta o relógio/estado sintético controlado pelo teste. Evita depender de
        esperas físicas e permite reproduzir timeout, playback e pausas de forma determinística.
        """
        if self.started is not None and self.state not in (3, 4):
            elapsed = max(0., self.clock.now()-self.started)
            self.q = self.curve.at(min(elapsed, self.curve.duration))
            self.state = 2 if elapsed >= self.curve.duration else 1
            if self.fault_at is not None and elapsed >= self.fault_at:
                self.error_code = 31; self.state = 4

    def get_servo_angle(self, **kwargs):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_servo_angle. Devolve os valores/código usados para exercitar
        o chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        self.update()
        return 0, self.q.tolist()

    def get_state(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_state. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        self.update()
        return 0, self.state

    def get_cmdnum(self):
        r"""
        Notas de leitura (PT)
        Resposta simulada para get_cmdnum. Devolve os valores/código usados para exercitar o
        chamador e, quando aplicável, regista a leitura; não consulta um controlador.
        """
        self.update()
        if self.state == 3:
            return 0, len(self.queue)-(1 if self.drop_at == len(self.queue) else 0)
        if self.started is None or self.state in (2, 4):
            return 0, 0
        elapsed = self.clock.now()-self.started
        pending = sum(row['source_time_s'] > elapsed for row in self.plan['commands'])
        # During the non-motion hold all motion targets are pending. After it,
        # the active motion command is excluded from the controller cache count.
        return 0, pending if elapsed < 0 else max(0, pending-1)

    def set_servo_angle(self, angle, **kwargs):
        r"""
        Notas de leitura (PT)
        Operação simulada set_servo_angle: regista o pedido e altera apenas o estado do objeto
        de teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha
        pediria stop.
        """
        self.calls.append(('move', angle, kwargs))
        if self.state != 3:
            raise AssertionError('Every swing command must be preloaded while stationary')
        if self.reject_at == len(self.queue):
            return 42
        self.queue.append((angle, kwargs))
        self.clock.sleep(self.admission_delay)
        return 0

    def set_pause_time(self, seconds, wait=False):
        """Non-motion task required to admit commands while paused on the controller."""
        self.calls.append(('hold', seconds, wait))
        self.hold_until = self.clock.now() + seconds
        self.state = 1
        return 0

    def set_state(self, state):
        r"""
        Notas de leitura (PT)
        Operação simulada set_state: regista o pedido e altera apenas o estado do objeto de
        teste. Permite provar que uma rejeição não enviaria movimentos ou que uma falha pediria
        stop.
        """
        self.calls.append(('state', state))
        if state == 0:
            if self.state != 3 or len(self.queue) != len(self.plan['commands']):
                raise AssertionError('Resume without the complete owned queue')
            if self.clock.now() >= self.hold_until:
                raise AssertionError('Resume after the non-motion hold expired')
            self.started = self.hold_until; self.state = 1
        else:
            self.state = state
        if state == 4:
            self.queue.clear()
            return self.stop_code
        return 0


class ContinuousSwingTests(unittest.TestCase):
    r"""
    Notas de leitura (PT)
    Agrupa os ensaios de continuous swing. Usa modelos/objetos simulados e ficheiros
    temporários; estes resultados não são evidência de um ensaio físico.
    """
    @classmethod
    def setUpClass(cls):
        r"""
        Notas de leitura (PT)
        Prepara modelos, curvas e fixtures sintéticos para os ensaios deste módulo. Partilha
        apenas cálculos offline; não cria uma sessão real nem transforma fixtures em evidência
        de controlador.
        """
        with patch('socket.socket', side_effect=AssertionError('Offline only')):
            cls.reference, cls.metadata = load_approved()
            cls.swing, cls.path = cls.reference
            cls.plan = continuous.build_plan(cls.path.at(0), reference=cls.reference)
            cls.curve = continuous.ScaledReference(cls.path, 25.)
            cls.t = np.linspace(0., 25., 2501)
            cls.q = cls.curve.at(cls.t)
            cls.review = dict(source='SYNTHETIC_UNIT_TEST_ONLY', sha256='fixture-only',
                             max_tcp_speed_m_s=.20)

    def test_native_plan_contains_positive_blends_and_only_one_final_stop(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: native plan contains positive blends and only one final stop.

                Contrato assertTrue: p['passed'], p['failures'].
                Contrato assertFalse: p['execution_ready'].
                Contrato assertTrue: p['fluidity_required'].
                Contrato assertLessEqual: len(p['commands']), continuous.MAX_QUEUE.
        """
        p = self.plan
        self.assertTrue(p['passed'], p['failures'])
        self.assertFalse(p['execution_ready'])
        self.assertTrue(p['fluidity_required'])
        self.assertLessEqual(len(p['commands']), continuous.MAX_QUEUE)
        self.assertEqual(p['intermediate_settling_waits'], 0)
        self.assertTrue(all(row['radius_mm'] > 0 for row in p['commands'][:-1]))
        self.assertEqual(p['commands'][-1]['radius_mm'], -1)
        self.assertTrue(all(row['speed_rad_s'] > 0 for row in p['commands']))
        times = np.array([row['source_time_s'] for row in p['commands']])
        actual = np.array([row['target_rad'] for row in p['commands']])
        np.testing.assert_allclose(actual, self.curve.at(times), atol=1e-12)
        self.assertTrue(continuous.assess_fluidity(self.t, self.q)['passed'])
        self.assertLessEqual(p['reference_audit']['max_joint_speed_rad_s'], .65)
        self.assertLessEqual(p['reference_audit']['max_tcp_speed_m_s'], .25)

    def test_digest_detects_changes_to_blending_or_the_native_targets(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: digest detects changes to blending or the native targets.

                Contrato assertNotEqual: continuous.command_digest(changed),
        self.plan['command_sha256'].
        """
        for key in ('radius_mm', 'speed_rad_s'):
            changed = copy.deepcopy(self.plan)
            changed['commands'][10][key] *= 1.1
            self.assertNotEqual(continuous.command_digest(changed), self.plan['command_sha256'])

    def test_sustained_dwell_is_rejected_but_a_single_reversal_is_allowed(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: sustained dwell is rejected but a single reversal is allowed.

                Contrato assertTrue: continuous.assess_fluidity(t, q)['passed'].
                Contrato assertFalse: continuous.assess_fluidity(t, q)['passed'].
                Exige rejeição por ValueError.
        """
        t = np.linspace(0, 2, 201)
        q = np.zeros((len(t), 6)); q[:, 0] = (t-1)**2
        self.assertTrue(continuous.assess_fluidity(t, q)['passed'])
        q[(t >= .8) & (t <= 1.2)] = q[80]
        self.assertFalse(continuous.assess_fluidity(t, q)['passed'])
        with self.assertRaises(ValueError):
            continuous.assess_fluidity([0., 0., 1.], np.zeros((3, 6)))

    def invoke(self, arm, input_fn=lambda _: 'MOVE TEST_ONLY'):
        r"""
        Notas de leitura (PT)
        Auxiliar do cenário de teste invoke. Os argumentos/efeitos são locais à fixture; as
        asserções do teste que o chama especificam o resultado e as operações que devem ser
        recusadas.
        """
        journal = Mock(); journal.base = {}
        info = dict(robot_serial='TEST_ONLY', firmware_version='2.7.103')
        with patch.object(continuous, 'build_plan', return_value=copy.deepcopy(self.plan)), \
             patch.object(continuous, 'load_review', return_value=(self.review, (self.t, self.q))), \
             patch.object(continuous.fast_swing, 'live_preflight', return_value=info), \
             patch('socket.socket', side_effect=AssertionError('Offline only')), \
             contextlib.redirect_stdout(io.StringIO()):
            result = continuous.execute(arm, fast_config(), journal, reference=self.reference,
                reference_metadata=self.metadata, review_path='mock-review-only.json',
                input_fn=input_fn, clock=arm.clock.now, sleep=arm.clock.sleep)
        return result, journal

    def test_final_ready_with_actual_feedback_lag_can_settle_without_stop(self):
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        update = arm.update
        snapshot = continuous.diag.snapshot
        def lagging_update():
            update()
            if arm.started is not None and arm.state == 2 and arm.clock.now()-arm.started < self.curve.duration+.2:
                arm.q = np.array(self.plan['final_rad'])
                arm.q[0] -= .0015
        arm.update = lagging_update
        def with_target(*args, **kwargs):
            value=snapshot(*args, **kwargs)
            value['q_controller_target_rad']=self.plan['final_rad']
            return value
        with patch.object(continuous.diag,'snapshot',side_effect=with_target):
            result,journal=self.invoke(arm)
        self.assertTrue(result['measured_fluidity']['passed'])
        self.assertNotIn(('state',4),arm.calls)
        self.assertTrue(any(call.args[0]=='final_actual_settling' for call in journal.write.call_args_list))

    def test_owned_resume_accepts_short_state_zero_transition(self):
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        update = arm.update
        observed_zero = []
        def transient_update():
            update()
            if (arm.started is not None and arm.state not in (3,4) and
                    arm.clock.now() < arm.hold_until-12.+.1):
                arm.state = 0
                observed_zero.append(arm.clock.now())
        arm.update = transient_update
        result, _ = self.invoke(arm)
        self.assertTrue(observed_zero)
        self.assertTrue(result['measured_fluidity']['passed'])
        self.assertEqual(arm.calls.count(('state',0)), 1)
        self.assertNotIn(('state',4), arm.calls)

    def test_all_targets_are_queued_before_one_resume_and_no_host_wait_occurs_between_them(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: all targets are queued before one resume and no host wait occurs
        between them.

                Compara len(moves) com len(self.plan['commands']).
                Contrato assertTrue: all((index < resume for index, _ in moves)).
                Contrato assertTrue: all((call[2]['wait'] is False for _, call in moves)).
                Contrato assertTrue: all((call[2]['radius'] > 0 for _, call in moves[:-1])).
        """
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        result, journal = self.invoke(arm)
        resume = arm.calls.index(('state', 0))
        moves = [(i, call) for i, call in enumerate(arm.calls) if isinstance(call, tuple) and call[0] == 'move']
        self.assertEqual(len(moves), len(self.plan['commands']))
        self.assertTrue(all(index < resume for index, _ in moves))
        self.assertTrue(all(call[2]['wait'] is False for _, call in moves))
        self.assertTrue(all(call[2]['radius'] > 0 for _, call in moves[:-1]))
        self.assertEqual(sum(call == ('state', 0) for call in arm.calls), 1)
        self.assertNotIn(('state', 4), arm.calls)
        self.assertTrue(result['measured_fluidity']['passed'])
        self.assertTrue(any(call.args[0] == 'continuous_feedback'
                            and call.kwargs['state'] == 1
                            and call.kwargs['queue_count'] == 0
                            for call in journal.write.call_args_list))
        np.testing.assert_allclose(arm.q, self.path.at(self.path.duration), atol=1e-10)
        events = [call.args[0] for call in journal.write.call_args_list]
        self.assertIn('whole_swing_preloaded', events)
        self.assertIn('completed_continuous_swing', events)

    def test_failed_admission_or_missing_queue_entry_never_resumes(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: failed admission or missing queue entry never resumes.

                Contrato assertNotIn: ('state', 0), arm.calls.
                Compara arm.calls[-1] com ('state', 4).
                Contrato assertFalse: arm.queue.
                Exige rejeição por RuntimeError.
        """
        for field in ('reject_at', 'drop_at'):
            arm = BufferedArm(self.plan, self.curve, FakeClock()); setattr(arm, field, 2)
            with self.subTest(field=field), self.assertRaises(RuntimeError):
                self.invoke(arm)
            self.assertNotIn(('state', 0), arm.calls)
            self.assertEqual(arm.calls[-1], ('state', 4))
            self.assertFalse(arm.queue)

    def test_timeout_during_stationary_preload_discards_queue_without_starting(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: timeout during stationary preload discards queue without starting.

                Contrato assertNotIn: ('state', 0), arm.calls.
                Compara arm.calls[-1] com ('state', 4).
                Exige rejeição por TimeoutError.
        """
        arm = BufferedArm(self.plan, self.curve, FakeClock()); arm.admission_delay = .1
        with self.assertRaises(TimeoutError):
            self.invoke(arm)
        self.assertNotIn(('state', 0), arm.calls)
        self.assertEqual(arm.calls[-1], ('state', 4))

    def test_fault_during_playback_stops_and_does_not_resume_or_retry(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: fault during playback stops and does not resume or retry.

                Compara arm.calls[-1] com ('state', 4).
                Compara sum((call == ('state', 0) for call in arm.calls)) com 1.
                Exige rejeição por RuntimeError, 'Fault'.
        """
        arm = BufferedArm(self.plan, self.curve, FakeClock()); arm.fault_at = 1.
        with self.assertRaisesRegex(RuntimeError, 'Fault'):
            self.invoke(arm)
        self.assertEqual(arm.calls[-1], ('state', 4))
        self.assertEqual(sum(call == ('state', 0) for call in arm.calls), 1)

    def test_operator_refusal_and_missing_review_send_no_pause_or_motion(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: operator refusal and missing review send no pause or motion.

                Contrato assertFalse: any((isinstance(call, tuple) for call in arm.calls)).
                Exige rejeição por RuntimeError, 'declined'.
        """
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        with self.assertRaisesRegex(RuntimeError, 'declined'):
            self.invoke(arm, input_fn=lambda _: '')
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))

    def test_old_firmware_cannot_silently_dispatch_blends_as_stopped_moves(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: old firmware cannot silently dispatch blends as stopped moves.

                Contrato assertFalse: any((isinstance(call, tuple) for call in arm.calls)).
                Exige rejeição por ValueError, 'stopped fallback is forbidden'.
                Exige rejeição por ValueError, '--review'.
        """
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        config = fast_config(); config['firmware_version'] = '1.5.19'
        with self.assertRaisesRegex(ValueError, 'stopped fallback is forbidden'):
            continuous.execute(arm, config, Mock(), review_path='not-read.json')
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))
        config['firmware_version'] = '6,9,LI1006,DL1000,v2.7.1'
        continuous.require_native_firmware(config)
        with self.assertRaisesRegex(ValueError, '--review'):
            continuous.execute(arm, fast_config(), Mock())
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))

    def test_review_rejects_model_only_data_changed_commands_and_stopped_traces(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: review rejects model only data changed commands and stopped traces.

                Exige rejeição por ValueError, 'MuJoCo'.
                Exige rejeição por ValueError, 'different commands'.
                Exige rejeição por ValueError, 'standstill'.
        """
        fixture = dict(source='MUJOCO_SIMULATION_ONLY', command_sha256=self.plan['command_sha256'],
            robot_serial='TEST_ONLY', firmware_version='2.7.103', t_s=self.t.tolist(), q_rad=self.q.tolist())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'mock-only.json'
            path.write_text(json.dumps(fixture))
            with self.assertRaisesRegex(ValueError, 'MuJoCo'):
                continuous.load_review(path, self.plan, fast_config())
            fixture.update(source='UFACTORY_STUDIO_SIMULATION', command_sha256='wrong')
            path.write_text(json.dumps(fixture))
            with self.assertRaisesRegex(ValueError, 'different commands'):
                continuous.load_review(path, self.plan, fast_config())
            fixture['command_sha256'] = self.plan['command_sha256']
            fixture['q_rad'][1000:1050] = [fixture['q_rad'][1000]]*50
            path.write_text(json.dumps(fixture))
            with self.assertRaisesRegex(ValueError, 'standstill'):
                continuous.load_review(path, self.plan, fast_config())

    def test_protocol_fixture_exercises_native_trace_geometry_and_limits_audit(self):
        # A mock of the Studio export format, generated from a known curve ONLY
        # for this unit test. It is never offered as native-controller evidence.
        r"""
        Notas de leitura (PT)
        Regressão offline: protocol fixture exercises native trace geometry and limits audit.

                Contrato assertTrue: audit['native_geometry_verified'].
                Contrato assertTrue: audit['fluidity']['passed'].
                Contrato assertGreaterEqual: audit['minimum_clearance_m'], 0.008.
                Contrato assert_allclose: trace[1], self.q.
        """
        fixture = dict(source='UFACTORY_STUDIO_SIMULATION', command_sha256=self.plan['command_sha256'],
            robot_serial='TEST_ONLY', firmware_version='2.7.103', t_s=self.t.tolist(), q_rad=self.q.tolist())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'synthetic-protocol-fixture.json'
            path.write_text(json.dumps(fixture))
            audit, trace = continuous.load_review(path, self.plan, fast_config())
        self.assertTrue(audit['native_geometry_verified'])
        self.assertTrue(audit['fluidity']['passed'])
        self.assertGreaterEqual(audit['minimum_clearance_m'], .008)
        np.testing.assert_allclose(trace[1], self.q)

    def test_launcher_selects_continuous_and_refuses_an_unreviewed_live_run(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: launcher selects continuous and refuses an unreviewed live run.

                Compara run.call_args.args[0][0] com 'swing-continuous'.
                Exige rejeição por SystemExit.
        """
        with patch.object(robot_lab, 'main', return_value=self.plan) as run, contextlib.redirect_stdout(io.StringIO()):
            from lite6lab.cli.main import main as legacy_main
            legacy_main(['plan', '--start-deg', *map(str, np.rad2deg(self.path.at(0)))])
        self.assertEqual(run.call_args.args[0][0], 'swing-continuous')
        with patch.object(robot_lab.diag, 'connect_readonly') as connect, \
             contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            golf.main(['run', '--connect', '--execute'])
        connect.assert_not_called()

    def test_studio_capture_refuses_a_physical_robot_before_any_state_or_motion_command(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: studio capture refuses a physical robot before any state or motion
        command.

                Contrato assertFalse: any((isinstance(call, tuple) for call in arm.calls)).
                Exige rejeição por RuntimeError, 'physical motion is forbidden'.
        """
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        with tempfile.TemporaryDirectory() as directory, \
             self.assertRaisesRegex(RuntimeError, 'physical motion is forbidden'):
            native_capture.capture(arm, fast_config(), self.plan, Path(directory)/'review.json', Mock())
        self.assertFalse(any(isinstance(call, tuple) for call in arm.calls))

    def test_digest_binds_the_stationary_startup_protocol(self):
        """Uma revisão antiga não autoriza uma sequência de arranque diferente."""
        altered = copy.deepcopy(self.plan)
        altered['startup_hold_s'] += 1.
        self.assertNotEqual(continuous.command_digest(altered), self.plan['command_sha256'])
        altered = copy.deepcopy(self.plan)
        altered['preload_strategy'] = 'unreviewed'
        self.assertNotEqual(continuous.command_digest(altered), self.plan['command_sha256'])

    def test_studio_rejection_logs_actual_state_before_abort_overwrites_it(self):
        """Conserva a causa original, mesmo quando o finally muda state para 4."""
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        arm.is_simulation_robot = True
        original = arm.set_state
        def changed_state(value):
            code = original(value)
            if value == 3:
                arm.state = 5
            return code
        arm.set_state = changed_state
        journal = Mock()
        with tempfile.TemporaryDirectory() as directory, \
             contextlib.redirect_stdout(io.StringIO()), \
             self.assertRaisesRegex(RuntimeError, 'state=5.*queued=0'):
            native_capture.capture(arm, fast_config(), self.plan,
                Path(directory)/'rejected.json', journal,
                input_fn=lambda _: 'SIMULATE TEST_ONLY',
                clock=arm.clock.now, sleep=arm.clock.sleep)
        rejected = [call.kwargs for call in journal.write.call_args_list
                    if call.args[0] == 'studio_state_rejected']
        self.assertEqual(len(rejected), 1)
        self.assertEqual(rejected[0]['state'], 5)
        self.assertEqual(rejected[0]['expected_states'], [3])
        self.assertEqual(rejected[0]['queued_commands'], 0)
        self.assertEqual(arm.state, 4)
        self.assertFalse(any(isinstance(call, tuple) and call[0] == 'move' for call in arm.calls))
        self.assertNotIn(('state', 0), arm.calls)

    def test_studio_rejection_records_last_acknowledged_command_count(self):
        """Uma falha na admissão guarda quantos comandos foram aceites sem retomar."""
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        arm.is_simulation_robot = True
        original = arm.set_servo_angle
        def fault_after_admission(*args, **kwargs):
            code = original(*args, **kwargs)
            arm.error_code = 31
            return code
        arm.set_servo_angle = fault_after_admission
        journal = Mock()
        with tempfile.TemporaryDirectory() as directory, \
             contextlib.redirect_stdout(io.StringIO()), \
             self.assertRaisesRegex(RuntimeError, 'error=31.*queued=1'):
            native_capture.capture(arm, fast_config(), self.plan,
                Path(directory)/'rejected.json', journal,
                input_fn=lambda _: 'SIMULATE TEST_ONLY',
                clock=arm.clock.now, sleep=arm.clock.sleep)
        rejected = [call.kwargs for call in journal.write.call_args_list
                    if call.args[0] == 'studio_state_rejected']
        self.assertEqual(rejected[0]['queued_commands'], 1)
        self.assertEqual(rejected[0]['error_code'], 31)
        self.assertNotIn(('state', 0), arm.calls)
        self.assertEqual(arm.state, 4)

    def test_sdk_success_without_cached_command_does_not_allow_resume(self):
        """Reproduz ACK zero/cache zero observado na bancada; não aceita só o ACK."""
        arm = BufferedArm(self.plan, self.curve, FakeClock())
        arm.is_simulation_robot = True
        arm.get_cmdnum = lambda: (0, 0)
        journal = Mock()
        with tempfile.TemporaryDirectory() as directory, \
             contextlib.redirect_stdout(io.StringIO()), \
             self.assertRaisesRegex(RuntimeError, 'expected=1, observed=0, acknowledged=1'):
            native_capture.capture(arm, fast_config(), self.plan,
                Path(directory)/'rejected.json', journal,
                input_fn=lambda _: 'SIMULATE TEST_ONLY',
                clock=arm.clock.now, sleep=arm.clock.sleep)
            self.fail('An acknowledged command with an empty cache must not pass')
        rejected = [call.kwargs for call in journal.write.call_args_list
                    if call.args[0] == 'studio_queue_rejected']
        self.assertEqual(rejected[0]['expected_queue_count'], 1)
        self.assertEqual(rejected[0]['queue_count'], 0)
        self.assertEqual(rejected[0]['queued_commands'], 1)
        self.assertLessEqual(rejected[0]['pose_error_rad'], .001)
        self.assertNotIn(('state', 0), arm.calls)
        self.assertEqual(arm.state, 4)

    def test_studio_capture_records_native_protocol_samples_without_changing_simulation_flag(self):
        r"""
        Notas de leitura (PT)
        Regressão offline: studio capture records native protocol samples without changing
        simulation flag.

                Compara recorded['source'] com 'UFACTORY_STUDIO_SIMULATION'.
                Compara recorded['command_sha256'] com self.plan['command_sha256'].
                Contrato assertFalse: recorded['physical_motion'].
                Contrato assertGreater: len(recorded['t_s']), 101.
        """
        arm = BufferedArm(self.plan, self.curve, FakeClock()); arm.is_simulation_robot = True
        journal = Mock(); journal.base = {}
        with tempfile.TemporaryDirectory() as directory, \
             patch.object(native_capture, 'load_review', return_value=(self.review, (self.t, self.q))), \
             contextlib.redirect_stdout(io.StringIO()):
            path = Path(directory)/'mock-controller-protocol-only.json'
            native_capture.capture(arm, fast_config(), self.plan, path, journal,
                input_fn=lambda _: 'SIMULATE TEST_ONLY', clock=arm.clock.now, sleep=arm.clock.sleep)
            recorded = json.loads(path.read_text())
        self.assertEqual(recorded['source'], 'UFACTORY_STUDIO_SIMULATION')
        self.assertEqual(recorded['command_sha256'], self.plan['command_sha256'])
        self.assertFalse(recorded['physical_motion'])
        self.assertGreater(len(recorded['t_s']), 101)
        self.assertTrue(np.all(np.diff(recorded['t_s']) > 0))
        self.assertTrue(arm.is_simulation_robot)
        self.assertEqual(sum(call == ('state', 0) for call in arm.calls), 1)
        self.assertTrue(any(call.args[0] == 'studio_native_feedback'
                            and call.kwargs['state'] == 1
                            and call.kwargs['queue_count'] == 0
                            for call in journal.write.call_args_list))


if __name__ == '__main__':
    unittest.main()
