"""Isolation/provenance regressions; these do not substitute for live Docker tests."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from lite6lab.robot.docker_controller import validate_docker_proof, factory_zero_initialization
from lite6lab.robot.hardware import validate_config, SOURCE_DOCKER
from lite6lab.robot.fast_swing import validate_fast_config
from lite6lab.robot.continuous_swing import load_review
from lite6lab.analysis.task4 import controller_plan
from .test_hardware_task4 import config


def proof_fixture():
    return dict(Id='test-container', Image='sha256:test', State=dict(Running=True),
                HostConfig=dict(NetworkMode='bridge', Privileged=False, Devices=[]),
                Config=dict(Image='danielwang123321/uf-ubuntu-docker'), Mounts=[],
                NetworkSettings=dict(Ports={p+'/tcp': [dict(HostIp='127.0.0.1', HostPort=p)]
                                           for p in ('502', '30002', '18333')}))


class DockerSafetyTests(unittest.TestCase):
    def test_ik_reference_uses_selected_time_law_and_retains_sdk_fk(self):
        # An earlier acquisition evaluated q_g(t) instead of q_g(s(t)).
        # Exercise the acquisition with the actual selected curve and synthetic
        # SDK replies; no network connection or motion is involved in this test.
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        from lite6lab.robot.docker_controller import acquire_ik
        from lite6lab.robot.selected_swing import selected_reference
        from lite6lab.core.kinematics import Kinematics
        from lite6lab.robot.hardware import sdk_pose
        (_, curve), _ = selected_reference()
        q = curve.at(1.5).tolist()
        fk_pose = sdk_pose(Kinematics('nominal').fk(q, False))
        arm = Mock()
        arm.get_inverse_kinematics.return_value = (0, q)
        arm.get_forward_kinematics.return_value = (0, fk_pose)
        session = SimpleNamespace(arm=arm, proof={'test_only': True},
            config=dict(T_flange_tcp=np.eye(4).tolist(), T_world_base=np.eye(4).tolist()),
            verify=Mock(return_value=dict(q_measured_rad=[0.]*6, state=2)))
        with tempfile.TemporaryDirectory() as directory, \
             patch('lite6lab.robot.docker_controller.diagnose', return_value=dict(passed=True)), \
             patch('lite6lab.analysis.current_swing.export_current_analysis'), \
             patch('lite6lab.analysis.docker_comparison.export_ik_continuity'):
            target = Path(directory)/'ik'
            acquire_ik(session, target, count=101)
            record = json.loads((target/'record.json').read_bytes())
        times = [r['t_s'] for r in record['records']]
        self.assertAlmostEqual(times[-1], curve.duration)
        np.testing.assert_allclose([r['q_reference_rad'] for r in record['records']],
                                   curve.at(times), rtol=0, atol=1e-12)
        self.assertGreater(np.max(abs(curve.at(1.5)-curve.path.at(1.5))), .1)
        self.assertTrue(all(r['sdk_forward_kinematics']['pose_mm_rad'] == fk_pose
                            for r in record['records']))
        self.assertEqual(arm.get_forward_kinematics.call_count, len(times))
        arm.set_servo_angle.assert_not_called()

    def test_reject_unproven_or_nonlocal_destinations(self):
        mutations = [
            lambda c: c['State'].update(Running=False),
            lambda c: c['HostConfig'].update(NetworkMode='host'),
            lambda c: c['HostConfig'].update(Privileged=True),
            lambda c: c['HostConfig'].update(Devices=['device']),
            lambda c: c.update(Mounts=[dict(Source='/dev')]),
            lambda c: c['Config'].update(Image='unrelated/image'),
            lambda c: c['NetworkSettings']['Ports']['502/tcp'][0].update(HostIp='0.0.0.0'),
            lambda c: c['NetworkSettings']['Ports']['502/tcp'][0].update(HostPort='503'),
            lambda c: c['NetworkSettings']['Ports'].pop('30002/tcp'),
        ]
        for change in mutations:
            with self.subTest(change=change):
                info = proof_fixture()
                change(info)
                with self.assertRaises(RuntimeError):
                    validate_docker_proof(info, './xarm6-type9-controller -loutes')

    def test_reject_xarm6_and_mixed_controllers(self):
        for processes in ('xarm6-type6-controller', '', 'xarm6-type9-controller xarm6-type6-controller'):
            with self.assertRaises(RuntimeError):
                validate_docker_proof(proof_fixture(), processes)
        self.assertEqual(validate_docker_proof(proof_fixture(), 'xarm6-type9-controller')['host'], '127.0.0.1')

    def test_docker_profile_never_authorizes_physical_code(self):
        c = config()
        c['environment'] = 'docker_virtual'
        for validator in (validate_config, validate_fast_config):
            with self.assertRaisesRegex(ValueError, 'Docker profiles'):
                validator(c)

    def test_docker_capture_cannot_be_a_physical_native_review(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'capture.json'
            path.write_text(json.dumps(dict(source='UFACTORY_DOCKER_VIRTUAL_FEEDBACK')), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'native controller'):
                load_review(path, {}, {})

    def test_docker_ik_cannot_become_physical_command_plan(self):
        # Gate remains strict even after virtual IK is admitted to numerical analysis.
        from unittest.mock import patch
        with patch('lite6lab.analysis.task4.analyze', return_value=dict(failed=[], missing_indices=[], branch_jump_indices=[])):
            with self.assertRaises(ValueError):
                controller_plan(dict(source=SOURCE_DOCKER))

    def test_reset_initialization_cannot_accept_an_arbitrary_pose(self):
        with self.assertRaisesRegex(RuntimeError, 'factory-zero'):
            factory_zero_initialization(np.ones(6)*.1, np.zeros(6), [.3, 0, .1])

    def test_all_does_not_repeat_work_or_request_manual_pose(self):
        from contextlib import nullcontext
        from unittest.mock import Mock, patch
        from scripts.docker_studio import main
        session = Mock()
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'run'
            with patch('scripts.docker_studio.start_docker') as start, \
                 patch('scripts.docker_studio.connect_docker', return_value=nullcontext(session)), \
                 patch('scripts.docker_studio.acquire_ik', return_value=dict(successful=210)) as ik, \
                 patch('scripts.docker_studio.execute_swing') as swing, \
                 patch('lite6lab.analysis.docker_comparison.export_comparison', return_value=dict(audit_failed_checks=['duration'])) as compare:
                self.assertEqual(main(['all', '--execute', '--output', str(target)]), 0)
                start.assert_called_once_with('uf_software')
                ik.assert_called_once_with(session, target/'ik')
                swing.assert_called_once_with(session, target/'swing', 'reference', .5, 257)
                compare.assert_called_once_with(target/'swing', target/'comparison')
            result = json.loads((target/'summary.json').read_text(encoding='utf-8'))
            self.assertTrue(result['workflow_completed'])
            self.assertFalse(result['virtual_review_passed'])
            self.assertFalse(result['physical_motion_ready'])

    def test_cli_refuses_motion_without_explicit_opt_in(self):
        import contextlib
        import io
        from scripts.docker_studio import main
        from unittest.mock import patch
        with patch('scripts.docker_studio.connect_docker') as connect, contextlib.redirect_stderr(io.StringIO()):
            for command in ('swing', 'all'):
                with self.assertRaises(SystemExit):
                    main([command])
            connect.assert_not_called()
