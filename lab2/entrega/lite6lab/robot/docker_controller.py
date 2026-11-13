"""Local Lite 6 virtual controller. No configurable IP and no physical authorization.

Docker identity, loopback bindings, Lite6 executable and simulation feedback are
required together. Observed virtual payload/blank serial are retained verbatim.
Nothing changes TCP, payload, calibration, faults, mode or motor enable flags.
"""
from contextlib import contextmanager
import copy
import json
from pathlib import Path
import re
import subprocess
import time

import numpy as np

from . import diagnostics as diag
from .hardware import (SOURCE_DOCKER, checked, from_sdk_pose, preflight,
                       sdk_joints, sdk_pose)
from .sdk_guard import motors_ready
from ..core.kinematics import Kinematics, LIMITS, pose_error, transform
from ..io import write_new

HOST = '127.0.0.1'


def docker_command(*args):
    result = subprocess.run(['docker', *args], capture_output=True, text=True,
                            encoding='utf-8', timeout=20, check=True)
    return result.stdout


def validate_docker_proof(info, processes):
    """Fail closed before any socket connection when Docker isolation differs."""
    if not info.get('State', {}).get('Running'):
        raise RuntimeError('Virtual controller container is not running')
    host = info.get('HostConfig', {})
    if host.get('NetworkMode') in ('host', 'container') or str(host.get('NetworkMode', '')).startswith('container:'):
        raise RuntimeError('An isolated Docker bridge network is required')
    if host.get('Privileged') or host.get('Devices') or host.get('DeviceRequests') or info.get('Mounts'):
        raise RuntimeError('Virtual test container must have no privileges, devices or host mounts')
    image = info.get('Config', {}).get('Image', '')
    if image.split(':')[0] != 'danielwang123321/uf-ubuntu-docker':
        raise RuntimeError('Unexpected virtual controller image')
    ports = info.get('NetworkSettings', {}).get('Ports', {})
    for port in ('502/tcp', '30002/tcp', '18333/tcp'):
        bindings = ports.get(port)
        if bindings != [{'HostIp': HOST, 'HostPort': port.split('/')[0]}]:
            raise RuntimeError('Required Docker port must be bound exclusively to loopback: '+port)
    if any(b['HostIp'] != HOST for bindings in ports.values() if bindings for b in bindings):
        raise RuntimeError('All published virtual controller ports must be loopback-only')
    executables = re.findall(r'xarm\d+-type\d+-controller', processes)
    if not executables or set(executables) != {'xarm6-type9-controller'}:
        raise RuntimeError('Docker must run the Lite 6 (6 9) executable exclusively')
    return dict(environment='docker_virtual', host=HOST, container_id=info['Id'],
                image_id=info['Image'], image=image, ports=ports, processes=processes,
                observed_utc=diag.utc_now(), physical_motion=False)


def prove_docker(container='uf_software'):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', container):
        raise ValueError('Use a Docker container name, not an address or options')
    info = json.loads(docker_command('inspect', '--type', 'container', container))[0]
    return validate_docker_proof(info, docker_command('top', container))


def start_docker(container='uf_software'):
    """Start the existing container/controller once; never pull/create or restart a live controller."""
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', container):
        raise ValueError('Invalid container name')
    info = json.loads(docker_command('inspect', '--type', 'container', container))[0]
    # Check the configured isolation before a stopped container is started.
    candidate = dict(info, State=dict(info['State'], Running=True))
    if not info['State']['Running']:
        candidate['NetworkSettings'] = dict(Ports=info['HostConfig']['PortBindings'])
    validate_docker_proof(candidate, 'xarm6-type9-controller')
    if not info['State']['Running']:
        docker_command('start', container)
    processes = docker_command('top', container)
    if re.search(r'xarm\d+-type\d+-controller', processes):
        return prove_docker(container)
    docker_command('exec', '-d', container, '/xarm_scripts/xarm_start.sh', '6', '9')
    deadline = time.monotonic()+20.
    while time.monotonic() < deadline:
        processes = docker_command('top', container)
        if 'xarm6-type9-controller' in processes:
            return prove_docker(container)
        time.sleep(.25)
    raise TimeoutError('Docker Lite 6 controller did not start within 20 seconds')


class DockerSession:
    def __init__(self, arm, container, proof):
        self.arm, self.container, self.proof = arm, container, proof
        self.initial = self.verify()
        self.config = dict(environment='docker_virtual', robot_ip=HOST,
            robot_serial=self.initial['robot_serial'], firmware_version=self.initial['firmware_version'],
            sdk_version='1.18.4', container_id=proof['container_id'], image_id=proof['image_id'],
            T_world_base=np.eye(4).tolist(),
            T_flange_tcp=from_sdk_pose(self.initial['tcp_offset_mm_rad']).tolist(),
            controller_world_offset_mm_rad=self.initial['world_offset_mm_rad'],
            payload_kg=self.initial['payload'][0], payload_cog_mm=self.initial['payload'][1],
            joint_speed_limit_rad_s=.65, joint_acc_limit_rad_s2=1., tcp_speed_limit_m_s=.5,
            hardware_qualified=False)

    def verify(self):
        if self.arm.arm._port != HOST:
            raise RuntimeError('Docker SDK connection must stay on fixed loopback')
        info = diag.inspect(self.arm)
        if not info['simulation_robot'] or info['axis'] != 6 or info['device_type'] != 9:
            raise RuntimeError('Docker requires simulated Lite 6 feedback')
        if info['mode'] != 0 or info['error_code'] or info['warning_code']:
            raise RuntimeError('Fault-free mode 0 is required; no automatic fault clearing or mode changes')
        if not np.allclose(info['world_offset_mm_rad'], np.zeros(6), atol=1e-10, rtol=0):
            raise RuntimeError('Nonzero world offset requires separate frame validation')
        active = from_sdk_pose(info['tcp_offset_mm_rad'])
        if not any(np.allclose(active, frame, atol=1e-6, rtol=0)
                   for frame in (np.eye(4), transform(p=[0, 0, .0811]))):
            raise RuntimeError('Unreviewed virtual TCP; not changing it automatically')
        if hasattr(self, 'config'):
            preflight(self.arm, self.config)
        return info

    def authorize_capture(self, arm, config):
        if arm is not self.arm or config != self.config or config.get('environment') != 'docker_virtual':
            raise ValueError('Capture must use this verified Docker connection and observed configuration')
        fresh = prove_docker(self.container)
        if any(fresh[k] != self.proof[k] for k in ('container_id', 'image_id', 'ports')):
            raise RuntimeError('Docker endpoint changed since connection')
        info = self.verify()
        if info['state'] != 2 or not motors_ready(arm):
            raise RuntimeError('Docker must confirm standby with motors already enabled')

    def reconnect_before_motion(self, expected_q):
        """Renew a read-only connection after expensive offline planning, before any motion."""
        fresh = prove_docker(self.container)
        if any(fresh[k] != self.proof[k] for k in ('container_id', 'image_id', 'ports')):
            raise RuntimeError('Docker identity changed while planning')
        self.arm.disconnect()
        self.arm = diag.connect_readonly(HOST)
        info = self.verify()
        if np.max(abs(np.asarray(info['q_measured_rad'])-expected_q)) > .001:
            raise RuntimeError('Virtual arm moved while planning; the approach must be rebuilt')
        return info


@contextmanager
def connect_docker(container='uf_software'):
    proof = prove_docker(container)  # Must precede the fixed loopback socket.
    arm = diag.connect_readonly(HOST)
    session = None
    try:
        session = DockerSession(arm, container, proof)
        yield session
    finally:
        (session.arm if session is not None else arm).disconnect()


def diagnose(session):
    """Read SDK features and independently check base/TCP conventions; no writes."""
    arm = session.arm
    before = session.verify()
    q = before['q_measured_rad']
    active = np.asarray(session.config['T_flange_tcp'])
    kin = Kinematics('nominal')
    probes = {}
    calls = {
        'get_cmdnum': lambda: arm.get_cmdnum(),
        'get_forward_kinematics': lambda: arm.get_forward_kinematics(q, input_is_radian=True, return_is_radian=True),
        'get_inverse_kinematics': lambda: arm.get_inverse_kinematics(before['tcp_measured_mm_rad'], input_is_radian=True, return_is_radian=True),
        'is_joint_limit': lambda: arm.is_joint_limit(q, is_radian=True),
        'get_reduced_states': lambda: arm.get_reduced_states(is_radian=True),
    }
    for name, call in calls.items():
        try:
            raw = call()
            probes[name] = dict(status_code=int(raw[0]), raw_return=raw, supported=raw[0] == 0)
        except Exception as exc:
            probes[name] = dict(supported=False, error=str(exc))
    error = pose_error(kin.fk(q, False) @ active, from_sdk_pose(before['tcp_measured_mm_rad']))
    fk = probes['get_forward_kinematics']
    fk_error = None
    if fk['supported']:
        fk_error = pose_error(kin.fk(q, False) @ active, from_sdk_pose(fk['raw_return'][1]))
    after = session.verify()
    result = dict(source='UFACTORY_DOCKER_VIRTUAL_DIAGNOSTIC', docker_proof=session.proof,
        before=before, after=after, configuration=session.config, sdk_read_probes=probes,
        frame_check=dict(convention='T_world_base=I; R=Rz(yaw)Ry(pitch)Rx(roll); SDK mm/rad; independent DH metres/radians',
            active_tcp_preserved=True, position_error_mm=float(np.linalg.norm(error[:3])*1000),
            orientation_error_deg=float(np.rad2deg(np.linalg.norm(error[3:]))),
            sdk_fk_position_error_mm=None if fk_error is None else float(np.linalg.norm(fk_error[:3])*1000),
            sdk_fk_orientation_error_deg=None if fk_error is None else float(np.rad2deg(np.linalg.norm(fk_error[3:])))),
        stationary=bool(np.max(np.abs(np.asarray(q)-after['q_measured_rad'])) <= .001),
        motion_features='Not tested by read-only diagnostics; verified separately by capture feedback',
        hardware_qualified=False)
    result['passed'] = bool(result['stationary'] and fk['supported'] and
                            result['frame_check']['position_error_mm'] < 1. and
                            result['frame_check']['orientation_error_deg'] < .1 and
                            result['frame_check']['sdk_fk_position_error_mm'] < 1. and
                            result['frame_check']['sdk_fk_orientation_error_deg'] < .1)
    return result


def acquire_ik(session, output, count=201):
    """Actual read-only requests to Docker; preserve failures and all returned slots."""
    from ..analysis.current_swing import selected_requests, export_current_analysis
    from ..analysis.task4 import analyze
    from .selected_swing import selected_reference
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    diagnostic = diagnose(session)
    write_new(output/'diagnostic.json', diagnostic)
    if not diagnostic['passed']:
        raise RuntimeError('Independent frame check failed; refusing IK acquisition')
    requests = selected_requests(count, session.config['T_flange_tcp'])
    (_, curve), _ = selected_reference()
    record = dict(schema_version=1, source=SOURCE_DOCKER, environment='docker_virtual',
        units='m,rad,s', docker_proof=session.proof, configuration=session.config,
        requests=requests, records=[], started_utc=diag.utc_now(), complete=False,
        physical_motion=False, hardware_qualified=False, test_mode='READ_ONLY_IK',
        ik_options='No reference joint seed supplied; returned joint limits checked independently. '
                   'Optional SDK limited/ref_angles controls are firmware-dependent.')
    initial = np.asarray(session.verify()['q_measured_rad'])
    try:
        for sample in requests['samples']:
            info = session.verify()
            if info['state'] == 1 or np.max(np.abs(initial-info['q_measured_rad'])) > .001:
                raise RuntimeError('IK queries require unchanged stationary feedback')
            pose = sdk_pose(sample['T_world_tcp'])
            code, raw = session.arm.get_inverse_kinematics(pose, input_is_radian=True, return_is_radian=True)
            row = dict(index=sample['index'], t_s=sample['t_s'], timestamp_utc=diag.utc_now(),
                       sdk_requested_pose_mm_rad=pose, status_code=int(code),
                       raw_returned_angles=None if raw is None else list(raw), q_rad=None,
                       q_reference_rad=curve.at(sample['t_s']).tolist(), validation_error=None,
                       measured_stationary_state=info)
            if code == 0:
                try:
                    q = sdk_joints(raw)
                    if np.any(q < LIMITS[:, 0]) or np.any(q > LIMITS[:, 1]):
                        raise ValueError('Returned solution violates Lite 6 joint limits')
                    row['q_rad'] = q.tolist()
                    # Supplement the independent DH reconstruction with SDK FK
                    # closure, so solver consistency and model mismatch can be
                    # discussed separately. These queries never send motion.
                    fk_code, fk_pose = session.arm.get_forward_kinematics(
                        q.tolist(), input_is_radian=True, return_is_radian=True)
                    row['sdk_forward_kinematics'] = dict(
                        status_code=int(fk_code),
                        pose_mm_rad=None if fk_pose is None else list(fk_pose))
                except ValueError as exc:
                    row['validation_error'] = str(exc)
            record['records'].append(row)
        final = session.verify()
        if np.max(np.abs(initial-final['q_measured_rad'])) > .001:
            raise RuntimeError('Stationary feedback changed after the last IK request')
        record.update(complete=True, completed_utc=diag.utc_now(), final_stationary_state=final)
    except BaseException as exc:
        record['acquisition_error'] = str(exc)
        raise
    finally:
        write_new(output/'record.json', record)
    export_current_analysis(record, output/'analysis')
    from ..analysis.docker_comparison import export_ik_continuity
    export_ik_continuity(record, output)
    analysis = analyze(record)
    metrics = dict(source=SOURCE_DOCKER, requested=analysis['requested_count'],
                   successful=analysis['successful_count'],
                   success_rate=analysis['successful_count']/analysis['requested_count'],
                   branch_jump_indices=analysis['branch_jump_indices'], hardware_qualified=False)
    for name, values in [('position_error_mm', [r['position_error_m']*1000 for r in analysis['rows']]),
                         ('orientation_error_deg', [np.rad2deg(r['orientation_error_rad']) for r in analysis['rows']])]:
        if values:
            metrics[name] = dict(mean=float(np.mean(values)), median=float(np.median(values)),
                                 p95=float(np.percentile(values, 95)), max=float(np.max(values)))
    write_new(output/'metrics.json', metrics)
    lines = ['% Actual Docker SDK IK; independent nominal DH reconstruction',
             '\\begin{tabular}{lrrrr}', 'Error & Mean & Median & P95 & Max \\\\', '\\hline']
    for key, label in [('position_error_mm', 'Position (mm)'), ('orientation_error_deg', 'Orientation (deg)')]:
        if key in metrics:
            lines.append(label+' & '+' & '.join(f'{metrics[key][k]:.6f}' for k in ('mean', 'median', 'p95', 'max'))+' \\\\')
    lines += ['\\end{tabular}', f"% Success: {metrics['successful']}/{metrics['requested']}; physical validation pending."]
    (output/'metrics.tex').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    return metrics


def make_plan(start, command_profile='reference', blend_mm=.5, sampling_nodes=257):
    from .continuous_swing import build_plan
    from ..swing.path_geometry import load_geometry
    _, identity = load_geometry()
    plan = build_plan(start, duration=25., total_budget=45., speed=.64,
                      command_profile=command_profile, blend_mm=blend_mm, sampling_nodes=sampling_nodes)
    plan.update(environment='docker_virtual', reference=identity)
    return plan


def factory_zero_initialization(start, address, ball):
    """Docker-only escape from its reset pose, retaining the FAILED physical audit.

    The factory-zero pose already has less than 8 mm nominal clearance and less
    than 5 degrees joint margin. This is explicitly a virtual initialization,
    not an approved physical approach: require no contacts, no hard-limit
    violation and no clearance/margin degradation from that exact reset pose.
    The swing itself must independently pass the unchanged 8 mm/5 degree checks.
    """
    import mujoco
    from .fast_swing import _audit_segment
    from ..simulation.simulation import make_model, CollisionAudit, set_configuration
    start, address = np.asarray(start), np.asarray(address)
    if np.max(abs(start)) > 1e-6:
        raise RuntimeError('Virtual reset initialization is restricted to the exact factory-zero pose')
    model = make_model(ball)
    data = mujoco.MjData(model)
    collision = CollisionAudit(model)
    set_configuration(model, data, start)
    initial_gap, _, initial_contacts = collision.measure(data)
    initial_margin = float(np.min(np.minimum(start-LIMITS[:, 0], LIMITS[:, 1]-start)))
    audit = _audit_segment(start, address, model, data, collision, Kinematics('mjcf'), .15, .3, .125)
    samples = np.linspace(start, address, audit['sample_count'])
    margin = float(np.min(np.minimum(samples-LIMITS[:, 0], LIMITS[:, 1]-samples)))
    checks = dict(factory_zero=bool(np.max(abs(start)) <= 1e-6),
                  no_initial_contacts=not initial_contacts,
                  no_swept_contacts='forbidden_contact' not in audit['failures'],
                  hard_joint_limits=margin >= 0.,
                  clearance_not_degraded=bool(audit['minimum_clearance_m'] >= initial_gap-1e-8),
                  joint_margin_not_degraded=bool(margin >= initial_margin-1e-8))
    return dict(source='DOCKER_FACTORY_ZERO_INITIALIZATION', environment='docker_virtual',
                physical_approach_approved=False, hardware_qualified=False,
                passed=all(checks.values()), checks=checks, retained_physical_audit=audit,
                initial_clearance_m=float(initial_gap), initial_joint_margin_rad=initial_margin,
                scope='Virtual reset initialization only; physical 8 mm/5 degree preflight remains failed. '
                      'No contacts, hard-limit violations or smaller nominal clearance/margin permitted.')


def move_factory_zero(session, target, audit, journal):
    """One guarded virtual initialization; confirm feedback and stop on any failure."""
    session.authorize_capture(session.arm, session.config)
    if not audit['passed'] or max(abs(v) for v in session.verify()['q_measured_rad']) > 1e-6:
        raise RuntimeError('Virtual initialization audit/start changed')
    arm = session.arm
    journal.write('docker_factory_zero_initialization', audit=audit)
    active = True
    try:
        checked(arm.set_servo_angle(angle=list(target), is_radian=True, relative=False,
                speed=audit['retained_physical_audit']['speed_rad_s'], mvacc=.3,
                radius=-1., wait=False), 'Docker reset initialization')
        began = time.perf_counter()
        settled = 0
        while settled < 2:
            info = session.verify()
            queue = diag.read_value(arm, 'get_cmdnum')
            journal.write('docker_initialization_feedback', **info, queue_count=queue)
            if info['state'] not in (0, 1, 2):
                raise RuntimeError('Unexpected state during Docker initialization')
            if info['state'] == 0 and time.perf_counter()-began > .5:
                raise RuntimeError('Docker initialization did not start within 0.5 s')
            final = np.max(abs(np.asarray(info['q_measured_rad'])-target)) <= .001
            settled = settled+1 if final and queue == 0 and info['state'] == 2 else 0
            if time.perf_counter()-began > 30.:
                raise TimeoutError('Docker initialization exceeded 30 seconds')
            time.sleep(.02)
        active = False
        journal.write('docker_initialization_complete', **session.verify())
    finally:
        if active:
            checked(arm.set_state(4), 'stop failed Docker initialization')
            journal.write('software_stop_requested')


def execute_swing(session, output, command_profile='reference', blend_mm=.5, sampling_nodes=257):
    """Audited approach, original 265-command queue, capture through shared executor."""
    from .native_capture import capture
    from .session import Journal
    from scripts.studio_standby import prepare, return_to_address
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    diagnostic = diagnose(session)
    write_new(output/'diagnostic.json', diagnostic)
    if not diagnostic['passed']:
        raise RuntimeError('Frame diagnostics failed')
    start = session.verify()['q_measured_rad']
    plan = make_plan(start, command_profile, blend_mm, sampling_nodes)
    write_new(output/'approach-plan.json', plan)
    bootstrap = None
    if not plan['passed']:
        # A failed physical approach is NEVER executed as an approved approach.
        # The exact Docker reset pose has a separate, visibly unqualified initialization.
        if set(plan['failures']) != {'approach:clearance', 'approach:joint_margin'}:
            raise RuntimeError('Nominal approach/reference preflight failed: '+str(plan['failures']))
        bootstrap = factory_zero_initialization(start, plan['address_rad'], plan['ball_m'])
        write_new(output/'virtual-initialization.json', bootstrap)
        if not bootstrap['passed']:
            raise RuntimeError('Virtual factory-zero initialization failed its independent checks')
    # The swing is independent of the approach: reuse its completed audit instead
    # of recomputing thousands of identical geometry checks a second time.
    from .fast_swing import _audit_segment
    from ..simulation.simulation import make_model, CollisionAudit
    import mujoco
    model = make_model(plan['ball_m']); data = mujoco.MjData(model)
    address = np.asarray(plan['address_rad'])
    stationary = _audit_segment(address, address, model, data, CollisionAudit(model),
                                Kinematics('mjcf'), .15, .3, .125)
    stationary['stage'] = 'approach'
    capture_plan = copy.deepcopy(plan)
    capture_plan.update(start_rad=plan['address_rad'], approach_segments=[],
                        approach_audit=stationary, direct_approach_audit=stationary,
                        approach_route='direct', ideal_total_duration_s=25.,
                        failures=[f for f in plan['failures'] if not f.startswith('approach:')])
    capture_plan['passed'] = not capture_plan['failures'] and not stationary['failures']
    if not capture_plan['passed'] or capture_plan['command_sha256'] != plan['command_sha256']:
        raise RuntimeError('The unchanged full swing preflight/digest failed')
    write_new(output/'plan.json', capture_plan)
    journal = Journal(output/'swing.jsonl', 'docker_selected_swing', 'DOCKER_VIRTUAL_MOTION')
    journal.base.update(source='UFACTORY_DOCKER_VIRTUAL_FEEDBACK', environment='docker_virtual',
                        physical_motion=False, hardware_qualified=False)
    try:
        journal.write('docker_endpoint_verified', proof=session.proof, configuration=session.config)
        fresh = prove_docker(session.container)
        if fresh['container_id'] != session.proof['container_id'] or fresh['image_id'] != session.proof['image_id']:
            raise RuntimeError('Docker changed before virtual preparation')
        session.reconnect_before_motion(start)
        prepare(session.arm, session.config, journal, recover_stop=False)
        if bootstrap is not None:
            print('Docker factory-zero initialization: physical approach remains REJECTED; '
                  'virtual no-contact/non-degradation audit passed.', flush=True)
            move_factory_zero(session, plan['address_rad'], bootstrap, journal)
        else:
            # Every original planned approach segment already passed the unchanged
            # collision/margin audit; slower stopped moves preserve each joint line.
            expected = np.asarray(start)
            for segment in plan['approach_segments']:
                if np.max(abs(np.asarray(session.verify()['q_measured_rad'])-expected)) > .001:
                    raise RuntimeError('Virtual approach start changed after planning')
                return_to_address(session.arm, session.config, journal, segment['target_rad'],
                                  speed=min(.15, segment['speed_rad_s']),
                                  acceleration=min(.3, segment['acceleration_rad_s2']))
                expected = np.asarray(segment['target_rad'])
        session.authorize_capture(session.arm, session.config)
        # Replan at address; commands/digest must remain identical to the approach plan.
        # User authorized Docker execution; the explicit CLI --execute is required.
        result = capture(session.arm, session.config, capture_plan, output/'capture.json', journal,
            input_fn=lambda _: 'SIMULATE '+session.config['robot_serial'], diagnostic=True,
            capture_timeout_s=90., docker_session=session, controller_clock=command_profile!='reference')
        final = session.verify()
        write_new(output/'final-state.json', final)
        return result
    finally:
        journal.close()
