r"""
Offline MuJoCo comparison of stopped and C2-continuous joint trajectories.

The stopped curve is a rest-to-rest model, not identified controller firmware.
The continuous spline is a candidate, not a reproduction of native arc blending.
Both use exactly the same six-axis waypoints, endpoints and playback duration.
No robot SDK, connection, enable or motion command is used.

Notas de leitura (PT)
Ferramentas de comparação e simulação da fluidez. A dinâmica é integrada a 500 Hz com
compensação de gravidade/velocidade apenas no modelo. Os resultados avaliam a referência e o
simulador, não o firmware ou a segurança real da bancada.
"""
import json
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from scipy.interpolate import CubicSpline

from ..core.kinematics import Kinematics, LIMITS
from .simulation import make_model, set_configuration, CollisionAudit

SPEED = .6457718014717102
ACCELERATION = 1.
TCP_SPEED = .25
JERK = 6.
# Same instantaneous simulation gate used by the existing research_swing_v3
# checks in simulation.py. It is distinct from the 1 rad/s^2 trajectory cap:
# held position-control updates produce instantaneous model acceleration spikes.
MODEL_ACCELERATION = 3.


@dataclass(frozen=True)
class PreviewLimits:
    r"""
    Explicit offline study limits; never update controller configuration.

    Notas de leitura (PT)
    Limites de aceitação do estudo de simulação, separados dos limites de hardware. Cada cap
    deve ser positivo e finito; o modelo tem um critério próprio de aceleração instantânea.
    """
    joint_speed: float = SPEED
    tcp_speed: float = TCP_SPEED
    acceleration: float = ACCELERATION
    jerk: float = JERK
    model_acceleration: float = MODEL_ACCELERATION

    def __post_init__(self):
        r"""
        Notas de leitura (PT)
        Validação imediatamente após construir a dataclass. Rejeita parâmetros não
        finitos/incoerentes antes de permitir que o modelo ou os limites sejam usados na geração
        e auditoria.
        """
        if not np.isfinite(list(vars(self).values())).all() or min(vars(self).values()) <= 0:
            raise ValueError('Preview limits must be finite and positive')


class Continuous:
    r"""
    Notas de leitura (PT)
    Curva contínua interpolada com condições PVA e avaliação de derivadas. Representa movimento
    no modelo, sem paragens obrigatórias em todos os alvos intermédios.
    """
    def __init__(self, times, points):
        r"""
        Notas de leitura (PT)
        Inicializa Continuous.

                Curva contínua interpolada com condições PVA e avaliação de derivadas.
        Representa movimento no modelo, sem paragens obrigatórias em todos os alvos intermédios.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        self.times = np.asarray(times)
        self.points = np.asarray(points)
        self.duration = float(times[-1])
        self.spline = CubicSpline(times, points, axis=0,
                                  bc_type=((1, np.zeros(6)), (1, np.zeros(6))))

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia diretamente a spline cúbica global e a derivada pedida. As seis juntas têm
        velocidades nulas nos extremos e continuidade C2 nos nós internos. Posição em radianos;
        derivadas em rad/s, rad/s² e rad/s³.
        """
        return self.spline(t, nu=derivative)


class Stopped:
    r"""
    Notas de leitura (PT)
    Referência comparativa que termina cada segmento em repouso. Permite quantificar o efeito
    das paragens intermédias sobre a fluidez sem alterar os alvos de comparação.
    """
    def __init__(self, times, points):
        r"""
        Notas de leitura (PT)
        Inicializa Stopped.

                Referência comparativa que termina cada segmento em repouso. Permite quantificar
        o efeito das paragens intermédias sobre a fluidez sem alterar os alvos de comparação.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        self.times = np.asarray(times)
        self.points = np.asarray(points)
        self.duration = float(times[-1])

    def at(self, t, derivative=0):
        r"""
        Notas de leitura (PT)
        Seleciona o intervalo temporal e avalia a transição quíntica 10u³ - 15u⁴ + 6u⁵ entre os
        dois alvos. Cada derivada de ordem n é dividida por dt^n. Velocidade e aceleração
        anulam-se nos extremos de cada segmento: este modelo introduz paragens intermédias
        deliberadas.
        """
        t = np.asarray(t)
        index = np.clip(np.searchsorted(self.times, t, side='right')-1, 0, len(self.times)-2)
        dt = self.times[index+1]-self.times[index]
        u = np.clip((t-self.times[index])/dt, 0, 1)
        coefficients = ((0, 0, 0, 10, -15, 6), (0, 0, 30, -60, 30),
                        (0, 60, -180, 120), (60, -360, 360))
        if derivative not in range(4):
            raise ValueError('Use derivatives 0..3')
        value = np.polynomial.polynomial.polyval(u, coefficients[derivative])/dt**derivative
        result = (self.points[index+1]-self.points[index])*value[..., None]
        return result+self.points[index] if derivative == 0 else result


def build_comparison(duration=25.):
    r"""
    Notas de leitura (PT)
    Constrói versões parada e contínua a partir dos mesmos alvos históricos para estudar a
    fluidez. Mantém duração/endpoints comparáveis sem afirmar que qualquer uma reproduz o
    firmware.
    """
    from ..analysis.evidence import load_final
    if not np.isfinite(duration) or not 20 <= duration <= 30:
        raise ValueError('Offline swing duration must be 20..30 seconds')
    swing, original = load_final()
    times = np.unique(np.r_[np.linspace(0, swing.duration, 9), swing.knots])
    points = original.at(times)
    keep = np.r_[True, np.max(abs(np.diff(points, axis=0)), axis=1) > 1e-8]
    times, points = times[keep], points[keep]
    # Rest-to-rest quintic bounds on joint speed, acceleration and jerk.
    distances = np.max(abs(np.diff(points, axis=0)), axis=1)
    intervals = np.maximum.reduce([1.875*distances/SPEED,
        np.sqrt((10/np.sqrt(3))*distances/ACCELERATION), np.cbrt(60*distances/JERK)])
    kin = Kinematics('mjcf')
    for i, (first, last) in enumerate(zip(points[:-1], points[1:])):
        delta = last-first
        gain = max(np.linalg.norm(kin.jacobian(q)[:3]@delta)
                   for q in np.linspace(first, last, 101))
        intervals[i] = max(intervals[i], 1.875*gain/TCP_SPEED)
    if intervals.sum() > duration:
        raise ValueError(f'Stopped comparison needs at least {intervals.sum():.3f} s at these limits')
    stopped_times = np.r_[0., np.cumsum(intervals)]
    stopped_times *= duration/stopped_times[-1]
    continuous_times = (times-times[0])/(times[-1]-times[0])*duration
    return swing, Stopped(stopped_times, points), Continuous(continuous_times, points)


def audit_reference(plan, ball, period=.01, limits=None):
    r"""
    Notas de leitura (PT)
    Avalia a curva e derivadas em grelha densa incluindo os nós. Verifica velocidades,
    aceleração, jerk, margens e folgas da referência antes de integrar a dinâmica.
    """
    limits = limits or PreviewLimits()
    times = np.unique(np.r_[np.linspace(0, plan.duration, int(np.ceil(plan.duration/period))+1), plan.times])
    q = plan.at(times)
    qd, qdd, qddd = (plan.at(times, i) for i in (1, 2, 3))
    model = make_model(ball)
    data = mujoco.MjData(model)
    audit = CollisionAudit(model)
    kin = Kinematics('mjcf')
    gap, contacts, tcp = .5, 0, 0.
    for qi, vi in zip(q, qd):
        set_configuration(model, data, qi)
        distance, _, bad = audit.measure(data)
        gap, contacts = min(gap, distance), contacts+len(bad)
        tcp = max(tcp, float(np.linalg.norm(kin.jacobian(qi)[:3]@vi)))
    margin = float(np.minimum(q-LIMITS[:, 0], LIMITS[:, 1]-q).min())
    metrics = dict(max_joint_speed_rad_s=float(abs(qd).max()),
                   max_joint_acceleration_rad_s2=float(abs(qdd).max()),
                   max_joint_jerk_rad_s3=float(abs(qddd).max()),
                   max_tcp_speed_m_s=tcp, minimum_clearance_m=float(gap),
                   joint_margin_rad=margin, forbidden_contacts=contacts,
                   samples=len(times))
    failures = []
    for field, cap in [('max_joint_speed_rad_s', limits.joint_speed),
                       ('max_joint_acceleration_rad_s2', limits.acceleration),
                       ('max_joint_jerk_rad_s3', limits.jerk), ('max_tcp_speed_m_s', limits.tcp_speed)]:
        if metrics[field] > cap+1e-8:
            failures.append(field)
    if gap < .008 or contacts:
        failures.append('collision_clearance')
    if margin < np.deg2rad(5):
        failures.append('joint_margin')
    metrics.update(passed=not failures, failures=failures)
    return metrics


def simulate(plan, ball, limits=None):
    r"""
    Run model dynamics at 500 Hz; inspect distances at 100 Hz.

        Both cases use identical model-only gravity/velocity compensation. This
        control law is never exported to hardware and is not a firmware model.

    Notas de leitura (PT)
    Integra o estado MuJoCo com a mesma referência e controlador apenas de modelo.

        Em cada passo aplica q_ref, velocidade e compensação de bias, mede limites/contactos e
    grava amostras. O último passo pode ser fracionário para terminar exatamente na duração, sem
    duplicar o extremo. As métricas não qualificam o timing ou controlo físico.
    """
    limits = limits or PreviewLimits()
    model = make_model(ball)
    data = mujoco.MjData(model)
    set_configuration(model, data, plan.at(0))
    audit = CollisionAudit(model)
    kin = Kinematics('mjcf')
    sid = model.site('end_effector').id
    dt = float(model.opt.timestep)
    records = {key: [] for key in ('t', 'q', 'qd', 'q_ref', 'qd_ref', 'clearance', 'tcp_error')}
    max_speed, max_tcp, max_acceleration, contacts = 0., 0., 0., 0
    margin = float('inf')
    # Avoid an extra integration step when a nominal exact multiple such as
    # 20.48 s is stored as 20.480000000000004. A genuine partial last step
    # uses its own smaller timestep rather than duplicating the endpoint.
    n = int(np.ceil(plan.duration/dt-1e-10))
    for step in range(n+1):
        t = min(step*dt, plan.duration)
        qr, vr = plan.at(t), plan.at(t, 1)
        mujoco.mj_forward(model, data)
        data.ctrl[:6] = qr+.1*vr+data.qfrc_bias[:6]/2000.
        data.ctrl[6] = 0.
        if np.any(data.ctrl[:6] < model.actuator_ctrlrange[:6, 0]) or np.any(data.ctrl[:6] > model.actuator_ctrlrange[:6, 1]):
            raise ValueError('Simulation control exceeds actuator bounds')
        # Recompute acceleration with the intended controller already active,
        # including the initial gravity-compensated equilibrium.
        mujoco.mj_forward(model, data)
        max_speed = max(max_speed, float(abs(data.qvel[:6]).max()))
        max_acceleration = max(max_acceleration, float(abs(data.qacc[:6]).max()))
        margin = min(margin, float(np.minimum(data.qpos[:6]-LIMITS[:, 0], LIMITS[:, 1]-data.qpos[:6]).min()))
        jacp = np.zeros((3, model.nv))
        jacr = np.zeros_like(jacp)
        mujoco.mj_jacSite(model, data, jacp, jacr, sid)
        max_tcp = max(max_tcp, float(np.linalg.norm(jacp@data.qvel)))
        for contact in data.contact:
            if frozenset((int(contact.geom1), int(contact.geom2))) not in audit.allowed:
                contacts += 1
        if step % 5 == 0 or step == n:
            gap, _, _ = audit.measure(data)
            error = np.linalg.norm(data.site_xpos[sid]-kin.fk(qr)[:3, 3])
            for key, value in dict(t=t, q=data.qpos[:6].copy(), qd=data.qvel[:6].copy(),
                                   q_ref=qr, qd_ref=vr, clearance=gap, tcp_error=error).items():
                records[key].append(value)
        if step == n:
            break
        model.opt.timestep = min((step+1)*dt, plan.duration)-t
        mujoco.mj_step(model, data)
        if not np.isfinite(data.qpos).all():
            raise ValueError('Nonfinite simulation state')
    arrays = {key: np.array(value) for key, value in records.items()}
    sampled_acceleration = float(abs(np.diff(arrays['qd'], axis=0)
                                     /np.diff(arrays['t'])[:, None]).max())
    failures = []
    if arrays['clearance'].min() < .008 or contacts:
        failures.append('collision_clearance')
    if max_speed > limits.joint_speed or max_tcp > limits.tcp_speed or margin < np.deg2rad(5):
        failures.append('motion_limit')
    if max_acceleration > limits.model_acceleration or sampled_acceleration > limits.acceleration:
        failures.append('joint_acceleration')
    if arrays['tcp_error'].max() > .003:
        failures.append('tracking')
    if any(warning.number for warning in data.warning):
        failures.append('mujoco_warning')
    metrics = dict(passed=not failures, failures=failures, duration_s=plan.duration,
                   max_joint_speed_rad_s=max_speed, max_tcp_speed_m_s=max_tcp,
                   max_joint_acceleration_rad_s2=max_acceleration,
                   sampled_joint_acceleration_rad_s2=sampled_acceleration,
                   acceleration_criteria=dict(trajectory_rad_s2=limits.acceleration,
                       sampled_rad_s2=limits.acceleration, instantaneous_model_rad_s2=limits.model_acceleration,
                       scope='Project simulation criteria, not identified manufacturer limits'),
                   minimum_clearance_m=float(arrays['clearance'].min()),
                   max_tcp_tracking_error_m=float(arrays['tcp_error'].max()),
                   final_joint_error_rad=float(abs(arrays['q'][-1]-plan.at(plan.duration)).max()),
                   forbidden_contacts=contacts, physics_step_s=dt,
                   clearance_sampling_s=.01, source='MUJOCO_SIMULATION_ONLY')
    return metrics, arrays


def preview_markers(scene, model, data, head_reference=None, tool_axes=False):
    r"""
    Visualization only: these markers are not collision or robot geometry.

    Notas de leitura (PT)
    Acrescenta marcadores de desenho ao preview. As referências visuais não contam como
    geometrias humanas qualificadas para segurança.
    """
    if head_reference is not None:
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_SPHERE,
            np.array([.06, .06, .06]), np.array(head_reference), np.eye(3).ravel(),
            np.array([.1, .65, 1., .2], dtype=np.float32))
        scene.ngeom += 1
    if tool_axes:
        site = model.site('end_effector').id
        origin = data.site_xpos[site].copy()
        rotation = data.site_xmat[site].reshape(3, 3)
        for axis, color in [(0, [1., .15, .1, 1.]), (2, [.1, .85, .3, 1.])]:
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW,
                np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.array(color, dtype=np.float32))
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, .004,
                                origin, origin+.075*rotation[:, axis])
            scene.ngeom += 1


def render_comparison(ball, cases, output, fps=20, azimuth=130,
                      head_reference=None, tool_axes=False,
                      camera_distance=1.25, camera_lookat=(.03, 0, .36)):
    r"""
    Notas de leitura (PT)
    Renderiza a comparação de movimento para inspeção visual e exportação. A animação deriva do
    modelo; não representa uma captura física do robô.
    """
    import imageio_ffmpeg
    from PIL import Image, ImageDraw
    model = make_model(ball)
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = camera_lookat
    camera.distance, camera.azimuth, camera.elevation = camera_distance, azimuth, -20
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    writer = imageio_ffmpeg.write_frames(str(output), (480*len(cases), 480), fps=fps,
        codec='libx264', output_params=['-crf', '22', '-preset', 'fast'])
    writer.send(None)
    duration = max(arrays['t'][-1] for _, arrays in cases)
    try:
        with mujoco.Renderer(model, height=480, width=480) as renderer:
            for frame in range(int(np.ceil(duration*fps))):
                t = min(frame/fps, duration)
                sheet = Image.new('RGB', (480*len(cases), 480), 'white')
                for i, (label, arrays) in enumerate(cases):
                    q = np.array([np.interp(t, arrays['t'], arrays['q'][:, j]) for j in range(6)])
                    set_configuration(model, data, q)
                    renderer.update_scene(data, camera, option)
                    preview_markers(renderer.scene, model, data, head_reference, tool_axes)
                    panel = Image.fromarray(renderer.render())
                    draw = ImageDraw.Draw(panel)
                    draw.rectangle((0, 0, 480, 45), fill='white')
                    draw.text((10, 8), label, fill='black')
                    finished = t > arrays['t'][-1]
                    time_label = f'FINISHED at {arrays["t"][-1]:.2f}s' if finished else f't={t:05.2f}s'
                    draw.text((10, 26), f'MuJoCo offline | {time_label} | playback 1x', fill='black')
                    if tool_axes:
                        wrist = np.rad2deg(q[3:])
                        draw.rectangle((0, 436, 480, 480), fill='white')
                        draw.text((10, 440), f'J4 {wrist[0]:+.0f} | J5 {wrist[1]:+.0f} | J6 {wrist[2]:+.0f} deg', fill='black')
                        draw.text((10, 457), 'Setas: orientacao da garra | esfera: cabeca virtual', fill='black')
                    sheet.paste(panel, (480*i, 0))
                writer.send(np.asarray(sheet))
                if frame % (5*fps) == 0:
                    print(f'Video: {t:.0f}/{duration:.0f} s', flush=True)
    finally:
        writer.close()


def save_json(path, value):
    r"""
    Notas de leitura (PT)
    Serializa resultados numéricos com identificação de origem. Não transforma uma saída de
    simulação numa medição do controlador.
    """
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False)+'\n', encoding='utf-8')
