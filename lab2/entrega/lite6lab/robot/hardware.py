r"""
SDK conversions and historical servo draft; live streaming is disabled.

No SDK import or connection at module scope. Use lab.cmd for supervised
mode-0 commissioning. stream() is retained for offline fault regression only.

Notas de leitura (PT)
Conversões de unidades, validação de configuração e adaptador histórico. Internamente usam-se
m/rad; poses SDK usam mm e rad. O streaming físico mode 1 permanece bloqueado. Configuração
observada, simulação e autorização de movimento são conceitos separados.
"""
from pathlib import Path
import hashlib
import ipaddress
import json
import time
import numpy as np
from scipy.spatial.transform import Rotation
from ..core.kinematics import LIMITS, joint_vector, transform, validate_transform
from ..core.validation import check_joint_samples
from ..core.trajectory import JointPlan
from .sdk_guard import motors_ready

SOURCE_REAL="UFACTORY_CONTROLLER_IK"
SOURCE_SIM="SIMULATION_ONLY"
SOURCE_DOCKER="UFACTORY_DOCKER_VIRTUAL_IK"

def checked(code,operation):
    r"""
    Notas de leitura (PT)
    Transforma códigos SDK não-zero em exceções com o nome da operação. Impede que um
    comando/leitura rejeitado permita continuar a sequência como se tivesse sido aceite.
    """
    if code!=0:raise RuntimeError(f"{operation} failed with SDK code {code}")

def sdk_joints(values):
    r"""
    Protocol may return seven slots; preserve raw record and use six arm joints.

    Notas de leitura (PT)
    Valida seis juntas ou os sete slots do protocolo e conserva apenas as seis juntas do braço.
    As unidades são radianos; o retorno bruto deve manter-se no registo de aquisição.
    """
    a=np.asarray(values,dtype=float)
    if a.shape not in ((6,),(7,)) or not np.isfinite(a).all():
        raise ValueError("SDK joint vector must contain six joints or seven protocol slots")
    return joint_vector(a[:6])

def sdk_pose(T):
    r"""
    SI homogeneous pose -> [mm,mm,mm,roll,pitch,yaw in rad], R=Rz Ry Rx.

    Notas de leitura (PT)
    Converte T homogénea em SI para [x,y,z,roll,pitch,yaw] SDK. A translação passa de metros a
    milímetros e R=Rz(yaw) Ry(pitch) Rx(roll); a orientação permanece em radianos.
    """
    T=validate_transform(T)
    return np.r_[T[:3,3]*1000.,Rotation.from_matrix(T[:3,:3]).as_euler("xyz")].tolist()

def from_sdk_pose(pose):
    r"""
    Notas de leitura (PT)
    Conversão inversa da pose SDK: milímetros para metros e Euler xyz para matriz de rotação.
    Valida seis valores finitos antes de construir a transformação.
    """
    p=np.asarray(pose,dtype=float)
    if p.shape!=(6,) or not np.isfinite(p).all():raise ValueError("Invalid SDK pose")
    return transform(Rotation.from_euler("xyz",p[3:]).as_matrix(),p[:3]/1000.)

def config_hash(config):
    r"""
    Notas de leitura (PT)
    Identifica a configuração por JSON ordenado e SHA-256. Liga uma aquisição/revisão aos
    parâmetros medidos em vez de confiar apenas no nome do ficheiro.
    """
    return hashlib.sha256(json.dumps(config,sort_keys=True,separators=(",",":")).encode()).hexdigest()

def validate_config(c,motion=False):
    r"""
    Notas de leitura (PT)
    Confirma identidade, transformações, semântica IK, offset de mundo, garra e carga medidas.
    Quando motion=true, exige também as autorizações e limites específicos do commissioning.
    """
    if not isinstance(c,dict):raise ValueError("A measured hardware configuration is required")
    if c.get("environment") == "docker_virtual":
        raise ValueError("Docker profiles cannot authorize physical acquisition or motion")
    for k in ["robot_ip","robot_serial","firmware_version","calibration_id","frame_validation_id"]:
        if not isinstance(c.get(k),str) or not c[k].strip() or "REQUIRED" in c[k]:
            raise ValueError(f"Missing measured configuration: {k}")
    ipaddress.ip_address(c["robot_ip"])
    validate_transform(c.get("T_world_base"))
    validate_transform(c.get("T_flange_tcp"))
    if c.get("ik_pose_frame") not in ("flange","active_tcp") or c.get("ik_frame_verified") is not True:
        raise ValueError("Confirm controller IK flange/TCP semantics without guessing")
    offset=np.asarray(c.get("controller_world_offset_mm_rad"),dtype=float)
    if offset.shape!=(6,) or not np.isfinite(offset).all():
        raise ValueError("Record controller world offset")
    if np.linalg.norm(offset)>1e-10:
        raise ValueError("This adapter requires a supervised zero controller world offset; it never resets it")
    if c.get("gripper_variant")!="narrow":raise ValueError("Revalidate geometry for the actual gripper")
    mass=c.get("payload_kg")
    if not isinstance(mass,(int,float)) or not np.isfinite(mass) or not 0<=mass<=.6:
        raise ValueError("Valid measured payload including the tool is required")
    center=np.asarray(c.get("payload_cog_mm"),dtype=float)
    if center.shape!=(3,) or not np.isfinite(center).all():raise ValueError("Record payload centre of gravity")
    if motion:
        for k in ["mounting_reviewed","workspace_reviewed","estop_verified","reduced_mode_verified",
                  "low_speed_test_authorized","timing_qualified"]:
            if c.get(k) is not True:raise ValueError(f"Commissioning check missing: {k}")
        for k in ["physical_review_id","timing_validation_id","validated_controller_record_sha256"]:
            if not isinstance(c.get(k),str) or not c[k].strip():raise ValueError(f"Missing evidence: {k}")
        for k,cap in [("joint_speed_limit_rad_s",.5),("tcp_speed_limit_m_s",.125)]:
            v=c.get(k)
            if not isinstance(v,(int,float)) or not np.isfinite(v) or not 0<v<=cap:
                raise ValueError(f"Commissioning reduced limit invalid: {k}")
        scale=c.get("execution_speed_scale")
        if not isinstance(scale,(int,float)) or not np.isfinite(scale) or not 0<scale<=.25:
            raise ValueError("First hardware execution must be <=25% of reference speed")
    return c

def connect_real(c):
    # Only called after explicit execute/acquire and configuration validation.
    r"""
    Notas de leitura (PT)
    Abre a ligação protegida apenas depois da validação e opt-in do chamador. Reutiliza o
    conector read-only; abrir uma sessão não autoriza por si um movimento.
    """
    from .diagnostics import connect_readonly
    return connect_readonly(c["robot_ip"])

def preflight(arm,c):
    r"""
    Notas de leitura (PT)
    Compara identidade/firmware, erros/avisos e offsets/carga lidos com a configuração revista.
    Não ajusta automaticamente TCP, payload ou mundo para resolver discrepâncias.
    """
    if not arm.connected or arm.axis!=6:raise RuntimeError("Connected six-axis Lite6 required")
    code,sn=arm.get_robot_sn();checked(code,"get_robot_sn")
    code,version=arm.get_version();checked(code,"get_version")
    if sn!=c["robot_serial"] or version!=c["firmware_version"]:
        raise RuntimeError("Robot identity/firmware differs from reviewed configuration")
    if arm.error_code or arm.warn_code:raise RuntimeError("Controller error or warning active")
    if not np.allclose(np.asarray(arm.world_offset),c["controller_world_offset_mm_rad"],atol=1e-6,rtol=0):
        raise RuntimeError("Controller world offset mismatch")
    expected=validate_transform(c["T_flange_tcp"])
    actual=from_sdk_pose(arm.tcp_offset)
    if not np.allclose(actual,expected,atol=1e-6,rtol=0):
        raise RuntimeError("Active TCP differs from reviewed calibration")
    load=arm.tcp_load
    if abs(load[0]-c["payload_kg"])>1e-4 or not np.allclose(load[1],c["payload_cog_mm"],atol=.1,rtol=0):
        raise RuntimeError(
            f"Payload configuration mismatch: controller={load!r}; "
            f"expected mass={c['payload_kg']} kg, CoG={c['payload_cog_mm']} mm")
    return {"serial":sn,"firmware":version,"axis":arm.axis}

def commands(plan,speed_scale=.25,hz=100):
    r"""
    Notas de leitura (PT)
    Amostra um plano escalado na cadência nominal definida para o estudo de streaming. Não é uma
    qualificação de emissão real-time em Windows; o caminho físico mode 1 permanece desativado.
    """
    if not np.isfinite(speed_scale) or not 0<speed_scale<=1:
        raise ValueError("Speed scale must be in (0,1]")
    if not 50<=hz<=200:raise ValueError("Validated command rate is 50-200 Hz")
    duration=float(plan.times[-1]/speed_scale)
    t=np.arange(0,duration,1/hz)
    if not len(t) or duration-t[-1]>1e-10:t=np.r_[t,duration]
    q=plan.at(t*speed_scale);qd=plan.at(t*speed_scale,1)*speed_scale
    failed,_=check_joint_samples(q,qd)
    if failed:raise ValueError(f"Command generation failed: {failed}")
    if np.max(abs(np.diff(q,axis=0)))>.02:raise ValueError("Command step exceeds 0.02 rad")
    return t,q,qd

def stream(arm,plan,c,clock=time.monotonic,sleep=time.sleep):
    r"""
    Run only after external connection and validated preflight. Test with mocks.

    Notas de leitura (PT)
    Rotina histórica de streaming conservada para regressões com objetos simulados. Controla
    cadência e falhas sem recuperar atrasos em rajada; não contorna o bloqueio do streaming
    físico não comissionado.
    """
    validate_config(c,motion=True)
    t,q,qd=commands(plan,c["execution_speed_scale"])
    if abs(qd).max()>c["joint_speed_limit_rad_s"]:raise ValueError("Reduced joint speed exceeded")
    preflight(arm,c)
    code,start=arm.get_servo_angle(is_radian=True);checked(code,"get_servo_angle")
    if np.max(abs(sdk_joints(start)-q[0]))>.005:
        raise RuntimeError("Robot must already be at the reviewed start pose; no automatic approach")
    if not motors_ready(arm) or arm.state!=2:raise RuntimeError("Operator must prepare an enabled, ready robot (feedback state 2)")
    log=[]
    activated=False;failure=None
    try:
        checked(arm.set_mode(1),"set_mode(1)"); activated=True
        checked(arm.set_state(0),"set_state(0)")
        begin=clock()
        for deadline,target in zip(t,q):
            wait=begin+deadline-clock()
            if wait>0:sleep(wait)
            lateness=clock()-(begin+deadline)
            if lateness>.004:raise RuntimeError(f"Missed servo deadline by {lateness:.6f} s")
            if not arm.connected or arm.error_code or arm.warn_code or arm.state not in (0,1,2):
                raise RuntimeError("Robot state changed during servo streaming")
            code,measured=arm.get_servo_angle(is_radian=True);checked(code,"get_servo_angle")
            if np.max(abs(sdk_joints(measured)-target))>.05:
                raise RuntimeError("Measured joint tracking error exceeds 0.05 rad")
            # Check again after the synchronous read; never burst commands to catch up.
            if clock()-(begin+deadline)>.004:raise RuntimeError("Feedback read missed servo deadline")
            checked(arm.set_servo_angle_j(target.tolist(),is_radian=True),"set_servo_angle_j")
            log.append({"scheduled_s":float(deadline),"actual_s":clock()-begin,
                        "q_command_rad":target.tolist(),"q_measured_rad":sdk_joints(measured).tolist()})
        return log
    except BaseException as exc:
        failure=exc;exc.motion_log=log
        raise
    finally:
        if activated:
            try:checked(arm.set_state(4),"software stop set_state(4)")
            except Exception as stop_error:
                if failure is not None:failure.stop_error=str(stop_error)
                else:
                    stop_error.motion_log=log
                    raise
        # A software/network stop is not a physical emergency stop or safety watchdog.

def run_motion(plan,config=None,execute=False,record=None,record_path=None,factory=None):
    r"""
    Pure dry-run by default. A false execute flag never calls any factory.

    Notas de leitura (PT)
    Distingue o plano seco de uma tentativa explicitamente autorizada. Valida a proveniência e
    configuração antes de construir qualquer ligação, e mantém a restrição do executor físico
    não qualificado.
    """
    if not execute:
        t,q,qd=commands(plan)
        return {"mode":"DRY_RUN","connected":False,"command_count":len(t),
                "duration_s":float(t[-1]),"max_joint_speed_rad_s":float(abs(qd).max()),
                "first_q_rad":q[0].tolist(),"last_q_rad":q[-1].tolist()}
    validate_config(config,motion=True)
    # Deliberately retire unqualified live streaming. The mode-0 commissioning
    # CLI is separate; it never claims to reproduce the reference timing.
    raise RuntimeError("Live mode-1 streaming is not commissioned. Use lab.cmd for supervised mode-0 rehearsals")

MOTION_KEYS={"mounting_reviewed","workspace_reviewed","estop_verified","reduced_mode_verified",
             "low_speed_test_authorized","timing_qualified","physical_review_id","timing_validation_id",
             "validated_controller_record_sha256","joint_speed_limit_rad_s","tcp_speed_limit_m_s",
             "execution_speed_scale"}
MOTION_KEYS.update({"instructor_authorized", "scene_matches_simulation", "gripper_open_verified",
                   "mode0_interpolation_reviewed", "firmware_compatibility_review_id",
                   "joint_acc_limit_rad_s2", "motion_timeout_s"})
