r"""
Read-only controller inspection. No enabling, state changes, or motion APIs.

Notas de leitura (PT)
Ligação protegida e diagnóstico apenas de leitura. Confirma rich report recente e identidade
Lite 6. Este módulo não habilita motores, limpa falhas, seleciona modo ou envia alvos. Falhas de
ligação/leitura preservam informação parcial e desligam a sessão.
"""
from datetime import datetime, timezone
from importlib.metadata import version
import ipaddress
import time
import numpy as np
from .hardware import checked, sdk_joints, from_sdk_pose
from .sdk_guard import require_sdk_version, install_fault_guards, bounded_connect


def utc_now():
    r"""
    Notas de leitura (PT)
    Timestamp UTC para rastreabilidade no diário. Não é apresentado como relógio de alta
    precisão do controlador nem usado em lugar do relógio monótono para deadlines.
    """
    return datetime.now(timezone.utc).isoformat()


def connect_readonly(ip):
    r"""
    Notas de leitura (PT)
    Cria o SDK desligado, instala os bloqueios de clears e só então abre a ligação explícita.
    Exige Lite 6 e rich report recente dentro do prazo; desconecta em qualquer falha.
    """
    if ipaddress.ip_address(ip).version != 4:
        raise ValueError("The inspected SDK Ethernet connector requires an IPv4 address")
    require_sdk_version()
    from xarm.wrapper import XArmAPI
    arm = XArmAPI(ip, is_radian=True, do_not_open=True, report_type="rich",
                  check_is_pause=False, check_cmdnum_limit=False, timed_comm=False,
                  enable_heartbeat=False, timeout=2)
    arm._lab_report_health = {"reported": False, "updated": None}
    def on_connection(data):
        r"""
        Notas de leitura (PT)
        Callback de saúde do canal de reports. Atualiza apenas a flag local que determina se as
        leituras de modo/configuração podem ser consideradas recentes.
        """
        arm._lab_report_health["reported"] = bool(data.get("reported"))
    def on_report(data):
        r"""
        Notas de leitura (PT)
        Callback que regista a receção com relógio monótono. Permite detetar perda/falta de
        atualização do rich report sem inventar timestamps do controlador.
        """
        arm._lab_report_health["updated"] = time.monotonic()
    try:
        install_fault_guards(arm)
        if not arm.register_connect_changed_callback(on_connection) or not arm.register_report_callback(on_report):
            raise RuntimeError("SDK report callbacks could not be registered")
        bounded_connect(arm)
        arm.set_timeout(2)  # local SDK response timeout; sends no controller state/motion command
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            health = arm._lab_report_health
            if arm.connected and arm.axis == 6 and arm.device_type == 9 and health["reported"] and health["updated"] is not None:
                return arm
            time.sleep(.1)
        raise RuntimeError("No six-axis Lite 6 rich report within 5 s; check IP, cable and controller")
    except BaseException as exc:
        arm.disconnect()
        if isinstance(exc, Exception):
            raise RuntimeError(f"Read-only connection to {ip} failed: {exc}") from exc
        raise


def read_value(arm, name, **kwargs):
    r"""
    Notas de leitura (PT)
    Chama uma leitura SDK e valida o código de retorno antes de devolver o valor. Um valor com
    código de erro não é tratado como medição válida.
    """
    code, value = getattr(arm, name)(**kwargs)
    checked(code, name)
    return value


def snapshot(arm):
    r"""
    Notas de leitura (PT)
    Lê juntas, TCP, estado, modo e falhas com validação de ligação e freshness do rich report.
    Mantém unidades explícitas e verifica novamente a ligação antes de devolver a amostra.
    """
    if not arm.connected:
        raise RuntimeError("Controller disconnected")
    health = getattr(arm, "_lab_report_health", None)
    if health is not None and (not health["reported"] or health["updated"] is None or time.monotonic()-health["updated"] > 1.):
        raise RuntimeError("Rich report disconnected or stale (>1 s); controller mode/configuration cannot be trusted")
    q = sdk_joints(read_value(arm, "get_servo_angle", is_radian=True))
    pose = read_value(arm, "get_position", is_radian=True)
    from_sdk_pose(pose)  # validates finite mm/rad pose
    errors = read_value(arm, "get_err_warn_code")
    result = {"timestamp_utc": utc_now(), "connected": bool(arm.connected),
              "q_measured_rad": q.tolist(), "tcp_measured_mm_rad": list(pose),
              "state": int(read_value(arm, "get_state")), "mode": int(arm.mode),
              "error_code": int(errors[0]), "warning_code": int(errors[1])}
    if not arm.connected:
        raise RuntimeError("Controller disconnected during read")
    return result


def inspect(arm):
    r"""
    Notas de leitura (PT)
    Acrescenta identidade, firmware, offsets, carga e limites à amostra recente. São leituras de
    diagnóstico; não é feita configuração ou recuperação do controlador.
    """
    result = snapshot(arm)
    result.update(robot_serial=read_value(arm, "get_robot_sn"),
                  firmware_version=read_value(arm, "get_version"),
                  sdk_version=version("xarm-python-sdk"), axis=int(arm.axis),
                  device_type=int(arm.device_type), simulation_robot=bool(arm.is_simulation_robot),
                  tcp_offset_mm_rad=list(arm.tcp_offset), world_offset_mm_rad=list(arm.world_offset),
                  payload=arm.tcp_load, joint_speed_limit_rad_s=list(arm.joint_speed_limit),
                  joint_acc_limit_rad_s2=list(arm.joint_acc_limit),
                  suppressed_sdk_fault_clears=getattr(arm,"_lab_suppressed_fault_clears",None),
                  units="joint rad; TCP mm, rad; R=Rz(yaw) Ry(pitch) Rx(roll)")
    return result


def diagnose(ip=None, connect=False, factory=connect_readonly):
    r"""
    Notas de leitura (PT)
    Por defeito devolve um diagnóstico seco com connected=false. Apenas connect explícito usa a
    rede; conserva contexto parcial em falhas e termina a ligação no bloco finally.
    """
    if not connect:
        return {"mode": "DIAGNOSTIC_DRY_RUN", "connected": False,
                "message": "Use --connect --ip with the instructor-confirmed address to read hardware"}
    if ipaddress.ip_address(ip).version != 4:
        raise ValueError("Use the instructor-confirmed IPv4 address")
    arm = factory(ip)
    try:
        return {"mode": "READ_ONLY_HARDWARE", "robot_ip": ip, **inspect(arm)}
    except Exception as exc:
        partial = {"connected": bool(arm.connected), "error": str(exc)}
        try:
            partial["error_warning_codes"] = read_value(arm, "get_err_warn_code")
        except Exception as fault_read:
            partial["fault_read_error"] = str(fault_read)
        exc.partial_diagnostic = partial
        raise
    finally:
        arm.disconnect()
