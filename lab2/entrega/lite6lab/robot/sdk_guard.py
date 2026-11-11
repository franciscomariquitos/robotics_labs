r"""
Per-instance guard for inspected xArm SDK 1.18.4 connection side effects.

Base._check_version(is_first=True) calls clean_warn when a warning is present.
Keep warnings/errors intact. This uses the documented-but-unstable `arm`
implementation handle, so the exact SDK version is enforced before connection.
No installed SDK file is edited, and no class/global monkey patch is used.

Notas de leitura (PT)
Proteções por instância para o SDK 1.18.4 inspecionado. Bloqueia os clears automáticos de
avisos/erros durante o handshake e limita a espera por versão. O temporizador do computador não
é um watchdog de segurança nem substitui o E-stop físico.
"""
from importlib.metadata import version
import time


def motors_ready(arm):
    r"""
    Read the six motor enable/brake flags exposed by XArmAPI 1.18.4.

        A brake flag of 1 means released. Reserved slots after axis six are
        ignored, matching the SDK's own readiness calculation. Mode, state,
        faults and report freshness are checked separately by motion preflight.

    Notas de leitura (PT)
    Confirma enable e travões libertados nas seis juntas efetivas. Ignora slots reservados do
    protocolo e não habilita motores; modo/estado/falhas são validados separadamente.
    """
    if arm.axis != 6:
        return False
    enabled = arm.motor_enable_states
    brakes = arm.motor_brake_states
    return (len(enabled) >= 6 and len(brakes) >= 6
            and all(value == 1 for value in enabled[:6])
            and all(value == 1 for value in brakes[:6]))


def require_sdk_version():
    r"""
    Notas de leitura (PT)
    Exige exatamente o SDK 1.18.4 inspecionado antes de usar os acessos internos protegidos. Uma
    atualização requer nova revisão, em vez de assumir compatibilidade.
    """
    if version("xarm-python-sdk") != "1.18.4":
        raise RuntimeError("Read-only connection guard requires inspected xarm-python-sdk==1.18.4")


def install_fault_guards(arm):
    r"""
    Notas de leitura (PT)
    Substitui os clears apenas nesta instância desligada por respostas de falha sem transmissão.
    Preserva avisos/erros reais durante o handshake e contabiliza tentativas suprimidas.
    """
    require_sdk_version()
    core=arm.arm
    arm._lab_suppressed_fault_clears={"warning":0,"error":0}
    def preserve_warning(*args,**kwargs):
        r"""
        Notas de leitura (PT)
        Contabiliza e recusa um clear de warning sem enviar comandos. Devolve um código não-zero
        para não fazer a biblioteca acreditar que a falha foi limpa.
        """
        arm._lab_suppressed_fault_clears["warning"]+=1
        return 2  # warning status; no controller command, never a success code
    def preserve_error(*args,**kwargs):
        r"""
        Notas de leitura (PT)
        Contabiliza e recusa um clear de erro sem transmissão ao controlador. Mantém a condição
        de falha visível ao operador.
        """
        arm._lab_suppressed_fault_clears["error"]+=1
        return 1  # error status; no controller command
    core.clean_warn=preserve_warning
    core.clean_error=preserve_error


def bounded_connect(arm, timeout_s=10., clock=time.monotonic):
    r"""
    Bound the SDK's repeated version query loop, including empty successes.

        SDK socket connect/read operations have their own timeouts. This bound is
        checked at query boundaries, not a hard-real-time watchdog or safety stop.

    Notas de leitura (PT)
    Limita o loop de consulta da versão nas fronteiras das queries e restaura o getter original
    no finally. Timeouts de socket continuam separados; não é um mecanismo de paragem em tempo
    real.
    """
    core=arm.arm;original=core.get_version;deadline=clock()+timeout_s
    def get_version(*args,**kwargs):
        r"""
        Notas de leitura (PT)
        Encapsula a query original de versão com uma deadline monótona antes e depois da
        leitura. Não altera a resposta da versão nem limpa condições do controlador.
        """
        if clock()>=deadline:raise TimeoutError("Controller version handshake exceeded deadline")
        value=original(*args,**kwargs)
        if clock()>=deadline:raise TimeoutError("Controller version response exceeded deadline")
        return value
    core.get_version=get_version
    try:
        arm.connect()
    finally:
        core.get_version=original
