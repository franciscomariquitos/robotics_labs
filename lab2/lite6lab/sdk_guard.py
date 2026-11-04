"""Per-instance guard for inspected xArm SDK 1.18.4 connection side effects.

Base._check_version(is_first=True) calls clean_warn when a warning is present.
Keep warnings/errors intact. This uses the documented-but-unstable `arm`
implementation handle, so the exact SDK version is enforced before connection.
No installed SDK file is edited, and no class/global monkey patch is used.
"""
from importlib.metadata import version
import time


def require_sdk_version():
    if version("xarm-python-sdk") != "1.18.4":
        raise RuntimeError("Read-only connection guard requires inspected xarm-python-sdk==1.18.4")


def install_fault_guards(arm):
    require_sdk_version()
    core=arm.arm
    arm._lab_suppressed_fault_clears={"warning":0,"error":0}
    def preserve_warning(*args,**kwargs):
        arm._lab_suppressed_fault_clears["warning"]+=1
        return 2  # warning status; no controller command, never a success code
    def preserve_error(*args,**kwargs):
        arm._lab_suppressed_fault_clears["error"]+=1
        return 1  # error status; no controller command
    core.clean_warn=preserve_warning
    core.clean_error=preserve_error


def bounded_connect(arm, timeout_s=10., clock=time.monotonic):
    """Bound the SDK's repeated version query loop, including empty successes.

SDK socket connect/read operations have their own timeouts. This bound is
checked at query boundaries, not a hard-real-time watchdog or safety stop.
"""
    core=arm.arm;original=core.get_version;deadline=clock()+timeout_s
    def get_version(*args,**kwargs):
        if clock()>=deadline:raise TimeoutError("Controller version handshake exceeded deadline")
        value=original(*args,**kwargs)
        if clock()>=deadline:raise TimeoutError("Controller version response exceeded deadline")
        return value
    core.get_version=get_version
    try:
        arm.connect()
    finally:
        core.get_version=original
