"""Offline readiness check; never opens a robot or network connection."""
import argparse
import contextlib
import hashlib
import importlib
import importlib.metadata
import io
import json
from pathlib import Path
import platform
import subprocess
import sys
from unittest.mock import patch

LAB = Path(__file__).resolve().parent


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--render",action="store_true")
    p.add_argument("--tests",action="store_true")
    p.add_argument("--output",type=Path)
    args=p.parse_args()
    failures=[]
    report={"mode":"OFFLINE_READINESS","python":platform.python_version(),
            "virtual_environment":sys.prefix!=sys.base_prefix,"packages":{},"checks":{}}
    if sys.version_info[:2] != (3,12): failures.append("Use the validated CPython 3.12 environment")
    if sys.prefix==sys.base_prefix: failures.append("Activate lab2/.venv or use its Python directly")
    pins=[line.strip().split("==") for line in (LAB/"requirements-lock.txt").read_text().splitlines()
          if "==" in line and not line.startswith("#")]
    for name,expected in pins:
        try:
            actual=importlib.metadata.version(name)
            report["packages"][name]=actual
            if actual!=expected:failures.append(f"{name}: expected {expected}, installed {actual}")
        except importlib.metadata.PackageNotFoundError:failures.append(f"Missing {name}=={expected}")
    try:
        with patch("socket.socket",side_effect=AssertionError("Readiness must not create sockets")),contextlib.redirect_stdout(io.StringIO()):
            for name in ("numpy","scipy","matplotlib","mujoco","PIL","lite6lab.hardware",
                         "lite6lab.diagnostics","lite6lab.session","lite6lab.task4"):
                importlib.import_module(name)
            from xarm.wrapper import XArmAPI
            arm=XArmAPI(is_radian=True,do_not_open=True)
            assert not arm.connected
        report["checks"]["sdk_import_disconnected_constructor_socket_guard"]=True
        import mujoco
        from lite6lab.simulation import make_model,set_configuration
        from lite6lab.experiments import load_final
        swing,plan=load_final();m=make_model(swing.ball);d=mujoco.MjData(m)
        set_configuration(m,d,plan.at(0))
        for _ in range(20):mujoco.mj_step(m,d)
        report["checks"]["mujoco_steps"]=20
        if args.render:
            with mujoco.Renderer(m,height=120,width=160) as renderer:
                renderer.update_scene(d)
                assert renderer.render().shape==(120,160,3)
            report["checks"]["offscreen_render"]=True
        checksums=json.loads((LAB/"model_checksums.json").read_text())
        for row in checksums["files"]:
            path=LAB/"vendor/mujoco_menagerie"/row["path"]
            assert hashlib.sha256(path.read_bytes()).hexdigest()==row["sha256"],row["path"]
        report["checks"]["pinned_model_files"]=len(checksums["files"])
        for name in ("hardware_config.template.json","session_config.template.json"):
            json.loads((LAB/name).read_text())
        report["checks"]["configuration_templates_parse"]=True
        report["physical_readiness"]="PENDING: measured local config, controller compatibility, scene and instructor review"
    except Exception as exc:failures.append(f"Import/model/config check: {type(exc).__name__}: {exc}")
    check=subprocess.run([sys.executable,"-m","pip","check"],capture_output=True,text=True)
    report["checks"]["pip_check"]=check.returncode==0
    if check.returncode:failures.append(check.stdout+check.stderr)
    if args.tests:
        tests=subprocess.run([sys.executable,"-m","unittest","discover","-s",str(LAB/"tests"),"-v"],capture_output=True,text=True)
        path=LAB/"verification/readiness_tests.log";path.parent.mkdir(exist_ok=True)
        path.write_text(tests.stdout+tests.stderr,encoding="utf-8")
        report["checks"]["test_suite"]=tests.returncode==0
        if tests.returncode:failures.append("Tests failed; see verification/readiness_tests.log")
    report.update(passed=not failures,failures=failures)
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(report,indent=2))
    return 0 if report["passed"] else 1


if __name__=="__main__":sys.exit(main())
