r"""
Offline readiness check; never opens a robot or network connection.

Notas de leitura (PT)
Auditoria offline do ambiente, dependências, integridade, plano, modelo e render. O teste de
importação bloqueia sockets; hardware_ready continua falso porque a bancada não foi verificada.
"""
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

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))


def main():
    r"""
    Notas de leitura (PT)
    Auditoria offline do ambiente, dependências, integridade, plano, modelo e render. O teste de
    importação bloqueia sockets; hardware_ready continua falso porque a bancada não foi
    verificada.
    """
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
            for name in ("numpy", "scipy", "matplotlib", "mujoco", "PIL",
                         "lite6lab.robot.hardware", "lite6lab.robot.diagnostics",
                         "lite6lab.robot.session", "lite6lab.analysis.task4"):
                importlib.import_module(name)
            from xarm.wrapper import XArmAPI
            arm=XArmAPI(is_radian=True,do_not_open=True)
            assert not arm.connected
        report["checks"]["sdk_import_disconnected_constructor_socket_guard"]=True
        import mujoco
        from lite6lab.simulation.simulation import make_model,set_configuration
        from lite6lab.robot.selected_swing import selected_reference
        with patch('socket.socket',side_effect=AssertionError('Readiness must not create sockets')):
            (swing,plan),metadata=selected_reference()
        report['checks']['selected_trajectory_integrity']=metadata
        report['checks']['selected_reference_duration_s']=plan.duration
        from lite6lab.robot.continuous_swing import build_plan
        from lite6lab.robot.fast_swing import validate_fast_config
        local_config=LAB/'config/fast_session_config.local.json'
        limits={}
        report['checks']['local_fast_config']={'available':local_config.is_file(), 'physical_review_current':False}
        if local_config.is_file():
            config=validate_fast_config(json.loads(local_config.read_text(encoding='utf-8-sig')))
            limits=dict(speed=config['joint_speed_limit_rad_s'], acceleration=config['joint_acc_limit_rad_s2'],
                        tcp_speed=config['tcp_speed_limit_m_s'])
            report['checks']['local_fast_config']['schema_valid']=True
        fast_plan=build_plan(plan.at(0),reference=(swing,plan),**limits)
        if not fast_plan['passed']:
            raise ValueError('Approved mode-0 plan: '+', '.join(fast_plan['failures']))
        report['checks']['approved_continuous_plan_from_address']={
            'passed':True,'commands':len(fast_plan['commands']),
            'intermediate_settling_waits':0,
            'native_blend_review_pending':True,
            'ideal_duration_s':fast_plan['ideal_total_duration_s'],
            'assumed_start':'Approved address only; actual approach requires current controller feedback',
            'exact_controller_time_law':False}
        m=make_model(swing.ball);d=mujoco.MjData(m)
        set_configuration(m,d,plan.at(0))
        for _ in range(20):mujoco.mj_step(m,d)
        report["checks"]["mujoco_steps"]=20
        if args.render:
            with mujoco.Renderer(m,height=120,width=160) as renderer:
                renderer.update_scene(d)
                assert renderer.render().shape==(120,160,3)
            report["checks"]["offscreen_render"]=True
        checksums=json.loads((LAB/"config/model_checksums.json").read_text())
        for row in checksums["files"]:
            path=LAB/"vendor/mujoco_menagerie"/row["path"]
            assert hashlib.sha256(path.read_bytes()).hexdigest()==row["sha256"],row["path"]
        report["checks"]["pinned_model_files"]=len(checksums["files"])
        for name in ("hardware_config.template.json","session_config.template.json","fast_session_config.template.json"):
            json.loads((LAB/'config'/name).read_text())
        report["checks"]["configuration_templates_parse"]=True
        report['hardware_ready']=False
        report["physical_readiness"]="PENDING: current controller feedback, actual scene/interpolation review and on-site trial of the selected swing"
    except Exception as exc:failures.append(f"Import/model/config check: {type(exc).__name__}: {exc}")
    check=subprocess.run([sys.executable,"-m","pip","check"],capture_output=True,text=True)
    report["checks"]["pip_check"]=check.returncode==0
    if check.returncode:failures.append(check.stdout+check.stderr)
    if args.tests:
        tests=subprocess.run([sys.executable, "-m", "unittest", "discover",
                              "-s", "tests", "-t", ".", "-v"],
                             cwd=LAB, capture_output=True, text=True)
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
