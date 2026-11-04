"""Offline environment/model checks only. Never imports the supplied robot scripts."""
from pathlib import Path
import argparse
import hashlib
import importlib
import importlib.metadata
import json
import os
import platform
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
os.environ.setdefault("MUJOCO_GL", "glfw")
os.environ.setdefault("MPLBACKEND", "Agg")

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--render", action="store_true")
    args = parser.parse_args()
    import numpy as np
    import mujoco
    import matplotlib.pyplot as plt
    from scipy.spatial.transform import Rotation
    for name in ["mujoco", "numpy", "scipy", "matplotlib", "pymupdf", "glfw", "OpenGL"]:
        importlib.import_module(name)
    out = ROOT / "verification"
    out.mkdir(exist_ok=True)
    report = {
        "python": sys.version, "executable": sys.executable,
        "platform": platform.platform(), "MUJOCO_GL": os.environ["MUJOCO_GL"],
        "versions": {n: importlib.metadata.version(n) for n in
                     ["mujoco", "numpy", "scipy", "matplotlib", "PyMuPDF", "glfw", "PyOpenGL"]},
        "original_sha256": {n: hashlib.sha256((ROOT / n).read_bytes()).hexdigest() for n in
                            ["lab_2_2026.pdf", "lab2_ufactory_pick_and_place.py", "lab2_ufactory_velocity_test.py"]},
        "models": {},
    }
    check = subprocess.run([sys.executable, "-m", "pip", "check"], capture_output=True, text=True)
    report["pip_check"] = {"returncode": check.returncode, "stdout": check.stdout, "stderr": check.stderr}
    assert check.returncode == 0, check.stdout + check.stderr
    modelroot = ROOT / "vendor" / "mujoco_menagerie" / "ufactory_lite6"
    for filename in ["lite6.xml", "lite6_gripper_narrow.xml", "lite6_gripper_wide.xml", "scene.xml"]:
        m = mujoco.MjModel.from_xml_path(str(modelroot / filename))
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        info = {
            "nq": m.nq, "nv": m.nv, "nu": m.nu, "timestep_s": m.opt.timestep,
            "joint_names": [m.joint(i).name for i in range(m.njnt)],
            "joint_ranges": m.jnt_range.tolist(), "ctrl_ranges": m.actuator_ctrlrange.tolist(),
            "force_ranges": m.actuator_forcerange.tolist(),
            "initial_contacts": d.ncon,
            "initial_limit_violation": np.maximum(m.jnt_range[:, 0] - d.qpos,
                                                  np.maximum(d.qpos - m.jnt_range[:, 1], 0)).tolist(),
            "sites_at_home": {m.site(i).name: {"position_m": d.site_xpos[i].tolist(),
                                               "rotation": d.site_xmat[i].reshape(3, 3).tolist()}
                              for i in range(m.nsite)},
        }
        runs = []
        for repeat in range(2):
            mujoco.mj_resetDataKeyframe(m, d, 0)
            for _ in range(1000):
                mujoco.mj_step(m, d)
                assert np.all(np.isfinite(d.qpos)) and np.all(np.isfinite(d.qvel)), filename
            runs.append(d.qpos.copy())
            assert not np.any(d.warning.number), filename
        assert np.array_equal(runs[0], runs[1]), filename
        info.update(steps_per_run=1000, repeats=2, finite=True, warnings=d.warning.number.tolist(),
                    exactly_repeatable=True, final_time_s=d.time,
                    final_qpos=d.qpos.tolist(), final_contacts=d.ncon)
        report["models"][filename] = info
    assert np.allclose(Rotation.from_rotvec([0, 0, 0]).as_matrix(), np.eye(3))
    fig, ax = plt.subplots()
    ax.plot([0, 1], [0, 1])
    ax.set(xlabel="Smoke-test x", ylabel="Smoke-test y")
    fig.savefig(out / "matplotlib_smoke.png")
    plt.close(fig)
    report["matplotlib_png"] = "written"
    if args.render:
        m = mujoco.MjModel.from_xml_path(str(modelroot / "scene.xml"))
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        with mujoco.Renderer(m, height=480, width=640) as renderer:
            camera = mujoco.MjvCamera()
            camera.lookat[:] = [0.15, 0, 0.25]
            camera.distance = 1.2
            camera.azimuth = 135
            camera.elevation = -20
            renderer.update_scene(d, camera=camera)
            pixels = renderer.render()
            assert pixels.shape == (480, 640, 3) and pixels.std() > 1
            plt.imsave(out / "lite6_smoke.png", pixels)
        report["glfw_offscreen_render"] = "passed; interactive viewer not tested"
    (out / "environment_model_checks.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    freeze = subprocess.run([sys.executable, "-m", "pip", "freeze"], capture_output=True, text=True, check=True)
    (ROOT / "requirements-lock.txt").write_text(freeze.stdout, encoding="utf-8")
    print(json.dumps(report, indent=2))

if __name__ == "__main__":
    main()

