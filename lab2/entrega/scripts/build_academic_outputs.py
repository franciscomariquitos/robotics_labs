r"""
Generate the report and task outputs offline from the selected frozen swing.

Notas de leitura (PT)
Gera figuras científicas e relatório a partir da seleção congelada, sem ligar ao robô. As saídas
derivadas não substituem os arrays originais de evidência; a fonte LaTeX e o PDF portátil têm
processos de geração distintos.
"""
import argparse
import json
from pathlib import Path
import sys
import tempfile

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from lite6lab.analysis.current_swing import selected_requests
from lite6lab.cli.tasks import task_fk
from lite6lab.core.kinematics import DH, Kinematics, dh_matrix
from lite6lab.robot.continuous_swing import build_plan
from lite6lab.swing.approved_swing import load_approved


def main():
    r"""
    Notas de leitura (PT)
    Gera figuras científicas e relatório a partir da seleção congelada, sem ligar ao robô. As
    saídas derivadas não substituem os arrays originais de evidência; a fonte LaTeX e o PDF
    portátil têm processos de geração distintos.
    """
    p = argparse.ArgumentParser(description=__doc__)
    p.parse_args()
    (swing, curve), identity = load_approved()
    figures = LAB / "report/figures"
    figures.mkdir(parents=True, exist_ok=True)
    data = LAB / "experiments/simulation"
    data.mkdir(parents=True, exist_ok=True)
    q0 = curve.at(0)
    with tempfile.TemporaryDirectory() as temporary:
        fk_output = Path(temporary) / "fk.json"
        task_fk(["--output", str(fk_output)])
        if (data / "fk.json").exists():
            assert json.loads((data / "fk.json").read_text()) == json.loads(fk_output.read_text())
        else:
            (data / "fk.json").write_bytes(fk_output.read_bytes())
    (data / "ik_requests.json").write_text(json.dumps(selected_requests(), indent=2) + "\n", encoding="utf-8")
    plan = build_plan(q0, reference=(swing, curve))
    plan.update(identity)
    (data / "offline-plan.json").write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")
    t = np.unique(np.r_[np.linspace(0, curve.duration, 1186), curve.times])
    q, qd, qdd = [curve.at(t, d) for d in range(3)]
    kin = Kinematics("mjcf")
    poses = np.array([kin.fk(qi) for qi in q])
    quat = Rotation.from_matrix(poses[:, :3, :3]).as_quat()
    for i in range(1, len(quat)):
        if np.dot(quat[i - 1], quat[i]) < 0:
            quat[i] *= -1
    plt.rcParams.update({"font.size": 9, "axes.grid": True, "savefig.dpi": 150})

    def save(fig, name):
        r"""
        Notas de leitura (PT)
        Conclui o layout da figura, exporta-a com resolução explícita e fecha os recursos
        gráficos. O conteúdo provém dos arrays/referência, sem edição manual dos resultados.
        """
        fig.tight_layout()
        fig.savefig(figures / name, dpi=150)
        plt.close(fig)

    fig = plt.figure(figsize=(8, 4.5))
    ax = fig.add_subplot(111, projection="3d")
    state = Kinematics("nominal").state(q0)
    origins = state.frames[:, :3, 3]
    ax.plot(*origins.T, "o-", color=".25")
    for i, frame in enumerate(state.frames):
        point = frame[:3, 3]
        for j, color in enumerate(("#b33434", "#2d8a45", "#305db3")):
            ax.quiver(*point, *(frame[:3, j] * .045), color=color, arrow_length_ratio=.2)
        ax.text(*(point + np.array([.005, .005, .005]) * (1 + i % 2)), str(i))
    ax.set(xlabel="Base x (m)", ylabel="Base y (m)", zlabel="Base z (m)",
           title="Standard-DH frames at address: x red, y green, z blue")
    ax.view_init(elev=24, azim=-60)
    save(fig, "frames.png")

    fig, axes = plt.subplots(3, 2, figsize=(8, 7))
    for i, (ax, (offset, d, length, alpha)) in enumerate(zip(axes.flat, DH)):
        ax.axis("off")
        A = dh_matrix(q0[i] + offset, d, length, alpha)
        text = "\n".join("[ " + "  ".join(f"{x: .5f}" for x in row) + " ]" for row in A)
        ax.text(.01, .9, f"A{i + 1} = T_{i}_{i + 1}\n\n" + text,
                family="monospace", fontsize=9, va="top")
    fig.suptitle("Six independent DH transformations, selected address (m, rad)")
    save(fig, "matrices.png")

    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(221, projection="3d")
    ax.plot(*poses[:, :3, 3].T)
    ax.scatter(*swing.ball, color="#bb820d", label="Virtual ball")
    ax.set(xlabel="x (m)", ylabel="y (m)", zlabel="z (m)", title="Selected model tool path")
    ax.legend()
    ax = fig.add_subplot(222)
    ax.plot(t, poses[:, :3, 3], label=["x", "y", "z"])
    ax.set(xlabel="Time (s)", ylabel="Position (m)")
    ax.legend()
    ax = fig.add_subplot(212)
    ax.plot(t, quat, label=["qx", "qy", "qz", "qw"])
    ax.set(xlabel="Time (s)", ylabel="Unit quaternion", title="Tool orientation, continuous quaternion sign")
    ax.legend(ncol=4)
    save(fig, "trajectory.png")

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
    for ax, values, label in zip(axes, (np.rad2deg(q), qd, qdd),
                                  ("Joint angle (deg)", "Joint speed (rad/s)", "Joint acceleration (rad/s²)")):
        ax.plot(t, values, label=[f"J{i}" for i in range(1, 7)])
        ax.set_ylabel(label)
    axes[0].legend(ncol=6)
    for ax, limit in ((axes[1], 1.3089969389957472), (axes[2], 2.5)):
        ax.axhline(limit, color="black", ls="--", lw=.8)
        ax.axhline(-limit, color="black", ls="--", lw=.8)
    axes[-1].set_xlabel("Selected simulation time (s)")
    save(fig, "joints.png")

    with np.load(LAB / "approved/motion.npz") as saved:
        fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 4.8))
        axes[0].plot(saved["t"], saved["tcp_error"] * 1000)
        axes[0].set_ylabel("TCP tracking error (mm)")
        axes[1].plot(saved["t"], saved["clearance"] * 1000)
        axes[1].axhline(8., color="red", ls="--", label="Project nominal threshold")
        axes[1].set(xlabel="Time (s)", ylabel="Min sampled gap (mm)")
        axes[1].legend()
        save(fig, "simulation.png")
    metrics = json.loads((LAB / "approved/simulation_metrics.json").read_text())
    (data / "status.json").write_text(json.dumps(dict(reference=identity,
        physical_final="PENDING", current_controller_ik="PENDING", native_review="PENDING",
        controller_commands=len(plan["commands"]), hardware_operations=0), indent=2) + "\n")
    make_pdf(figures, metrics)
    print(json.dumps(dict(figures=5, report="report/academic.pdf", controller_commands=len(plan["commands"]),
                          hardware_operations=0), indent=2))


def make_pdf(figures, metrics):
    r"""
    Portable PDF using the installed PyMuPDF; LaTeX remains editable source.

    Notas de leitura (PT)
    Produz o relatório PDF portátil com o texto e figuras atuais. Verifica se os blocos cabem em
    cada página e comprime as imagens; não afirma que a fonte LaTeX tenha sido compilada.
    """
    import fitz
    pdf = fitz.open()
    pages = [
        ("IST Robotics Lab 2 | Task 1 - Forward kinematics",
         "Selected reference: outward_bent_20261106. Units: metres, radians, seconds. "
         "Independent standard DH uses A_i = Rz(q_i + offset_i) Tz(d_i) Tx(a_i) Rx(alpha_i); "
         "joint i acts about z_(i-1), with column vectors and T_A_B mapping B into A. "
         "DH rows (offset, d, a, alpha): (0,.2433,0,-pi/2), (-pi/2,0,.2,pi), "
         "(-pi/2,0,.087,pi/2), (0,.2276,0,pi/2), (0,0,0,-pi/2), (0,.0615,0,0). "
         "T_base_flange = A1 A2 A3 A4 A5 A6. The virtual model tool is 81.1 mm along flange z. "
         "A second independent XML chain is checked against MuJoCo; nominal DH and XML geometry are distinguished.", "frames.png"),
        ("Task 1 | Six transformations at the selected address",
         "The six matrices below are evaluated directly from standard DH at q = "
         "[11.459373,13.184262,28.459724,0,-35,0] degrees. The exact values and final flange/tool "
         "matrices are in experiments/simulation/fk.json. The matrix convention and symbolic "
         "factorization are also given in main.tex. Tests independently verify DH factorization, "
         "zero pose, Jacobians and the pinned XML chain over representative configurations.", "matrices.png"),
        ("Task 2 | Exact selected golf swing",
         "The layered C2 joint reference and its authored timing are unchanged. Cartesian tool "
         "position and orientation follow from independent pinned-XML FK of those same joints. "
         "The stock gripper is open and empty; the ball is a virtual marker, with no club or impact. "
         "Original parameters, motion arrays, MP4 and hash manifest remain in approved/. "
         "Candidate generation is not rerun to reproduce the selection.", "trajectory.png"),
        ("Task 2 | Feasibility and timing",
         "Duration 11.85 s; nominal peak joint speed 1.205083 rad/s, peak TCP speed 0.414390 m/s, "
         "peak reference acceleration 1.515468 rad/s^2 and jerk 6.223173 rad/s^3. Minimum joint "
         "margin 0.537287 rad. Dashed limits are project simulation criteria: joint speed "
         "1.308997 rad/s and acceleration 2.5 rad/s^2. These are not claims of measured hardware "
         "limits. The controller reference is uniformly stretched to 25 s, under separate caps.", "joints.png"),
        ("Task 2 | MuJoCo validation",
         "Pinned Menagerie revision b0655057a9df2abe39ea7fc989914ba6f248301c. Physics step "
         "2 ms; clearance sampled every 10 ms. Model-only velocity/gravity compensation is used; "
         "it is never exported to hardware. Maximum tracking error 0.252802 mm; minimum sampled "
         "nominal clearance 8.179770 mm; zero forbidden contacts. Instantaneous simulated joint "
         "acceleration peaks at 5.918084 rad/s^2 under the separate 6 rad/s^2 model criterion; "
         "sampled acceleration is 1.517358 rad/s^2. Finite nominal checks do not establish real clearance.", "simulation.png"),
        ("Tasks 3 and 4 | Controller work and experimental limits",
         "Task 3 retains SDK 1.18.4, mode-0 buffered joint blends, a separately audited approach, "
         "265 preloaded commands, exact identity/frame/limit checks, matching native review and "
         "typed operator confirmation. Firmware below 1.5.20 is rejected. Only the final target "
         "settles; the owned queue is resumed once. Runtime faults, path departure, queue loss "
         "and standstill trigger rejection/stop. No physical operation was performed during this work.\n\n"
         "The 5 November high_open experiment was preliminary: 29.609 s total, including 7.187 s "
         "approach and 22.422 s swing, with ten intermediate stops. It does not validate the selected "
         "outward swing or the current continuous executor.\n\n"
         "Task 4 now generates 201+ distributed poses from the CURRENT selected swing. Built-in "
         "controller IK is read-only, with explicit connection and measured configuration. Each "
         "valid returned joint vector is reconstructed with nominal DH: position residual and "
         "SO(3) logarithm orientation residual are reported with missing/failed poses and branch jumps. "
         "Active TCP (previously zero) is mapped separately from the 81.1 mm virtual tool. "
         "Differences include DH/XML geometry, frame calibration, solver behaviour and sampling.\n\n"
         "CURRENT-SWING IK, native Studio trace and DEFINITIVE PHYSICAL SWING: PENDING. "
         "The laboratory guide specifies supervised commissioning, final feedback/video collection "
         "and offline time/geometry/fluidity comparisons. Historical SIMULATION_ONLY IK data "
         "tests the analysis implementation and is not manufacturer IK evidence.\n\n"
         "Reproduction: Python 3.12; golf.py fk / simulate / ik / robot. Checks and current equivalence "
         "results are in docs/VERIFICATION.md and experiments/simulation/equivalence.json. "
         "Primary sources: UFACTORY Studio manual (live control, motion modes/states), inspected "
         "xArm Python SDK 1.18.4 source, and licensed MuJoCo Menagerie model; links in main.tex "
         "and docs/physical_lab/. The full research snapshot is preserved in lab2/full-research.", None)
    ]
    for number, (title, text, figure) in enumerate(pages, 1):
        page = pdf.new_page(width=595, height=842)
        page.insert_text((40, 45), title, fontsize=13, fontname="hebo")
        bottom = 205 if figure else 765
        spare = page.insert_textbox(fitz.Rect(40, 70, 555, bottom), text, fontsize=9.5, lineheight=1.3)
        if spare < 0:
            raise ValueError("Report text does not fit page " + str(number))
        if figure:
            page.insert_image(fitz.Rect(35, 220, 560, 785), filename=str(figures / figure), keep_proportion=True)
        page.insert_text((40, 818), f"IST Robotics | selected simulation; physical final pending | {number}/{len(pages)}", fontsize=8)
    pdf.set_metadata(dict(title="IST Robotics Lab 2 - selected Lite 6 golf swing", author="Robotics Lab project"))
    pdf.save(LAB / "report/academic.pdf", garbage=4, deflate=True, use_objstms=1)
    pdf.close()


if __name__ == "__main__":
    main()
