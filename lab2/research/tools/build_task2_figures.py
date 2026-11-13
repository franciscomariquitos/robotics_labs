"""Figures for Task 2, evaluated offline from the selected trajectory and saved runs.

No robot connection or new dynamics integration is performed. Derivative values
from real measurements are explicitly identified as host-sampled estimates.
"""
import hashlib
import argparse
import json
from pathlib import Path
import sys

import matplotlib
# Select the backend before importing pyplot. Batch generation stays headless;
# interactive mode uses a local desktop window with Matplotlib's save toolbar.
PARSER = argparse.ArgumentParser(description=__doc__)
PARSER.add_argument('--interactive', action='store_true',
                    help='Open figures 01 and 02; rotate 01 with the mouse and press s to export a custom view')
PARSER.add_argument('--elev', type=float, default=23., help='Initial 3D elevation in degrees')
PARSER.add_argument('--azim', type=float, default=-57., help='Initial 3D azimuth in degrees')
ARGS = PARSER.parse_args() if __name__ == '__main__' else PARSER.parse_args([])
matplotlib.use("TkAgg" if ARGS.interactive else "Agg")
if ARGS.interactive:
    # Reserve plain s for our PDF/PNG export; Ctrl+S keeps the standard dialog.
    matplotlib.rcParams['keymap.save'] = ['ctrl+s']
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button
from matplotlib.collections import LineCollection
from mpl_toolkits.mplot3d.art3d import Line3DCollection
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from PIL import Image, ImageDraw, ImageFont

LAB = Path(__file__).resolve().parents[2] / "entrega"
sys.path.insert(0, str(LAB))
from lite6lab.core.kinematics import Kinematics, LIMITS
from lite6lab.robot.prepared_swing import load
from lite6lab.robot.continuous_swing import project_trace
from lite6lab.simulation.simulation import make_model, set_configuration, CollisionAudit


def enable_interactive_export(fig, name, out):
    """Keep the chosen camera and export a separate report image on key s."""
    spatial = [a for a in fig.axes if hasattr(a, 'elev')]
    if spatial:
        ax = spatial[0]
        def rotate_mode(event=None):
            toolbar = fig.canvas.manager.toolbar
            mode = ax.get_navigate_mode()
            if mode == 'PAN':
                toolbar.pan()
            elif mode == 'ZOOM':
                toolbar.zoom()
            ax.mouse_init(rotate_btn=[1, 3], pan_btn=2, zoom_btn=[])
        rotate_mode()
        # Explicit angles remain usable even if the toolbar captures mouse
        # drags. Keep controls in a separate window so exports stay clean.
        controls = plt.figure(figsize=(6.4, 2.5))
        controls.canvas.manager.set_window_title('Camera 3D - change the viewing angle here')
        azimuth = Slider(controls.add_axes([.19, .64, .73, .10]), 'Azimuth', -180, 180, valinit=ax.azim)
        elevation = Slider(controls.add_axes([.19, .39, .73, .10]), 'Elevation', -90, 90, valinit=ax.elev)
        rotate = Button(controls.add_axes([.29, .08, .48, .16]), 'Enable mouse rotation')
        def change_angle(value):
            ax.view_init(elev=elevation.val, azim=azimuth.val, roll=0)
            fig.canvas.draw_idle()
        azimuth.on_changed(change_angle)
        elevation.on_changed(change_angle)
        rotate.on_clicked(rotate_mode)
        controls._camera_widgets = (azimuth, elevation, rotate)
    fig.canvas.manager.set_window_title(name + ' | mouse: rotate/pan/zoom | s: export custom PDF + PNG')
    def export_view(event):
        if event.key != 's':
            return
        target = out / (name + '-custom')
        for extension in ('png', 'pdf'):
            fig.savefig(target.with_suffix('.' + extension), dpi=220)
        camera = [dict(elev=float(a.elev), azim=float(a.azim), roll=float(a.roll),
                       xlim=list(a.get_xlim()), ylim=list(a.get_ylim()), zlim=list(a.get_zlim()))
                  for a in fig.axes if hasattr(a, 'elev')]
        if camera:
            target.with_suffix('.json').write_text(json.dumps(camera, indent=2)+'\n', encoding='utf-8')
        print('Saved: ' + str(target) + '.pdf / .png', flush=True)
    fig.canvas.mpl_connect('key_press_event', export_view)


def main():
    out = LAB / "report/Images"
    out.mkdir(parents=True, exist_ok=True)
    swing, curve, _ = load(LAB / "trajectories/selected")
    strike_dir = LAB / "results/analysis/20261112-central-strike"
    strike = json.loads((strike_dir / "summary.json").read_bytes())
    dynamics = np.load(strike_dir / "reference-dynamics.npz")
    swing.ball = np.array(strike["ball_center_m"])
    def ball_at(t):
        return np.array([np.interp(t, dynamics["t_s"], dynamics["ball_xyz_m"][:, j]) for j in range(3)])
    times = np.unique(np.r_[np.linspace(0, curve.duration, 401 if ARGS.interactive else 1601), curve.times])
    q, qd = [curve.at(times, order) for order in (0, 1)]
    qdd = None if ARGS.interactive else curve.at(times, 2)
    flange = Kinematics("mjcf", tcp_offset=[0, 0, 0])
    gripper = Kinematics("mjcf")
    transforms = np.array([gripper.fk(row) for row in q])
    positions = transforms[:, :3, 3]
    active_positions = np.array([flange.fk(row)[:3, 3] for row in q])
    speed = np.array([np.linalg.norm(flange.jacobian(a)[:3] @ b) for a, b in zip(q, qd)])
    tip_speed = np.array([np.linalg.norm(gripper.jacobian(a)[:3] @ b) for a, b in zip(q, qd)])
    angular_speed = np.array([np.linalg.norm(gripper.jacobian(a)[3:] @ b) for a, b in zip(q, qd)])
    quaternion = Rotation.from_matrix(transforms[:, :3, :3]).as_quat()
    for i in range(1, len(quaternion)):
        if quaternion[i-1] @ quaternion[i] < 0:
            quaternion[i] *= -1
    top = float(curve.clock(curve.path.times[curve.path.phase_indices["top"]]) - curve.origin)
    passage = strike["reference"]["first_contact_s"]
    mid = (top + passage) / 2
    key_times = [0., top, mid, passage, curve.duration]
    key_names = ["Address", "Top", "Downswing", "Passage", "Finish"]

    def save(fig, name):
        if ARGS.interactive:
            enable_interactive_export(fig, name, out)
            return
        for extension in ("png", "pdf"):
            fig.savefig(out / (name + "." + extension), dpi=180)
        plt.close(fig)

    # The colored line and moving tool axes show both position and orientation.
    fig = plt.figure(figsize=(12, 8), layout="constrained")
    ax = fig.add_subplot(projection="3d")
    segments = np.stack([positions[:-1], positions[1:]], axis=1) * 1000
    collection = Line3DCollection(segments, cmap="viridis", linewidth=2.6)
    collection.set_array(100 * tip_speed[:-1])
    ax.add_collection3d(collection)
    fig.colorbar(collection, ax=ax, shrink=.65, label="Gripper reference-point speed (cm/s)")
    ax.scatter(*(swing.ball * 1000), color="orange", s=65, label="Initial ball position on tee")
    for t, label in zip(key_times, key_names):
        transform = gripper.fk(curve.at(t)); p = transform[:3, 3] * 1000
        ax.scatter(*p, color="black", s=18)
        offset = np.array([0., 0., -25. if label == "Address" else 20. if label == "Passage" else 0.])
        ax.text(*(p + offset), " " + label, fontsize=8)
        for j, color in enumerate(["#c83737", "#32804a", "#365cad"]):
            direction = transform[:3, j] * 35
            ax.quiver(*p, *direction, color=color, arrow_length_ratio=.2)
    all_p = np.vstack([positions * 1000, swing.ball * 1000])
    ax.auto_scale_xyz(all_p[:, 0], all_p[:, 1], all_p[:, 2])
    span = np.ptp(all_p, axis=0); ax.set_box_aspect(np.maximum(span, 1))
    ax.set(xlabel="x (mm)", ylabel="y (mm)", zlabel="z (mm)",
           title="Swing signature: trajectory, speed and gripper orientation")
    ax.view_init(elev=ARGS.elev, azim=ARGS.azim); ax.legend(loc="upper left")
    save(fig, "01-trajectory-orientation")

    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True, layout="constrained")
    for j, label in enumerate("xyz"):
        axes[0].plot(times, positions[:, j] * 1000, label=label + " gripper point")
        axes[0].plot(times, active_positions[:, j] * 1000, ls=":", alpha=.55)
    axes[0].set_ylabel("Position (mm)"); axes[0].legend(ncol=3)
    for j, label in enumerate(["qx", "qy", "qz", "qw"]):
        axes[1].plot(times, quaternion[:, j], label=label)
    axes[1].set_ylabel("Continuous-sign quaternion"); axes[1].legend(ncol=4)
    axes[2].plot(times, angular_speed, label="Angular speed norm")
    axes[2].set(xlabel="Analytical reference time (s)", ylabel="Angular speed (rad/s)")
    for ax in axes:
        ax.axvspan(top, passage, color="green", alpha=.1); ax.grid(alpha=.25)
    fig.suptitle("Selected swing: position and orientation functions")
    save(fig, "02-pose-versus-time")

    if ARGS.interactive:
        print('Rotate figure 01 with the mouse. Press s in either window to export its current view. '
              'Custom files are saved under ' + str(out), flush=True)
        plt.show()
        return

    fig, axes = plt.subplots(3, 1, figsize=(12, 10), sharex=True, layout="constrained")
    for j in range(6):
        axes[0].plot(times, np.rad2deg(q[:, j]), label=f"J{j+1}")
        axes[1].plot(times, np.rad2deg(qd[:, j]), label=f"J{j+1}")
    axes[0].set_ylabel("Joint position (degrees)"); axes[0].legend(ncol=6)
    axes[1].axhline(180, color="red", ls="--"); axes[1].axhline(-180, color="red", ls="--")
    axes[1].set_ylabel("Joint speed (degrees/s)")
    axes[2].plot(times, speed * 100, label="Active controller TCP (zero offset)")
    axes[2].plot(times, tip_speed * 100, label="Virtual gripper point (+81.1 mm)")
    axes[2].axhline(50, color="red", ls="--", label="50 cm/s reference ceiling")
    axes[2].set(xlabel="Analytical reference time (s)", ylabel="Linear speed (cm/s)"); axes[2].legend()
    for ax in axes:
        ax.axvspan(top, passage, color="green", alpha=.1); ax.grid(alpha=.25)
    fig.suptitle("Analytical feasibility: joint motion and Cartesian speeds")
    save(fig, "03-joints-and-speed-limits")

    # Audit a static-geometry copy, with the ball repositioned from dynamics.
    import xml.etree.ElementTree as ET
    scene = ET.parse(strike_dir / "scene.xml").getroot()
    world = scene.find("worldbody")
    ball_body = world.find("body[@name='dynamic_ball']")
    sphere = ball_body.find("geom")
    sphere.set("pos", " ".join(map(str, swing.ball)))
    sphere.attrib.pop("mass", None)
    world.remove(ball_body); world.append(sphere)
    compiler = scene.find("compiler")
    compiler.set("meshdir", str((strike_dir / compiler.get("meshdir")).resolve()))
    model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"))
    data = mujoco.MjData(model); audit = CollisionAudit(model)
    ball_id = model.geom("ball_reference").id
    for name in ("gripper_lite_body_c", "gripper_left_finger", "gripper_right_finger"):
        audit.allowed.add(frozenset((ball_id, model.geom(name).id)))
    clearance_times = np.unique(np.r_[np.linspace(0, curve.duration, 837), key_times])
    categories, pairs, contacts = [], [], []
    for t in clearance_times:
        model.geom_pos[ball_id] = ball_at(t)
        set_configuration(model, data, curve.at(t))
        _, pair, bad, _ = audit.measure(data, details=True)
        distances = dict(self=.5, ball=.5, environment=.5)
        for a, b in audit.pairs:
            names = [model.geom(a).name, model.geom(b).name]
            category = "ball" if "ball_reference" in names else "environment" if any(n in ("table", "floor") or n.startswith("tee_") for n in names) else "self"
            distances[category] = min(distances[category], mujoco.mj_geomDistance(model, data, a, b, .5, None))
        categories.append([distances[key] for key in ("self", "ball", "environment")])
        pairs.append(pair); contacts.extend(bad)
    categories = np.array(categories)
    margin = np.minimum(q - LIMITS[:, 0], LIMITS[:, 1] - q)
    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True, layout="constrained")
    for j, label in enumerate(["Self clearance", "Ball gap (intended contact)", "Table/floor/tee clearance"]):
        axes[0].plot(clearance_times, categories[:, j] * 1000, label=label)
    axes[0].axhline(0, color="red", ls="--", label="Contact boundary; gripper-ball touch intended")
    axes[0].set_ylabel("Nominal geometry distance (mm)"); axes[0].legend(ncol=2)
    for j in range(6):
        axes[1].plot(times, np.rad2deg(margin[:, j]), label=f"J{j+1}")
    axes[1].set(xlabel="Analytical reference time (s)", ylabel="Distance to nearest joint limit (degrees)")
    axes[1].legend(ncol=6)
    for ax in axes:
        ax.axvspan(top, passage, color="green", alpha=.1); ax.grid(alpha=.25)
    fig.suptitle("Sampled geometry with dynamic ball: intended contact and other margins")
    save(fig, "04-clearance-and-joint-margins")

    # Phase alignment compares the same motion locations despite different clocks.
    plan = json.loads((LAB / "trajectories/selected/native-plan.json").read_bytes())
    sim_path = LAB / "results/physical/workflow/candidato-sim-20261112-160027-489.json"
    sim = json.loads(sim_path.read_bytes())
    real_path = LAB / "results/physical/workflow/candidato-real-20261112-160404-610.jsonl"
    real_rows = [json.loads(x) for x in real_path.read_text().splitlines()]
    real = [x for x in real_rows if x["outcome"] == "continuous_feedback"]
    assert sim["command_sha256"] == plan["command_sha256"]
    points = np.array([plan["address_rad"], *[x["target_rad"] for x in plan["commands"]]])
    source = [0., *[x["original_source_s"] for x in plan["commands"]]]
    def phase(q):
        _, progress = project_trace(q, points)
        return np.interp(progress, np.linspace(0, 1, len(points)), source) / curve.path.duration
    sq, sv = np.array(sim["q_rad"]), np.array(sim["target_qd_rad_s"])
    ss = np.array([np.linalg.norm(flange.jacobian(a)[:3] @ b) for a, b in zip(sq, sv)])
    rt = np.array([x["swing_time_s"] for x in real]); rq = np.array([x["q_measured_rad"] for x in real])
    rqd = np.diff(rq, axis=0) / np.diff(rt)[:, None]
    rs = np.array([np.linalg.norm(flange.jacobian(a)[:3] @ b) for a, b in zip((rq[1:]+rq[:-1])/2, rqd)])
    fig, ax = plt.subplots(figsize=(12, 5), layout="constrained")
    ax.plot(curve.parameter_at(times)/curve.path.duration, speed*100, label="Analytical reference")
    ax.plot(phase(sq), ss*100, alpha=.65, label="Assigned-controller Sim: raw target velocity")
    ax.plot(phase((rq[1:]+rq[:-1])/2), rs*100, label="Real: derivative of actual joint readings")
    ax.axhline(50, color="red", ls="--", label="Configured 50 cm/s ceiling")
    ax.axvspan(curve.path.times[curve.path.phase_indices["top"]]/curve.path.duration,
               float(curve.parameter_at(passage))/curve.path.duration,
               color="green", alpha=.1)
    ax.set(xlabel="Projected geometric phase (0 to 1)", ylabel="Active TCP speed (cm/s)",
           title="Same command sequence: analytical reference, controller Sim and real run")
    ax.grid(alpha=.25); ax.legend(fontsize=9)
    save(fig, "05-simulation-real-phase-comparison")

    # Five fixed camera views form a storyboard, without simulating new dynamics.
    camera = mujoco.MjvCamera(); camera.lookat[:] = [.03, 0, .40]
    camera.distance, camera.azimuth, camera.elevation = 1.50, 130, -20
    option = mujoco.MjvOption(); option.geomgroup[3] = 0
    sheet = Image.new("RGB", (640*5, 520), "white")
    font = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 23)
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        for j, (t, label) in enumerate(zip(key_times, key_names)):
            model.geom_pos[ball_id] = ball_at(t)
            set_configuration(model, data, curve.at(t))
            renderer.update_scene(data, camera, option)
            sheet.paste(Image.fromarray(renderer.render()), (640*j, 40))
            ImageDraw.Draw(sheet).text((640*j+15, 8), f"{label} | reference t={t:.2f} s", font=font, fill="black")
    sheet.save(out / "06-swing-storyboard.png")

    q_pass = curve.at(passage); p_pass = gripper.fk(q_pass)[:3, 3]
    metrics = dict(reference_duration_s=curve.duration, phase_top_s=top, phase_passage_s=passage,
        ball_m=swing.ball.tolist(), central_strike=strike, gripper_reference_offset_m=[0, 0, .0811], active_tcp_offset_m=[0, 0, 0],
        passage_gripper_position_m=p_pass.tolist(), passage_gripper_minus_ball_m=(p_pass-swing.ball).tolist(),
        max_reference_joint_speed_deg_s=float(np.rad2deg(abs(qd).max())),
        max_reference_joint_acceleration_rad_s2=float(abs(qdd).max()),
        max_reference_active_tcp_speed_m_s=float(speed.max()), max_reference_gripper_speed_m_s=float(tip_speed.max()),
        minimum_joint_margin_deg=float(np.rad2deg(margin.min())),
        joint_ranges_deg=np.rad2deg(LIMITS).tolist(), joint_observed_min_deg=np.rad2deg(q.min(axis=0)).tolist(),
        joint_observed_max_deg=np.rad2deg(q.max(axis=0)).tolist(),
        minimum_self_clearance_mm=float(categories[:,0].min()*1000),
        minimum_ball_clearance_mm=float(categories[:,1].min()*1000),
        minimum_environment_clearance_mm=float(categories[:,2].min()*1000),
        forbidden_contacts=len(contacts), sampled_clearance_configurations=len(clearance_times),
        active_position_min_m=active_positions.min(axis=0).tolist(), active_position_max_m=active_positions.max(axis=0).tolist(),
        virtual_gripper_position_min_m=positions.min(axis=0).tolist(), virtual_gripper_position_max_m=positions.max(axis=0).tolist(),
        reference_samples=len(times), command_sha256=plan["command_sha256"],
        sources={str(p.relative_to(LAB)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [sim_path,real_path,LAB/"trajectories/selected/manifest.json"]},
        scope="Central tee-strike scene. Gripper/ball contact is intentional; ball position is interpolated from model dynamics. Other contacts and joint bounds are audited. Real force or physical ball contact was not measured.")
    # A position-only witness confirms that the fixed ball lies in the model's
    # kinematic workspace. This pose is never executed and is not the swing.
    witness = least_squares(
        lambda a: gripper.fk(np.r_[a, q_pass[3:]])[:3, 3] - swing.ball,
        q_pass[:3], bounds=(LIMITS[:3, 0]+1e-6, LIMITS[:3, 1]-1e-6),
        xtol=1e-13, gtol=1e-13, ftol=1e-13, max_nfev=200)
    witness_q = np.r_[witness.x, q_pass[3:]]
    witness_error = np.linalg.norm(gripper.fk(witness_q)[:3, 3] - swing.ball)
    assert witness_error < 1e-8
    metrics["ball_reachability_witness"] = dict(q_deg=np.rad2deg(witness_q).tolist(),
        position_error_m=float(witness_error),
        scope="Offline position-only numerical reachability witness; not controller built-in IK or an executed pose.")
    metrics["phase_keyframes"] = [dict(name=name, reference_time_s=t,
        joints_deg=np.rad2deg(curve.at(t)).tolist(), gripper_position_m=gripper.fk(curve.at(t))[:3, 3].tolist())
        for name, t in [("address", 0.), ("top", top), ("passage", passage), ("finish", curve.duration)]]
    assert metrics["max_reference_joint_speed_deg_s"] < 180
    assert metrics["max_reference_active_tcp_speed_m_s"] < .5
    assert metrics["max_reference_gripper_speed_m_s"] < .5
    assert metrics["minimum_joint_margin_deg"] > 0 and not contacts
    (LAB/"report/task2_metrics.json").write_text(json.dumps(metrics,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(metrics,indent=2), flush=True)


if __name__ == "__main__":
    main()
