"""Predict gripper/ball contact in a separate scene using the saved swing.

This is geometric replay. The ball and tee are fixed; ball-flight dynamics,
impact force and any physical ball strike are outside this experiment.
"""
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.optimize import brentq

LAB = Path(__file__).resolve().parents[2] / "entrega"
sys.path.insert(0, str(LAB))
from lite6lab.robot.experimental_golf import load
from lite6lab.core.kinematics import Kinematics
from lite6lab.simulation.simulation import make_model, set_configuration


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    output = LAB / "results/analysis/20261112-tee-contact"
    output.mkdir(parents=True, exist_ok=False)
    package = LAB / "trajectories/candidato"
    package_hash = digest(package / "manifest.json")
    swing, curve, _ = load(package)
    passage = float(curve.clock(curve.path.times[curve.path.phase_indices["passage"]]) - curve.origin)
    target_time = passage + .15
    model = make_model(swing.ball)
    data = mujoco.MjData(model)
    ball_id = model.geom("ball_reference").id
    gripper_names = ["gripper_lite_body_c", "gripper_left_finger", "gripper_right_finger"]
    grip_ids = [model.geom(name).id for name in gripper_names]
    contact_pose = curve.at(target_time)
    point = Kinematics("mjcf").fk(contact_pose)[:3, 3]
    def target_distance(z):
        model.geom_pos[ball_id] = [point[0], point[1], z]
        set_configuration(model, data, contact_pose)
        return min(mujoco.mj_geomDistance(model, data, ball_id, g, .5, None) for g in grip_ids)
    # A small virtual overlap at the selected later pose ensures a genuine
    # zero crossing before it. The rendered replay stops at first touch.
    z = brentq(lambda z: target_distance(z) + .002, point[2]-.08, point[2]-.01, xtol=1e-11)
    ball_position = np.array([point[0], point[1], z])
    model.geom_pos[ball_id] = ball_position
    scene_path = output / "tee-scene.xml"
    mujoco.mj_saveLastXML(str(scene_path), model)
    root = ET.parse(scene_path).getroot()
    world = root.find("worldbody")
    world.find("geom[@name='ball_reference']").set("pos", " ".join(map(str, ball_position)))
    radius = .02135
    support_height = .04
    tee_top = z - radius
    shaft_top = tee_top - .003
    ET.SubElement(world, "geom", name="tee_support", type="cylinder",
        pos=f"{point[0]} {point[1]} {support_height/2}", size=f".025 {support_height/2}",
        rgba=".32 .22 .12 1")
    ET.SubElement(world, "geom", name="tee_shaft", type="cylinder",
        pos=f"{point[0]} {point[1]} {(support_height+shaft_top)/2}",
        size=f".0018 {(shaft_top-support_height)/2}", rgba=".88 .82 .65 1")
    ET.SubElement(world, "geom", name="tee_cup", type="ellipsoid",
        pos=f"{point[0]} {point[1]} {tee_top-.002}", size=".005 .005 .002",
        rgba=".88 .82 .65 1")
    ET.ElementTree(root).write(scene_path, encoding="unicode")
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    ball_id = model.geom("ball_reference").id
    robot_ids = [g for g in range(model.ngeom) if model.geom_bodyid[g] != 0
                 and (model.geom_contype[g] or model.geom_conaffinity[g])]
    grip_ids = [model.geom(name).id for name in gripper_names]
    tee_ids = [model.geom(name).id for name in ("tee_support", "tee_shaft", "tee_cup")]
    other_ids = [g for g in robot_ids if g not in grip_ids]
    def distances(q):
        set_configuration(model, data, q)
        grip = [(mujoco.mj_geomDistance(model, data, ball_id, g, .5, None), model.geom(g).name) for g in grip_ids]
        minimum, name = min(grip)
        arm_ball = min(mujoco.mj_geomDistance(model, data, ball_id, g, .5, None) for g in other_ids)
        robot_tee = min(mujoco.mj_geomDistance(model, data, a, b, .5, None) for a in robot_ids for b in tee_ids)
        return minimum, arm_ball, robot_tee, name

    times = np.linspace(0., curve.duration, 2001)
    trace = [distances(q) for q in curve.at(times)]
    values = np.array([row[:3] for row in trace])
    crossings = np.flatnonzero(values[:, 0] <= 0)
    assert len(crossings), "No gripper/ball contact"
    index = int(crossings[0]); assert index > 0
    first_contact = brentq(lambda t: distances(curve.at(t))[0], times[index-1], times[index], xtol=1e-10)
    assert values[0, 0] > 0, "Ball already touches at address"
    assert values[:, 1:].min() > 0, "Unintended contact with arm or tee"
    contact_distance, _, _, contact_part = distances(curve.at(first_contact))
    np.savetxt(output / "reference-distances.csv", np.column_stack([times, values]), delimiter=",",
        header="reference_time_s,gripper_ball_signed_distance_m,other_arm_ball_distance_m,robot_tee_distance_m", comments="")
    recorded = []
    for journal in sorted((LAB / "results/physical/workflow").glob("candidato-real-*.jsonl")):
        rows = [json.loads(line) for line in journal.read_text().splitlines()]
        feedback = [row for row in rows if row["outcome"] == "continuous_feedback"]
        assert all(row["joint_quantity"] == "ACTUAL_JOINT_READ_IS_REAL_TRUE" for row in feedback)
        evaluations = [distances(row["q_measured_rad"]) for row in feedback]
        ds = np.array([row[:3] for row in evaluations])
        hits = np.flatnonzero(ds[:, 0] <= 0)
        item = dict(journal=journal.relative_to(LAB).as_posix(), sha256=digest(journal),
            gripper_ball_intersection_predicted=bool(len(hits)), minimum_signed_distance_m=float(ds[:, 0].min()),
            minimum_other_arm_ball_distance_m=float(ds[:, 1].min()), minimum_robot_tee_distance_m=float(ds[:, 2].min()),
            physical_ball_contact_verified=False,
            scope="Nominal-model replay of recorded real joint configurations with a newly placed virtual ball; no physical ball contact measurement.")
        recorded.append(item)

    fig, axes = plt.subplots(2, 1, figsize=(11, 7), layout="constrained")
    for j, label in enumerate(["Gripper / ball", "Other arm / ball", "Robot / tee and support"]):
        axes[0].plot(times, values[:, j]*1000, label=label)
    axes[0].axhline(0, color="red", ls="--"); axes[0].axvline(first_contact, color="black", ls=":")
    axes[0].set(xlabel="Reference time (s)", ylabel="Signed distance (mm)", title="Full fixed-ball geometric replay; negative distance indicates overlap")
    axes[0].legend()
    axes[1].plot(times, values[:, 0]*1000)
    axes[1].set(xlim=(first_contact-.18, first_contact+.14), ylim=(-4, 18),
        xlabel="Reference time (s)", ylabel="Gripper / ball signed distance (mm)", title="First-touch neighbourhood; post-contact ball dynamics are not simulated")
    axes[1].axhline(0, color="red", ls="--"); axes[1].axvline(first_contact, color="black", ls=":")
    for ax in axes: ax.grid(alpha=.25)
    for extension in ("png", "pdf"): fig.savefig(output / ("contact-distances."+extension), dpi=170)
    plt.close(fig)

    camera = mujoco.MjvCamera(); camera.lookat[:] = ball_position + [0., 0., .035]
    camera.distance, camera.azimuth, camera.elevation = .42, 120, -15
    option = mujoco.MjvOption(); option.geomgroup[3] = 0
    font = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 20)
    def render(renderer, t):
        set_configuration(model, data, curve.at(t)); renderer.update_scene(data, camera, option)
        image = Image.new("RGB", (640, 560), "white")
        image.paste(Image.fromarray(renderer.render()), (0, 40))
        draw = ImageDraw.Draw(image)
        draw.text((12, 8), f"MODEL: virtual ball on tee | t={t:.3f} s", font=font, fill="black")
        draw.text((12, 526), "Geometric first touch; physical strike not recorded", font=font, fill="black")
        return image
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        frames = [render(renderer, t) for t in np.linspace(first_contact-.45, first_contact, 36)]
        frames[-1].save(output / "first-contact.png")
        frames[0].save(output / "before-contact.png")
    frames[0].save(output / "approach-first-touch.gif", save_all=True, append_images=frames[1:],
                   duration=[60]*35+[1500], loop=0, disposal=2)
    # Produce a compact clip with an explicit slow-replay label in its metadata.
    import imageio_ffmpeg
    writer = imageio_ffmpeg.write_frames(str(output / "approach-first-touch.mp4"), (640, 560), fps=15,
        codec="libx264", output_params=["-crf", "21", "-preset", "fast"])
    writer.send(None)
    try:
        for image in frames + [frames[-1]]*22: writer.send(np.asarray(image))
    finally: writer.close()
    summary = dict(source="SIMULATION_ONLY_GEOMETRIC_TEE_CONTACT_EXPERIMENT", physical_ball_strike_observed=False,
        trajectory_changed=False, original_ball_m=swing.ball.tolist(), ball_center_m=ball_position.tolist(),
        ball_radius_m=radius, support_height_m=support_height, tee_height_above_support_m=tee_top-support_height,
        total_support_to_ball_bottom_height_m=tee_top, first_reference_contact_s=first_contact,
        contacting_gripper_geometry=contact_part, first_contact_signed_distance_m=contact_distance,
        initial_gripper_ball_clearance_m=float(values[0, 0]),
        minimum_other_arm_ball_clearance_m=float(values[:, 1].min()), minimum_robot_tee_clearance_m=float(values[:, 2].min()),
        full_reference_samples=len(times), fixed_ball_overlap_after_contact_expected=True,
        post_impact_ball_motion_simulated=False, contact_forces_measured=False,
        video_scope="Slow geometric approach replay ending at first touch, then frozen; no ball flight or impact dynamics.",
        recorded_real_joint_replays=recorded,
        provenance=dict(candidate_manifest_sha256=package_hash,
            command_sha256=json.loads((package/"native-plan.json").read_bytes())["command_sha256"]))
    assert digest(package / "manifest.json") == package_hash
    (output / "summary.json").write_text(json.dumps(summary, indent=2)+"\n", encoding="utf-8")
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
