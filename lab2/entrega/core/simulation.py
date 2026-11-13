"""MuJoCo scene construction and sampled geometry checks. Model results are separate from physical measurements."""

from core.kinematics import Kinematics, LIMITS, MODEL
from dataclasses import dataclass
import itertools
import mujoco
import numpy as np
import xml.etree.ElementTree as ET

SPEED = 0.6457718014717102
ACCELERATION = 1.0
PREVIEW_TCP_SPEED = 0.25
JERK = 6.0
MODEL_ACCELERATION = 3.0
FINGERS = np.array([-0.006, 0.006])
CLEARANCE = 0.005


@dataclass(frozen=True)
class PreviewLimits:
    """Explicit offline study limits; never update controller configuration."""

    joint_speed: float = SPEED
    tcp_speed: float = PREVIEW_TCP_SPEED
    acceleration: float = ACCELERATION
    jerk: float = JERK
    model_acceleration: float = MODEL_ACCELERATION

    def __post_init__(self):
        if not np.isfinite(list(vars(self).values())).all() or min(vars(self).values()) <= 0:
            raise ValueError("Preview limits must be finite and positive")


def audit_reference(plan, ball, period=0.01, limits=None):
    limits = limits or PreviewLimits()
    times = np.unique(
        np.r_[np.linspace(0, plan.duration, int(np.ceil(plan.duration / period)) + 1), plan.times]
    )
    q = plan.at(times)
    qd, qdd, qddd = (plan.at(times, i) for i in (1, 2, 3))
    model = make_model(ball)
    data = mujoco.MjData(model)
    audit = CollisionAudit(model)
    kin = Kinematics("mjcf")
    gap, contacts, tcp = (0.5, 0, 0.0)
    for qi, vi in zip(q, qd):
        set_configuration(model, data, qi)
        distance, _, bad = audit.measure(data)
        gap, contacts = (min(gap, distance), contacts + len(bad))
        tcp = max(tcp, float(np.linalg.norm(kin.jacobian(qi)[:3] @ vi)))
    margin = float(np.minimum(q - LIMITS[:, 0], LIMITS[:, 1] - q).min())
    metrics = dict(
        max_joint_speed_rad_s=float(abs(qd).max()),
        max_joint_acceleration_rad_s2=float(abs(qdd).max()),
        max_joint_jerk_rad_s3=float(abs(qddd).max()),
        max_tcp_speed_m_s=tcp,
        minimum_clearance_m=float(gap),
        joint_margin_rad=margin,
        forbidden_contacts=contacts,
        samples=len(times),
    )
    failures = []
    for field, cap in [
        ("max_joint_speed_rad_s", limits.joint_speed),
        ("max_joint_acceleration_rad_s2", limits.acceleration),
        ("max_joint_jerk_rad_s3", limits.jerk),
        ("max_tcp_speed_m_s", limits.tcp_speed),
    ]:
        if metrics[field] > cap + 1e-08:
            failures.append(field)
    if gap < 0.008 or contacts:
        failures.append("collision_clearance")
    if margin < np.deg2rad(5):
        failures.append("joint_margin")
    metrics.update(passed=not failures, failures=failures)
    return metrics


def make_model(ball=(0.28, 0, 0.17), timestep=0.002):
    root = ET.parse(MODEL).getroot()
    root.find("compiler").set("meshdir", str(MODEL.parent / "assets"))
    root.find("option").set("timestep", str(timestep))
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="960", offheight="720", azimuth="130", elevation="-20")
    ET.SubElement(visual, "headlight", ambient=".45 .45 .45", diffuse=".65 .65 .65")
    asset = root.find("asset")
    ET.SubElement(
        asset,
        "texture",
        name="grid",
        type="2d",
        builtin="checker",
        width="256",
        height="256",
        rgb1=".18 .23 .29",
        rgb2=".23 .29 .35",
    )
    ET.SubElement(
        asset, "material", name="ground", texture="grid", texrepeat="8 8", texuniform="true"
    )
    w = root.find("worldbody")
    ET.SubElement(w, "light", pos="0 -1 2", dir="0 0 -1", directional="true")
    ET.SubElement(
        w,
        "geom",
        name="table",
        type="box",
        pos="0 0 -.025",
        size=".65 .65 .025",
        rgba=".35 .4 .45 1",
        material="ground",
    )
    ET.SubElement(
        w,
        "geom",
        name="floor",
        type="plane",
        pos="0 0 -.70",
        size="1.5 1.5 .01",
        rgba=".13 .16 .20 1",
    )
    ET.SubElement(
        w,
        "geom",
        name="ball_reference",
        type="sphere",
        pos=" ".join(map(str, ball)),
        size=".02135",
        rgba=".9 .73 .15 1",
    )
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class CollisionAudit:
    """Check every relevant collision geom pair, including MuJoCo-filtered pairs.

    Exempt only same rigid cluster, directly neighbouring kinematic clusters,
    base/table mounting interface and environment/environment pairs. Welded
    gripper body belongs to link6's cluster. Finger/finger remains checked.
    Exemptions are enumerated in policy(), not silently discarded."""

    def __init__(self, m):
        self.m = m
        self.geoms = [i for i in range(m.ngeom) if m.geom_contype[i] or m.geom_conaffinity[i]]

        def cluster(b):
            while b and m.body_jntnum[b] == 0:
                b = int(m.body_parentid[b])
            return b

        base = m.body("link_base").id

        def grouping(g):
            b = int(m.geom_bodyid[g])
            if b == 0:
                return ("env", g)
            if b == base:
                return ("robot", base)
            c = cluster(b)
            return ("robot", c)

        groups = {g: grouping(g) for g in self.geoms}
        self.pairs = []
        self.exempt = []
        for a, b in itertools.combinations(self.geoms, 2):
            ga, gb = (groups[a], groups[b])
            reason = None
            if ga[0] == gb[0] == "env":
                reason = "fixed environment pair"
            elif ga == gb:
                reason = "same rigid cluster"
            elif (
                m.geom(a).name == "table"
                and gb == ("robot", base)
                or (m.geom(b).name == "table" and ga == ("robot", base))
            ):
                reason = "base mounting interface"
            elif ga[0] == gb[0] == "robot":
                names = frozenset((m.geom(a).name, m.geom(b).name))
                links = ["link_base_c"] + [f"link{i}_c" for i in range(1, 7)]
                direct = {frozenset((links[i], links[i + 1])) for i in range(6)}
                direct.update(
                    (
                        frozenset(("gripper_lite_body_c", f))
                        for f in ["gripper_left_finger", "gripper_right_finger"]
                    )
                )
                if names in direct:
                    reason = "direct mechanical joint interface"
            if reason:
                self.exempt.append((a, b, reason))
            else:
                self.pairs.append((a, b))
        self.allowed = {frozenset((a, b)) for a, b, _ in self.exempt}

    def name(self, g):
        return self.m.geom(g).name or f"geom_{g}"

    def policy(self):
        return {
            "margin_m": CLEARANCE,
            "forbidden_pairs": [[self.name(a), self.name(b)] for a, b in self.pairs],
            "exemptions": [[self.name(a), self.name(b), r] for a, b, r in self.exempt],
            "method": "mj_geomDistance, all forbidden collision geoms; finite samples, not a swept-volume proof",
        }

    def measure(self, d, details=False):
        best = 0.5
        pair = None
        categories = {"self": 0.5, "ball": 0.5, "environment": 0.5}
        for a, b in self.pairs:
            dist = mujoco.mj_geomDistance(self.m, d, a, b, 0.5, None)
            names = [self.name(a), self.name(b)]
            category = (
                "ball"
                if "ball_reference" in names
                else "environment" if any((n in ("table", "floor") for n in names)) else "self"
            )
            categories[category] = min(categories[category], float(dist))
            if dist < best:
                best = float(dist)
                pair = names
        bad = []
        for c in d.contact:
            a, b = (int(c.geom1), int(c.geom2))
            if frozenset((a, b)) not in self.allowed:
                bad.append([self.name(a), self.name(b), float(c.dist)])
        return (best, pair, bad, categories) if details else (best, pair, bad)


def set_configuration(m, d, q):
    mujoco.mj_resetData(m, d)
    d.qpos[:6] = q
    d.qpos[6:8] = FINGERS
    d.ctrl[:6] = q
    d.ctrl[6] = 0.0
    mujoco.mj_forward(m, d)
