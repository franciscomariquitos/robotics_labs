"""Reconstruct q_g(s), the geometric component of the selected swing.

The path parameter s is distinct from execution time. The selected time law
is applied by robot.prepared_swing. No previous trajectory or archived movie
is loaded to construct the current motion.
"""
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from ..paths import LAB

DEFAULT_PROFILE = LAB / "trajectories/selected/geometry/parameters.json"
MANIFEST = LAB / "trajectories/selected/geometry/manifest.json"


def load_geometry(path=DEFAULT_PROFILE):
    """Verify construction inputs, then return the path and recorded identity.

    Identity fields retain their recorded values so the existing Sim trace
    and physical journals remain identifiable. They do not select an older
    motion; q_g(s) and the selected time law together define one trajectory.
    """
    manifest = json.loads(MANIFEST.read_bytes())
    if manifest.get("schema_version") != 1 or manifest.get("source") != "SELECTED_SWING_GEOMETRY":
        raise ValueError("Unsupported path-geometry manifest")
    path = Path(path)
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != manifest["files"][manifest["parameter_file"]]:
        raise ValueError("Geometry parameters differ from the selected definition")
    for name, expected in manifest["files"].items():
        target = (LAB / name).resolve()
        if not target.is_relative_to(LAB.resolve()):
            raise ValueError("Geometry manifest path leaves Lab 2")
        if not target.is_file() or hashlib.sha256(target.read_bytes()).hexdigest() != expected:
            raise ValueError("Geometry integrity check failed: " + name)
    identity = dict(manifest["recorded_reference"])
    if identity["reference_sha256"] != digest:
        raise ValueError("Geometry identity differs from the selected parameters")
    from .swing_profile import build
    curve = build(json.loads(path.read_text(encoding="utf-8-sig")))
    if manifest["parameter_domain"] != [0, curve.duration]:
        raise ValueError("Geometry parameter domain differs from its definition")
    # ball_m is a legacy planning marker, retained in the native command digest.
    # The dynamic ball/tee scene is defined independently in the report model.
    native = json.loads((LAB / "trajectories/selected/native-plan.json").read_bytes())
    swing = SimpleNamespace(duration=curve.duration, knots=np.asarray(curve.times),
                            ball=np.asarray(native["ball_m"], dtype=float),
                            approach_wrist_first=True)
    return (swing, curve), identity
