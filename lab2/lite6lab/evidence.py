"""Read the historical report evidence directly from its ZIP; never extract it."""
import hashlib
import io
import json
from pathlib import Path
import zipfile

import numpy as np

LAB = Path(__file__).resolve().parents[1]
BUNDLE = LAB/'report.zip'


def read_bytes(name):
    with zipfile.ZipFile(BUNDLE) as bundle:
        expected = json.loads(bundle.read('manifest.json'))['files'][name]
        value = bundle.read(name)
    if hashlib.sha256(value).hexdigest() != expected:
        raise ValueError('Report evidence integrity check failed: '+name)
    return value


def read_json(name):
    return json.loads(read_bytes(name))


def load_final():
    """Original high_open reference for baseline comparisons and commissioning."""
    from .arm_swing import load_swing
    from .trajectory import JointPlan
    swing = load_swing(read_json('results/final/parameters.json'))
    with np.load(io.BytesIO(read_bytes('results/final/joint_plan.npz'))) as arrays:
        plan = JointPlan(arrays['t'], arrays['q'])
    return swing, plan


def verify_bundle():
    expected = (LAB/'report.zip.sha256').read_text().split()[0]
    if hashlib.sha256(BUNDLE.read_bytes()).hexdigest() != expected:
        raise ValueError('Report ZIP differs from its published checksum')
    with zipfile.ZipFile(BUNDLE) as bundle:
        manifest = json.loads(bundle.read('manifest.json'))
        assert bundle.testzip() is None
        for name, expected in manifest['files'].items():
            assert hashlib.sha256(bundle.read(name)).hexdigest() == expected, name
    return len(manifest['files'])
