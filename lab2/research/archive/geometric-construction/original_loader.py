r"""
Integrity-checked, user-selected simulation reference for laboratory planning.

Approval refers to the visual motion. It does not qualify hardware execution.
The native adapter reviews the controller's blended interpolation separately.

Notas de leitura (PT)
Carregamento da seleção congelada com verificação de integridade. Valida parâmetros, código
construtor, modelo e evidência antes de reconstruir a curva. Aprovação da simulação não
significa qualificação de execução física.
"""
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from ..paths import LAB

DEFAULT_PROFILE = LAB/'approved/trajectory.json'
MANIFEST = LAB/'approved/manifest.json'


def load_approved(path=DEFAULT_PROFILE):
    r"""
    Reject modified profiles, evidence, models or curve-building code.

    Notas de leitura (PT)
    Verifica parâmetros, evidência, código e modelo contra o manifest e só depois reconstrói a
    curva selecionada. Mantém hardware_qualified falso; a metadata identifica precisamente a
    referência usada pelo plano.
    """
    manifest = json.loads(MANIFEST.read_text(encoding='utf-8'))
    if manifest.get('schema_version') != 1 or manifest.get('source') != 'MUJOCO_SIMULATION_ONLY':
        raise ValueError('Unsupported approved-swing manifest')
    path = Path(path)
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != manifest['files']['approved/trajectory.json']:
        raise ValueError('Trajectory differs from the approved swing; review and validate it first')
    for name, expected in manifest['files'].items():
        target = (LAB/name).resolve()
        if not target.is_relative_to(LAB.resolve()):
            raise ValueError('Approved manifest path leaves Lab 2')
        if not target.is_file() or hashlib.sha256(target.read_bytes()).hexdigest() != expected:
            raise ValueError('Approved-swing integrity check failed: '+name)
    metrics = json.loads((LAB/'approved/simulation_metrics.json').read_text(encoding='utf-8'))
    if not metrics.get('passed') or not metrics['reference']['passed'] or not metrics['simulation']['passed']:
        raise ValueError('Approved simulation evidence did not pass')
    from .swing_profile import build
    plan = build(json.loads(path.read_text(encoding='utf-8-sig')))
    if abs(plan.duration-metrics['simulation']['duration_s']) > 1e-9:
        raise ValueError('Approved reference and recorded simulation durations disagree')
    swing = SimpleNamespace(duration=plan.duration, knots=np.asarray(plan.times),
                            ball=np.asarray(manifest['ball_m'], dtype=float),
                            approach_wrist_first=True)
    metadata = dict(source='APPROVED_SIMULATION_REFERENCE',
                    reference_name=manifest['name'], reference_sha256=digest,
                    reference_duration_s=plan.duration,
                    reference_manifest_sha256=hashlib.sha256(MANIFEST.read_bytes()).hexdigest(),
                    reference_hardware_qualified=False)
    return (swing, plan), metadata
