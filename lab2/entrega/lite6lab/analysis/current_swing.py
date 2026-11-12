r"""
Current selected-swing IK requests and independent frame reconstruction.

Notas de leitura (PT)
Prepara e valida exclusivamente as poses do swing atualmente selecionado. Separa o TCP ativo do
controlador do ponto virtual do modelo a 81,1 mm da flange. A geometria escolhida mantém-se,
mesmo quando o TCP ativo é zero; os offsets do controlador não são alterados.
"""
from pathlib import Path
import numpy as np

from ..io import write_new
from ..robot.selected_swing import selected_reference


def selected_requests(count=201, active_tcp=None):
    r"""
    Sample the CURRENT selected tool path; never read historical pose requests.

    Notas de leitura (PT)
    Gera pedidos da curva selecionada, incluindo fases e 201 instantes uniformes por defeito
    (count permite 101..10001). Calcula separadamente a pose do TCP ativo e a pose original da
    ferramenta virtual; com TCP ativo zero, os pedidos correspondem à flange.
    """
    from ..core.kinematics import Kinematics, transform, validate_transform
    reference, identity = selected_reference()
    _, curve = reference
    if not isinstance(count, int) or not 101 <= count <= 10001:
        raise ValueError("Use 101..10001 uniformly distributed IK samples")
    times = np.unique(np.r_[np.linspace(0, curve.duration, count), curve.times])
    kin = Kinematics("mjcf")
    tool = transform(p=[0, 0, .0811])
    active = tool if active_tcp is None else validate_transform(active_tcp)
    return dict(schema_version=1, source="REFERENCE_POSES_ONLY", units="m,rad,s", frame="world",
                reference=identity, duration_s=curve.duration,
                T_flange_tcp_simulation=tool.tolist(), T_flange_tcp_active=active.tolist(),
                pose_model="Independent pinned-MJCF FK of the selected joint reference",
                samples=[dict(index=i, t_s=float(t),
                              T_world_tcp=(kin.fk(curve.at(t), False) @ active).tolist(),
                              T_world_tool_model=kin.fk(curve.at(t)).tolist())
                         for i, t in enumerate(times)])


def verify_selected_record(record):
    r"""
    Reject stale requests or data relabelled as the current reference.

    Notas de leitura (PT)
    Confirma hash da seleção, cobertura temporal, TCP medido e cada pose pedida. Impede
    reutilizar ou reetiquetar dados de high_open como medição do swing atual.
    """
    from ..analysis.task4 import validate_requests
    from ..core.kinematics import Kinematics, validate_transform
    (swing, curve), identity = selected_reference()
    requests = record["requests"]
    if any(requests.get("reference", {}).get(key) != identity[key]
           for key in ("reference_sha256", "trajectory_manifest_sha256")):
        raise ValueError("IK record does not identify the CURRENT selected trajectory")
    samples = validate_requests(requests)
    t = np.array([s["t_s"] for s in samples])
    if abs(t[0]) > 1e-10 or abs(t[-1] - curve.duration) > 1e-10 or np.diff(t).max() > curve.duration / 100 + 1e-10:
        raise ValueError("IK requests must cover the full current trajectory with at least 101 distributed poses")
    kin = Kinematics("mjcf")
    active = validate_transform(requests["T_flange_tcp_active"])
    if not np.allclose(active, record["configuration"]["T_flange_tcp"], atol=1e-12, rtol=0):
        raise ValueError("IK request TCP differs from the measured acquisition configuration")
    for row in samples:
        q = curve.at(row["t_s"])
        if (not np.allclose(row["T_world_tcp"], kin.fk(q, False) @ active, atol=1e-12, rtol=0)
                or not np.allclose(row["T_world_tool_model"], kin.fk(q), atol=1e-12, rtol=0)):
            raise ValueError("IK target differs from the selected Cartesian pose")
    return identity


def export_current_analysis(record, output):
    r"""
    Retain the established DH analysis and also reconstruct the virtual tool.

    Notas de leitura (PT)
    Executa a análise DH já verificada e acrescenta a reconstrução do ponto virtual de 81,1 mm.
    Guarda estatísticas separadas, para que uma diferença de TCP não seja interpretada
    automaticamente como erro do IK.
    """
    from ..analysis.task4 import analyze, export_analysis
    from ..core.kinematics import Kinematics, pose_error, transform
    from ..core.validation import summary
    identity = verify_selected_record(record)
    result = export_analysis(record, output)
    analysis = analyze(record)
    wanted = {s["index"]: np.asarray(s["T_world_tool_model"]) for s in record["requests"]["samples"]}
    base = np.asarray(record["configuration"]["T_world_base"])
    kin = Kinematics("nominal")
    tool = transform(p=[0, 0, .0811])
    errors = [pose_error(base @ kin.fk(r["q_rad"], False) @ tool, wanted[r["index"]])
              for r in analysis["rows"]]
    tool_result = dict(reference=identity, source=record["source"],
                       scope="Independent nominal-DH reconstruction of the selected 81.1 mm model tool site",
                       requested=analysis["requested_count"], reconstructed=len(errors),
                       failed=analysis["failed"], missing=analysis["missing_indices"],
                       branch_jump_indices=analysis["branch_jump_indices"])
    if errors:
        errors = np.asarray(errors)
        tool_result.update(position_error_m=summary(np.linalg.norm(errors[:, :3], axis=1)),
                           orientation_error_rad=summary(np.linalg.norm(errors[:, 3:], axis=1)))
    write_new(Path(output) / "selected_tool_analysis.json", tool_result)
    return result
