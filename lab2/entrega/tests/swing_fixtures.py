r"""
Fixed legacy presets for clock/curve unit tests, independent of live tuning.

Notas de leitura (PT)
Testes offline de swing fixtures. As fixtures usam identificadores sintéticos e os testes de
segurança verificam rejeições antes de qualquer operação real. Cada cenário documenta as
asserções que tornam uma regressão observável.
"""
import json
from pathlib import Path


def legacy_curved_config():
    r"""
    Notas de leitura (PT)
    Carrega o preset histórico usado para comparar curvas de final. Mantém os fixtures fora da
    seleção aprovada e evita dependência do diretório de trabalho. Neste ficheiro a
    implementação é uma fixture de teste, não uma chamada física.
    """
    lab = Path(__file__).resolve().parents[1]
    c = json.loads((lab/'tests/fixtures/swing_open_fast.json').read_text())
    c.update(duration_s=15.15,
        continuous_finish=dict(finish_deg=[208., -55., -55., 130.], base_delta_deg=18.,
            shoulder_delta_deg=-8., start_s=14.9, roll_bridge_deg=102., roll_bridge_speed_deg_s=4.),
        transition_bridge=dict(start_s=13., end_s=19., ball_velocity=[-.006, .09, 0.],
            ball_acceleration=[0., 0., .035]),
        clock=dict(core_start_s=9.8, core_end_s=22.5, blend_s=1.5,
            outside_pace=.094, settling_pace=[22.5, .11, 1.]),
        coordinated_roll=dict(passage_speed_deg_s=240./15.15),
        curved_finish=dict(start_s=22., peak_s=24.2, peak_deg=200., return_deg=8.,
            peak_acceleration_deg_s2=-16., other_delta_deg=[2., 1., 0., 0., .5, 0.]))
    return c
