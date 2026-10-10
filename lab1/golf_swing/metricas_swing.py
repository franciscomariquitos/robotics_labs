"""Verificação independente da velocidade física e do raio após o impacto."""

import numpy as np


def avaliar_swing(cinematica, impacto, raio_alvo):
    """Avalia as medições a 2000 Hz; não lê os comandos de velocidade desejada."""
    out = {"descida_progressiva": False, "raio_saida_estavel": False}
    if impacto is None or raio_alvo is None:
        return out
    descida = cinematica[(cinematica[:, 4] == 2) & (cinematica[:, 0] <= impacto + 1e-8)]
    if len(descida) < 2:
        return out
    # Numa inversão 3D, a velocidade total pode atingir o mínimo ligeiramente
    # depois do máximo da altura: o peito também está a rodar. Identificar
    # esse mínimo dentro de UM ciclo do controlador (4 ms), sem procurar
    # mínimos posteriores nem filtrar os dados. O intervalo de inversão fica
    # explicitamente registado; o gráfico conserva todas as amostras.
    topo = int(np.argmax(descida[:, 3]))
    dt = float(cinematica[1, 0] - cinematica[0, 0])
    fim_inversao = min(len(descida), topo + int(round(0.004 / dt)) + 1)
    inicio = topo + int(np.argmin(descida[topo:fim_inversao, 1]))
    out["instante_altura_maxima_descida_s"] = float(descida[topo, 0])
    out["duracao_inversao_apos_topo_s"] = float(descida[inicio, 0] - descida[topo, 0])
    out["reducao_velocidade_inversao_m_s"] = float(descida[topo, 1] - descida[inicio, 1])
    descida = descida[inicio:]
    v = descida[:, 1]
    perda = float(np.max(np.maximum.accumulate(v) - v))
    pico = int(np.argmax(v))
    out.update(
        {
            "inicio_descida_geometrica_s": float(descida[0, 0]),
            "velocidade_taco_pre_impacto_m_s": float(v[-1]),
            "velocidade_taco_max_descida_m_s": float(v[pico]),
            "instante_velocidade_max_descida_s": float(descida[pico, 0]),
            "reducao_max_velocidade_descida_m_s": perda,
            "amostragem_cinematica_s": float(cinematica[1, 0] - cinematica[0, 0]),
            # Tolerância de 2 cm/s para pequenas oscilações numéricas dos motores;
            # não permite a travagem de vários m/s que existia na versão anterior.
            "tolerancia_monotonia_m_s": 0.02,
            "descida_progressiva": bool(perda < 0.02 and v[-1] >= max(v) - 0.02),
            "velocidades_por_descida": {},
        }
    )
    for percent in (0, 25, 50, 75, 90, 100):
        altura = descida[0, 3] + percent / 100 * (descida[-1, 3] - descida[0, 3])
        k = int(np.argmin(abs(descida[:, 3] - altura)))
        out["velocidades_por_descida"][str(percent)] = {
            "instante_s": float(descida[k, 0]),
            "velocidade_m_s": float(v[k]),
        }
    saida = cinematica[cinematica[:, 4] == 3]
    if len(saida):
        error = float(np.max(abs(saida[:, 2] - raio_alvo)))
        out.update(
            {
                "raio_saida_alvo_m": float(raio_alvo),
                "raio_saida_min_m": float(np.min(saida[:, 2])),
                "raio_saida_max_m": float(np.max(saida[:, 2])),
                "erro_raio_saida_max_m": error,
                "raio_saida_estavel": bool(error < 0.015),
                "fim_arco_raio_constante_s": float(saida[-1, 0]),
            }
        )
    return out
