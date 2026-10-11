"""Organização dos resultados, recolha de telemetria e avaliação do swing."""

from pathlib import Path
import mujoco
import numpy as np


# Pastas de saída e localização dos dados
RAIZ = Path(__file__).resolve().parent
OUTPUTS = RAIZ / "outputs"
DADOS = OUTPUTS / "dados"
GRAFICOS = OUTPUTS / "graficos"
ANIMACOES = OUTPUTS / "animacoes"


def preparar_outputs():
    """Cria as pastas de resultados, caso ainda não existam."""
    for pasta in (DADOS, GRAFICOS, ANIMACOES):
        pasta.mkdir(parents=True, exist_ok=True)


def ficheiro_dados(nome):
    """Obtém o caminho de um ficheiro, usando a pasta de dados por defeito."""
    preparar_outputs()
    caminho = Path(nome)
    return caminho if caminho.is_absolute() else DADOS / caminho

# Recolha de telemetria e métricas do contacto
# Variáveis registadas durante a simulação
COLUNAS = [
    "tempo_s", "fase", "velocidade_taco_m_s", "velocidade_bola_m_s",
    "bola_vx_m_s", "bola_vy_m_s", "bola_vz_m_s",
    "bola_x_m", "bola_y_m", "bola_z_m",
    "energia_bola_translacao_J", "energia_bola_rotacao_J",
    "energia_cinetica_sistema_J", "energia_potencial_sistema_J",
    "com_x_m", "com_y_m", "com_z_m",
    "forca_taco_bola_normal_N", "forca_taco_bola_x_N",
    "forca_taco_bola_y_N", "forca_taco_bola_z_N",
    "forca_chao_bola_x_N", "forca_chao_bola_y_N", "forca_chao_bola_z_N",
    "apoio_esquerdo_N", "apoio_direito_N",
    "potencia_motores_W", "potencia_motores_positiva_W",
    "potencia_motores_negativa_W", "potencia_passiva_W",
    "fracao_limite_motor", "penetracao_taco_bola_m",
]


class Telemetria:
    """Regista velocidades, energias, forças de contacto e potência dos motores."""

    def __init__(self, s):
        self.s = s
        self.rows = []

        # Propriedades físicas da bola e limites de comando dos atuadores
        self.mass = float(s.m.body("bola").mass[0])
        self.inertia = s.m.body("bola").inertia.copy()
        self.ctrlmax = np.max(abs(s.m.actuator_ctrlrange), axis=1)

    def antes(self, velocidade, fase, guardar):
        """Regista o estado cinemático e energético antes do passo físico."""
        self.pendente = None
        if not guardar:
            return

        s = self.s
        m, d = s.m, s.d

        # Atualizar as energias potencial e cinética calculadas pelo MuJoCo
        mujoco.mj_energyPos(m, d)
        mujoco.mj_energyVel(m, d)

        self.v = d.qvel.copy()
        vb = self.v[s.ballv:s.ballv+3]
        wb = self.v[s.ballv+3:s.ballv+6]

        # Guardar tempo, fase, velocidades, posição e energias.
        self.pendente = [
            d.time, fase, float(np.linalg.norm(velocidade)), float(np.linalg.norm(vb)),
            *vb, *d.qpos[s.ballq:s.ballq+3],
            .5*self.mass*float(vb@vb), .5*float(self.inertia@(wb*wb)),
            float(d.energy[1]), float(d.energy[0]), *d.subtree_com[m.body("pelvis").id],
        ]

    def depois(self, normal, forca_bola, forca_chao, esquerda, direita, penetracao):
        """Completa o registo com os contactos e a potência dos motores."""
        if self.pendente is None:
            return

        s = self.s
        d = s.d

        # Potência mecânica instantânea: P = binário × velocidade angular
        p = d.qfrc_actuator[s.vi]*self.v[s.vi]

        # Distinguir potência positiva (fornecida) e negativa (absorvida)
        # Registar também a potência das forças passivas e a fração
        # do limite de comando utilizada pelos motores.
        self.rows.append(self.pendente + [
            normal, *forca_bola, *forca_chao, esquerda, direita,
            float(p.sum()), float(np.maximum(p, 0).sum()), float(np.minimum(p, 0).sum()),
            float(d.qfrc_passive@self.v), float(np.max(abs(d.ctrl)/self.ctrlmax)),
            penetracao,
        ])


def avaliar_impacto(cinematica, telemetria, instante, dt):
    """Quantifica a colisão taco-bola e a evolução da velocidade após o impacto."""

    if instante is None:
        return {"analise_impacto": {"houve_contacto": False}}

    c, a = np.asarray(cinematica), np.asarray(telemetria)

    # Identificar as amostras com força normal de contacto significativa.
    # O último contacto termina no final do respetivo passo de integração.
    contact = a[:, COLUNAS.index("forca_taco_bola_normal_N")] > 1e-8
    tcont = a[contact, 0]
    fim = float(tcont[-1]+dt)

    # Comparar a rapidez do taco imediatamente antes e depois da colisão.
    pre = float(c[np.argmin(abs(c[:, 0]-instante)), 1])
    depois = float(c[np.argmin(abs(c[:, 0]-fim)), 1])

    janela = c[(c[:, 0] >= instante-1e-8) & (c[:, 0] <= fim+1e-8)]
    minimo = float(janela[:, 1].min())

    # Verificar se existe um novo aumento de rapidez nos 0,35 s
    # seguintes ao impacto, distinguindo a colisão da fase de saída.
    saida = c[(c[:, 0] >= fim) & (c[:, 0] <= instante+.35)]
    imax = int(np.argmax(saida[:, 1]))

    i0 = int(np.argmin(abs(a[:, 0]-instante)))
    i1 = int(np.argmin(abs(a[:, 0]-fim)))

    # Integrar as forças exercidas sobre a bola para obter o impulso:
    # J = integral(F dt), em N.s.
    # Inclui as forças do taco, do chão e o impulso da gravidade.
    duracoes = np.diff(a[i0:i1+1, 0])
    impulso = np.sum((a[i0:i1, 18:21]+a[i0:i1, 21:24])*duracoes[:, None], axis=0)
    impulso += np.array([0, 0, -.0459*9.81*(fim-instante)])

    # Comparar o impulso calculado com a variação da quantidade
    # de movimento da bola: J = m × (v_final - v_inicial).
    delta_p = .0459*(a[i1, 4:7]-a[i0, 4:7])

    return {"analise_impacto": {
        "houve_contacto": True,
        "primeiro_contacto_s": float(instante), "fim_contacto_s": fim,
        "duracao_contacto_ms": float(1000*(fim-instante)),
        "velocidade_antes_m_s": pre, "velocidade_apos_contacto_m_s": depois,
        "velocidade_minima_no_contacto_m_s": minimo,
        "perda_no_contacto_percentagem": float(100*(pre-depois)/pre),
        "pico_forca_normal_N": float(a[:, 17].max()),
        "penetracao_maxima_m": float(a[:, 31].max()),
        "pico_velocidade_subida_m_s": float(saida[imax, 1]),
        "instante_pico_subida_s": float(saida[imax, 0]),
        "altura_taco_no_pico_subida_m": float(saida[imax, 3]),
        "energia_bola_translacao_max_J": float(a[:, 10].max()),
        "velocidade_bola_saida_m_s": float(a[i1, 3]),
        "velocidade_bola_saida_xyz_m_s": a[i1, 4:7].tolist(),
        "energia_bola_translacao_saida_J": float(a[i1, 10]),
        "impulso_total_bola_xyz_Ns": impulso.tolist(),
        "erro_balanco_quantidade_movimento_Ns": float(np.linalg.norm(impulso-delta_p)),
    }}


# Avaliação quantitativa da trajetória do swing
def avaliar_swing(cinematica, impacto, raio_alvo):

    out = {"descida_progressiva": False, "raio_saida_estavel": False}

    if impacto is None or raio_alvo is None:
        return out

    # Selecionar as amostras da fase DESCER até ao instante de impacto.
    descida = cinematica[(cinematica[:, 4] == 2) & (cinematica[:, 0] <= impacto + 1e-8)]

    if len(descida) < 2:
        return out

    topo = int(np.argmax(descida[:, 3]))
    dt = float(cinematica[1, 0] - cinematica[0, 0])
    fim_inversao = min(len(descida), topo + int(round(0.004 / dt)) + 1)
    inicio = topo + int(np.argmin(descida[topo:fim_inversao, 1]))

    out["instante_altura_maxima_descida_s"] = float(descida[topo, 0])
    out["duracao_inversao_apos_topo_s"] = float(descida[inicio, 0] - descida[topo, 0])
    out["reducao_velocidade_inversao_m_s"] = float(descida[topo, 1] - descida[inicio, 1])

    descida = descida[inicio:]
    v = descida[:, 1]

    # Medir a maior queda de rapidez relativamente ao máximo anteriormente
    # atingido. Uma descida ideal apresenta rapidez crescente até ao impacto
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

            # Aceitar oscilações inferiores a 0,02 m/s, associadas a
            # pequenas variações numéricas e dinâmicas dos motores.
            "tolerancia_monotonia_m_s": 0.02,
            "descida_progressiva": bool(perda < 0.02 and v[-1] >= max(v) - 0.02),
            "velocidades_por_descida": {},
        }
    )

    # Registar a rapidez em diferentes percentagens da variação de altura
    # durante a descida, permitindo analisar a evolução do movimento.
    for percent in (0, 25, 50, 75, 90, 100):
        altura = descida[0, 3] + percent / 100 * (descida[-1, 3] - descida[0, 3])
        k = int(np.argmin(abs(descida[:, 3] - altura)))
        out["velocidades_por_descida"][str(percent)] = {
            "instante_s": float(descida[k, 0]),
            "velocidade_m_s": float(v[k]),
        }

    # Avaliar a estabilidade da distância entre o taco e o peito durante
    # a fase ACOMPANHAR, evitando que a cabeça do taco se afaste excessivamente.
    saida = cinematica[cinematica[:, 4] == 3]

    if len(saida):
        error = float(np.max(abs(saida[:, 2] - raio_alvo)))

        out.update(
            {
                "raio_saida_alvo_m": float(raio_alvo),
                "raio_saida_min_m": float(np.min(saida[:, 2])),
                "raio_saida_max_m": float(np.max(saida[:, 2])),
                "erro_raio_saida_max_m": error,

                # Considerar o raio estável se o desvio máximo for
                # inferior a 1,5 cm relativamente ao valor pretendido.
                "raio_saida_estavel": bool(error < 0.015),
                "fim_arco_raio_constante_s": float(saida[-1, 0]),
            }
        )

    return out