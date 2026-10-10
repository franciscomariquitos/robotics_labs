"""Medições em SI. Ler energia e forças não modifica o estado integrado."""
import mujoco
import numpy as np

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
    def __init__(self, s):
        self.s = s
        self.rows = []
        self.mass = float(s.m.body("bola").mass[0])
        self.inertia = s.m.body("bola").inertia.copy()
        self.ctrlmax = np.max(abs(s.m.actuator_ctrlrange), axis=1)

    def antes(self, velocidade, fase, guardar):
        self.pendente = None
        if not guardar:
            return
        s = self.s
        m, d = s.m, s.d
        mujoco.mj_energyPos(m, d)
        mujoco.mj_energyVel(m, d)
        self.v = d.qvel.copy()
        vb = self.v[s.ballv:s.ballv+3]
        wb = self.v[s.ballv+3:s.ballv+6]
        self.pendente = [
            d.time, fase, float(np.linalg.norm(velocidade)), float(np.linalg.norm(vb)),
            *vb, *d.qpos[s.ballq:s.ballq+3],
            .5*self.mass*float(vb@vb), .5*float(self.inertia@(wb*wb)),
            float(d.energy[1]), float(d.energy[0]), *d.subtree_com[m.body("pelvis").id],
        ]

    def depois(self, normal, forca_bola, forca_chao, esquerda, direita, penetracao):
        if self.pendente is None:
            return
        s = self.s
        d = s.d
        # qfrc_actuator é a força aplicada neste passo; v é a velocidade no
        # início do mesmo passo. Gear=1 e um motor por articulação neste modelo.
        p = d.qfrc_actuator[s.vi]*self.v[s.vi]
        self.rows.append(self.pendente + [
            normal, *forca_bola, *forca_chao, esquerda, direita,
            float(p.sum()), float(np.maximum(p, 0).sum()), float(np.minimum(p, 0).sum()),
            float(d.qfrc_passive@self.v), float(np.max(abs(d.ctrl)/self.ctrlmax)),
            penetracao,
        ])


def avaliar_impacto(cinematica, telemetria, instante, dt):
    """Separar a queda no choque da travagem posterior na subida."""
    if instante is None:
        return {"analise_impacto": {"houve_contacto": False}}
    c, a = np.asarray(cinematica), np.asarray(telemetria)
    contact = a[:, COLUNAS.index("forca_taco_bola_normal_N")] > 1e-8
    tcont = a[contact, 0]
    fim = float(tcont[-1]+dt)
    pre = float(c[np.argmin(abs(c[:, 0]-instante)), 1])
    depois = float(c[np.argmin(abs(c[:, 0]-fim)), 1])
    janela = c[(c[:, 0] >= instante-1e-8) & (c[:, 0] <= fim+1e-8)]
    minimo = float(janela[:, 1].min())
    saida = c[(c[:, 0] >= fim) & (c[:, 0] <= instante+.35)]
    imax = int(np.argmax(saida[:, 1]))
    i0 = int(np.argmin(abs(a[:, 0]-instante)))
    i1 = int(np.argmin(abs(a[:, 0]-fim)))
    # A força de cada linha atua no intervalo [t, t+dt). Comparar o seu
    # impulso com m*Delta v verifica a orientação e as unidades do registo.
    duracoes = np.diff(a[i0:i1+1, 0])
    impulso = np.sum((a[i0:i1, 18:21]+a[i0:i1, 21:24])*duracoes[:, None], axis=0)
    impulso += np.array([0, 0, -.0459*9.81*(fim-instante)])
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
