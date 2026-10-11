"""Calcula as acelerações pretendidas para o movimento do taco.
O progresso do swing é determinado pela posição e orientação relativas
entre o peito, o taco e a bola.
"""

import numpy as np
from scipy.spatial.transform import Rotation
import mujoco


class ArcoTaco:
    """Separa a aceleração tangencial das correções do raio e do plano do swing."""

    def __init__(self, m, bola, Rimpacto, fator):
        self.m = m
        self.bola = bola.copy()
        self.Rimpacto = Rimpacto.copy()
        self.fator = fator

        # Jacobiano utilizado para calcular a velocidade dos pontos do modelo.
        self.J = np.zeros((3, m.nv))

        # Histórico necessário para calcular o progresso do swing
        # e estimar a aceleração do peito.
        self.angulo_inicial = None
        self.ultima_vpeito = None
        self.ultimo_t = None

    def medir(self, d):

        peito = d.geom("tronco_geom").xpos.copy()
        ponta = d.geom("cabeca_taco").xpos.copy()

        # Calcular as velocidades lineares do peito e da cabeça do taco
        # através dos respetivos Jacobianos: v = J(q) * qvel.
        mujoco.mj_jac(self.m, d, self.J, None, peito, self.m.body("tronco").id)
        vc = self.J @ d.qvel
        mujoco.mj_jac(self.m, d, self.J, None, ponta, self.m.body("taco").id)
        v = self.J @ d.qvel - vc

        # Definir o plano de referência do swing:
        # - baixo: direção do peito para a zona de impacto;
        # - frente: direção de saída da bola (+Y), projetada nesse plano;
        # - normal: direção perpendicular ao plano.
        alvo = self.bola.copy()
        alvo[2] = 0.035
        baixo = alvo - peito
        raio = np.linalg.norm(baixo)
        baixo /= raio

        frente = np.array([0.0, 1.0, 0.0])
        frente -= baixo * (frente @ baixo)
        frente /= np.linalg.norm(frente)
        normal = np.cross(baixo, frente)

        # Determinar a posição do taco relativamente ao peito e o ângulo
        # que representa o seu progresso ao longo do arco.
        r = ponta - peito
        angulo = np.arctan2(r @ frente, r @ baixo)

        # Vetores unitários radial e tangencial, que permitem separar
        # a aceleração que curva a trajetória da que aumenta a rapidez.
        radial = np.cos(angulo) * baixo + np.sin(angulo) * frente
        tangente = -np.sin(angulo) * baixo + np.cos(angulo) * frente

        # Distância do taco ao peito, projetada no plano do swing.
        rho = np.linalg.norm(r - (r @ normal) * normal)

        return peito, r, v, vc, raio, rho, angulo, normal, radial, tangente

    def comando(self, d):
        """Calcula a aceleração pretendida do taco a partir do estado medido."""

        _, r, v, vc, raio, rho, angulo, normal, radial, tangente = self.medir(d)

        # Guardar o ângulo inicial para calcular o progresso relativo do swing.
        if self.angulo_inicial is None:
            self.angulo_inicial = min(-0.1, angulo)

        # Estimar a aceleração do peito por diferenças finitas entre
        # velocidades consecutivas, limitando oscilações excessivas.
        if self.ultima_vpeito is None:
            ac = np.zeros(3)
        else:
            ac = np.clip(
                (vc - self.ultima_vpeito) / max(d.time - self.ultimo_t, 1e-6), -30, 30
            )

        self.ultima_vpeito = vc.copy()
        self.ultimo_t = d.time

        # Projetar a velocidade relativa na direção tangencial.
        vt = float(v @ tangente)

        # Progresso normalizado entre 0 e 1, determinado pelo ângulo
        # percorrido e não pelo tempo decorrido na simulação.
        progresso = float(np.clip(1 - angulo / self.angulo_inicial, 0, 1))

        # Definir uma rapidez tangencial de referência crescente com
        # o progresso, ajustada pelo fator de velocidade da simulação.
        velocidade = self.fator * np.sqrt(0.8**2 + 7.5**2 * progresso**1.5)

        # Derivada da rapidez de referência em relação ao percurso angular.
        # Introduz uma componente antecipativa de aceleração, evitando
        # depender apenas do erro entre a rapidez pretendida e a medida.
        derivada = (
            self.fator**2
            * 7.5**2
            * 1.5
            * np.sqrt(progresso)
            / max(2 * velocidade * (-self.angulo_inicial), 1e-6)
        )

        # Aceleração tangencial: combina a correção do erro de rapidez
        # com a antecipação da aceleração necessária durante a descida.
        at = 16 * self.fator * (velocidade - vt) + derivada * max(vt, 0) / max(rho, 0.5)

        # Aceleração radial: corrige o raio do arco e inclui a parcela
        # centrípeta (-v²/r), necessária para curvar a trajetória.
        ar = -100 * (rho - raio) - 22 * (v @ radial) - vt**2 / max(rho, 0.5)

        # Aceleração normal: corrige desvios de posição e velocidade
        # relativamente ao plano de referência do swing.
        an = -100 * (r @ normal) - 22 * (v @ normal)

        # Combinar as três componentes e compensar o movimento do peito
        # para obter a aceleração cartesiana pretendida do taco.
        acc = ac + at * tangente + ar * radial + an * normal

        # Orientação pretendida da cabeça do taco, obtida rodando a
        # orientação de impacto em torno da normal ao plano do swing.
        orient = Rotation.from_rotvec(normal * angulo).as_matrix() @ self.Rimpacto

        # Velocidade angular de referência aproximada por omega = v/r.
        omega = normal * max(vt, 0) / max(rho, 0.5)

        return acc, orient, omega



# Postura de finalização
POSTURA_FINAL = {
    "ombro_esq_pitch": 110,
    "ombro_esq_roll": 25,
    "ombro_esq_axial": 0,
    "cotovelo_esq": 125,
    "pronacao_esq": -70,
    "pulso_esq_flex": -25,
    "pulso_esq_desvio": 25,
    "ombro_dir_pitch": 128,
    "ombro_dir_roll": -40,
    "ombro_dir_axial": 50,
    "cotovelo_dir": 100,
    "pronacao_dir": 60,
    "pulso_dir_flex": -50,
    "pulso_dir_desvio": 0,
}


# Proteção contra colisões com o corpo
def pares_corpo(m):
    """Identifica os pares de geometrias usados na proteção dos braços."""

    # Reunir as geometrias dos braços, cotovelos, antebraços e luvas
    membros = [
        nome
        for lado in ("esq", "dir")
        for nome in (
            f"protecao_braco_{lado}",
            f"segmento_cotovelo_body_{lado}",
            f"segmento_antebraco_{lado}",
            f"luva_{lado}",
        )
    ]

    # Associar cada geometria dos membros ao tronco e à bacia
    return [
        (m.geom(corpo).id, m.geom(membro).id)
        for corpo in ("tronco_geom", "pelvis_geom")
        for membro in membros
    ]


# Distância mínima pretendida entre as superfícies dos braços e do corpo
FOLGA_CORPO = 0.018

# Distância a partir da qual o controlador começa a aplicar as restrições preventivas de aproximação ao corpo
DISTANCIA_ATIVACAO = 0.16