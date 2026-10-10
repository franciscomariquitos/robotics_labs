"""Campo de acelerações do taco calculado a partir do estado medido.

O progresso é o ângulo entre o peito, o taco e a bola. Não há tabela de
posições em função do tempo: os motores e os contactos decidem o movimento.
"""

import numpy as np
from scipy.spatial.transform import Rotation
import mujoco


class ArcoTaco:
    """Separa a aceleração tangencial da correção do raio e do plano do swing."""

    def __init__(self, m, bola, Rimpacto, fator):
        self.m = m
        self.bola = bola.copy()
        self.Rimpacto = Rimpacto.copy()
        self.fator = fator
        self.J = np.zeros((3, m.nv))
        self.angulo_inicial = None
        self.ultima_vpeito = None
        self.ultimo_t = None

    def medir(self, d):
        """Decompõe a posição e a velocidade do taco em relação ao peito móvel."""
        peito = d.geom("tronco_geom").xpos.copy()
        ponta = d.geom("cabeca_taco").xpos.copy()
        mujoco.mj_jac(self.m, d, self.J, None, peito, self.m.body("tronco").id)
        vc = self.J @ d.qvel
        mujoco.mj_jac(self.m, d, self.J, None, ponta, self.m.body("taco").id)
        v = self.J @ d.qvel - vc
        # Direção inferior do arco: centro do peito -> zona de impacto.
        # A direção de saída (+y) define com ela o plano de referência.
        alvo = self.bola.copy()
        alvo[2] = 0.035
        baixo = alvo - peito
        raio = np.linalg.norm(baixo)
        baixo /= raio
        frente = np.array([0.0, 1.0, 0.0])
        frente -= baixo * (frente @ baixo)
        frente /= np.linalg.norm(frente)
        normal = np.cross(baixo, frente)
        r = ponta - peito
        angulo = np.arctan2(r @ frente, r @ baixo)
        radial = np.cos(angulo) * baixo + np.sin(angulo) * frente
        tangente = -np.sin(angulo) * baixo + np.cos(angulo) * frente
        rho = np.linalg.norm(r - (r @ normal) * normal)
        return peito, r, v, vc, raio, rho, angulo, normal, radial, tangente

    def comando(self, d):
        """Pede energia crescente na descida, sem impor uma velocidade ao corpo."""
        _, r, v, vc, raio, rho, angulo, normal, radial, tangente = self.medir(d)
        if self.angulo_inicial is None:
            self.angulo_inicial = min(-0.1, angulo)
        if self.ultima_vpeito is None:
            ac = np.zeros(3)
        else:
            ac = np.clip(
                (vc - self.ultima_vpeito) / max(d.time - self.ultimo_t, 1e-6), -30, 30
            )
        self.ultima_vpeito = vc.copy()
        self.ultimo_t = d.time
        vt = float(v @ tangente)
        progresso = float(np.clip(1 - angulo / self.angulo_inicial, 0, 1))
        velocidade = self.fator * np.sqrt(0.8**2 + 7.5**2 * progresso**1.5)
        # Derivada da velocidade pedida em relação ao ângulo percorrido.
        # O termo antecipativo evita acelerar tudo no início e travar na bola.
        derivada = (
            self.fator**2
            * 7.5**2
            * 1.5
            * np.sqrt(progresso)
            / max(2 * velocidade * (-self.angulo_inicial), 1e-6)
        )
        at = 16 * self.fator * (velocidade - vt) + derivada * max(vt, 0) / max(rho, 0.5)
        # A parcela centrípeta curva o gesto. As restantes corrigem o erro
        # radial e o afastamento do plano; não deslocam diretamente o modelo.
        ar = -100 * (rho - raio) - 22 * (v @ radial) - vt**2 / max(rho, 0.5)
        an = -100 * (r @ normal) - 22 * (v @ normal)
        acc = ac + at * tangente + ar * radial + an * normal
        orient = Rotation.from_rotvec(normal * angulo).as_matrix() @ self.Rimpacto
        omega = normal * max(vt, 0) / max(rho, 0.5)
        return acc, orient, omega
