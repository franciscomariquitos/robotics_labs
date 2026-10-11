"""Dinâmica inversa com apoio no chão e pega bilateral.
Só devolve binários: não modifica qpos nem aplica forças externas.
"""
import numpy as np
import scipy.sparse as sp
import osqp
import mujoco
from aux import rotvec, rot_z, rot_y
from arco_taco import pares_corpo, FOLGA_CORPO, DISTANCIA_ATIVACAO
from arco_taco import POSTURA_FINAL


# Controlador de corpo inteiro: cada chamada a solve() calcula os binários
# dos motores a partir do estado físico atual, sem impor poses diretamente.
class ControloCorpo:
    """Calcula binários conciliando o gesto, apoio, pega e limites articulares."""

    def __init__(self, m, d, ids, fator=1.0):
        # m: modelo MuJoCo (estrutura e parâmetros); d: estado instantâneo.
        # ids: juntas atuadas, usadas para associar objetivos a motores.
        self.m = m
        self.fator = float(fator)
        # Valor de referência da aceleração tangencial na descida (m/s²).
        self.aceleracao_minima = 3.5
        self.peso_aceleracao = 210.0 if self.fator > 1.0 else 180.0
        self.ids = ids
        # Endereços das juntas nos vetores de velocidades (qvel) e posições (qpos).
        self.vi = m.jnt_dofadr[ids]
        self.qi = m.jnt_qposadr[ids]
        # Exclui os GDL da bola; x contém n acelerações e 24 incógnitas de contacto/pega.
        self.n = int(m.joint("bola_livre").dofadr[0])
        # Cada apoio contribui com 3 forças e 3 momentos (6 valores),
        # e a pega bilateral acrescenta 6 multiplicadores de restrição.
        self.nx = self.n + 24
        self.M = np.zeros((m.nv, m.nv))
        self._mass_api_antiga = None
        # Histórico dos Jacobianos, necessário à estimativa de J_dot * q_dot.
        self.previous = {}
        self.club_kind = None
        self.lasttime = None
        # Posições iniciais dos pontos de apoio, usadas como referência do equilíbrio.
        self.feet = {
            s: d.site("apoio_esq" if s == "esq" else "apoio_dir_ponta").xpos.copy()
            for s in ["esq", "dir"]
        }
        # Guarda a configuração original; não é modificada neste controlador.
        self.initial = d.qpos.copy()
        self.base = d.qpos[:3].copy()
        # Referência articular suavizada para evitar mudanças bruscas de postura.
        self.qref = d.qpos[self.qi].copy()
        self.names = {m.joint(int(j)).name: i for i, j in enumerate(ids)}
        self.com0 = d.subtree_com[m.body("pelvis").id].copy()
        # O QP é resolvido de novo a cada passo: este estado permite
        # tolerar falhas transitórias sem perder imediatamente o controlo
        self.failures = 0
        self.consecutive_failures = 0
        self.last = np.zeros(m.nu)
        self.corpo_pairs = pares_corpo(m)
        # A altura inicial da pega serve para parametrizar a abertura do
        # cotovelo direito durante o backswing
        self.grip_height = float(d.body("taco").xpos[2])
        self.elbow_right = d.body("tronco").xmat.reshape(3, 3).T @ (
            d.body("cotovelo_body_dir").xpos - d.body("tronco").xpos
        )


    # point está em coordenadas globais; body identifica o corpo associado.
    def jac(self, d, point, body):
        """Jacobiano de posição/orientação: relaciona velocidades articulares e do ponto."""
        jp = np.zeros((3, self.m.nv))
        jr = jp.copy()
        # O MuJoCo calcula ambas as partes: velocidade linear (jp) e velocidade angular (jr)
        mujoco.mj_jac(self.m, d, jp, jr, point, body)
        return np.vstack([jp, jr])[:, : self.n]


    # Para um ponto móvel: a = J*q_ddot + J_dot*q_dot.
    # O segundo termo é estimado numericamente com o Jacobiano anterior.
    def drift(self, key, J, d, dt):
        """Estima a parcela de aceleração causada pela variação do Jacobiano."""
        # Aceleração de deriva: x_ddot = J*q_ddot + J_dot*q_dot; diferenças finitas.
        out = (
            np.zeros(J.shape[0])
            if key not in self.previous
            else ((J - self.previous[key]) / dt) @ d.qvel[: self.n]
        )
        self.previous[key] = J.copy()
        # Limita erros numéricos nas estimativas
        return np.clip(out, -180, 180)


    def solve(
        self, d, phase, point, body, acc, rotacc, postgoals, finish, raio_saida=None
    ):
        """Resolve a dinâmica inversa limitada e devolve apenas comandos dos motores.
        As forças de apoio são variáveis do problema de otimização. Não são
        aplicadas como forças externas: MuJoCo calcula os contactos efetivos.
        """
        # Entradas: phase identifica a fase; acc/rotacc são acelerações
        # alvo do taco; postgoals define preferências articulares;
        # finish (0 a 1) gradua a transição para a postura final.
        m = self.m
        n = self.n
        nx = self.nx
        dt = 0.002 if self.lasttime is None else max(d.time - self.lasttime, 1e-5)
        self.lasttime = d.time
        # A matriz de massa está armazenada em d.qM num formato compacto.
        if self._mass_api_antiga is None:
            try:
                mujoco.mj_fullM(m, d, self.M)
                self._mass_api_antiga = False
            except TypeError:
                mujoco.mj_fullM(m, self.M, d.qM)
                self._mass_api_antiga = True
        elif self._mass_api_antiga:
            mujoco.mj_fullM(m, self.M, d.qM)
        else:
            mujoco.mj_fullM(m, d, self.M)
        # Matriz de inércia do golfista, excluindo a bola
        M = self.M[:n, :n]
        # Compensa gravidade e termos de velocidade
        # bias reúne gravidade, Coriolis e outros termos do modelo;
        bias = d.qfrc_bias[:n] - d.qfrc_passive[:n]
        Jfeet = []
        constraints = []
        lower = []
        upper = []
        # H e g definem uma função objetivo quadrática convexa
        H = np.eye(nx) * 1e-5
        g = np.zeros(nx)
        # Objetivo suave: minimizar (w/2)*||A*x - b||²; pesos definem prioridades
        # Acrescenta uma tarefa SUAVE: A*x deve aproximar-se de b
        # Um peso maior penaliza mais o erro, mas não garante prioridade
        # absoluta relativamente às restantes tarefas
        def task(A, b, w):
            nonlocal H, g
            H += w * (A.T @ A)
            g -= w * (A.T @ b)
        # Acrescenta colunas nulas às tarefas que dependem apenas das acelerações
        def pad(J):
            A = np.zeros((J.shape[0], nx))
            A[:, :n] = J
            return A
        # Restrição rígida: lo <= A*x <= hi (igualdade se lo == hi)
        # Ao contrário de task(), acrescenta uma condição obrigatória
        # É possível fixar uma igualdade definindo lo == hi
        def constrain(A, lo, hi):
            constraints.append(A)
            lower.extend(np.atleast_1d(lo))
            upper.extend(np.atleast_1d(hi))
        # Apoio esquerdo na sola, direito no antepé já existente no modelo
        for side in ["esq", "dir"]:
            site = d.site("apoio_esq" if side == "esq" else "apoio_dir_ponta")
            bid = m.body("pe_esq" if side == "esq" else "antepe_dir").id
            J = self.jac(d, site.xpos, bid)
            R = site.xmat.reshape(3, 3)
            # O pé direito pode rodar na finalização; o esquerdo permanece orientado.
            yaw = np.deg2rad(40) * finish if side == "dir" else 0.0
            Rgoal = rot_z(yaw)
            # rotvec transforma a rotação relativa numa representação
            # vetorial do erro angular a corrigir pelo controlador.
            er = rotvec(Rgoal @ R.T)
            # A finalização desloca ligeiramente a referência do antepé direito; o apoio esquerdo conserva a posição inicial
            footgoal = self.feet[side] + (
                np.array([0, 0.055 * finish, 0]) if side == "dir" else 0
            )
            # Aceleração PD: corrige erro de posição/orientação e amortece a velocidade
            desired = np.r_[180 * (footgoal - site.xpos), 100 * er] - 30 * (
                J @ d.qvel[:n]
            )
            # A componente J_dot*q_dot é retirada porque o QP decide
            # q_ddot, e não diretamente a aceleração cartesiana do pé.
            desired -= self.drift("foot_" + side, J, d, dt)
            constrain(pad(J[:5]), desired[:5], desired[:5])
            task(
                pad(J[5:]), desired[5:], 15.0 if side == "dir" and finish > 0 else 30.0
            )
        # Esta tarefa começa apenas quando se inicia a finalização:
        # orienta o pé direito sem bloquear rigidamente a sua rotação.
        if finish > 0:
            # Preferência suave para elevar/rodar o calcanhar na postura final.
            bid = m.body("pe_dir").id
            R = d.body("pe_dir").xmat.reshape(3, 3)
            goal = rot_z(np.deg2rad(40) * finish) @ rot_y(np.deg2rad(30) * finish)
            er = rotvec(goal @ R.T)
            J = self.jac(d, d.body("pe_dir").xpos, bid)[3:]
            task(
                pad(J),
                90 * er - 18 * (J @ d.qvel[:n]) - self.drift("heel", J, d, dt),
                35.0,
            )
        # Caracteriza os três contactos de apoio: pontos, orientação e área efetiva.
        patches = []
        floor = m.geom("chao").id
        for name in ["sola_esq", "sola_dir_traseira", "sola_dir"]:
            gid = m.geom(name).id
            bid = int(m.geom_bodyid[gid])
            geom = d.geom(name)
            R = geom.xmat.reshape(3, 3)
            # Inspeciona os contactos que o MuJoCo detetou neste passo;
            # não cria novos contactos nem altera forças físicas.
            contacts = [
                c.pos.copy()
                for c in d.contact
                if {int(c.geom1), int(c.geom2)} == {floor, gid}
            ]
            point0 = (
                np.mean(contacts, axis=0)
                if contacts
                else geom.xpos - R[:, 2] * m.geom_size[gid, 2]
            )
            # O Jacobiano do apoio relaciona as acelerações articulares
            # com as velocidades do ponto onde atuaria a força auxiliar.
            Jc = self.jac(d, point0, bid)
            Jfeet.append(Jc)
            local = (
                np.array([(p - point0) @ R for p in contacts])
                if contacts
                else np.zeros((1, 3))
            )
            lx = max(abs(local[:, 0])) if contacts else 0.0
            ly = max(abs(local[:, 1])) if contacts else 0.0
            # lx e ly são extensões observadas da região de contacto,
            # usadas depois para restringir o centro de pressão.
            patches.append((len(contacts), lx, ly, R))
        # Restrições de igualdade da pega bilateral: Jacobiano E e erro atual.
        # Seleciona linhas das restrições de igualdade do simulador.
        Eall = d.efc_J.reshape(-1, m.nv)[np.asarray(d.efc_type) == 0]
        E = Eall[:6, :n]
        error = np.asarray(d.efc_pos)[np.asarray(d.efc_type) == 0][:6]
        # Aceleração corretiva para conservar a ligação entre as mãos e o taco.
        # Lei proporcional-derivativa de estabilização da pega: o erro
        # geométrico e a velocidade relativa devem tender para zero.
        weld_acc = -500 * error - 35 * (E @ d.qvel[:n]) - self.drift("weld", E, d, dt)
        constrain(pad(E), weld_acc, weld_acc)
        for g1, g2 in self.corpo_pairs:
            points = np.zeros(6)
            dist = mujoco.mj_geomDistance(m, d, g1, g2, DISTANCIA_ATIVACAO, points)
            key = f"corpo_{g1}_{g2}"
            if dist >= DISTANCIA_ATIVACAO:
                self.previous.pop(key, None)
                continue
            normal = (points[3:] - points[:3]) / max(abs(dist), 1e-8)
            if dist < 0:
                normal *= -1
            # Normalizada, a direção entre os pontos de menor distância
            # permite medir a rapidez com que os dois corpos se aproximam.
            normal /= max(np.linalg.norm(normal), 1e-8)
            Jrel = (
                self.jac(d, points[3:], int(m.geom_bodyid[g2]))[:3]
                - self.jac(d, points[:3], int(m.geom_bodyid[g1]))[:3]
            )
            row = (normal @ Jrel)[None, :]
            # A projeção do Jacobiano relativo fornece a taxa de
            # variação da distância, usada na barreira de aceleração.
            rate = float((row @ d.qvel[:n])[0])
            drift = self.drift(key, row, d, dt)[0]
            constrain(pad(row), -400 * (dist - FOLGA_CORPO) - 40 * rate - drift, np.inf)
        # Barreiras já existentes: preservar folga ao chão e à cabeça.
        # Antecipação dos pares de colisão definidos no modelo envolvendo a cabeça.
        head = m.geom("cabeca").id
        candidates = [
            (
                int(m.pair_geom2[k])
                if int(m.pair_geom1[k]) == head
                else int(m.pair_geom1[k])
            )
            for k in range(m.npair)
            if head in [int(m.pair_geom1[k]), int(m.pair_geom2[k])]
        ]
        # Analisa apenas os pares de colisão explícitos que envolvem a cabeça
        for gid in candidates:
            points = np.zeros(6)
            dist = mujoco.mj_geomDistance(m, d, head, gid, 0.15, points)
            # Quando próximos, impõe aceleração que contrarie o fecho
            # excessivo, preservando a folga pretendida de 0,018 m.
            if dist < 0.15:
                normal = (
                    (points[3:] - points[:3]) / dist
                    if abs(dist) > 1e-7
                    else (d.geom(gid).xpos - d.geom(head).xpos)
                )
                normal /= max(np.linalg.norm(normal), 1e-8)
                Jr = (
                    self.jac(d, points[3:], int(m.geom_bodyid[gid]))[:3]
                    - self.jac(d, points[:3], int(m.geom_bodyid[head]))[:3]
                )
                row = (normal @ Jr)[None, :]
                rate = float((row @ d.qvel[:n])[0])
                drift = self.drift("clear_" + str(gid), row, d, dt)[0]
                constrain(pad(row), -400 * (dist - 0.018) - 40 * rate - drift, np.inf)

        # Impõe folga ao chão nos oito vértices aproximados da cabeça do taco.
        clubgeom = m.geom("cabeca_taco").id
        Rhead = d.geom("cabeca_taco").xmat.reshape(3, 3)
        for k, signs in enumerate(
            [(x, y, z) for x in [-1, 1] for y in [-1, 1] for z in [-1, 1]]
        ):
            corner = d.geom("cabeca_taco").xpos + Rhead @ (
                np.array(signs) * m.geom_size[clubgeom]
            )
            # Só interessa a componente vertical: a barreira tende
            # a impedir que o vértice desça abaixo da folga definida.
            Jfloor = self.jac(d, corner, m.body("taco").id)[2:3]
            rate = float((Jfloor @ d.qvel[:n])[0])
            drift = self.drift("floor_" + str(k), Jfloor, d, dt)[0]
            constrain(
                pad(Jfloor), -2500 * (corner[2] - 0.002) - 100 * rate - drift, np.inf
            )
        # Equações de Newton–Euler da base livre. Forças só como incógnitas;
        # os contactos físicos do MuJoCo produzem o apoio real.
        # Dinâmica inversa: M*q_ddot + bias = tau + J_apoio.T*f + E.T*lambda.
        # Dinâmica rearranjada: M*q_ddot - Japoio.T*f - E.T*lambda = -bias + tau.
        # D reúne os coeficientes das incógnitas; tau é nulo nos GDL
        # da base livre, que não dispõe de motores
        D = np.zeros((n, nx))
        D[:, :n] = M
        for k, Jc in enumerate(Jfeet):
            D[:, n + 6 * k : n + 6 * k + 6] = -Jc.T
        D[:, n + 18 :] = -E.T
        # A base livre não possui atuadores: equilíbrio dinâmico nos primeiros 6 GDL
        constrain(D[:6], -bias[:6], -bias[:6])
        # Binários calculados nas juntas atuadas, com limites do XML
        # Seleciona as linhas das articulações atuadas, nas quais a
        # força generalizada se traduz no comando de cada motor.
        torque = D[self.vi]
        limits = m.actuator_ctrlrange
        constrain(torque, limits[:, 0] - bias[self.vi], limits[:, 1] - bias[self.vi])
        # Penalização fraca dos binários necessários: evita comandos
        # desnecessariamente elevados quando há soluções equivalentes.
        task(torque, -bias[self.vi], 0.0003)
        # Cones de atrito e centro de pressão dentro das áreas de apoio.
        # Atrito aproximado por desigualdades lineares e centro de pressão limitado.
        for k, (count, lx, ly, R) in enumerate(patches):
            offset = n + 6 * k
            # Sem contacto físico observado, a força auxiliar deste apoio é nula.
                # Um contacto ausente não pode sustentar o corpo:
                # força e momento auxiliares deste apoio passam a zero.
            if not count:
                A = np.zeros((6, nx))
                A[:, offset : offset + 6] = np.eye(6)
                constrain(A, np.zeros(6), np.zeros(6))
                continue
            row = np.zeros((1, nx))
            row[0, offset + 2] = 1
            # A componente vertical prevista é compressiva e limitada.
            # O limite superior é uma escolha de controlo, não medição
            # da força efetiva aplicada pelo chão.
            constrain(row, 0.0, 1100.0)
            # Duas desigualdades por componente limitam esforços
            # tangenciais (atrito), momentos de inclinação e torção.
            for index, ratio in [
                (0, 0.65),
                (1, 0.65),
                (3, max(0.002, ly)),
                (4, max(0.002, lx)),
                (5, 0.009),
            ]:
                for sign in [-1, 1]:
                    row = np.zeros((1, nx))
                    if index < 3:
                        row[0, offset + index] = sign
                    else:
                        row[0, offset + 3 : offset + 6] = sign * R[:, index - 3]
                    row[0, offset + 2] = -ratio
                    constrain(row, -np.inf, 0.0)
        # Posição e atitude da bacia: coordenam pernas, rotação e transferência de peso.
        # A referência é interpolada a partir da posição inicial da bacia
        basegoal = self.base + finish * np.array([0.075, 0.16, 0.022])
        yawgoal = np.deg2rad(15 + 28 * finish) if finish > 0 else 0.0
        if phase == "SUBIR":
            yawgoal = np.deg2rad(-18)
        elif phase == "DESCER":
            yawgoal = np.deg2rad(15)
        R = d.body("pelvis").xmat.reshape(3, 3)
        Rgoal = rot_z(yawgoal)
        er = rotvec(Rgoal @ R.T)
        Jbase = self.jac(d, d.body("pelvis").xpos, m.body("pelvis").id)
        damping_base = 32 if phase == "CONCLUIDO" else 24
        # Objetivo PD para posição e orientação da bacia.
        abase = np.r_[70 * (basegoal - d.qpos[:3]), 65 * er] - damping_base * (
            Jbase @ d.qvel[:n]
        )
        task(
            pad(Jbase),
            abase - self.drift("base", Jbase, d, dt),
            100.0,
        )
        # Centro de massa e atitude do tronco
        jp = np.zeros((3, m.nv))
        mujoco.mj_jacSubtreeCom(m, d, jp, m.body("pelvis").id)
        Jcom = jp[:, :n]
        comgoal = self.com0 + finish * np.array([0.035, 0.15, 0.025])
        damping_com = 30 if phase == "CONCLUIDO" else 22
        ac = 60 * (comgoal - d.subtree_com[m.body("pelvis").id]) - damping_com * (
            Jcom @ d.qvel[:n]
        )
        # Só se regulam explicitamente as coordenadas horizontais do
        # centro de massa, deixando a altura mais livre para o gesto.
        task(
            pad(Jcom[:2]),
            (ac - self.drift("com", Jcom, d, dt))[:2],
            80.0,
        )
        # Rotação desejada do tronco ao longo das fases do swing.
        Jtr = self.jac(d, d.body("tronco").xpos, m.body("tronco").id)[3:]
        tr_yaw = np.deg2rad(
            -60
            if phase == "SUBIR"
            else (20 if phase == "DESCER" else 20 + 65 * finish if finish > 0 else 0)
        )
        # Combina a inclinação do tronco com a rotação axial
        Rtr = rot_y(np.deg2rad(20) * (1 - finish)) @ rot_z(tr_yaw)
        et = rotvec(Rtr @ d.body("tronco").xmat.reshape(3, 3).T)
        task(
            pad(Jtr),
            90 * et - 18 * (Jtr @ d.qvel[:n]) - self.drift("trunk", Jtr, d, dt),
            12.0,
        )
        # Na subida, o cotovelo direito abre e permanece abaixo do ombro. O objetivo
        # acompanha o referencial do tronco e cresce com a altura MEDIDA da
        # pega, sem tabela temporal de poses. Na descida esta preferência
        # desaparece: o braço pode aproximar-se, respeitando a folga corporal.
        if phase == "SUBIR":
            # Abertura do cotovelo proporcional à altura observada do taco.
            abertura = np.clip((d.body("taco").xpos[2] - self.grip_height) / 0.45, 0, 1)
            local = (1 - abertura) * self.elbow_right + abertura * np.array(
                [0.13, -0.40, 0.27]
            )
            R = d.body("tronco").xmat.reshape(3, 3)
            anchor = d.body("tronco").xpos + R @ local
            elbow = d.body("cotovelo_body_dir").xpos
            Jrel = (
                self.jac(d, elbow, m.body("cotovelo_body_dir").id)[:3]
                - self.jac(d, anchor, m.body("tronco").id)[:3]
            )
            # A abertura lateral e a altura são preferências suaves. A
            # coordenada para a frente fica livre para preservar a pega.
            # O erro é expresso no referencial do tronco; só duas
            # componentes entram na tarefa para não fixar o cotovelo
            # numa posição cartesiana incompatível com a pega.
            Jlocal = (R.T @ Jrel)[1:3]
            desired = 65 * (R.T @ (anchor - elbow))[1:3] - 16 * (Jlocal @ d.qvel[:n])
            task(pad(Jlocal), desired - self.drift("abertura_dir", Jlocal, d, dt), 25.0)
        else:
            self.previous.pop("abertura_dir", None)

        kind = "ponta" if phase in ["ESTABILIZAR", "DESCER"] else "pega"
        if kind != self.club_kind:
            self.previous.pop("club", None)
            self.club_kind = kind
        # Tarefa do taco
        # O movimento desejado provém do planeamento da fase de swing.
        J = self.jac(d, point, body)
        wanted = np.r_[acc, rotacc] - self.drift("club", J, d, dt)
        # Aumentar a prioridade de centragem quando a cabeça do taco está
        # baixa. A rotação mantém a face alinhada e faz o arco subir na saída.
        peso_posicao = 4.0
        if phase == "DESCER":
            peso_posicao = 12.0 + 38 * np.clip(
                (0.65 - d.geom("cabeca_taco").xpos[2]) / 0.55, 0, 1
            )
        # A orientação da face torna-se mais relevante na descida
        # e na saída; os pesos afetam apenas a função objetivo.
        peso_rotacao = 6.0 if phase == "DESCER" or finish > 0 else 0.6
        task(pad(J[:3]), wanted[:3], peso_posicao)
        task(pad(J[3:]), wanted[3:], peso_rotacao)
        # Travagem dinâmica da cabeça do taco após o impacto
        peso_travagem = getattr(self, "travar_saida", 0.0)
        if phase in ("ACOMPANHAR", "FINALIZAR") and peso_travagem > 0:
            Jp = self.jac(
                d,
                d.geom("cabeca_taco").xpos,
                m.body("taco").id
            )[:3]
            velocidade = Jp @ d.qvel[:n]
            rapidez = np.linalg.norm(velocidade)
            if rapidez > 0.25:
                direcao = velocidade / rapidez
                linha = (direcao @ Jp)[None, :]
                deriva = self.drift("travar_saida", linha, d, dt)[0]
                aceleracao = -rapidez / 0.6 - deriva
                task(
                    pad(linha),
                    np.array([aceleracao]),
                    peso_travagem
                )
        else:
            self.previous.pop("travar_saida", None)
        if phase == "DESCER":
            # Na descida, reforça a aceleração tangencial para favorecer rapidez crescente.
            velocidade = J[:3] @ d.qvel[:n]
            norma = np.linalg.norm(velocidade)
            if norma > 0.5:
                direcao = velocidade / norma

                desejada = max(self.aceleracao_minima, float(direcao @ acc))
                deriva = float(direcao @ (acc - wanted[:3]))
                task(pad((direcao @ J[:3])[None, :]),
                     np.array([desejada - deriva]), self.peso_aceleracao)
        if raio_saida is not None:
            # Raio medido relativamente ao peito móvel: evita que a tarefa
            # das mãos empurre a cabeça do taco para a frente após o impacto.
            tip = d.geom("cabeca_taco").xpos
            chest = d.geom("tronco_geom").xpos
            r = tip - chest
            dist = np.linalg.norm(r)
            Jrel = (
                self.jac(d, tip, m.body("taco").id)[:3]
                - self.jac(d, chest, m.body("tronco").id)[:3]
            )
            # Projeção radial do Jacobiano relativo: traduz a
            # velocidade de afastamento taco–peito num escalar.
            row = (r / dist @ Jrel)[None, :]
            vr = float((row @ d.qvel[:n])[0])
            desired = -250 * (dist - raio_saida) - 32 * vr
            task(
                pad(row),
                np.array([desired]) - self.drift("raio_saida", row, d, dt),
                500.0,
            )
        else:
            self.previous.pop("raio_saida", None)


        for name, value in postgoals.items():
            i = self.names[name]
            step = 3.0 * dt
            self.qref[i] += np.clip(value - self.qref[i], -step, step)
        target = self.qref
        A = np.zeros((m.nu, nx))
        # Cada linha seleciona a aceleração de uma junta motorizada
        A[np.arange(m.nu), self.vi] = 1
        # Controlo PD articular
        posture = (
            35 * (target - d.qpos[self.qi])
            - (16 if finish > 0.8 else 10) * d.qvel[self.vi]
        )

        task(A, posture, 0.03)
        # Reforça especificamente o cotovelo esquerdo; os pesos
        # variam de acordo com a fase do movimento.
        if phase in ["SUBIR", "DESCER", "ACOMPANHAR"]:
            elbow = self.names["cotovelo_esq"]
            task(
                A[elbow : elbow + 1],
                posture[elbow : elbow + 1],
                1.4 if phase == "DESCER" else 1.0 if phase == "SUBIR" else 3.0,
            )
        if phase == "SUBIR":
            elbow = self.names["cotovelo_dir"]
            task(A[elbow : elbow + 1], posture[elbow : elbow + 1], 2.0)
        # As rotações axiais recebem uma preferência de postura;
        # essa preferência é menor durante subida e descida.
        if phase != "ESTABILIZAR":
            twists = [self.names[name] for name in ["ombro_esq_axial", "pronacao_esq"]]
            task(
                A[twists], posture[twists], 0.1 if phase in ["SUBIR", "DESCER"] else 3.0
            )
        # A postura final dos braços é ativada progressivamente
        if finish > 0.1:
            arms = [self.names[name] for name in POSTURA_FINAL]
            task(A[arms], posture[arms], 0.8 * finish)
        # A partir desta fase, reforça-se a configuração da perna
        # esquerda de apoio e a orientação dos dedos direitos
        if finish > 0.3:
            knee = self.names["joelho_esq"]
            task(A[knee : knee + 1], posture[knee : knee + 1], 3.0)
            toe = self.names["dedos_dir_pitch"]
            task(A[toe : toe + 1], posture[toe : toe + 1], 3.0)
        neck = [
            i
            for i, j in enumerate(self.ids)
            if m.joint(int(j)).name.startswith("pescoco")
        ]
        task(A[neck], posture[neck], 3.0)
        # Impedir que a aceleração empurre as articulações para fora dos limites.
        q = d.qpos[self.qi]
        v = d.qvel[self.vi]
        # Restrições de aceleração com margem de 0,02 rad aos limites
        # angulares, acompanhadas de amortecimento da velocidade.
        ranges = m.jnt_range[self.ids]
        constrain(
            A,
            80 * (ranges[:, 0] + 0.02 - q) - 18 * v,
            80 * (ranges[:, 1] - 0.02 - q) - 18 * v,
        )

        Aall = sp.csc_matrix(np.vstack(constraints))
        H = (H + H.T) / 2
        solver = osqp.OSQP(algebra="builtin")

        solver.setup(
            P=sp.csc_matrix(H),
            q=g,
            A=Aall,
            l=np.array(lower),
            u=np.array(upper),
            verbose=False,
            eps_abs=2e-3,
            eps_rel=2e-3,
            max_iter=4000,
            polishing=False,
        )
        # Estados 1 e 2 correspondem a soluções aceites pelo programa.
        # Outros estados indicam falha, inviabilidade ou falta de convergência.
        solution = solver.solve(raise_error=False)
        if solution.info.status_val not in [1, 2]:
            self.failures += 1
            self.consecutive_failures += 1
            if self.consecutive_failures > 5:
                raise RuntimeError(
                    "O controlador perdeu uma solução admissível: "
                    + solution.info.status
                )
            if self.failures % 100 == 1:
                print("QP", solution.info.status, "time", d.time, flush=True)
            # Mantém o último comando válido apenas enquanto a falha
            # não persiste além do limite definido acima.
            return self.last
        self.consecutive_failures = 0
        # O único resultado enviado ao simulador são os binários abaixo.
        self.pred = solution.x.copy()
        # Recupera binários do vetor ótimo e limita-os à gama dos atuadores.
        tau = torque @ solution.x + bias[self.vi]
        self.last = np.clip(tau, limits[:, 0], limits[:, 1])
        return self.last
