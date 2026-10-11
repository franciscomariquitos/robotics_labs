"""Swing dinâmico por fases: mede o estado e envia binários aos motores."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = os.environ.get("GOLF_BLAS_THREADS", "1")
from pathlib import Path
import numpy as np, mujoco
from scipy.spatial.transform import Rotation
from controlo_corpo import ControloCorpo
from aux import rotvec
from arco_taco import POSTURA_FINAL
from arco_taco import ArcoTaco
# Alterna a representação visual
from aux import aplicar_modo

P = Path(__file__).resolve().parent


class Simulacao:
    # Parâmetros: visual seleciona apenas a aparência; bola_dx desloca a bola
    # no eixo x; fator_velocidade escala referências e ganhos do controlador
    def __init__(self, visual=True, bola_dx=0.0, fator_velocidade=1.0):
        """Carrega sempre a mesma física; visual controla só o desenho na janela."""
        self.fator = float(fator_velocidade)
        self.bola_dx = bola_dx
        self.visual = bool(visual)
        # MjModel contém a descrição fixa: corpos, massas, juntas, atuadores e contactos
        self.m = mujoco.MjModel.from_xml_path(str(P / "golfista.xml"))
        # MjData contém as variáveis dinâmicas: posições, velocidades, forças e tempo
        self.d = mujoco.MjData(self.m)
        m = self.m
        d = self.d
        self.ids = m.actuator_trnid[:, 0]
        # Índice inicial de qpos para cada junta atuada (posição generalizada).
        self.qi = m.jnt_qposadr[self.ids]
        # Índice inicial de qvel para cada junta atuada (grau de liberdade).
        self.vi = m.jnt_dofadr[self.ids]
        self.reiniciar()


    # Reiniciar o ensaio
    def reiniciar(self):
        """Repõe a preparação e limpa o controlador; aqui é legítimo definir qpos."""
        m, d = self.m, self.d
        # Aplicar a keyframe 0 do XML: postura e velocidades iniciais especificadas
        mujoco.mj_resetDataKeyframe(m, d, 0)
        # Recalcular geometrias e variáveis dependentes do estado restaurado
        mujoco.mj_forward(m, d)
        self.ballq = int(m.joint("bola_livre").qposadr[0])
        self.ballv = int(m.joint("bola_livre").dofadr[0])
        d.qpos[self.ballq] += self.bola_dx
        # Atualizar as posições globais após deslocar a bola
        mujoco.mj_forward(m, d)
        self.club = m.body("taco").id
        self.clubgeom = m.geom("cabeca_taco").id
        self.ballgeom = m.geom("bola_geom").id
        self.R0 = d.geom("cabeca_taco").xmat.reshape(3, 3).copy()
        self.grip0 = d.body("taco").xpos.copy()
        self.tip0 = d.geom("cabeca_taco").xpos.copy()
        self.ball0 = d.qpos[self.ballq : self.ballq + 3].copy()
        self.lancamento = None
        self.falhou = False
        self.finish_stable = 0.0
        # Máquina de estados: ESTABILIZAR → SUBIR → DESCER → ACOMPANHAR → FINALIZAR → CONCLUIDO
        self.fase = "ESTABILIZAR"
        self.impacto = None
        self.eventos = []
        self.count = 0
        self.stable = 0.0
        self.finish = 0.0
        self.raio_saida = None
        self.ctrl = ControloCorpo(m, d, self.ids, fator=self.fator)
        # Travagem dinâmica da cabeça do taco após o impacto.
        self.ctrl.travar_saida = 50.0
        # ArcoTaco calcula referências de movimento em função da geometria/ângulo
        self.arco = ArcoTaco(m, self.ball0, self.R0, self.fator)
        self.J = np.zeros((3, m.nv))
        self.Jr = self.J.copy()
        self.original = d.qpos[self.qi].copy()
        # Associar nome da junta ao índice correspondente em self.original
        self.names = {m.joint(int(j)).name: i for i, j in enumerate(self.ids)}

    # Gestao da transicoes
    def mudar(self, f):
        self.fase = f
        if f == "ACOMPANHAR":
            self.raio_saida = float(
                np.linalg.norm(
                    self.d.geom("cabeca_taco").xpos - self.d.geom("tronco_geom").xpos
                )
            )
        # Guardar histórico com o tempo da simulação    
        self.eventos.append({"fase": f, "instante_s": self.d.time})
        print(round(self.d.time, 3), f, flush=True)


    def passo(self, estado_preparado=False):
        """Avança 0,5 ms de física, usando a medição atual para controlar o gesto."""
        m, d = self.m, self.d
        # Atualizar contactos, Jacobianos e forças passivas ANTES de controlar.
        # Ler os resultados deixados por mj_step misturava qpos atual com
        # geometrias do passo anterior; o viewer podia alterar essa defasagem.
        if not estado_preparado:
            mujoco.mj_step1(m, d)

        # Medir as posições globais da cabeça do taco e da zona da pega
        tip = d.geom("cabeca_taco").xpos.copy()
        grip = d.body("taco").xpos.copy()
        mujoco.mj_jac(m, d, self.J, self.Jr, tip, self.club)
        v = self.J @ d.qvel
        omega = self.Jr @ d.qvel
        g1, g2 = d.contact.geom1, d.contact.geom2
        # Só há lançamento registado quando MuJoCo deteta contacto taco-bola
        hit = bool(
            np.any(
                ((g1 == self.clubgeom) & (g2 == self.ballgeom))
                | ((g2 == self.clubgeom) & (g1 == self.ballgeom))
            )
        )
        if hit and self.impacto is None:
            self.impacto = d.time
            self.lancamento = d.time
            self.mudar("ACOMPANHAR")
        # As fases mudam por condições do estado: equilíbrio, proximidade ao alvo, impacto e imobilidade
        if self.fase == "ESTABILIZAR":
            self.stable = (
                self.stable + m.opt.timestep
                if np.linalg.norm(d.qvel[:3]) < 0.02 and np.linalg.norm(v) < 0.1
                else 0
            )
            if self.stable > 0.3:
                self.mudar("SUBIR")
        # FASE 2 - SUBIR (backswing): só iniciar a descida quando todas as condições de postura e posição forem satisfeitas em simultâneo.
        elif self.fase == "SUBIR":
            if (
                np.linalg.norm(grip - (self.grip0 + [-0.25, -0.50, 0.64])) < 0.16
                # A pega deve estar aproximadamente à altura da cabeça
                and grip[2] > d.geom("cabeca").xpos[2] - 0.06
                and -(
                    d.body("tronco").xmat.reshape(3, 3).T
                    @ (d.body("cotovelo_body_dir").xpos - d.body("braco_dir").xpos)
                )[1]
                > 0.16
                # Exigir flexão do cotovelo direito superior a 95°
                and d.joint("cotovelo_dir").qpos[0] > np.deg2rad(95)
                and d.body("cotovelo_body_dir").xpos[2] < grip[2] - 0.06
            ):
                self.mudar("DESCER")

        # FASE 3 - DESCER (downswing): se o taco ultrapassar a bola sem contacto, assinalar falha e avançar para uma saída controlada     
        elif self.fase == "DESCER":
            if tip[1] > self.ball0[1] + 0.15 and self.impacto is None:
                self.falhou = True
                self.lancamento = d.time
                print("A bola não foi atingida. A terminar o gesto em segurança.")
                self.mudar("ACOMPANHAR")

        # FASE 4 — ACOMPANHAR: continuar o arco de saída até o ângulo medido        
        elif self.fase == "ACOMPANHAR":
            # Conservar o raio até o taco ter percorrido ~115° após o ponto
            # inferior. Só então dobrar os cotovelos para a pose de chegada.
            if self.arco.medir(d)[6] > 2.0:
                self.mudar("FINALIZAR")

        # FASE 5 — FINALIZAR: declarar conclusão apenas se o movimento estiver praticamente parado durante mais de 0,5 s        
        elif self.fase == "FINALIZAR":
            quiet = (
                self.finish > 0.99
                and np.linalg.norm(v) < 0.18
                and np.linalg.norm(d.qvel[:3]) < 0.06
            )
            self.finish_stable = self.finish_stable + m.opt.timestep if quiet else 0.0
            if self.finish_stable > 0.5:
                self.mudar("CONCLUIDO")
        if self.lancamento is not None:
            self.finish = min(1.0, self.finish + 0.8 * self.fator * m.opt.timestep)
        # Física a 2000 Hz; novo cálculo de binários de 8 em 8 passos = 250 Hz
        # Entre cálculos, os motores mantêm o último comando
        if self.count % 8 == 0:
            phase = self.fase
            point = tip
            orientgoal = self.R0
            post = {}
            pos_gain = 70.0
            damping = 16.0
            if phase == "ESTABILIZAR":
                goal = self.tip0
            elif phase == "SUBIR":
                pos_gain = 32.0 * self.fator**2
                damping = 13.0 * self.fator
                point = grip
                goal = self.grip0 + [-0.25, -0.50, 0.64]
                orientgoal = (
                    Rotation.from_rotvec(
                        np.array([0.866, 0, 0.5]) * np.deg2rad(-155)
                    ).as_matrix()
                    @ self.R0
                )
            # DESCER: controlar a trajetória e a velocidade do taco até à bola
            elif phase in ["DESCER", "FALHOU"]:

                # Obter a orientação atual da cabeça do taco
                R = d.geom("cabeca_taco").xmat.reshape(3, 3)

                # Calcular a extensão vertical da cabeça do taco.
                height = abs(R[2]) @ m.geom_size[self.clubgeom]

                # Definir a altura-alvo, evitando o contacto com o chão.
                zgoal = max(self.ball0[2] - 0.005, height + 0.001)

                # Corrigir a direção e a altura para atingir a bola.
                vel = self.fator * np.array(
                    [
                        25 * (self.ball0[0] - tip[0]),9.5/ (1+ 4 * max(0, tip[2] - zgoal)+ 8 * abs(self.ball0[0] - tip[0])),50 * (zgoal - tip[2]),
                    ]
                )

                # Calcular as referências de aceleração, orientação e velocidade angular do taco.
                arcacc, orientarc, arcvel = self.arco.comando(d)

                # Medir o ângulo atual do arco
                theta = self.arco.medir(d)[6]

                # Calcular a transição gradual entre o arco e a correção do impacto.
                aproxima = np.clip((theta + 1.05) / 0.85, 0.0, 1.0)
                aproxima = aproxima**2 * (3 - 2 * aproxima)

                # Calcular o progresso da descida
                progresso = np.clip(1 - theta / self.arco.angulo_inicial, 0.0, 1.0)

                # Definir uma velocidade de referência crescente até ao impacto
                velocidade = self.fator * np.sqrt(0.8**2 + 7.5**2 * progresso**1.5)

                # Ajustar o módulo do vetor de velocidade à referência calculada.
                vel *= velocidade / max(np.linalg.norm(vel), 1e-6)

                # Calcular a aceleração necessária para corrigir o erro de velocidade
                localacc = (vel - v) * (30 * self.fator)

                # Limitar a correção vertical para evitar movimentos bruscos
                localacc[2] -= np.clip(
                    650 * self.fator**2 * (tip[2] - zgoal),
                    -15 * self.fator**2,
                    15 * self.fator**2,
                )

                # Combinar a aceleração do arco com a correção perto da bola.
                arcacc = (1 - aproxima) * arcacc + aproxima * localacc

                # Calcular a velocidade de referência a partir da aceleração.
                vel = v + arcacc / (30 * self.fator)

                # Ajustar gradualmente a orientação da cabeça do taco para o impacto.
                orientgoal = (
                    Rotation.from_rotvec(
                        rotvec(self.R0 @ orientarc.T) * aproxima
                    ).as_matrix()
                    @ orientarc #multiplicacao das matrizes
                )

                # Definir a posição-alvo a partir da aceleração pretendida.
                goal = tip + (vel - v) * (30 * self.fator) / pos_gain

                # Desativar o amortecimento adicional, já considerado no controlo.
                damping = 0.0

            # ACOMPANHAR: elevar a pega do taco pelo exterior do tronco.
            elif phase == "ACOMPANHAR":
                point = grip
                R = d.body("tronco").xmat.reshape(3, 3)

                # Definir a posição-alvo da pega relativamente ao tronco.
                goal = d.geom("cabeca").xpos + R @ np.array([0.24, 0.30, 0.08])
                pos_gain = 90.0 * self.fator**2
                damping = 12.0 * self.fator

            else:
                point = grip
                R = d.body("tronco").xmat.reshape(3, 3)

                # Definir a posição-alvo da pega para a postura final.
                goal = d.geom("cabeca").xpos + R @ np.array([0.10, 0.30, 0.04])

            # Aumentar o amortecimento para estabilizar a posição final.
            if phase in ["FINALIZAR", "CONCLUIDO"]:
                damping = 24.0 * self.fator

            # Calcular o Jacobiano e a velocidade do ponto controlado.
            mujoco.mj_jac(m, d, self.J, self.Jr, point, self.club)
            vpoint = self.J @ d.qvel

            # Calcular a aceleração de referência através de um controlador PD
            acc = pos_gain * (goal - point) - damping * vpoint

            # Obter a orientação atual e calcular o erro de rotação
            Rhead = d.geom("cabeca_taco").xmat.reshape(3, 3)
            er = rotvec(orientgoal @ Rhead.T)

            # Controlar a direção da haste durante a subida e a finalização
            if phase in ["SUBIR", "ACOMPANHAR", "FINALIZAR", "CONCLUIDO"]:

                # Calcular a direção atual da haste do taco
                shaft = d.body("taco").xmat.reshape(3, 3) @ np.array([0, 0, -1.0])

                # Definir a direção desejada da haste conforme a fase.
                target = (
                    (orientgoal @ self.R0.T @ (self.tip0 - self.grip0))
                    if phase == "SUBIR"
                    else d.body("tronco").xmat.reshape(3, 3)
                    @ np.array([-0.9, -0.1, -0.4])
                )

                # Ajustar a direção da haste durante o acompanhamento.
                if phase == "ACOMPANHAR":
                    target = np.array([-0.2, 0.8, 0.6])

                # Normalizar o vetor da direção desejada.
                target /= np.linalg.norm(target)

                # Calcular o erro angular entre as direções atual e desejada.
                ax = np.cross(shaft, target)
                er = (
                    ax
                    * np.arctan2(np.linalg.norm(ax), shaft @ target)
                    / max(1e-6, np.linalg.norm(ax))
                )
            # DESCER: corrigir a orientação da face do taco para o impacto.
            if phase == "DESCER":
                er = rotvec(orientgoal @ Rhead.T)

            # Calcular a aceleração angular com ganhos ajustados à fase do swing.
            rotacc = (
                35 if phase == "SUBIR" else (180 if phase == "DESCER" else 65)
            ) * self.fator**2 * er - (
                12
                if phase == "SUBIR"
                else (
                    28
                    if phase == "DESCER"
                    else 22 if phase in ["FINALIZAR", "CONCLUIDO"] else 14
                )
            ) * self.fator * omega

            # Combinar o controlo do arco com a correção angular durante a descida
            if phase == "DESCER":
                rotacc = (1 - aproxima) * (
                    100 * self.fator**2 * er + 22 * self.fator * (arcvel - omega)
                ) + aproxima * rotacc

            # Definir as referências articulares para cada fase do swing.
            post["tronco_yaw"] = np.deg2rad(
                -35 if phase == "SUBIR" else (35 * self.finish)
            )

            # Ajustar gradualmente a inclinação do tronco.
            post["tronco_pitch"] = self.original[self.names["tronco_pitch"]] * (
                1 - self.finish
            )

            # Fletir o joelho esquerdo durante a finalização.
            if self.finish > 0.3:
                post["joelho_esq"] = np.deg2rad(15)

            # Ajustar gradualmente a inclinação do pescoço.
            post["pescoco_pitch"] = self.original[self.names["pescoco_pitch"]] * (
                1 - self.finish
            )

            # Rodar os dedos do pé direito durante a finalização.
            post["dedos_dir_pitch"] = np.deg2rad(-30) * self.finish

            # Definir a flexão dos cotovelos conforme a fase do swing.
            post["cotovelo_esq"] = np.deg2rad(
                25 if phase == "SUBIR" else 65 if phase == "DESCER"
                else 15 if self.finish < 0.5 else 105
            )

            post["cotovelo_dir"] = np.deg2rad(
                110 if phase == "SUBIR" else 85 if self.finish > 0.5 else 30
            )

            # Ajustar as rotações dos braços para manter uma pega adequada.
            if phase != "ESTABILIZAR":
                post["ombro_esq_axial"] = np.deg2rad(
                    -25 if phase == "SUBIR" else 20 * self.finish
                )

                post["pronacao_esq"] = np.deg2rad(
                    25 if phase == "SUBIR" else -40 - 30 * self.finish
                )

                post["pronacao_dir"] = np.deg2rad(
                    25 if phase == "SUBIR" else -20 + 75 * self.finish
                )
            if self.finish > 0.1:
                post.update(
                    {name: np.deg2rad(value) for name, value in POSTURA_FINAL.items()}
                )
            d.ctrl[:] = self.ctrl.solve(
                d,
                phase,
                point,
                self.club,
                np.clip(acc, -120 * self.fator, 120 * self.fator),
                np.clip(rotacc, -140 * self.fator, 140 * self.fator),
                post,
                self.finish,
                self.raio_saida if phase == "ACOMPANHAR" else None,
            )
        self.count += 1
        mujoco.mj_step2(m, d)  # Integra velocidades/posições a partir das forças.

# EXECUÇÃO DO PROGRAMA E INTERFACE DE LINHA DE COMANDOS
def main():
    import argparse
    import threading
    import time

    parser = argparse.ArgumentParser(
        description="Golfista dinâmico: comandos nos motores, sem animação de qpos."
    )
    parser.add_argument(
        "--testar", action="store_true", help="Executar sem janela e gravar medições."
    )
    parser.add_argument(
        "--duracao",
        type=float,
        default=20.0,
        help="Duração do teste, em segundos simulados.",
    )
    parser.add_argument(
        "--bola-dx",
        type=float,
        default=0.0,
        help="Desvio inicial lateral da bola, em metros.",
    )
    parser.add_argument(
        "--estatico", action="store_true", help="Abrir em pausa; Espaço inicia o swing."
    )
    parser.add_argument(
        "--fisica", action="store_true", help="Mostrar apenas os corpos físicos, sem MakeHuman."
    )
    parser.add_argument(
        "--fator-velocidade", type=float, default=1.0,
        help="Fator de velocidade/ganhos do swing: 1.0 normal, 1.10 variante rápida.",
    )
    parser.add_argument(
        "--visualizacao", choices=("realista", "fisica"), default="realista",
        help="Representação gráfica; não modifica a física (tecla V alterna).",
    )
    parser.add_argument(
        "--saida", default=None,
        help="Prefixo dos ficheiros do ensaio quando se utiliza --testar.",
    )

    # Ler argumentos fornecidos pelo utilizador na linha de comandos.
    args = parser.parse_args()
    # Rejeitar valores não finitos, nulos ou negativos antes da simulação
    if not np.isfinite(args.fator_velocidade) or args.fator_velocidade <= 0:
        parser.error("--fator-velocidade tem de ser positivo e finito.")
    # Escolher pele MakeHuman ou corpos físicos
    realista = not (args.fisica or args.visualizacao == "fisica")
    prefixo = args.saida or (
        "resultado_rapido" if args.fator_velocidade != 1.0 else "resultado"
    )
    # executar a simulação sem abrir a janela gráfica do MuJoCo
    if args.testar:
        from ferramentas.verificar import verificar

        result = verificar(
            segundos=args.duracao, visual=realista, desvio=args.bola_dx,
            prefixo=prefixo, fator_velocidade=args.fator_velocidade,
        )
        raise SystemExit(0 if result["aprovado"] else 1)

    import mujoco.viewer

    sim = Simulacao(
        visual=realista, bola_dx=args.bola_dx,
        fator_velocidade=args.fator_velocidade,
    )
    state = {"pause": args.estatico, "reset": False, "follow": False,
             "realista": realista}

    # Evitar leituras/escritas simultâneas inconsistentes do estado das teclas         
    lock = threading.Lock()

    # Associar atalhos: Espaço pausa, R reinicia, B segue a bola, V muda apenas a aparência. O callback não altera diretamente a dinâmica.
    def key(code):
        with lock:
            if code == 32:
                state["pause"] = not state["pause"]
            elif code == 82:
                state["reset"] = True
            elif code == 66:
                state["follow"] = not state["follow"]
            elif code == 86:
                state["realista"] = not state["realista"]

    print(
        "Espaço: pausa/continuar | R: reiniciar | B: seguir a bola | V: mudar visualização | fechar: sair"
    )
    print("O movimento é calculado em direto pelos motores e pelos contactos físicos.")
    # Iniciar o viewer passivo com acesso ao modelo e ao estado da simulaçao
    with mujoco.viewer.launch_passive(sim.m, sim.d, key_callback=key) as viewer:
        # Configurar centro, distância, azimute e elevação da câmara inicial
        viewer.cam.lookat[:] = [0.15, 0.0, 1.10]
        viewer.cam.distance = 4.0
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -12
        aplicar_modo(viewer.opt, realista)
        while viewer.is_running():
            start = time.perf_counter()
            # Copiar as opções de interface sob proteção do mutex
            with lock:
                selected = state.copy()
                state["reset"] = False
            with viewer.lock():
                aplicar_modo(viewer.opt, selected["realista"])
                if selected["reset"]:
                    sim.reiniciar()
                if not selected["pause"]:
                    for _ in range(20):
                        sim.passo()
                if selected["follow"]:
                    viewer.cam.lookat[:] = sim.d.qpos[sim.ballq : sim.ballq + 3]
            viewer.sync()
            time.sleep(
                max(0.0, 20 * sim.m.opt.timestep - (time.perf_counter() - start))
            )


if __name__ == "__main__":
    main()
