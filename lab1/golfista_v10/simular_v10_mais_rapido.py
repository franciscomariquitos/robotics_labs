"""Swing por objetivos espaciais; binários calculados por dinâmica inversa."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = os.environ.get("GOLF_BLAS_THREADS", "1")
from pathlib import Path
import numpy as np, mujoco
from scipy.spatial.transform import Rotation
from controle_corpo import ControleCorpo
from rotacoes import rotvec

P = Path(__file__).resolve().parent

# Ajuste global do ritmo do gesto. Mantém a mesma geometria/poses; apenas torna
# as tarefas do taco mais rápidas. 1.25 = aproximadamente 25% mais agressivo.
FATOR_VELOCIDADE_SWING = 1.25


class Simulacao:
    def __init__(self, visual=True, bola_dx=0.0):
        """Carrega o esqueleto físico e, opcionalmente, a aparência humana."""
        self.bola_dx = bola_dx
        self.m = mujoco.MjModel.from_xml_path(
            str(P / ("golfista.xml" if visual else "golfista_fisica.xml"))
        )
        self.d = mujoco.MjData(self.m)
        m = self.m
        d = self.d
        self.ids = m.actuator_trnid[:, 0]
        self.qi = m.jnt_qposadr[self.ids]
        self.vi = m.jnt_dofadr[self.ids]
        self.reiniciar()

    def reiniciar(self):
        """Define a pose apenas no reinício e limpa todos os estados de controlo."""
        m, d = self.m, self.d
        mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        self.ballq = int(m.joint("bola_livre").qposadr[0])
        self.ballv = int(m.joint("bola_livre").dofadr[0])
        d.qpos[self.ballq] += self.bola_dx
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
        self.fase = "ESTABILIZAR"
        self.impacto = None
        self.eventos = []
        self.count = 0
        self.stable = 0.0
        self.finish = 0.0
        self.ctrl = ControleCorpo(m, d, self.ids)
        self.J = np.zeros((3, m.nv))
        self.Jr = self.J.copy()
        self.original = d.qpos[self.qi].copy()
        self.names = {m.joint(int(j)).name: i for i, j in enumerate(self.ids)}

    def mudar(self, f):
        self.fase = f
        self.eventos.append({"fase": f, "instante_s": self.d.time})
        print(round(self.d.time, 3), f, flush=True)

    def passo(self):
        """Mede contactos e estado; comanda motores antes de avançar a física."""
        m, d = self.m, self.d
        tip = d.geom("cabeca_taco").xpos.copy()
        grip = d.body("taco").xpos.copy()
        mujoco.mj_jac(m, d, self.J, self.Jr, tip, self.club)
        v = self.J @ d.qvel
        omega = self.Jr @ d.qvel
        g1, g2 = d.contact.geom1, d.contact.geom2
        # A bola só conta como atingida quando existe um contacto físico real.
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
        if self.fase == "ESTABILIZAR":
            self.stable = (
                self.stable + m.opt.timestep
                if np.linalg.norm(d.qvel[:3]) < 0.02 and np.linalg.norm(v) < 0.1
                else 0
            )
            if self.stable > 0.3:
                self.mudar("SUBIR")
        elif self.fase == "SUBIR":
            if np.linalg.norm(grip - (self.grip0 + [-0.08, -0.58, 0.62])) < 0.13:
                self.mudar("DESCER")
        elif self.fase == "DESCER":
            if tip[1] > self.ball0[1] + 0.15 and self.impacto is None:
                self.falhou = True
                self.lancamento = d.time
                print("A bola não foi atingida. A terminar o gesto em segurança.")
                self.mudar("ACOMPANHAR")
        elif self.fase == "ACOMPANHAR":
            if tip[2] > 1.65 and tip[1] > 0.4:
                self.mudar("FINALIZAR")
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
            self.finish = min(
                1.0,
                self.finish + 0.8 * FATOR_VELOCIDADE_SWING * m.opt.timestep,
            )
        # O ritmo mais rápido muda os objetivos do controlador. A física
        # continua a 2000 Hz e os binários são recalculados a 250 Hz.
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
                # Mantém o mesmo alvo do backswing, mas chega lá mais depressa.
                pos_gain = 32.0 * FATOR_VELOCIDADE_SWING**2
                damping = 13.0 * FATOR_VELOCIDADE_SWING
                point = grip
                goal = self.grip0 + [-0.08, -0.58, 0.62]
                orientgoal = (
                    Rotation.from_rotvec(
                        np.array([0.866, 0, 0.5]) * np.deg2rad(-155)
                    ).as_matrix()
                    @ self.R0
                )
            elif phase in ["DESCER", "FALHOU"]:
                R = d.geom("cabeca_taco").xmat.reshape(3, 3)
                height = abs(R[2]) @ m.geom_size[self.clubgeom]
                zgoal = max(self.ball0[2] - 0.005, height + 0.001)
                vel = FATOR_VELOCIDADE_SWING * np.array(
                    [
                        10 * (self.ball0[0] - tip[0]),
                        9.5 / (1 + 4 * max(0, tip[2] - zgoal)),
                        15 * (zgoal - tip[2]),
                    ]
                )
                vel *= min(
                    1.0,
                    (14 * FATOR_VELOCIDADE_SWING)
                    / max(np.linalg.norm(vel), 1e-6),
                )
                goal = (
                    tip
                    + (vel - v)
                    * (30 * FATOR_VELOCIDADE_SWING)
                    / pos_gain
                )
                damping = 0.0
            elif phase == "ACOMPANHAR":
                goal = self.ball0 + [-0.25, 1.0, 1.7]
                pos_gain = 90.0 * FATOR_VELOCIDADE_SWING**2
                damping = 12.0 * FATOR_VELOCIDADE_SWING
            else:
                point = grip
                R = d.body("tronco").xmat.reshape(3, 3)
                goal = d.geom("cabeca").xpos + R @ np.array([-0.12, 0.24, 0.02])
            mujoco.mj_jac(m, d, self.J, self.Jr, point, self.club)
            vpoint = self.J @ d.qvel
            acc = pos_gain * (goal - point) - damping * vpoint
            Rhead = d.geom("cabeca_taco").xmat.reshape(3, 3)
            er = rotvec(orientgoal @ Rhead.T)
            if phase in ["SUBIR", "ACOMPANHAR", "FINALIZAR", "CONCLUIDO"]:
                shaft = d.body("taco").xmat.reshape(3, 3) @ np.array([0, 0, -1.0])
                target = (
                    (orientgoal @ self.R0.T @ (self.tip0 - self.grip0))
                    if phase == "SUBIR"
                    else d.body("tronco").xmat.reshape(3, 3)
                    @ np.array([-0.9, -0.1, -0.4])
                )
                if phase == "ACOMPANHAR":
                    target = np.array([-0.2, 0.8, 0.6])
                target /= np.linalg.norm(target)
                ax = np.cross(shaft, target)
                er = (
                    ax
                    * np.arctan2(np.linalg.norm(ax), shaft @ target)
                    / max(1e-6, np.linalg.norm(ax))
                )
            if phase == "DESCER":
                face = Rhead[:, 0]
                target = self.R0[:, 0]
                ax = np.cross(face, target)
                er = (
                    ax
                    * np.arctan2(np.linalg.norm(ax), face @ target)
                    / max(1e-6, np.linalg.norm(ax))
                )
            rot_gain = (
                35 if phase == "SUBIR" else 180 if phase == "DESCER" else 65
            ) * FATOR_VELOCIDADE_SWING**2
            rot_damping = (
                12 if phase == "SUBIR" else 28 if phase == "DESCER" else 14
            ) * FATOR_VELOCIDADE_SWING
            rotacc = rot_gain * er - rot_damping * omega
            post["tronco_yaw"] = np.deg2rad(
                -35 if phase == "SUBIR" else (35 * self.finish)
            )
            post["tronco_pitch"] = self.original[self.names["tronco_pitch"]] * (
                1 - self.finish
            )
            if self.finish > 0.3:
                post["joelho_esq"] = np.deg2rad(15)
            post["pescoco_pitch"] = self.original[self.names["pescoco_pitch"]] * (
                1 - self.finish
            )
            post["dedos_dir_pitch"] = np.deg2rad(-30) * self.finish
            post["cotovelo_esq"] = np.deg2rad(15 if self.finish < 0.5 else 105)
            post["cotovelo_dir"] = np.deg2rad(
                85 if phase == "SUBIR" or self.finish > 0.5 else 30
            )
            d.ctrl[:] = self.ctrl.solve(
                d,
                phase,
                point,
                self.club,
                np.clip(
                    acc,
                    -120 * FATOR_VELOCIDADE_SWING,
                    120 * FATOR_VELOCIDADE_SWING,
                ),
                np.clip(
                    rotacc,
                    -140 * FATOR_VELOCIDADE_SWING,
                    140 * FATOR_VELOCIDADE_SWING,
                ),
                post,
                self.finish,
            )
        self.count += 1
        mujoco.mj_step(m, d)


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
    args = parser.parse_args()
    if args.testar:
        from verificar import verificar

        result = verificar(
            # Testar este controlador, e não o ficheiro da variante normal.
            Path(__file__).name, args.duracao, True, args.bola_dx, "resultado_rapido"
        )
        raise SystemExit(0 if result["aprovado"] else 1)

    import mujoco.viewer

    sim = Simulacao(bola_dx=args.bola_dx)
    state = {"pause": args.estatico, "reset": False, "follow": False}
    lock = threading.Lock()

    def key(code):
        with lock:
            if code == 32:
                state["pause"] = not state["pause"]
            elif code == 82:
                state["reset"] = True
            elif code == 66:
                state["follow"] = not state["follow"]

    print(
        "Espaço: pausa/continuar | R: reiniciar | B: seguir a bola | fechar a janela: sair"
    )
    print("O movimento é calculado em direto pelos motores e pelos contactos físicos.")
    with mujoco.viewer.launch_passive(sim.m, sim.d, key_callback=key) as viewer:
        viewer.cam.lookat[:] = [0.15, 0.0, 1.10]
        viewer.cam.distance = 4.0
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -12
        viewer.opt.geomgroup[3] = 0
        viewer.opt.geomgroup[4] = 1
        viewer.opt.sitegroup[3] = 0
        while viewer.is_running():
            start = time.perf_counter()
            with lock:
                selected = state.copy()
                state["reset"] = False
            with viewer.lock():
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
