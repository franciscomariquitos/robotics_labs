"""Dinâmica inversa com apoio no chão e pega bilateral.
Só devolve binários: não modifica qpos nem aplica forças externas.
"""

import numpy as np
import scipy.sparse as sp
import osqp
import mujoco
from rotacoes import rotvec, rot_z, rot_y


class ControleCorpo:
    """Calcula binários conciliando o gesto, apoio, pega e limites articulares."""
    def __init__(self, m, d, ids):
        self.m = m
        self.ids = ids
        self.vi = m.jnt_dofadr[ids]
        self.qi = m.jnt_qposadr[ids]
        self.n = int(m.joint("bola_livre").dofadr[0])
        self.nx = self.n + 24
        self.M = np.zeros((m.nv, m.nv))
        self.previous = {}
        self.lasttime = None
        self.feet = {
            s: d.site("apoio_esq" if s == "esq" else "apoio_dir_ponta").xpos.copy()
            for s in ["esq", "dir"]
        }
        self.initial = d.qpos.copy()
        self.base = d.qpos[:3].copy()
        self.qref = d.qpos[self.qi].copy()
        self.names = {m.joint(int(j)).name: i for i, j in enumerate(ids)}
        self.com0 = d.subtree_com[m.body("pelvis").id].copy()
        self.failures = 0
        self.consecutive_failures = 0
        self.last = np.zeros(m.nu)

    def jac(self, d, point, body):
        """Jacobiano de posição/orientação: relaciona velocidades articulares e do ponto."""
        jp = np.zeros((3, self.m.nv))
        jr = jp.copy()
        mujoco.mj_jac(self.m, d, jp, jr, point, body)
        return np.vstack([jp, jr])[:, : self.n]

    def drift(self, key, J, d, dt):
        """Estima a parcela de aceleração causada pela variação do Jacobiano."""
        out = (
            np.zeros(J.shape[0])
            if key not in self.previous
            else ((J - self.previous[key]) / dt) @ d.qvel[: self.n]
        )
        self.previous[key] = J.copy()
        return np.clip(out, -180, 180)

    def solve(self, d, phase, point, body, acc, rotacc, postgoals, finish):
        """Resolve a dinâmica inversa limitada e devolve apenas comandos dos motores.

        As forças de apoio são variáveis do problema de otimização. Não são
        aplicadas como forças externas: MuJoCo calcula os contactos efetivos.
        """
        m = self.m
        n = self.n
        nx = self.nx
        dt = 0.002 if self.lasttime is None else max(d.time - self.lasttime, 1e-5)
        self.lasttime = d.time
        mujoco.mj_fullM(m, d, self.M)
        M = self.M[:n, :n]
        bias = d.qfrc_bias[:n] - d.qfrc_passive[:n]
        Jfeet = []
        constraints = []
        lower = []
        upper = []
        H = np.eye(nx) * 1e-5
        g = np.zeros(nx)

        def task(A, b, w):
            nonlocal H, g
            H += w * (A.T @ A)
            g -= w * (A.T @ b)

        def pad(J):
            A = np.zeros((J.shape[0], nx))
            A[:, :n] = J
            return A

        def constrain(A, lo, hi):
            constraints.append(A)
            lower.extend(np.atleast_1d(lo))
            upper.extend(np.atleast_1d(hi))

        # Apoio esquerdo na sola; direito no antepé já existente no modelo.
        for side in ["esq", "dir"]:
            site = d.site("apoio_esq" if side == "esq" else "apoio_dir_ponta")
            bid = m.body("pe_esq" if side == "esq" else "antepe_dir").id
            J = self.jac(d, site.xpos, bid)
            R = site.xmat.reshape(3, 3)
            yaw = np.deg2rad(40) * finish if side == "dir" else 0.0
            Rgoal = rot_z(yaw)
            er = rotvec(Rgoal @ R.T)
            footgoal = self.feet[side] + (
                np.array([0, 0.055 * finish, 0]) if side == "dir" else 0
            )
            desired = np.r_[180 * (footgoal - site.xpos), 100 * er] - 30 * (
                J @ d.qvel[:n]
            )
            desired -= self.drift("foot_" + side, J, d, dt)
            # Posição, roll e pitch prioritários. Yaw direito pode rodar após impacto.
            constrain(pad(J[:5]), desired[:5], desired[:5])
            task(
                pad(J[5:]), desired[5:], 15.0 if side == "dir" and finish > 0 else 30.0
            )
        if finish > 0:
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
        patches = []
        floor = m.geom("chao").id
        for name in ["sola_esq", "sola_dir_traseira", "sola_dir"]:
            gid = m.geom(name).id
            bid = int(m.geom_bodyid[gid])
            geom = d.geom(name)
            R = geom.xmat.reshape(3, 3)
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
            Jc = self.jac(d, point0, bid)
            Jfeet.append(Jc)
            local = (
                np.array([(p - point0) @ R for p in contacts])
                if contacts
                else np.zeros((1, 3))
            )
            lx = max(abs(local[:, 0])) if contacts else 0.0
            ly = max(abs(local[:, 1])) if contacts else 0.0
            patches.append((len(contacts), lx, ly, R))
        Eall = d.efc_J.reshape(-1, m.nv)[np.asarray(d.efc_type) == 0]
        E = Eall[:6, :n]
        error = np.asarray(d.efc_pos)[np.asarray(d.efc_type) == 0][:6]
        weld_acc = -500 * error - 35 * (E @ d.qvel[:n]) - self.drift("weld", E, d, dt)
        constrain(pad(E), weld_acc, weld_acc)
        # Barreiras geométricas: preservar folga ao chão e à cabeça.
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
        for gid in candidates:
            points = np.zeros(6)
            dist = mujoco.mj_geomDistance(m, d, head, gid, 0.15, points)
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
        clubgeom = m.geom("cabeca_taco").id
        Rhead = d.geom("cabeca_taco").xmat.reshape(3, 3)
        for k, signs in enumerate(
            [(x, y, z) for x in [-1, 1] for y in [-1, 1] for z in [-1, 1]]
        ):
            corner = d.geom("cabeca_taco").xpos + Rhead @ (
                np.array(signs) * m.geom_size[clubgeom]
            )
            Jfloor = self.jac(d, corner, m.body("taco").id)[2:3]
            rate = float((Jfloor @ d.qvel[:n])[0])
            drift = self.drift("floor_" + str(k), Jfloor, d, dt)[0]
            constrain(
                pad(Jfloor), -2500 * (corner[2] - 0.002) - 100 * rate - drift, np.inf
            )
        # Equações de Newton–Euler da base livre. Forças só como incógnitas;
        # os contactos físicos do MuJoCo produzem o apoio real.
        D = np.zeros((n, nx))
        D[:, :n] = M

        for k, Jc in enumerate(Jfeet):
            D[:, n + 6 * k : n + 6 * k + 6] = -Jc.T
        D[:, n + 18 :] = -E.T
        constrain(D[:6], -bias[:6], -bias[:6])
        torque = D[self.vi]
        limits = m.actuator_ctrlrange
        constrain(torque, limits[:, 0] - bias[self.vi], limits[:, 1] - bias[self.vi])
        task(torque, -bias[self.vi], 0.0003)
        # Cones de atrito e centro de pressão dentro das áreas de apoio.
        for k, (count, lx, ly, R) in enumerate(patches):
            offset = n + 6 * k
            if not count:
                A = np.zeros((6, nx))
                A[:, offset : offset + 6] = np.eye(6)
                constrain(A, np.zeros(6), np.zeros(6))
                continue
            row = np.zeros((1, nx))
            row[0, offset + 2] = 1
            constrain(row, 0.0, 1100.0)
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
        basegoal = self.base + finish * np.array([0.075, 0.16, 0.022])
        yawgoal = np.deg2rad(15 + 28 * finish) if finish > 0 else 0.0
        if phase == "SUBIR":
            yawgoal = np.deg2rad(-12)
        elif phase == "DESCER":
            yawgoal = np.deg2rad(15)
        R = d.body("pelvis").xmat.reshape(3, 3)
        Rgoal = rot_z(yawgoal)
        er = rotvec(Rgoal @ R.T)
        Jbase = self.jac(d, d.body("pelvis").xpos, m.body("pelvis").id)
        abase = np.r_[70 * (basegoal - d.qpos[:3]), 65 * er] - 24 * (Jbase @ d.qvel[:n])
        task(pad(Jbase), abase - self.drift("base", Jbase, d, dt), 100.0)
        # Centro de massa e atitude do tronco: o taco não pode dobrar o corpo
        # até aos limites para compensar um alvo que os braços não alcançam.
        jp = np.zeros((3, m.nv))
        mujoco.mj_jacSubtreeCom(m, d, jp, m.body("pelvis").id)
        Jcom = jp[:, :n]
        comgoal = self.com0 + finish * np.array([0.035, 0.15, 0.025])
        ac = 60 * (comgoal - d.subtree_com[m.body("pelvis").id]) - 22 * (
            Jcom @ d.qvel[:n]
        )
        task(pad(Jcom[:2]), (ac - self.drift("com", Jcom, d, dt))[:2], 80.0)
        Jtr = self.jac(d, d.body("tronco").xpos, m.body("tronco").id)[3:]
        tr_yaw = np.deg2rad(
            -45
            if phase == "SUBIR"
            else (20 if phase == "DESCER" else 20 + 65 * finish if finish > 0 else 0)
        )
        Rtr = rot_y(np.deg2rad(20) * (1 - finish)) @ rot_z(tr_yaw)
        et = rotvec(Rtr @ d.body("tronco").xmat.reshape(3, 3).T)
        task(
            pad(Jtr),
            90 * et - 18 * (Jtr @ d.qvel[:n]) - self.drift("trunk", Jtr, d, dt),
            12.0,
        )
        # Tarefa do taco.
        J = self.jac(d, point, body)
        wanted = np.r_[acc, rotacc] - self.drift("club", J, d, dt)
        task(pad(J[:3]), wanted[:3], 4.0)
        projector = np.eye(3)
        if phase == "DESCER":
            face = d.geom("cabeca_taco").xmat.reshape(3, 3)[:, 0]
            projector -= np.outer(face, face)
        task(
            pad(projector @ J[3:]),
            projector @ wanted[3:],
            2.0 if finish > 0.75 or phase == "DESCER" else 0.6,
        )
        # Preferência postural suave, subordinada à tarefa e ao apoio.
        for name, value in postgoals.items():
            i = self.names[name]
            step = 3.0 * dt
            self.qref[i] += np.clip(value - self.qref[i], -step, step)
        target = self.qref
        A = np.zeros((m.nu, nx))
        A[np.arange(m.nu), self.vi] = 1
        posture = 35 * (target - d.qpos[self.qi]) - 10 * d.qvel[self.vi]
        task(A, posture, 0.03)
        if phase in ["SUBIR", "DESCER", "ACOMPANHAR"]:
            elbow = self.names["cotovelo_esq"]
            task(A[elbow : elbow + 1], posture[elbow : elbow + 1], 3.0)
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
            return self.last
        self.consecutive_failures = 0
        self.pred = solution.x.copy()
        tau = torque @ solution.x + bias[self.vi]
        self.last = np.clip(tau, limits[:, 0], limits[:, 1])
        return self.last
