"""Mede a dinâmica real; não escreve posições nem velocidades da simulação."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = os.environ.get("GOLF_BLAS_THREADS", "1")
import argparse, importlib.util, json, time
from pathlib import Path
import numpy as np
import mujoco

P = Path(__file__).resolve().parent


def verificar(
    arquivo="simular_v10.py",
    segundos=15.0,
    visual=False,
    desvio=0.0,
    prefixo="verificacao",
):
    spec = importlib.util.spec_from_file_location("swing", P / arquivo)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    s = mod.Simulacao(visual=visual, bola_dx=desvio)
    m, d = s.m, s.d
    floor = m.geom("chao").id
    head = m.geom("cabeca").id
    left = m.geom("sola_esq").id
    right = {m.geom("sola_dir").id, m.geom("sola_dir_traseira").id}
    rows = []
    metrics = []
    minsole = 10.0
    minhead = 10.0
    external_forces = False
    limit_violation = 0.0
    shaft = m.geom("haste_taco").id
    clubgeoms = {s.clubgeom, shaft, m.geom("punho_taco").id}
    headpairs = [
        int(m.pair_geom2[k]) for k in range(m.npair) if int(m.pair_geom1[k]) == head
    ] + list(clubgeoms)
    minroot = 10.0
    maxweld = 0.0
    hits = 0
    ground = 0
    headtouch = 0
    impulse = 0.0
    maxball = 0.0
    maxcontrol = 0.0
    force = np.zeros(6)
    impact_velocity = None
    J = np.zeros((3, m.nv))
    start = time.perf_counter()
    previous = ""
    count = int(round(segundos / m.opt.timestep))
    warn0 = sum(w.number for w in d.warning)
    for i in range(count):
        mujoco.mj_jac(m, d, J, None, d.geom("cabeca_taco").xpos, s.club)
        tipvelocity = J @ d.qvel
        s.passo()
        external_forces |= bool(np.any(d.qfrc_applied) or np.any(d.xfrc_applied))
        q = d.qpos[s.qi]
        ranges = m.jnt_range[s.ids]
        limit_violation = max(
            limit_violation,
            float(np.max(ranges[:, 0] - q)),
            float(np.max(q - ranges[:, 1])),
        )
        minroot = min(minroot, float(d.qpos[2]))
        maxball = max(maxball, float(np.linalg.norm(d.qvel[s.ballv : s.ballv + 3])))
        g = d.geom("cabeca_taco")
        sole = g.xpos[2] - abs(g.xmat.reshape(3, 3)[2]) @ m.geom_size[s.clubgeom]
        minsole = min(minsole, float(sole))
        totalL = 0.0
        totalR = 0.0
        strike = 0.0
        for k, c in enumerate(d.contact):
            pair = {int(c.geom1), int(c.geom2)}
            if pair == {s.clubgeom, s.ballgeom}:
                hits += 1
                mujoco.mj_contactForce(m, d, k, force)
                strike += float(force[0])
                impulse += float(force[0]) * m.opt.timestep
                if impact_velocity is None:
                    impact_velocity = tipvelocity.tolist()
            if floor in pair and bool(pair.intersection(clubgeoms)):
                ground += 1
            if head in pair:
                headtouch += 1
            if floor in pair:
                mujoco.mj_contactForce(m, d, k, force)
                if left in pair:
                    totalL += force[0]
                if right.intersection(pair):
                    totalR += force[0]
        eq = np.asarray(d.efc_type) == 0
        if np.any(eq):
            maxweld = max(maxweld, float(np.linalg.norm(d.efc_pos[eq][:3])))
        maxcontrol = max(
            maxcontrol,
            float(
                np.max(
                    abs(d.ctrl)
                    / np.maximum(
                        abs(m.actuator_ctrlrange[:, 0]), abs(m.actuator_ctrlrange[:, 1])
                    )
                )
            ),
        )
        if i % 20 == 0:
            rows.append(np.r_[d.time, d.qpos, d.qvel, d.ctrl])
            for gid in headpairs:
                minhead = min(
                    minhead, float(mujoco.mj_geomDistance(m, d, head, gid, 0.5, None))
                )
            yaws = [
                np.rad2deg(np.arctan2(d.body(n).xmat[3], d.body(n).xmat[0]))
                for n in ["pelvis", "tronco", "pe_esq", "pe_dir"]
            ]
            metrics.append(
                [
                    d.time,
                    *g.xpos,
                    *tipvelocity,
                    sole,
                    totalL,
                    totalR,
                    *yaws,
                    *d.qpos[:3],
                    float(np.linalg.norm(d.qvel[:3])),
                    float(np.linalg.norm(d.qvel[s.vi])),
                    *d.qvel[s.ballv : s.ballv + 3],
                ]
            )
        if s.fase != previous:
            print("fase", s.fase, "t", round(d.time, 3), flush=True)
            previous = s.fase
        if not np.isfinite(d.qpos).all() or minroot < 0.55:
            break
    a = np.array(metrics)
    tail = a[a[:, 0] > d.time - 2]
    result = {
        "mujoco": mujoco.__version__,
        "segundos_simulados": float(d.time),
        "segundos_calculo": time.perf_counter() - start,
        "visual": visual,
        "desvio_bola_m": desvio,
        "fase": s.fase,
        "eventos": s.eventos,
        "impacto_s": s.impacto,
        "velocidade_bola_max_m_s": maxball,
        "velocidade_taco_contacto_m_s": impact_velocity,
        "contactos_taco_bola": hits,
        "impulso_normal_bola_Ns": impulse,
        "contactos_taco_chao": ground,
        "folga_taco_chao_min_m": minsole,
        "contactos_cabeca": headtouch,
        "erro_pega_max_m": maxweld,
        "altura_bacia_min_m": minroot,
        "fracao_limite_motor_max": maxcontrol,
        "avisos_mujoco": int(sum(w.number for w in d.warning) - warn0),
        "falhas_qp": s.ctrl.failures,
        "velocidade_base_final_m_s": float(np.linalg.norm(d.qvel[:3])),
        "velocidade_base_max_ultimos_2s": float(tail[:, 17].max()),
        "yaw_final_graus": dict(
            zip(["bacia", "tronco", "pe_esq", "pe_dir"], map(float, a[-1, 10:14]))
        ),
        "forca_media_ultimos_2s_N": {
            "esquerda": float(tail[:, 8].mean()),
            "direita": float(tail[:, 9].mean()),
        },
        "posicao_bola_final_m": d.qpos[s.ballq : s.ballq + 3].tolist(),
    }
    result["folga_cabeca_min_m"] = minhead
    result["forcas_externas_aplicadas"] = external_forces
    result["excesso_limite_articular_graus"] = float(
        np.rad2deg(max(0.0, limit_violation))
    )
    result["apoio_esquerdo_percentagem"] = (
        100
        * result["forca_media_ultimos_2s_N"]["esquerda"]
        / max(1e-6, sum(result["forca_media_ultimos_2s_N"].values()))
    )
    result["altura_calcanhar_direito_m"] = float(
        (
            d.body("pe_dir").xpos
            + d.body("pe_dir").xmat.reshape(3, 3) @ np.array([-0.095, 0, -0.09])
        )[2]
    )
    result["articulacoes_finais_graus"] = {
        name: float(np.rad2deg(d.joint(name).qpos[0]))
        for name in [
            "joelho_esq",
            "joelho_dir",
            "cotovelo_esq",
            "cotovelo_dir",
            "dedos_dir_pitch",
        ]
    }
    result["aprovado"] = bool(
        not external_forces
        and limit_violation < np.deg2rad(2)
        and minhead > 0.005
        and s.fase == "CONCLUIDO"
        and d.time >= 12
        and hits > 0
        and ground == 0
        and headtouch == 0
        and minroot > 0.75
        and result["velocidade_base_max_ultimos_2s"] < 0.06
        and maxweld < 0.015
        and not result["avisos_mujoco"]
        and not result["falhas_qp"]
    )
    np.savez_compressed(
        P / (prefixo + ".npz"),
        amostras=np.array(rows),
        metricas=a,
        nq=m.nq,
        nv=m.nv,
        nu=m.nu,
    )
    (P / (prefixo + ".json")).write_text(
        json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--arquivo", default="simular_v10.py")
    p.add_argument("--segundos", type=float, default=15.0)
    p.add_argument("--visual", action="store_true")
    p.add_argument("--desvio", type=float, default=0.0)
    p.add_argument("--saida", default="verificacao")
    a = p.parse_args()
    resultado = verificar(a.arquivo, a.segundos, a.visual, a.desvio, a.saida)
    raise SystemExit(0 if resultado["aprovado"] else 1)
