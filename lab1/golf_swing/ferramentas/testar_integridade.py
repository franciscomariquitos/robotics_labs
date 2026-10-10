"""Verifica compatibilidade física e reinício determinístico; não requer janela."""

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np
import mujoco
from simular import Simulacao
from protecao_corpo import pares_corpo


def main():
    # Um único ficheiro XML contém tanto colisores como malhas MakeHuman.
    s = Simulacao(visual=False)
    visual = Simulacao(visual=True)
    assert s.m.nq == visual.m.nq and s.m.nv == visual.m.nv
    assert np.array_equal(s.m.body_mass, visual.m.body_mass)
    assert np.array_equal(s.m.jnt_axis, visual.m.jnt_axis)
    assert np.array_equal(s.m.actuator_ctrlrange, visual.m.actuator_ctrlrange)
    assert s.m.nskin >= 1, "Malhas MakeHuman não encontradas."
    assert np.any(s.m.geom_group == 3), "Corpos físicos do grupo 3 não encontrados."
    from visualizacao import aplicar_modo
    opt = mujoco.MjvOption()
    aplicar_modo(opt, True)
    assert opt.geomgroup[3] == 0 and opt.geomgroup[2] == 1
    assert opt.flags[mujoco.mjtVisFlag.mjVIS_SKIN] == 1
    aplicar_modo(opt, False)
    assert opt.geomgroup[3] == 1 and opt.geomgroup[2] == 0
    assert opt.flags[mujoco.mjtVisFlag.mjVIS_SKIN] == 0
    for pair in pares_corpo(s.m):
        nomes = frozenset(s.m.geom(gid).name for gid in pair)
        assert nomes in {
            frozenset((s.m.geom(int(s.m.pair_geom1[i])).name,
                       s.m.geom(int(s.m.pair_geom2[i])).name))
            for i in range(s.m.npair)
        }, nomes
    # Todos os vértices visuais devem ter pesos finitos e normalizados.
    for skin in range(visual.m.nskin):
        total = np.zeros(visual.m.skin_vertnum[skin])
        start = visual.m.skin_boneadr[skin]
        for bone in range(start, start + visual.m.skin_bonenum[skin]):
            off = visual.m.skin_bonevertadr[bone]
            end = off + visual.m.skin_bonevertnum[bone]
            ids = visual.m.skin_bonevertid[off:end]
            weights = visual.m.skin_bonevertweight[off:end]
            assert np.all(np.isfinite(weights)) and np.all(weights >= 0)
            np.add.at(total, ids, weights)
        assert np.allclose(total, 1, rtol=0, atol=2e-6), skin
    # Percorrer o impacto, a troca do ponto de controlo e a finalização.
    # O reinício deve limpar o campo do arco, o raio capturado e os Jacobianos.
    initial = s.d.qpos.copy()
    percurso = []
    for i in range(12000):
        s.passo()
        if i % 20 == 19:
            percurso.append(s.d.qpos.copy())
    first = s.d.qpos.copy()
    s.reiniciar()
    assert np.array_equal(initial, s.d.qpos)
    assert s.d.time == 0 and s.count == 0 and not s.eventos
    for i in range(12000):
        s.passo()
        if i % 20 == 19:
            # Recalcular o estado como faz a sincronização da janela não
            # deve mudar o swing. O controlo prepara sempre o passo atual.
            mujoco.mj_forward(s.m, s.d)
            assert np.allclose(percurso[i // 20], s.d.qpos, rtol=0, atol=1e-10)
    assert np.allclose(first, s.d.qpos, rtol=0, atol=1e-10)
    assert not np.any(s.d.qfrc_applied) and not np.any(s.d.xfrc_applied)
    print(
        "APROVADO: XML único, grupos de desenho, skins, reinício e sincronização durante 6 s."
    )


if __name__ == "__main__":
    main()
