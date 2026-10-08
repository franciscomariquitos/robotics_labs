"""Verifica compatibilidade física e reinício determinístico; não requer janela."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np
from simular_v10 import Simulacao


def main():
    s = Simulacao(visual=False)
    visual = Simulacao(visual=True)
    assert s.m.nq == visual.m.nq and s.m.nv == visual.m.nv
    # As novas malhas são só aparência. Qualquer alteração de massa, eixos,
    # motores ou pega tornaria inválido reutilizar os ensaios da dinâmica.
    for campo in [
        "body_mass",
        "body_inertia",
        "body_ipos",
        "body_iquat",
        "body_pos",
        "body_quat",
        "jnt_pos",
        "jnt_axis",
        "jnt_range",
        "dof_damping",
        "dof_armature",
        "actuator_gear",
        "actuator_ctrlrange",
        "actuator_forcerange",
        "eq_type",
        "eq_data",
        "eq_solref",
        "eq_solimp",
        "key_qpos",
        "key_qvel",
        "key_ctrl",
    ]:
        assert np.array_equal(getattr(s.m, campo), getattr(visual.m, campo)), campo
    # Compara também as superfícies de contacto, por nome: os índices mudam
    # porque o modelo visual acrescenta olhos e mãos sem contacto nem massa.
    for nome in [
        "sola_esq",
        "sola_dir",
        "sola_dir_traseira",
        "bola_geom",
        "cabeca_taco",
        "haste_taco",
        "punho_taco",
        "cabeca",
    ]:
        a, b = s.m.geom(nome).id, visual.m.geom(nome).id
        for campo in [
            "geom_type",
            "geom_size",
            "geom_pos",
            "geom_quat",
            "geom_contype",
            "geom_conaffinity",
            "geom_condim",
            "geom_friction",
            "geom_solref",
            "geom_solimp",
        ]:
            assert np.array_equal(
                getattr(s.m, campo)[a], getattr(visual.m, campo)[b]
            ), (nome, campo)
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
    initial = s.d.qpos.copy()
    for _ in range(1600):
        s.passo()
    first = s.d.qpos.copy()
    s.reiniciar()
    assert np.array_equal(initial, s.d.qpos)
    assert s.d.time == 0 and s.count == 0 and not s.eventos
    for _ in range(1600):
        s.passo()
    assert np.allclose(first, s.d.qpos, rtol=0, atol=1e-10)
    assert not np.any(s.d.qfrc_applied) and not np.any(s.d.xfrc_applied)
    print(
        "APROVADO: física idêntica, pesos das malhas, reinício e repetibilidade de 0,8 s."
    )


if __name__ == "__main__":
    main()
