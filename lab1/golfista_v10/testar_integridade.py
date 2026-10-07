"""Verifica carregamento e reinício determinístico; não requer janela."""
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np
from simular_v10 import Simulacao


def main():
    s = Simulacao(visual=False)
    visual = Simulacao(visual=True)
    assert s.m.nq == visual.m.nq and s.m.nv == visual.m.nv
    assert np.allclose(s.m.body_mass, visual.m.body_mass)
    assert np.allclose(s.m.body_inertia, visual.m.body_inertia)
    assert np.allclose(s.m.jnt_range, visual.m.jnt_range)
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
    print("APROVADO: modelos compatíveis, reinício e repetibilidade de 0,8 s.")


if __name__ == "__main__":
    main()
