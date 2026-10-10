"""Alterna só o desenho: nunca altera o modelo MuJoCo ou a sua física."""
import mujoco


def aplicar_modo(opt, realista: bool):
    """Oculta ou mostra skins/cápsulas conforme o modo desejado."""
    # Grupo 3: colisores físicos; grupo 2: olhos e mãos visuais;
    # grupo 4: bola; grupo 0: chão e taco (sempre visíveis).
    opt.geomgroup[3] = 0 if realista else 1
    opt.geomgroup[2] = 1 if realista else 0
    opt.geomgroup[4] = 1
    opt.sitegroup[3] = 0
    opt.flags[mujoco.mjtVisFlag.mjVIS_SKIN] = 1 if realista else 0
    return opt
