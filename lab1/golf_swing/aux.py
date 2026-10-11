"""Módulo reorganizado: mantém intactas as funções originais.
Consultar os blocos comentados abaixo.
"""

# ==========================================================================
# Transformações e operações matemáticas de rotação
# ==========================================================================

"""Operações pequenas de rotação, sem validações repetidas do SciPy."""

import numpy as np
import mujoco


def rotvec(matrix):
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, np.asarray(matrix).reshape(9))
    if quat[0] < 0:
        quat *= -1
    vector = np.empty(3)
    mujoco.mju_quat2Vel(vector, quat, 1.0)
    return vector


def rot_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


# ==========================================================================
# Representação física/MakeHuman (somente visual)
# ==========================================================================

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
