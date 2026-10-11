import numpy as np
import mujoco


def rotvec(matrix):
    """Converte uma matriz de rotação num vetor de rotação (eixo-ângulo)."""
    # Converter a matriz 3x3 num quaternião, representação da orientação em 3D
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, np.asarray(matrix).reshape(9))

    if quat[0] < 0:
        quat *= -1

    # Converter o quaternião num vetor cuja direção representa o eixo
    # de rotação e cujo módulo corresponde ao ângulo, em radianos
    vector = np.empty(3)
    mujoco.mju_quat2Vel(vector, quat, 1.0)
    return vector


def rot_z(angle):
    """Devolve a matriz de rotação em torno do eixo Z."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(angle):
    """Devolve a matriz de rotação em torno do eixo Y."""
    # Rotação no plano XZ, segundo a convenção da mão direita
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def aplicar_modo(opt, realista: bool):
    """Configura a visualização do modelo físico ou da skin MakeHuman."""
    # Grupos de geometrias definidos no XML:
    # 0: chão e taco; 2: olhos e mãos visuais;
    # 3: colisores físicos; 4: bola
    # Estes grupos controlam apenas a visibilidade, não a física

    # No modo realista, ocultar os colisores e mostrar os elementos visuais
    opt.geomgroup[3] = 0 if realista else 1
    opt.geomgroup[2] = 1 if realista else 0

    # Manter a bola visível e ocultar os sites do grupo 3
    opt.geomgroup[4] = 1
    opt.sitegroup[3] = 0

    # Ativar a skin MakeHuman
    opt.flags[mujoco.mjtVisFlag.mjVIS_SKIN] = 1 if realista else 0
    return opt