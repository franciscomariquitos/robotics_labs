r"""
Physical segment geometry, rather than interpreting a joint encoder angle.

Notas de leitura (PT)
Métrica geométrica do dobrar do cotovelo a partir da cadeia espacial. Mede os vetores entre
ombro, cotovelo e pulso, não o aspeto numa imagem projetada.
"""
import numpy as np
from ..core.kinematics import Kinematics


def elbow_bend_deg(q, kin=None):
    r"""
    Angle between shoulder->elbow and elbow->wrist; zero is straight.

        Joint 3 has a link offset in the Lite6. Its encoder value and the angle
        between joint axes are therefore not the physical elbow bend.

    Notas de leitura (PT)
    Calcula a flexão do cotovelo em graus pela geometria dos segmentos adjacentes. É uma métrica
    de forma, distinta do valor isolado de uma junta ou de um ângulo numa fotografia.
    """
    state = (kin or Kinematics('mjcf')).state(q)
    upper = state.origins[2]-state.origins[1]
    forearm = state.origins[4]-state.origins[2]
    lengths = np.linalg.norm(upper)*np.linalg.norm(forearm)
    if lengths <= 1e-12:
        raise ValueError('Degenerate arm segments')
    return float(np.rad2deg(np.arccos(np.clip(upper@forearm/lengths, -1., 1.))))
