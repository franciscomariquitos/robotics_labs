"""Prepara mãos fechadas e contínuas em torno do punho do taco.

Usa uma superfície implícita para unir palma, pulso e dedos sem esferas visíveis
nas junções. É apenas geometria visual: a pega física continua a ser a mesma.
Requer scikit-image apenas ao reconstruir as malhas; não é preciso ao simular.
"""

from pathlib import Path
import numpy as np
import mujoco
from skimage.measure import marching_cubes
from scipy.ndimage import gaussian_filter

P = Path(__file__).resolve().parent


def construir(lado, modelo):
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, modelo.site_quat[modelo.site("pega_mao_" + lado).id])
    axis = R.reshape(3, 3) @ np.array([0.0, 0, -1.0])
    origin = np.array([0.0, 0.0, -0.04])
    radial = -origin - axis * np.dot(-origin, axis)
    radial /= np.linalg.norm(radial)
    tangent = np.cross(axis, radial)
    frame = np.column_stack([radial, tangent, axis])
    # Coordenadas da mão: x afasta-se do punho; z segue o comprimento do taco.
    lo = np.array([-0.048, -0.05, -0.085])
    step = 0.0013
    hi = np.array([0.092, 0.05, 0.085])
    axes = [np.arange(a, b + step, step) for a, b in zip(lo, hi)]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1)
    field = np.full(grid.shape[:-1], 0.5, dtype=float)

    def juntar(f, k=0.0025):
        nonlocal field
        # União suave: remove a costura onde os volumes se sobrepõem.
        h = np.clip(0.5 + 0.5 * (f - field) / k, 0, 1)
        field = (1 - h) * f + h * field - k * h * (1 - h)

    def elipsoide(c, r):
        q = (grid - c) / r
        # Aproximação de distância com escala suficiente para a fusão visual.
        juntar((np.linalg.norm(q, axis=-1) - 1) * min(r))

    def segmento(a, b, ra, rb):
        d = b - a
        t = np.clip(np.sum((grid - a) * d, axis=-1) / np.dot(d, d), 0, 1)
        juntar(
            np.linalg.norm(grid - a - t[..., None] * d, axis=-1) - (ra + (rb - ra) * t)
        )

    elipsoide(np.array([0.028, 0, -0.001]), np.array([0.013, 0.024, 0.035]))
    wrist = frame.T @ (-origin)
    # O pulso termina dentro da malha do antebraço, evitando uma fenda na união.
    segmento(
        wrist + frame.T @ np.array([0, 0, 0.013]),
        np.array([0.032, 0, -0.003]),
        0.019,
        0.016,
    )
    # Quatro dedos com comprimentos e espessuras diferentes, sem atravessar o punho.
    for k, z in enumerate([-0.026, -0.009, 0.009, 0.026]):
        angles = np.deg2rad(np.linspace(-30, -228 if k in [1, 2] else -210, 15))
        points = np.c_[
            0.0218 * np.cos(angles), 0.0218 * np.sin(angles), np.full(len(angles), z)
        ]
        radii = np.linspace(0.0080, 0.0055, len(points)) * (0.88 if k == 0 else 1)
        for i in range(len(points) - 1):
            segmento(points[i], points[i + 1], radii[i], radii[i + 1])
    # O polegar assenta na diagonal, no lado oposto aos restantes dedos.
    pts = np.array(
        [
            [0.038, 0.013, 0.021],
            [0.020, 0.023, 0.022],
            [0.004, 0.025, 0.008],
            [-0.006, 0.021, -0.004],
        ]
    )
    for i in range(len(pts) - 1):
        segmento(pts[i], pts[i + 1], 0.0085 - i * 0.0005, 0.008 - i * 0.0005)
    # Mantém o canal do taco desimpedido; só se modifica a malha visual.
    canal = 0.0143 - np.linalg.norm(grid[..., :2], axis=-1)
    field = np.maximum(field, canal)
    field = gaussian_filter(field, 0.45)
    verts, faces, _, _ = marching_cubes(
        field, 0, spacing=(step, step, step), allow_degenerate=False
    )
    verts = (verts + lo) @ frame.T + origin
    # A ordem original das faces aponta para o exterior desta superfície.
    path = P / "assets" / ("mao_" + lado + ".obj")
    path.write_text(
        "# Mão visual contínua; metros; sem massa ou contactos.\n"
        + "".join("v " + " ".join(f"{x:.9f}" for x in v) + "\n" for v in verts)
        + "".join("f " + " ".join(str(i + 1) for i in f) + "\n" for f in faces)
    )
    print(lado, len(verts), "vértices;", len(faces), "triângulos")


if __name__ == "__main__":
    m = mujoco.MjModel.from_xml_path(str(P / "golfista_fisica.xml"))
    for lado in ["esq", "dir"]:
        construir(lado, m)
