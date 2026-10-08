"""Pré-visualização de um registo físico, nunca usada pelo controlador."""

import os

os.environ.setdefault("MUJOCO_GL", "egl")
import argparse
from pathlib import Path
import mujoco
import numpy as np
from PIL import Image, ImageDraw

P = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--registo", default="validacao_aparencia.npz")
    args = parser.parse_args()
    a = np.load(P / args.registo)["amostras"]
    m = mujoco.MjModel.from_xml_path(str(P / "golfista.xml"))
    d = mujoco.MjData(m)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.12, 0, 1.20]
    camera.distance = 3.65
    camera.azimuth = 135
    camera.elevation = -12
    opt = mujoco.MjvOption()
    opt.geomgroup[3] = opt.sitegroup[3] = 0
    opt.geomgroup[4] = 1
    width, height = 800, 640
    with mujoco.Renderer(m, height, width) as renderer:

        def frame(t, label=""):
            row = a[np.argmin(abs(a[:, 0] - t))]
            # Só no visualizador de resultados: reproduz estados já calculados.
            d.qpos[:] = row[1 : 1 + m.nq]
            mujoco.mj_forward(m, d)
            renderer.update_scene(d, camera=camera, scene_option=opt)
            im = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(im)
            draw.rectangle((0, 0, width, 32), fill=(20, 25, 30))
            draw.text(
                (12, 10),
                f"{row[0]:.2f} s | {label or 'Simulacao fisica - motores e contactos'}",
                fill="white",
            )
            return im

        frames = [frame(t) for t in np.arange(0, 6.001, 0.05)]
        frames[0].save(
            P / "swing.gif",
            save_all=True,
            append_images=frames[1:],
            duration=50,
            loop=0,
            optimize=False,
        )
        sheet = Image.new("RGB", (3 * width, 2 * height))
        for i, (t, title) in enumerate(
            [
                (0, "Preparacao"),
                (1.14, "Topo do backswing"),
                (1.55, "Impacto"),
                (1.95, "Acompanhamento"),
                (5, "Finalizacao"),
                (a[-1, 0], "Equilibrio prolongado"),
            ]
        ):
            sheet.paste(frame(t, title), ((i % 3) * width, (i // 3) * height))
        sheet.save(P / "sequencia.png")
        # Vistas próximas para inspecionar as zonas corrigidas. Reproduzem
        # estados medidos, tal como a sequência; não alteram a simulação.
        details = Image.new("RGB", (3 * width, 2 * height))
        for i, (t, az, part) in enumerate(
            [
                (0, 40, "maos"),
                (0, 220, "maos"),
                (5, 130, "maos"),
                (0, 110, "pes"),
                (5, 110, "pes"),
                (5, 30, "ombros"),
            ]
        ):
            row = a[np.argmin(abs(a[:, 0] - t))]
            d.qpos[:] = row[1 : 1 + m.nq]
            mujoco.mj_forward(m, d)
            camera.azimuth = az
            camera.elevation = -15
            if part == "maos":
                camera.lookat[:] = (d.body("mao_esq").xpos + d.body("mao_dir").xpos) / 2
                camera.distance = 0.55
            elif part == "pes":
                camera.lookat[:] = [0.03, 0, 0.16]
                camera.distance = 0.95
            else:
                camera.lookat[:] = d.body("tronco").xpos + [0, 0, 0.40]
                camera.distance = 1.1
            details.paste(frame(t, part), ((i % 3) * width, (i // 3) * height))
        details.save(P / "detalhes.png")
    print("Criados swing.gif, sequencia.png e detalhes.png a partir do registo medido.")


if __name__ == "__main__":
    main()
