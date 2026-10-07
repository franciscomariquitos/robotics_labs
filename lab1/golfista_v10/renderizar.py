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
    parser.add_argument("--registo", default="nominal_final.npz")
    args = parser.parse_args()
    a = np.load(P / args.registo)["amostras"]
    m = mujoco.MjModel.from_xml_path(str(P / "golfista.xml"))
    d = mujoco.MjData(m)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.12, 0, 1.13]
    camera.distance = 4.0
    camera.azimuth = 135
    camera.elevation = -12
    opt = mujoco.MjvOption()
    opt.geomgroup[3] = opt.sitegroup[3] = 0
    opt.geomgroup[4] = 1
    with mujoco.Renderer(m, 480, 640) as renderer:
        def frame(t, label=""):
            row = a[np.argmin(abs(a[:, 0] - t))]
            # Só no visualizador de resultados: reproduz estados já calculados.
            d.qpos[:] = row[1:1 + m.nq]
            mujoco.mj_forward(m, d)
            renderer.update_scene(d, camera=camera, scene_option=opt)
            im = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(im)
            draw.rectangle((0, 0, 640, 32), fill=(20, 25, 30))
            draw.text((12, 10), f"{row[0]:.2f} s | {label or 'Simulacao fisica - motores e contactos'}", fill="white")
            return im

        frames = [frame(t) for t in np.arange(0, 6.001, 0.05)]
        frames[0].save(P / "swing.gif", save_all=True, append_images=frames[1:],
                       duration=50, loop=0, optimize=False)
        sheet = Image.new("RGB", (1920, 960))
        for i, (t, title) in enumerate([
            (0, "Preparacao"), (1.14, "Topo do backswing"),
            (1.55, "Impacto"), (1.95, "Acompanhamento"),
            (5, "Finalizacao"), (a[-1, 0], "Equilibrio prolongado")
        ]):
            sheet.paste(frame(t, title), ((i % 3) * 640, (i // 3) * 480))
        sheet.save(P / "sequencia.png")
    print("Criados swing.gif e sequencia.png a partir do registo medido.")


if __name__ == "__main__":
    main()
