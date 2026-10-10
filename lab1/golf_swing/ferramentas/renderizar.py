"""Gera somente swing.gif e swing_sequencia.png a partir do ensaio NORMAL.

Lê validacao_cotovelos.npz/.json; não executa nova dinâmica.
A aparência é MakeHuman. Para observar as geometrias físicas,
executar simular.py --fisica.
"""

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import os

os.environ.setdefault("MUJOCO_GL", "egl")
import json
from pathlib import Path
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from caminhos import DADOS, ANIMACOES, preparar_outputs
from visualizacao import aplicar_modo
P = Path(__file__).resolve().parents[1]


def main():
    if len(sys.argv) != 1:
        raise SystemExit("Este script gera apenas o GIF e a sequência do ensaio normal. Executa: python3 ferramentas/renderizar.py")
    preparar_outputs()
    path = DADOS / "validacao_cotovelos.npz"
    registo = np.load(path)
    a = registo["amostras"]
    cin = registo["cinematica"] if "cinematica" in registo else None
    report = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    events = report["eventos"]
    times = {e["fase"]: e["instante_s"] for e in events}
    m = mujoco.MjModel.from_xml_path(str(P / "golfista.xml"))
    d = mujoco.MjData(m)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.12, 0, 1.20]
    camera.distance = 3.9
    camera.elevation = -10
    opt = mujoco.MjvOption()
    aplicar_modo(opt, True)
    width, height = 560, 640
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 15)
    except OSError:
        font = ImageFont.load_default()
    with mujoco.Renderer(m, height, width) as renderer:

        def frame(t, azimuth, label=""):
            row = a[np.argmin(abs(a[:, 0] - t))]
            # Só neste leitor se atribuem poses gravadas. A simulação calcula
            # cada passo através dos motores e de mj_step.
            d.qpos[:] = row[1 : 1 + m.nq]
            mujoco.mj_forward(m, d)
            camera.azimuth = azimuth
            renderer.update_scene(d, camera=camera, scene_option=opt)
            im = Image.fromarray(renderer.render())
            phase = "ESTABILIZAR"
            for event in events:
                if row[0] >= event["instante_s"]:
                    phase = event["fase"]
            draw = ImageDraw.Draw(im)
            draw.rectangle((0, 0, width, 36), fill=(20, 25, 30))
            title = label or ("Frente" if azimuth == 180 else "Lateral")
            draw.text(
                (12, 9), f"{title} | {row[0]:.2f} s | {phase}", font=font, fill="white"
            )
            if cin is not None:
                med = cin[np.argmin(abs(cin[:, 0] - row[0]))]
                draw.rectangle((0, height - 34, width, height), fill=(20, 25, 30))
                draw.text(
                    (12, height - 25),
                    f"Taco: {med[1]:.2f} m/s | distancia ao peito: {med[2]:.3f} m",
                    font=font,
                    fill="white",
                )
            return im

        end = min(a[-1, 0], max(6.0, times.get("CONCLUIDO", 6.0) + 0.8))
        frames = []
        for t in np.arange(0, end + 0.001, 0.05):
            combined = Image.new("RGB", (2 * width, height))
            combined.paste(frame(t, 180), (0, 0))
            combined.paste(frame(t, 90), (width, 0))
            frames.append(combined)
        frames[0].save(
            ANIMACOES / "swing.gif",
            save_all=True,
            append_images=frames[1:],
            duration=50,
            loop=0,
            optimize=False,
        )

        up, down, hit = times["SUBIR"], times["DESCER"], times["ACOMPANHAR"]
        poses = [
            ((up + down) / 2, "Abertura na subida"),
            (down - 0.01, "Topo"),
            (down + 0.8 * (hit - down), "Descida"),
            (end, "Finalizacao"),
        ]
        sheet = Image.new("RGB", (4 * width, 2 * height))
        for j, azimuth in enumerate([180, 90]):
            for i, (t, title) in enumerate(poses):
                sheet.paste(frame(t, azimuth, title), (i * width, j * height))
        sheet.save(ANIMACOES / "swing_sequencia.png")
    print(
        "Criados swing.gif e swing_sequencia.png (ensaio normal validacao_cotovelos)."
    )


if __name__ == "__main__":
    main()
