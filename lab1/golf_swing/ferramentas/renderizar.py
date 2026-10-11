"""Gera somente swing.gif e swing_sequencia.png a partir do ensaio NORMAL.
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
from dados import DADOS, ANIMACOES, preparar_outputs
from aux import aplicar_modo

P = Path(__file__).resolve().parents[1]


def main():
    """Reconstitui visualmente o ensaio normal e guarda o GIF e a sequência PNG."""

    # Impedir argumentos adicionais
    if len(sys.argv) != 1:
        raise SystemExit("Este script gera apenas o GIF e a sequência do ensaio normal. Executa: python3 ferramentas/renderizar.py")

    preparar_outputs()

    # Carregar as posições articulares, a cinemática e os eventos
    # previamente registados durante a simulação física.
    path = DADOS / "validacao_cotovelos.npz"
    registo = np.load(path)
    a = registo["amostras"]
    cin = registo["cinematica"] if "cinematica" in registo else None

    report = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    events = report["eventos"]
    times = {e["fase"]: e["instante_s"] for e in events}

    # Recarregar o modelo MuJoCo para reconstruir visualmente os estados gravados.
    m = mujoco.MjModel.from_xml_path(str(P / "golfista.xml"))
    d = mujoco.MjData(m)

    # Configurar a câmara e ativar a representação visual MakeHuman.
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
            """Reconstrói uma imagem do golfista no instante e ângulo de câmara pedidos."""

            # Selecionar a amostra temporal mais próxima e reconstruir a pose.
            # Não há nova simulação: mj_forward atualiza a geometria a partir
            # das posições gravadas, sem avançar a dinâmica através de mj_step.
            row = a[np.argmin(abs(a[:, 0] - t))]
            d.qpos[:] = row[1 : 1 + m.nq]
            mujoco.mj_forward(m, d)

            camera.azimuth = azimuth
            renderer.update_scene(d, camera=camera, scene_option=opt)
            im = Image.fromarray(renderer.render())

            # Identificar a fase correspondente ao instante representado
            phase = "ESTABILIZAR"
            for event in events:
                if row[0] >= event["instante_s"]:
                    phase = event["fase"]

            # Apresentar a perspetiva, o instante e a fase no topo da imagem.
            draw = ImageDraw.Draw(im)
            draw.rectangle((0, 0, width, 36), fill=(20, 25, 30))
            title = label or ("Frente" if azimuth == 180 else "Lateral")
            draw.text(
                (12, 9), f"{title} | {row[0]:.2f} s | {phase}", font=font, fill="white"
            )

            # Acrescentar as medições reais da rapidez do taco e da sua
            # distância ao peito, quando existem dados cinemáticos.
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

        # Reproduzir o movimento até à conclusão
        end = min(a[-1, 0], max(6.0, times.get("CONCLUIDO", 6.0) + 0.8))

        # Criar o GIF com duas perspetivas lado a lado.
        # Uma imagem a cada 50 ms corresponde a 20 imagens por segundo.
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

        # Selecionar quatro momentos representativos do swing para
        # construir uma imagem estática com as duas perspetivas.
        up, down, hit = times["SUBIR"], times["DESCER"], times["ACOMPANHAR"]
        poses = [
            ((up + down) / 2, "Abertura na subida"),
            (down - 0.01, "Topo"),
            (down + 0.8 * (hit - down), "Descida"),
            (end, "Finalizacao"),
        ]

        # Organizar as quatro poses em colunas e as duas vistas em linhas.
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