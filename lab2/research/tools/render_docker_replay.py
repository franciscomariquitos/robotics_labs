"""Render newly tested accelerating Docker profiles; actual virtual target replay."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

LAB = (Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0, str(LAB))

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from lite6lab.core.kinematics import MODEL
from lite6lab.io import write_new
from lite6lab.simulation.simulation import make_model, set_configuration
from lite6lab.simulation.fluidity_preview import preview_markers
from lite6lab.swing.golf_release import HEAD_REFERENCE


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def font(size):
    for name in ('C:/Windows/Fonts/arial.ttf', 'DejaVuSans.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path,
                        default=LAB/'results/docker/20261111/fast-adaptive-5mm/capture.json')
    parser.add_argument('--plan', type=Path,
                        default=LAB/'experiments/docker_virtual/20261111-fast/plan.json')
    parser.add_argument('--output', type=Path, required=True, help='New output directory')
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--label', default='Swing')
    args = parser.parse_args(argv)
    if not 1 <= args.fps <= 30:
        parser.error('--fps must be between 1 and 30')

    capture = json.loads(args.capture.read_text(encoding='utf-8'))
    plan = json.loads(args.plan.read_text(encoding='utf-8'))
    if (capture.get('source') != 'UFACTORY_DOCKER_VIRTUAL_FEEDBACK'
            or capture.get('environment') != 'docker_virtual'
            or capture.get('physical_motion') is not False
            or capture.get('capture_complete') is not True
            or not capture.get('command_sha256')
            or capture['command_sha256'] != plan.get('command_sha256')):
        raise ValueError('Expected a complete Docker capture matching the frozen plan')
    t = np.asarray(capture['t_s'], dtype=float)
    q = np.asarray(capture['q_rad'], dtype=float)
    if (t.ndim != 1 or len(t) < 2 or q.shape != (len(t), 6)
            or not np.isfinite(t).all() or not np.isfinite(q).all()
            or t[0] != 0 or np.any(np.diff(t) <= 0)):
        raise ValueError('Invalid recorded timestamps/joints')
    duration = float(t[-1])
    count = max(2, int(np.ceil(duration*args.fps)))
    # Display interpolation only: never used for metrics or execution review.
    frame_times = np.linspace(0, duration, count)
    frame_q = np.column_stack([np.interp(frame_times, t, q[:, j]) for j in range(6)])
    # GIF timing has 10 ms precision. Distribute rounding instead of changing speed.
    boundaries_ms = np.rint(np.linspace(0, duration*100, count+1)).astype(int)*10
    durations_ms = np.diff(boundaries_ms).tolist()
    args.output.mkdir(parents=True, exist_ok=False)

    model = make_model(plan['ball_m'])
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [.03, 0, .43]
    camera.distance, camera.azimuth, camera.elevation = 1.55, 130, -20
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    title_font, label_font = font(21), font(15)
    frames = []
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        for index, (time, joints) in enumerate(zip(frame_times, frame_q)):
            set_configuration(model, data, joints)
            renderer.update_scene(data, camera, option)
            preview_markers(renderer.scene, model, data, HEAD_REFERENCE, True)
            sheet = Image.new('RGB', (640, 624), '#101c2c')
            sheet.paste(Image.fromarray(renderer.render()), (0, 72))
            draw = ImageDraw.Draw(sheet)
            draw.text((16, 10), f'{args.label} | Docker | {duration:.2f} s',
                      font=title_font, fill='white')
            draw.text((16, 43), ('DIAGNOSTICO: cadencia nao aprovada | replay 1x' if capture.get('diagnostic_cadence') else 'REPLAY dos alvos registados no controlador | 1x'),
                      font=label_font, fill='#b9def2')
            draw.rectangle((0, 548, int(640*time/duration), 552), fill='#62d3a8')
            method = (('servo C2 | Linux | diagnostico' if capture.get('diagnostic_cadence') else 'servo C2 | Linux | tabela 100 Hz') if plan.get('mode') == 'MODE1_C2_SERVO'
                      else f'blending <= {plan["blend_cap_mm"]:g} mm')
            draw.text((16, 562), f't = {time:05.2f} / {duration:.2f} s | '
                      f'{len(plan["commands"])} comandos | {method}',
                      font=label_font, fill='white')
            draw.text((16, 591), 'Alvos UFACTORY | nao e video do robo real',
                      font=label_font, fill='#ffca80')
            frames.append(sheet)
            if index % (5*args.fps) == 0:
                print(f'Render replay: {time:.1f}/{duration:.2f} s', flush=True)

    gif = args.output/'swing.gif'
    # A shared palette avoids color flicker; timestamps keep consecutive frames distinct.
    palette = frames[len(frames)//2].quantize(colors=256)
    indexed = [frame.quantize(palette=palette, dither=Image.Dither.NONE) for frame in frames]
    indexed[0].save(gif, save_all=True, append_images=indexed[1:],
                    duration=durations_ms, loop=0, optimize=False, disposal=2)
    frames[len(frames)//2].save(args.output/'preview.png')

    import imageio_ffmpeg
    video = args.output/'swing.mp4'
    writer = imageio_ffmpeg.write_frames(str(video), (640, 624), fps=count/duration,
                                        codec='libx264', output_params=['-crf', '22', '-preset', 'fast'])
    writer.send(None)
    try:
        for frame in frames:
            writer.send(np.asarray(frame))
    finally:
        writer.close()

    write_new(args.output/'provenance.json', dict(
        source='UFACTORY_DOCKER_TARGET_VISUAL_REPLAY', hardware_qualified=False,
        physical_motion=False, capture_source=capture['source'],
        capture_path=args.capture.resolve().relative_to(LAB).as_posix(),
        capture_sha256=digest(args.capture), plan_sha256=digest(args.plan),
        command_sha256=capture['command_sha256'], joint_quantity=capture['joint_quantity'],
        timestamp_basis=capture['timestamp_basis'], recorded_samples=len(t),
        recorded_duration_s=duration, frames=count, gif_duration_s=sum(durations_ms)/1000,
        display_interpolation='Linear interpolation of saved q_rad solely for visual playback',
        rendering='MuJoCo forward kinematics of recorded targets; no mj_step or new dynamics',
        model_xml_sha256=digest(MODEL), script_sha256=digest(Path(__file__)),
        studio_screen_recording=False, physical_joint_measurements=False,
        loop='Repeating the GIF restarts the replay; no return motion was recorded or added',
        annotations='Cyan sphere and tool arrows are visual reference markers only',
        qualification='Physical qualification pending; animation is not physical approval',
        files={p.name: digest(p) for p in (gif, video, args.output/'preview.png')}))
    print(f'Created: {gif}', flush=True)


if __name__ == '__main__':
    main()
