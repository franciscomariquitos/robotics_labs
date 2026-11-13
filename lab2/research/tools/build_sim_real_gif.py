"""Compose existing simulation and supplied laboratory footage without retiming."""
from pathlib import Path
import argparse
import hashlib
import json
import subprocess

import imageio_ffmpeg
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

lab = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('physical_video', type=Path)
args = parser.parse_args()
simulation = lab / 'entrega/results/task2/central-strike-reference.mp4'
output = lab / 'entrega/results/task3/simulation-versus-laboratory.gif'
ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
# Each clip retains its own timebase. Hold the shorter simulation's last frame.
filters = (
    '[0:v]fps=12,scale=480:420:force_original_aspect_ratio=decrease,'
    'pad=480:460:(ow-iw)/2:32:white,setsar=1,tpad=stop_mode=clone:stop_duration=2[s];'
    '[1:v]fps=12,scale=480:420:force_original_aspect_ratio=decrease,'
    'pad=480:460:(ow-iw)/2:32:white,setsar=1[r];'
    '[s][r]hstack=shortest=1,split[a][b];'
    '[a]palettegen=stats_mode=diff[p];[b][p]paletteuse=dither=sierra2_4a'
)
if not output.exists():
    subprocess.run([ffmpeg, '-y', '-v', 'error', '-i', str(simulation),
                    '-i', str(args.physical_video), '-filter_complex', filters,
                    '-an', '-loop', '0', str(output)], check=True)

# Reframe the saved simulation states; never rerun dynamics or retime the motion.
# Retain the existing palette so the entire right-hand panel stays pixel-identical.
scene = lab / 'entrega/results/task2/scene.xml'
states_path = lab / 'entrega/results/task2/reference-dynamics.npz'
states = np.load(states_path)
model = mujoco.MjModel.from_xml_path(str(scene))
data = mujoco.MjData(model)
ball_address = model.jnt_qposadr[model.joint('ball_free').id]
camera = mujoco.MjvCamera()
# Bound every robot component throughout the saved motion, using geometry radii.
robot_geoms = [i for i in range(model.ngeom)
               if model.geom_bodyid[i] != 0 and model.geom(i).name != 'ball_reference']
lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
for q in states['q_rad'][::10]:
    data.qpos[:6] = q
    data.qpos[6:8] = [-.006, .006]
    mujoco.mj_forward(model, data)
    centers = data.geom_xpos[robot_geoms]
    radii = model.geom_rbound[robot_geoms, None]
    lower = np.minimum(lower, (centers-radii).min(axis=0))
    upper = np.maximum(upper, (centers+radii).max(axis=0))
camera.lookat[:] = (lower+upper)/2
camera.distance = float(np.linalg.norm(upper-lower)*1.05)
camera.azimuth, camera.elevation = 135, -18
option = mujoco.MjvOption()
option.geomgroup[3] = 0
old = Image.open(output)
palette = Image.new('P', (1, 1))
palette.putpalette(old.getpalette())
colors = np.array(palette.getpalette(), dtype=np.uint32).reshape(-1, 3)
packed_colors = (colors[:, 0] << 16) | (colors[:, 1] << 8) | colors[:, 2]
color_indices = np.zeros(1 << 24, dtype=np.uint8)
color_indices[packed_colors] = np.arange(len(colors), dtype=np.uint8)
frames, durations, right_panels = [], [], []
with mujoco.Renderer(model, height=420, width=480) as renderer:
    for index in range(old.n_frames):
        old.seek(index)
        original = old.convert('RGB')
        right_panels.append(np.array(original)[:, 480:].copy())
        durations.append(old.info.get('duration', 80))
        t = min(index/12, float(states['t_s'][-1]))
        data.qpos[:6] = [np.interp(t, states['t_s'], states['q_rad'][:, j]) for j in range(6)]
        data.qpos[6:8] = [-.006, .006]
        data.qpos[ball_address:ball_address+3] = [np.interp(t, states['t_s'], states['ball_xyz_m'][:, j]) for j in range(3)]
        data.qpos[ball_address+3:ball_address+7] = [1, 0, 0, 0]
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera, option)
        left = Image.new('RGB', (480, 460), 'white')
        left.paste(Image.fromarray(renderer.render()), (0, 32))
        draw = ImageDraw.Draw(left)
        draw.text((9, 9), 'SIMULATION | Full robot + model ball', fill='black')
        original.paste(left, (0, 0))
        quantized = original.quantize(palette=palette, dither=Image.Dither.FLOYDSTEINBERG)
        # Pillow's approximate RGB lookup can change even existing palette colors.
        # Copy right-hand indices using an exact color lookup instead.
        rgb = right_panels[-1].astype(np.uint32)
        packed = (rgb[:, :, 0] << 16) | (rgb[:, :, 1] << 8) | rgb[:, :, 2]
        right_image = Image.fromarray(color_indices[packed], mode='P')
        right_image.putpalette(palette.getpalette())
        quantized.paste(right_image, (480, 0))
        frames.append(quantized)
old.close()
frames[0].save(output, save_all=True, append_images=frames[1:],
               duration=durations, loop=0, disposal=2, optimize=False)
with Image.open(output) as verified:
    assert verified.n_frames == len(right_panels)
    for index, right in enumerate(right_panels):
        verified.seek(index)
        assert np.array_equal(np.array(verified.convert('RGB'))[:, 480:], right), index
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
metadata = {
    'simulation': str(simulation.relative_to(lab / 'entrega')),
    'simulation_sha256': sha(simulation),
    'physical_video_filename': args.physical_video.name,
    'physical_video_sha256': sha(args.physical_video),
    'output_sha256': sha(output),
    'saved_states_sha256': sha(states_path),
    'camera': {'lookat': camera.lookat.tolist(), 'distance': camera.distance,
               'azimuth': camera.azimuth, 'elevation': camera.elevation},
    'right_panel_validation': 'Every decoded RGB pixel and frame duration preserved.',
    'presentation': 'Left: analytical-reference simulation with model ball. '
                    'Right: supplied laboratory video, two camera views, without ball.',
    'timing': '12 fps; original playback rates; clip starts aligned, not phase-synchronized. '
              'The shorter simulation freezes at its final frame until the real clip ends.',
    'identity': 'The supplied video is not independently matched to a particular telemetry journal.',
}
output.with_suffix('.json').write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')
print(output)
