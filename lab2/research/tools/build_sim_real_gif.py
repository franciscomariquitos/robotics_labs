"""Compose existing simulation and supplied laboratory footage without retiming."""
from pathlib import Path
import argparse
import hashlib
import json
import subprocess

import imageio_ffmpeg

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
subprocess.run([ffmpeg, '-y', '-v', 'error', '-i', str(simulation),
                '-i', str(args.physical_video), '-filter_complex', filters,
                '-an', '-loop', '0', str(output)], check=True)
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
metadata = {
    'simulation': str(simulation.relative_to(lab / 'entrega')),
    'simulation_sha256': sha(simulation),
    'physical_video_filename': args.physical_video.name,
    'physical_video_sha256': sha(args.physical_video),
    'output_sha256': sha(output),
    'presentation': 'Left: analytical-reference simulation with model ball. '
                    'Right: supplied laboratory video, two camera views, without ball.',
    'timing': '12 fps; original playback rates; clip starts aligned, not phase-synchronized. '
              'The shorter simulation freezes at its final frame until the real clip ends.',
    'identity': 'The supplied video is not independently matched to a particular telemetry journal.',
}
output.with_suffix('.json').write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')
print(output)
