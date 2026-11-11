r"""
Verify selected evidence, current report, historical inputs and read-only diagnostics.

Notas de leitura (PT)
Verifica estado/curva gravados, tracking, clearance, mídia, relatório e links públicos. A opção
simulate repete a integração e exige arrays idênticos, sem substituir a evidência aprovada.
"""
import argparse
import ast
import json
from pathlib import Path
import re
import subprocess
import sys
from urllib.parse import unquote
import zipfile

LAB_ROOT = Path(__file__).resolve().parents[1]
if str(LAB_ROOT) not in sys.path:
    sys.path.insert(0, str(LAB_ROOT))

import numpy as np
from PIL import Image

from lite6lab.swing.approved_swing import LAB, load_approved
from lite6lab.analysis.evidence import BUNDLE, verify_bundle
from lite6lab.core.kinematics import Kinematics


def main():
    r"""
    Notas de leitura (PT)
    Verifica estado/curva gravados, tracking, clearance, mídia, relatório e links públicos. A
    opção simulate repete a integração e exige arrays idênticos, sem substituir a evidência
    aprovada.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simulate', action='store_true', help='Repeat the selected simulation in memory')
    parser.add_argument('--output', type=Path, default=LAB/'verification/artifact_audit.json')
    args = parser.parse_args()
    (swing, plan), metadata = load_approved()
    report = {'source': 'OFFLINE_CURRENT_SWING_AUDIT', 'reference': metadata,
              'packed_report_files': verify_bundle()}
    metrics = json.loads((LAB/'approved/simulation_metrics.json').read_text())
    kin = Kinematics('mjcf')
    with np.load(LAB/'approved/motion.npz') as saved:
        assert np.all(np.diff(saved['t']) > 0)
        assert all(np.isfinite(saved[key]).all() for key in saved.files)
        assert abs(saved['t'][-1]-plan.duration) < 1e-9
        np.testing.assert_allclose(plan.at(saved['t']), saved['q_ref'], atol=1e-12)
        errors = np.array([np.linalg.norm(kin.fk(actual)[:3, 3]-kin.fk(target)[:3, 3])
                           for actual, target in zip(saved['q'], saved['q_ref'])])
        np.testing.assert_allclose(errors, saved['tcp_error'], atol=1e-12)
        np.testing.assert_allclose(errors.max(), metrics['simulation']['max_tcp_tracking_error_m'], atol=1e-12)
        np.testing.assert_allclose(saved['clearance'].min(), metrics['simulation']['minimum_clearance_m'], atol=1e-12)
        report['reconstructed_samples'] = len(errors)
        if args.simulate:
            from lite6lab.simulation.fluidity_preview import PreviewLimits, simulate
            fresh_metrics, arrays = simulate(plan, swing.ball, limits=PreviewLimits(**metrics['limits']))
            assert fresh_metrics['passed'], fresh_metrics['failures']
            for key in saved.files:
                np.testing.assert_array_equal(arrays[key], saved[key], err_msg=key)
            report['fresh_simulation_matches_saved_arrays'] = True
    with Image.open(LAB/'approved/swing.gif') as animation:
        duration = 0
        for frame in range(animation.n_frames):
            animation.seek(frame)
            duration += animation.info['duration']/1000
        assert abs(duration-plan.duration) < .051
        report['animation'] = {'frames': animation.n_frames, 'duration_s': duration}
    if (LAB/'report/main.tex').is_file():
        text = (LAB/'report/main.tex').read_text(encoding='utf-8')
        citations = {key.strip() for group in re.findall(r'\\cite\{([^}]+)\}', text) for key in group.split(',')}
        bibliography = set(re.findall(r'\\bibitem\{([^}]+)\}', text))
        labels = set(re.findall(r'\\label\{([^}]+)\}', text))
        references = set(re.findall(r'\\(?:eqref|ref)\{([^}]+)\}', text))
        assert citations <= bibliography and references <= labels
        figures = re.findall(r'\\includegraphics(?:\[[^]]*\])?\{([^}]+)\}', text)
        assert all((LAB/'report'/name).is_file() for name in figures)
        report['report_figures'] = len(figures)
        report['latex_compiled'] = False
    import fitz
    with fitz.open(LAB/'report/academic.pdf') as pdf:
        assert len(pdf) == 6 and all(page.get_text().strip() for page in pdf)
        report['portable_report_pages'] = len(pdf)
    documents = [LAB/'README.md', LAB/'START_HERE.md', LAB/'REFERENCE_ANALYSIS.md',
                 LAB/'LAB_DAY_QUICKSTART.md', LAB/'approved/README.md',
                 *sorted((LAB/'docs').rglob('*.md')), *sorted((LAB/'experiments').rglob('*.md')),
                 LAB/'report/README.md']
    try:
        git_root = subprocess.run(['git', 'rev-parse', '--show-toplevel'], cwd=LAB,
                                  capture_output=True, text=True)
        inside_git = git_root.returncode == 0 and Path(git_root.stdout.strip()).resolve() == LAB.parent.resolve()
    except OSError:
        inside_git = False
    links = 0
    for document in documents:
        for target in re.findall(r'!?\[[^\]]*\]\(([^)]+)\)', document.read_text(encoding='utf-8-sig')):
            target = target.split('#')[0]
            if not target or re.match(r'[a-z]+://', target):
                continue
            path = (document.parent/unquote(target)).resolve()
            assert path.is_relative_to(LAB) and path.exists(), (document.name, target)
            if inside_git:
                assert subprocess.run(['git', 'check-ignore', '-q', str(path)], cwd=LAB).returncode != 0, target
            links += 1
    report['public_links'] = links
    tree = ast.parse((LAB/'lite6lab/robot/diagnostics.py').read_text())
    forbidden = {'motion_enable', 'set_mode', 'set_state', 'reset', 'clean_error',
                 'clean_warn', 'set_servo_angle', 'set_servo_angle_j', 'set_position', 'move_gohome'}
    calls = {node.func.attr for node in ast.walk(tree)
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)}
    assert not calls & forbidden
    report['passed'] = True
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
