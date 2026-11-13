"""Rebuild Task 4 figures from saved, read-only Docker SDK responses.

No SDK connection or robot motion occurs here. The nominal DH reconstruction
is independent of the SDK; SDK FK is retained only as a closure diagnostic.
"""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import sys
import tempfile
import zipfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

LAB = Path(__file__).resolve().parents[2] / "entrega"
sys.path.insert(0, str(LAB))
from lite6lab.analysis.current_swing import verify_selected_record
from lite6lab.analysis.task4 import analyze
from lite6lab.core.kinematics import Kinematics, pose_error, transform, LIMITS
from lite6lab.robot.hardware import SOURCE_DOCKER, from_sdk_pose
from lite6lab.robot.selected_swing import selected_reference


def statistics(values):
    values = np.asarray(values)
    return dict(mean=float(values.mean()), median=float(np.median(values)),
                rms=float(np.sqrt(np.mean(values**2))),
                p95=float(np.percentile(values, 95)), max=float(values.max()))


def errors(reconstructed, requested):
    vectors = np.array([pose_error(a, b) for a, b in zip(reconstructed, requested)])
    return np.linalg.norm(vectors[:, :3], axis=1)*1000, np.rad2deg(np.linalg.norm(vectors[:, 3:], axis=1))


def build(path):
    record = json.loads(path.read_bytes())
    if record['source'] != SOURCE_DOCKER or not record['complete']:
        raise ValueError('This report requires a complete genuine Docker IK acquisition')
    identity = verify_selected_record(record)
    analysis = analyze(record)
    (_, curve), _ = selected_reference()
    requests = {r['index']: r for r in record['requests']['samples']}
    raw = {r['index']: r for r in record['records']}
    rows = analysis['rows']
    if not rows:
        raise ValueError('No valid IK solutions to reconstruct')
    indices = [r['index'] for r in rows]
    t = np.array([r['t_s'] for r in rows])
    q = np.array([r['q_rad'] for r in rows])
    reference = curve.at(t)
    # A regression check: the saved reference must use the selected 8.347 s
    # time law, rather than evaluating its internal geometric parameter as t.
    np.testing.assert_allclose([raw[i]['q_reference_rad'] for i in indices], reference,
                               atol=1e-12, rtol=0)
    desired = np.array([requests[i]['T_world_tcp'] for i in indices])
    desired_tool = np.array([requests[i]['T_world_tool_model'] for i in indices])
    base = np.asarray(record['configuration']['T_world_base'])
    active = np.asarray(record['configuration']['T_flange_tcp'])
    tool = transform(p=[0, 0, .0811])
    dh, mjcf = Kinematics('nominal'), Kinematics('mjcf')
    reconstructed = np.array([base @ dh.fk(a, False) @ active for a in q])
    model_reconstructed = np.array([base @ mjcf.fk(a, False) @ active for a in q])
    tool_reconstructed = np.array([base @ dh.fk(a, False) @ tool for a in q])
    # Only code-zero SDK FK results participate in the closure statistics.
    fk_indices = [j for j, i in enumerate(indices)
                  if raw[i].get('sdk_forward_kinematics', {}).get('status_code') == 0]
    sdk = np.array([base @ from_sdk_pose(raw[indices[j]]['sdk_forward_kinematics']['pose_mm_rad'])
                    for j in fk_indices])
    if not len(sdk):
        raise ValueError('No successful SDK FK closure diagnostics')
    residuals = dict(
        independent_dh=errors(reconstructed, desired),
        pinned_mjcf=errors(model_reconstructed, desired),
        sdk_closure=errors(sdk, desired[fk_indices]),
        dh_vs_sdk=errors(reconstructed[fk_indices], sdk),
        original_dh_vs_mjcf=errors(np.array([base @ dh.fk(a, False) @ active for a in reference]), desired),
        virtual_gripper_dh=errors(tool_reconstructed, desired_tool))
    step = np.diff(q, axis=0)
    wrapped_step = (step+np.pi) % (2*np.pi)-np.pi
    difference = q-reference
    wrapped_difference = (difference+np.pi) % (2*np.pi)-np.pi
    phase = {name: float(curve.times[i]) for name, i in curve.path.phase_indices.items()}
    stationary = np.array([r['measured_stationary_state']['q_measured_rad'] for r in record['records']]
                          + [record['final_stationary_state']['q_measured_rad']])
    metrics = dict(source=SOURCE_DOCKER, reference=identity,
        acquisition_record_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        analysis_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        sdk_version=record['configuration']['sdk_version'], firmware=record['configuration']['firmware_version'],
        requested=analysis['requested_count'], successful=len(rows),
        failed=analysis['failed'], missing=analysis['missing_indices'],
        sdk_fk_successful=len(sdk), duration_s=curve.duration,
        minimum_sample_spacing_s=float(np.diff(t).min()), maximum_sample_spacing_s=float(np.diff(t).max()),
        phases_s=phase, active_tcp_mm_rad=record['records'][0]['measured_stationary_state']['tcp_offset_mm_rad'],
        base_transform=base.tolist(), virtual_gripper_offset_mm=81.1,
        minimum_joint_limit_margin_deg=float(np.rad2deg(np.minimum(q-LIMITS[:, 0], LIMITS[:, 1]-q).min())),
        maximum_stationary_change_rad=float(abs(stationary-stationary[0]).max()),
        raw_jump_threshold_rad=.3, raw_jump_indices=analysis['branch_jump_indices'],
        raw_jump_times_s=[requests[i]['t_s'] for i in analysis['branch_jump_indices']],
        wrapped_jump_indices=[indices[j+1] for j in range(len(step)) if abs(wrapped_step[j]).max()>.3],
        maximum_adjacent_joint_step_deg=float(np.rad2deg(abs(step).max())),
        maximum_wrapped_adjacent_step_deg=float(np.rad2deg(abs(wrapped_step).max())),
        maximum_joint_difference_from_reference_deg=float(np.rad2deg(abs(difference).max())),
        maximum_wrapped_joint_difference_from_reference_deg=float(np.rad2deg(abs(wrapped_difference).max())),
        per_joint_maximum_difference_from_reference_deg=np.rad2deg(abs(difference).max(axis=0)).tolist(),
        models={name: dict(position_mm=statistics(p), orientation_deg=statistics(r))
                for name, (p, r) in residuals.items()},
        physical_motion=False,
        scope='Built-in virtual controller IK, independent nominal DH reconstruction, '
              'and SDK FK consistency. No physical Cartesian metrology or IK-derived motion.')
    report = LAB/'report'
    (report/'task4_metrics.json').write_text(json.dumps(metrics, indent=2)+'\n', encoding='utf-8')
    exported = path.parent/'task4-reconstruction.csv'
    with exported.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['index', 'reference_t_s']+[f'q{j+1}_ik_rad' for j in range(6)]
                        +[f'q{j+1}_reference_rad' for j in range(6)]
                        +['dh_position_error_mm', 'dh_orientation_error_deg'])
        for j, i in enumerate(indices):
            writer.writerow([i, t[j], *q[j], *reference[j], residuals['independent_dh'][0][j],
                             residuals['independent_dh'][1][j]])
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False,
                         'pdf.fonttype': 42, 'ps.fonttype': 42})
    image_dir = report/'Images'
    def save(fig, name):
        for suffix in ('pdf', 'png'):
            fig.savefig(image_dir/(name+'.'+suffix), dpi=190, bbox_inches='tight')
        plt.close(fig)
    def phases(ax):
        ax.axvspan(phase['top'], phase['passage'], color='#58a985', alpha=.10)
        ax.axvline(phase['passage'], color='#a87a42', lw=1, ls=':')
        ax.grid(alpha=.2)
    fig = plt.figure(figsize=(11.5, 6), layout='constrained')
    grid = fig.add_gridspec(3, 2, width_ratios=[1.3, 1])
    ax = fig.add_subplot(grid[:, 0], projection='3d')
    p, rec = desired_tool[:, :3, 3]*1000, tool_reconstructed[:, :3, 3]*1000
    ax.plot(*p.T, lw=2.2, label='Task 2 reference')
    ax.plot(*rec.T, lw=1.4, ls='--', color='#c16842', label='Independent DH from SDK IK')
    for name, label in [('top', 'Top'), ('passage', 'Ball passage')]:
        j = int(np.argmin(abs(t-phase[name])))
        ax.scatter(*p[j], s=30)
        ax.text(*p[j], ' '+label, fontsize=9)
    for j in np.linspace(0, len(t)-1, 7).astype(int):
        z = desired_tool[j, :3, 2]
        ax.quiver(*p[j], *z, length=25, color='#52826d', arrow_length_ratio=.18)
    ax.set(xlabel='x (mm)', ylabel='y (mm)', zlabel='z (mm)',
           title='Virtual gripper site (+81.1 mm from flange)')
    ax.set_box_aspect(np.maximum(np.ptp(p, axis=0), 20))
    ax.view_init(elev=21, azim=-57)
    ax.legend(loc='upper left', fontsize=8)
    for j, axis_name in enumerate('xyz'):
        a = fig.add_subplot(grid[j, 1])
        a.plot(t, p[:, j], lw=1.7, label='Reference')
        a.plot(t, rec[:, j], ls='--', lw=1.2, color='#c16842', label='DH reconstruction')
        a.set(ylabel=axis_name+' (mm)', xlim=(0, curve.duration))
        phases(a)
        if j == 0:
            a.set_title('Both curves overlap at this scale')
        if j == 2:
            a.set_xlabel('Analytical reference time (s)')
    fig.suptitle(f'Task 4: {len(rows)} built-in Docker IK solutions; independent Cartesian reconstruction')
    save(fig, '13-ik-cartesian-reconstruction')

    fig, axes = plt.subplots(2, 2, figsize=(11, 6.3), sharex=True, layout='constrained')
    for name, label, color, style, column in [
            ('independent_dh', 'Independent DH reconstruction', '#c16842', '-', 0),
            ('sdk_closure', 'SDK FK closure', '#315f90', '-', 0),
            ('pinned_mjcf', 'MJCF at returned IK joints', '#52826d', '-', 1),
            ('original_dh_vs_mjcf', 'DH vs MJCF at selected reference joints', '#7b7b7b', '--', 1)]:
        x = t[fk_indices] if name == 'sdk_closure' else t
        for j, ax in enumerate(axes[:, column]):
            ax.plot(x, residuals[name][j], color=color, ls=style, lw=1.4, label=label)
    axes[0, 0].set_title('Numerical reconstruction residuals')
    axes[0, 1].set_title('Effect of different kinematic models')
    for ax in axes[0]:
        ax.set_ylabel('Position residual (mm)')
        ax.legend(fontsize=8, loc='upper right')
    for ax in axes[1]:
        ax.set(ylabel='Orientation residual (degrees)', xlabel='Analytical reference time (s)', xlim=(0, curve.duration))
    for ax in axes.flat:
        phases(ax)
        ax.ticklabel_format(axis='y', style='sci', scilimits=(-3, 3))
        for index in analysis['branch_jump_indices']:
            ax.axvline(requests[index]['t_s'], color='#a63740', alpha=.45, lw=.8)
    fig.suptitle('Built-in IK: numerical closure and independent model comparison')
    save(fig, '14-ik-pose-errors')

    fig, axes = plt.subplots(3, 2, figsize=(11, 8.2), sharex=True, layout='constrained')
    for j, ax in enumerate(axes.flat):
        ax.plot(t, np.rad2deg(reference[:, j]), lw=1.8, label='Selected joint reference')
        ax.plot(t, np.rad2deg(q[:, j]), lw=1.2, ls='--', color='#c16842', label='Built-in IK solution (unseeded)')
        ax.set(ylabel='J'+str(j+1)+' (degrees)', xlim=(0, curve.duration))
        phases(ax)
        for index in analysis['branch_jump_indices']:
            ax.axvline(requests[index]['t_s'], color='#a63740', alpha=.5, lw=.8)
    for ax in axes[-1]:
        ax.set_xlabel('Analytical reference time (s)')
    axes[0, 0].legend(fontsize=8)
    fig.suptitle('Joint-space comparison: equal Cartesian poses can have different inverse solutions')
    save(fig, '15-ik-joint-solutions')

    evidence = report/'evidence'
    evidence.mkdir(exist_ok=True)
    members = [path, path.parent/'diagnostic.json', exported]
    with zipfile.ZipFile(evidence/'task4-docker-ik-records.zip', 'w', zipfile.ZIP_DEFLATED) as archive:
        for member in members:
            archive.write(member, member.name)
        archive.writestr('SHA256SUMS.txt', ''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n'
                                                 for p in members))
    print(json.dumps(metrics, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record', type=Path, help='Optional new acquisition; defaults to the saved evidence ZIP')
    args = parser.parse_args()
    if args.record:
        build(args.record)
    else:
        # The compressed evidence is sufficient on a clean clone. Extract only
        # these known files, avoiding dependence on an untracked acquisition.
        with tempfile.TemporaryDirectory(prefix='task4-evidence-') as directory:
            folder = Path(directory)
            with zipfile.ZipFile(LAB/'report/evidence/task4-docker-ik-records.zip') as archive:
                for name in ('record.json', 'diagnostic.json'):
                    (folder/name).write_bytes(archive.read(name))
            build(folder/'record.json')
