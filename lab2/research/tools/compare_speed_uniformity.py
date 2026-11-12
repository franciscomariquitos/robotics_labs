"""Compare visible speed ripple in saved Docker telemetry; never qualifies dynamics."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.signal import find_peaks
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg

LAB = (Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0, str(LAB))
from lite6lab.io import write_new


def summarize(path):
    record = json.loads(path.read_text(encoding='utf-8'))
    if (record.get('source') != 'UFACTORY_DOCKER_VIRTUAL_FEEDBACK'
            or record.get('capture_complete') is not True):
        raise ValueError('Expected completed Docker controller telemetry')
    t = np.asarray(record['t_s'], dtype=float)
    qd = np.asarray(record['target_qd_rad_s'], dtype=float)
    if (qd.shape != (len(t), 6) or not np.isfinite(qd).all()
            or not np.isfinite(t).all() or np.any(np.diff(t) <= 0)):
        raise ValueError('Invalid timestamps or target velocities')
    raw_speed = np.linalg.norm(qd, axis=1)
    bins = np.arange(0, t[-1], .05)
    speed = np.array([np.median(raw_speed[(t >= x) & (t < x+.05)])
                      if np.any((t >= x) & (t < x+.05)) else np.nan for x in bins])
    interior = (bins >= t[-1]*.05) & (bins <= t[-1]*.95)
    signal = speed[interior]
    valid = signal[np.isfinite(signal)]
    if not len(valid):
        raise ValueError('No interior velocity bins')
    # Same absolute prominence for every candidate. NaN bins break peak detection.
    peaks, _ = find_peaks(signal, prominence=.08, distance=3)
    dips, _ = find_peaks(-signal, prominence=.08, distance=3)
    quantiles = np.quantile(valid, [.1, .5, .9])
    relative_peaks, _ = find_peaks(signal, prominence=.2*quantiles[1], distance=3)
    metrics = dict(capture_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                   command_sha256=record['command_sha256'], recorded_samples=len(t),
                   duration_s=float(t[-1]), maximum_raw_sample_gap_s=float(np.diff(t).max()),
                   maximum_raw_target_joint_speed_rad_s=float(abs(qd).max()),
                   maximum_raw_target_joint_acceleration_rad_s2=float(abs(np.asarray(record['target_qdd_rad_s2'])).max()),
                   visible_speed_peaks=int(len(peaks)), visible_speed_dips=int(len(dips)),
                   relative_speed_peaks_at_20_percent_median=int(len(relative_peaks)),
                   median_bin_joint_vector_speed_p10_p50_p90_rad_s=quantiles.tolist(),
                   median_bin_joint_vector_speed_p90_over_p10=float(quantiles[2]/max(quantiles[0], 1e-12)),
                   missing_display_bins=int(np.count_nonzero(~np.isfinite(speed))),
                   hardware_qualified=False)
    return t, raw_speed, bins, speed, metrics


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', nargs=2, action='append', required=True, metavar=('LABEL', 'PATH'))
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    cases = [(label, *summarize(Path(path))) for label, path in args.capture]
    args.output.mkdir(parents=True, exist_ok=False)
    result = dict(source='DOCKER_VISIBLE_SPEED_RIPPLE_DIAGNOSTIC',
                  method=dict(quantity='Euclidean norm of six controller TARGET joint velocities',
                              display_bins_s=.05, peak_prominence_rad_s=.08, minimum_peak_separation_s=.15,
                              relative_peak_prominence_fraction_of_median=.2,
                              endpoints_excluded_fraction=.05),
                  limitation='50 ms medians describe visible ripple only. Raw peaks, gaps and acceleration '
                             'are preserved; these display statistics do not replace any native review gate.',
                  cases={label: metrics for label, _, _, _, _, metrics in cases},
                  physical_motion=False, hardware_qualified=False)
    write_new(args.output/'uniformity.json', result)
    fig = Figure(figsize=(11, 3.4*len(cases)), layout='constrained')
    FigureCanvasAgg(fig)
    axes = np.atleast_1d(fig.subplots(len(cases), 1, sharey=True))
    upper = max(float(np.max(raw)) for _, _, raw, _, _, _ in cases)*1.05
    for ax, (label, t, raw, bins, speed, metrics) in zip(axes, cases):
        ax.plot(t, raw, color='#8da5bb', alpha=.5, linewidth=.6, label='Raw controller target telemetry')
        ax.plot(bins, speed, color='#155998', linewidth=1.5, label='50 ms median: visual ripple only')
        ax.set(title=f'{label}: {metrics["duration_s"]:.2f} s | '
               f'{metrics["visible_speed_peaks"]} interior peaks with prominence >=0.08 rad/s',
               xlabel='Recorded controller time (s)', ylabel='Joint-vector speed (rad/s)', ylim=(0, upper))
        ax.grid(alpha=.2)
        ax.legend(loc='upper right', fontsize=8)
    fig.suptitle('Docker speed variation | target joints | physical qualification pending')
    fig.savefig(args.output/'uniformity.png', dpi=150)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
