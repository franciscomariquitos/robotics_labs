"""Offline analysis and recovery of measured Studio JSONL, including failed runs.

This does not qualify a native review. Historical timestamp collisions remain
visible in CSV; a recovered partial JSON retains only increasing measured times.
"""
import csv
import json
from pathlib import Path

import numpy as np

from ..robot.continuous_swing import assess_fluidity, command_digest, project_trace
from ..robot.native_capture import PARTIAL_SOURCE


def analyze_journal(record, plan):
    """Compare measured joints against an explicitly supplied reference plan."""
    record = Path(record)
    if command_digest(plan) != plan.get('command_sha256'):
        raise ValueError('Reference plan digest is invalid')
    events = [json.loads(line) for line in record.read_text(encoding='utf-8').splitlines() if line.strip()]
    feedback = [row for row in events if row.get('outcome') == 'studio_native_feedback']
    if len(feedback) < 2:
        raise ValueError('At least two measured Studio feedback samples are required')
    q = np.asarray([row['q_measured_rad'] for row in feedback], dtype=float)
    t = np.asarray([row['swing_time_s'] for row in feedback], dtype=float)
    if q.shape != (len(t), 6) or not np.isfinite(q).all() or not np.isfinite(t).all():
        raise ValueError('Expected finite measured times and six measured joints')
    if t[-1] <= t[0]:
        raise ValueError('No positive measured capture interval')
    metadata = next((row for row in events if row.get('outcome') == 'native_capture_plan'), {})
    reported_hash = metadata.get('command_sha256')
    if reported_hash and reported_hash != plan['command_sha256']:
        raise ValueError('Reference plan does not match the recorded command digest')
    points = np.asarray([plan['address_rad'], *[row['target_rad'] for row in plan['commands']]])
    distance, progress = project_trace(q, points)
    source_times = np.r_[0., [row['source_time_s'] for row in plan['commands']]]
    # project_trace returns normalized progress, not a command index.
    reference_t = np.interp(progress, np.linspace(0., 1., len(points)), source_times)
    gaps = np.diff(t)
    keep = np.r_[True, t[1:] > np.maximum.accumulate(t[:-1])]
    unique_t, unique_q = t[keep], q[keep]
    failures = [row.get('error') for row in events if row.get('outcome') == 'failed']
    completed = any(row.get('outcome') == 'diagnostic_capture_complete' and
                    row.get('capture_complete') is True for row in events)
    summary = dict(source='OFFLINE_STUDIO_JOURNAL_ANALYSIS', journal=str(record),
        native_review_passed=False, hardware_qualified=False,
        sample_count=len(t), strictly_increasing_sample_count=int(keep.sum()),
        nonincreasing_timestamp_count=int((gaps <= 0).sum()),
        diagnostic_capture_complete=completed,
        timestamp_gaps_over_20ms=int((gaps > .02).sum()),
        timestamp_gaps_over_100ms=int((gaps > .1).sum()),
        timestamp_gap_p99_s=float(np.percentile(gaps, 99)),
        observed_duration_s=float(t[-1]-t[0]),
        reference_duration_s=plan['target_swing_duration_s'],
        reference_time_reached_s=float(reference_t[-1]),
        reference_time_coverage_percent=float(100*reference_t[-1]/plan['target_swing_duration_s']),
        maximum_reference_distance_rad=float(distance.max()),
        maximum_timestamp_gap_s=float(gaps.max()),
        median_timestamp_gap_s=float(np.median(gaps)),
        remaining_cached_commands=feedback[-1]['queue_count'],
        final_observed_state=feedback[-1]['state'],
        recorded_command_sha256=reported_hash, expected_command_sha256=plan['command_sha256'],
        command_hash_recorded_and_matches=reported_hash == plan['command_sha256'],
        clock_implementation=metadata.get('clock_implementation', 'not recorded in historical journal'),
        clock_resolution_s=metadata.get('clock_resolution_s'), failures=failures,
        interpretation='source_time_s is reference metadata, not a controller arrival-time command. '
                       + ('The diagnostic completed; measured duration does not establish the cause of timing differences.'
                          if completed else 'This partial run cannot establish the complete native duration or its cause.'))
    if len(unique_t) >= 3:
        summary['observed_prefix_standstill_check'] = assess_fluidity(unique_t, unique_q)
    recovered = dict(schema_version=1, source=PARTIAL_SOURCE,
        capture_complete=False, native_review_passed=False, hardware_qualified=False,
        physical_motion=False, source_journal=record.name,
        command_sha256=reported_hash, expected_command_sha256=plan['command_sha256'],
        original_time_offset_s=float(unique_t[0]),
        timestamp_basis='Retained strictly increasing measured journal times, relative to first retained sample; raw timestamps remain in samples.csv',
        t_s=(unique_t-unique_t[0]).tolist(), q_rad=unique_q.tolist())
    columns = []
    for index, row in enumerate(feedback):
        columns.append(dict(sample=index, measured_time_s=float(t[index]),
            reference_time_s=float(reference_t[index]), normalized_progress=float(progress[index]),
            reference_distance_rad=float(distance[index]), queue_count=row['queue_count'],
            state=row['state'], timestamp_gap_s=None if index == 0 else float(gaps[index-1]),
            **{f'q{joint+1}_rad': float(q[index, joint]) for joint in range(6)}))
    return summary, recovered, columns


def export_analysis(record, plan, output):
    """Create a new local report directory with measured CSV, JSON and a plot."""
    summary, recovered, rows = analyze_journal(record, plan)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    for name, value in (('summary.json', summary), ('recovered.partial.json', recovered)):
        (output/name).write_text(json.dumps(value, indent=2)+'\n', encoding='utf-8')
    with (output/'samples.csv').open('x', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig = Figure(figsize=(11, 7), layout='constrained')
    FigureCanvasAgg(fig)
    axes = fig.subplots(2, 2)
    x = [row['measured_time_s'] for row in rows]
    axes[0, 0].plot(x, [row['reference_time_s'] for row in rows], label='Measured path progress')
    axes[0, 0].plot(x, x, '--', color='gray', label='Reference time = measured time')
    axes[0, 0].set(xlabel='Measured time (s)', ylabel='Reference time reached (s)')
    axes[0, 0].legend()
    axes[0, 1].plot(x, [row['queue_count'] for row in rows])
    axes[0, 1].set(xlabel='Measured time (s)', ylabel='Cached commands remaining')
    axes[1, 0].plot(x, [1000*row['reference_distance_rad'] for row in rows])
    axes[1, 0].set(xlabel='Measured time (s)', ylabel='Distance to reference (mrad)')
    axes[1, 1].plot(x[1:], [1000*row['timestamp_gap_s'] for row in rows[1:]])
    axes[1, 1].axhline(20., linestyle='--', color='red', label='Native-review gap limit')
    axes[1, 1].set(xlabel='Measured time (s)', ylabel='Host timestamp gap (ms)')
    axes[1, 1].legend()
    fig.suptitle('Studio capture: timing diagnostics, not an approved review')
    fig.savefig(output/'timing.png', dpi=150)
    return summary
