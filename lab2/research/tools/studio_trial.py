"""One Sim-only command: reset address, capture controller speeds, audit offline."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys

LAB = (Path(__file__).resolve().parents[2] / 'entrega')


def run_trial(config, output, run=subprocess.run, fluidity=False):
    config, output = Path(config).resolve(), Path(output).resolve()
    if not config.is_file():
        raise FileNotFoundError(config)
    output.mkdir(parents=True, exist_ok=False)
    capture = output/'studio-telemetry.json'
    stages = [
        ('1/3 Reposicao lenta da pose, exclusivamente em Sim',
         [sys.executable, str(LAB/'scripts/studio_standby.py'), '--config', str(config),
          '--prepare', '--recover-stop', '--address', '--output', str(output/'address.jsonl')]),
        ('2/3 Captura Sim: confirma SIMULATE quando solicitado; aguarda a conclusao',
         [sys.executable, str(LAB/'golf.py'), 'robot', 'record-studio', '--config', str(config),
          '--connect', '--execute', '--duration', '25', '--max-total-s', '45',
          '--diagnostic', '--diagnostic-nodes', '65', '--capture-timeout-s', '180' if fluidity else '90',
          '--output', str(capture)]),
        ('3/3 Auditoria offline: nao aprova movimento fisico',
         [sys.executable, str(LAB/'scripts/audit_studio_trial.py'), '--record', str(capture),
          '--plan', str(output/'studio-telemetry.plan.json'), '--config', str(config),
          '--output', str(output/'audit.json')])]
    if fluidity:
        stages[1][1].append('--diagnostic-fluidity')
    for title, command in stages:
        print(title, flush=True)
        result = run(command, cwd=LAB)
        if result.returncode:
            print('Etapa falhou; nao vou repetir nem continuar automaticamente.', flush=True)
            return result.returncode
    events = [json.loads(line) for line in capture.with_suffix('.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    samples = [row for row in events if row.get('outcome') == 'studio_native_feedback']
    reports = [row for row in samples if row.get('controller_speed_report_available')]
    summary = dict(hardware_qualified=False, samples=len(samples), speed_reports=len(reports),
        reported_peak_joint_speed_rad_s=max((abs(v) for row in reports for v in row['reported_joint_speed_rad_s']), default=None),
        reported_peak_tcp_speed_m_s=max((abs(row['reported_tcp_speed_m_s']) for row in reports), default=None),
        limitation='Asynchronous cached controller reports; not a complete physical validation.')
    (output/'controller-speed-summary.json').write_text(json.dumps(summary, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(summary, indent=2), flush=True)
    print('Registos: '+str(output), flush=True)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=LAB/'config/studio_diagnostic_config.local.json')
    parser.add_argument('--output', type=Path, default=LAB/'results/physical'/datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    parser.add_argument('--fluidity', action='store_true', help='Sim-only continuous trial at slow physical commissioning limits')
    args = parser.parse_args()
    return run_trial(args.config, args.output, fluidity=args.fluidity)


if __name__ == '__main__':
    sys.exit(main())
