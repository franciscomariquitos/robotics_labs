r"""
Single entry point for the selected golf swing. Defaults to offline checks.

Notas de leitura (PT)
Fluxo laboratorial protegido compatível com os comandos anteriores. Sem opções, executa checks
offline. As opções connect/execute, revisão nativa e confirmação do serial são validadas antes
de qualquer caminho que possa comandar o robô.
"""
import argparse
from datetime import datetime, timezone
from pathlib import Path
import subprocess
import sys

from lite6lab.paths import LAB
from lite6lab.swing.approved_swing import DEFAULT_PROFILE, load_approved


def main(argv=None):
    r"""
    Notas de leitura (PT)
    Valida os argumentos e opt-ins, prepara a referência e delega a operação adequada. Mantém
    diagnóstico, planeamento e execução como caminhos distintos e devolve erro se o
    plano/verificação falhar.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', nargs='?', default='check',
                        choices=['check', 'preview', 'diagnose', 'plan', 'record-studio', 'run'])
    parser.add_argument('--config', type=Path, default=LAB/'config/fast_session_config.local.json')
    parser.add_argument('--ip')
    parser.add_argument('--connect', action='store_true')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--enable', action='store_true')
    parser.add_argument('--start-deg', nargs=6, type=float)
    parser.add_argument('--duration', type=float, default=25.)
    parser.add_argument('--max-total-s', type=float, default=45.)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--review', type=Path, help='Native controller/Studio trace of the exact continuous command queue')
    parser.add_argument('--tests', action='store_true', help='check: also run the offline regression suite')
    args = parser.parse_args(argv)
    if args.connect and args.command not in ('diagnose', 'plan', 'record-studio', 'run'):
        parser.error('--connect applies only to diagnose/plan/run')
    if args.execute and args.command not in ('run', 'record-studio'):
        parser.error('--execute applies only to run/record-studio')
    if args.enable and not args.execute:
        parser.error('--enable requires --execute')
    if args.command == 'run' and not (args.connect and args.execute):
        parser.error('run requires --connect --execute and the existing typed operator confirmation')
    if args.command == 'run' and args.review is None:
        parser.error('run requires --review for the native blended path; the stopped executor is not a fallback')
    if args.command == 'record-studio' and (not args.connect or not args.execute or args.enable):
        parser.error('record-studio requires --connect --execute, without --enable; simulated robot only')
    if args.review and args.command not in ('plan', 'run'):
        parser.error('--review applies only to plan/run')
    if args.tests and args.command != 'check':
        parser.error('--tests applies only to check')
    if args.start_deg is not None and (args.command != 'plan' or args.connect):
        parser.error('--start-deg applies only to offline plan; connected runs read actual joints')
    if args.command == 'check':
        output = args.output.resolve() if args.output else LAB/'verification/lab_readiness.json'
        command = [sys.executable, str(LAB/'scripts/prepare_lab.py'), '--render', '--output', str(output)]
        if args.tests:
            command.append('--tests')
        return subprocess.run(command, cwd=LAB).returncode
    load_approved()
    if args.command == 'preview':
        from lite6lab.simulation.preview import preview
        preview(DEFAULT_PROFILE)
        return 0
    if args.command == 'record-studio':
        from lite6lab.robot import continuous_swing, diagnostics, native_capture, session
        import json
        if not args.config.is_file():
            parser.error('record-studio requires the measured controller configuration')
        config = json.loads(args.config.read_text(encoding='utf-8-sig'))
        ip = args.ip or config['robot_ip']
        if ip != config['robot_ip']:
            parser.error('--ip and reviewed configuration disagree')
        reference, metadata = load_approved()
        plan = continuous_swing.build_plan(reference[1].at(0), args.duration, args.max_total_s,
            config['joint_speed_limit_rad_s'], config['joint_acc_limit_rad_s2'],
            config['tcp_speed_limit_m_s'], reference=reference)
        plan.update(metadata)
        if not plan['passed']:
            parser.error('Continuous reference rejected: '+', '.join(plan['failures']))
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S-%fZ')
        output = args.output or LAB/'results/physical'/f'native-studio-review-{stamp}.json'
        if output.exists():
            parser.error('record-studio needs a new output filename')
        journal = session.Journal(output.with_suffix('.jsonl'), 'native-studio-capture', 'SIMULATED_CONTROLLER')
        arm = None
        try:
            arm = diagnostics.connect_readonly(ip)
            native_capture.capture(arm, config, plan, output, journal)
            print('Native review: '+str(output))
            return 0
        finally:
            try:
                if arm is not None:
                    arm.disconnect()
            finally:
                journal.close()
    if args.command == 'plan' and not args.connect and args.start_deg is None:
        parser.error('Offline plan needs --start-deg J1 J2 J3 J4 J5 J6; use --connect for fresh feedback')
    if args.command == 'run' and not args.config.is_file():
        parser.error('Missing measured --config; see START_HERE.md')
    from . import robot
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S-%fZ')
    suffix = '.jsonl' if args.connect else '.json'
    output = args.output or LAB/'results/physical'/f'approved-{args.command}-{stamp}{suffix}'
    command = ['diagnose' if args.command == 'diagnose' else 'swing-continuous', '--output', str(output)]
    if args.command != 'diagnose':
        command += ['--trajectory', str(DEFAULT_PROFILE), '--duration', str(args.duration),
                    '--max-total-s', str(args.max_total_s)]
    if args.config.is_file():
        command += ['--config', str(args.config)]
    if args.ip:
        command += ['--ip', args.ip]
    if args.review:
        command += ['--review', str(args.review)]
    for name in ('connect', 'execute', 'enable'):
        if getattr(args, name):
            command.append('--'+name)
    if args.start_deg is not None:
        command += ['--start-deg', *map(str, args.start_deg)]
    result = robot.main(command)
    print('Output: '+str(output))
    if isinstance(result, dict) and not result.get('passed', True):
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
