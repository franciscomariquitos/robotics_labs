r"""
Internal historical adapter retained for research regression tests.

The public single-trajectory entry point is lite6lab.cli.tasks, used by
golf.py. This adapter retains old profile options for historical comparisons.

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
    parser.add_argument('--command-profile', choices=('reference', 'continuous_fast', 'continuous_fast_adaptive', 'continuous_smooth_adaptive'), default='reference')
    parser.add_argument('--blend-mm', type=float, default=.5, help='Explicit fast-profile blend cap (0.1..50 mm), also bounded by adjacent track lengths')
    parser.add_argument('--sampling-nodes', type=int, default=257)
    parser.add_argument('--diagnostic', action='store_true', help='record-studio only: collect unqualified simulated timing evidence')
    parser.add_argument('--capture-timeout-s', type=float, help='diagnostic record-studio only: 1..180 seconds after the startup hold')
    parser.add_argument('--diagnostic-nodes', type=int, help='Sim diagnostic only: reference sampling nodes, 33..257; default 257')
    parser.add_argument('--diagnostic-speed-scale', type=float, help='Sim diagnostic only: scale command speeds within configured cap, 1..1.5')
    parser.add_argument('--diagnostic-fluidity', action='store_true', help='Sim-only native blending trial at the stopped physical commissioning limits')
    args = parser.parse_args(argv)
    if (args.command_profile != 'reference' or args.blend_mm != .5 or args.sampling_nodes != 257) and args.command not in ('plan', 'record-studio', 'run'):
        parser.error('Continuous profile options apply only to plan/record-studio/run')
    if args.sampling_nodes != 257 and args.command_profile == 'reference':
        parser.error('Use an explicit fast profile for changed sampling; diagnostic-nodes remains Sim diagnostic only')
    if args.diagnostic_fluidity:
        if args.command != 'record-studio' or not args.diagnostic:
            parser.error('--diagnostic-fluidity requires record-studio --diagnostic')
        if args.diagnostic_speed_scale is not None:
            parser.error('--diagnostic-fluidity cannot combine with --diagnostic-speed-scale')
    if args.diagnostic_speed_scale is not None:
        if args.command != 'record-studio' or not args.diagnostic:
            parser.error('--diagnostic-speed-scale requires record-studio --diagnostic')
        if not 1. <= args.diagnostic_speed_scale <= 1.5:
            parser.error('--diagnostic-speed-scale must be finite and within 1..1.5')
    if args.diagnostic_nodes is not None:
        if args.command != 'record-studio' or not args.diagnostic:
            parser.error('--diagnostic-nodes requires record-studio --diagnostic')
        if not 33 <= args.diagnostic_nodes <= 257:
            parser.error('--diagnostic-nodes must be within 33..257')
    if (args.diagnostic or args.capture_timeout_s is not None) and args.command != 'record-studio':
        parser.error('Diagnostic capture options apply only to record-studio')
    if args.capture_timeout_s is not None and not args.diagnostic:
        parser.error('--capture-timeout-s requires --diagnostic')
    if args.capture_timeout_s is not None and not 1. <= args.capture_timeout_s <= 180.:
        parser.error('--capture-timeout-s must be finite and within 1..180 seconds')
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
            config['tcp_speed_limit_m_s'], reference=reference,
            sampling_nodes=args.diagnostic_nodes if args.diagnostic_nodes is not None else args.sampling_nodes,
            **(dict(command_profile=args.command_profile, blend_mm=args.blend_mm)
               if args.command_profile != 'reference' or args.blend_mm != .5 else {}))
        plan.update(metadata)
        if args.diagnostic_fluidity:
            from lite6lab.robot.native_capture import fluidity_diagnostic_plan
            plan = fluidity_diagnostic_plan(plan)
        if args.diagnostic_speed_scale is not None:
            from lite6lab.robot.native_capture import scale_diagnostic_speeds
            plan = scale_diagnostic_speeds(plan, args.diagnostic_speed_scale,
                                           config['joint_speed_limit_rad_s'])
        if not plan['passed']:
            parser.error('Continuous reference rejected: '+', '.join(plan['failures']))
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S-%fZ')
        output = args.output or LAB/'results/physical'/f'native-studio-review-{stamp}.json'
        if output.exists():
            parser.error('record-studio needs a new output filename')
        journal = session.Journal(output.with_suffix('.jsonl'), 'native-studio-capture', 'SIMULATED_CONTROLLER')
        if args.diagnostic_nodes is not None or args.diagnostic_speed_scale is not None or args.diagnostic_fluidity:
            plan_output = output.with_name(output.stem+'.plan.json')
            with plan_output.open('x', encoding='utf-8') as stream:
                json.dump(plan, stream, indent=2, allow_nan=False)
        arm = None
        try:
            arm = diagnostics.connect_readonly(ip)
            result = native_capture.capture(arm, config, plan, output, journal,
                diagnostic=args.diagnostic, capture_timeout_s=args.capture_timeout_s,
                **(dict(controller_clock=True) if args.command_profile != 'reference' else {}))
            if args.diagnostic:
                print('Diagnostic capture (not a native review): '+json.dumps(result))
            else:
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
        if args.command_profile != 'reference' or args.blend_mm != .5 or args.sampling_nodes != 257:
            command += ['--command-profile', args.command_profile, '--blend-mm', str(args.blend_mm),
                        '--sampling-nodes', str(args.sampling_nodes)]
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
