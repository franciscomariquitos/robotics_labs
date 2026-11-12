"""Repeatable local Docker diagnostics, IK, planning and virtual swing; fixed 127.0.0.1."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

LAB = (Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0, str(LAB))

from lite6lab.io import write_new
from lite6lab.robot.docker_controller import connect_docker, diagnose, acquire_ik, make_plan, execute_swing, start_docker


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('start', 'diagnose', 'ik', 'plan', 'swing', 'compare', 'all'))
    parser.add_argument('--container', default='uf_software')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--execute', action='store_true', help='Explicit virtual motion authorization for swing/all')
    parser.add_argument('--capture', type=Path, help='Existing swing directory for offline comparison')
    parser.add_argument('--open-studio', action='store_true', help='Open the local Studio web page')
    parser.add_argument('--command-profile', choices=('reference', 'continuous_fast', 'continuous_fast_adaptive', 'continuous_smooth_adaptive'), default='reference')
    parser.add_argument('--blend-mm', type=float, default=.5)
    parser.add_argument('--sampling-nodes', type=int, default=257)
    args = parser.parse_args(argv)
    if args.command in ('swing', 'all') and not args.execute:
        parser.error('swing/all require --execute; use plan for a non-moving rehearsal')
    if args.execute and args.command not in ('swing', 'all'):
        parser.error('--execute is only valid for swing/all')
    output = args.output or LAB/'results/docker'/datetime.now(timezone.utc).strftime('%Y%m%d-%H%M%S-%f')/args.command
    if output.exists():
        raise FileExistsError(output)
    if args.command in ('start', 'all'):
        proof = start_docker(args.container)
        print('Studio: http://127.0.0.1:18333', flush=True)
    if args.open_studio:
        import webbrowser
        webbrowser.open('http://127.0.0.1:18333')
    if args.command == 'start':
        output.mkdir(parents=True, exist_ok=False)
        write_new(output/'docker-proof.json', proof)
        result = proof
    elif args.command == 'all':
        output.mkdir(parents=True, exist_ok=False)
        with connect_docker(args.container) as session:
            print('1/3 Read-only current-swing IK', flush=True)
            ik = acquire_ik(session, output/'ik')
            print('2/3 Automatic virtual initialization/approach and selected swing', flush=True)
            execute_swing(session, output/'swing', args.command_profile, args.blend_mm, args.sampling_nodes)
        print('3/3 Offline comparison using saved MuJoCo evidence; no dynamics rerun', flush=True)
        from lite6lab.analysis.docker_comparison import export_comparison
        comparison = export_comparison(output/'swing', output/'comparison')
        result = dict(source='DOCKER_LOCAL_WORKFLOW', ik=ik, comparison=comparison,
                      workflow_completed=True, hardware_qualified=False, physical_motion=False,
                      virtual_review_passed=not comparison['audit_failed_checks'],
                      physical_motion_ready=False)
        write_new(output/'summary.json', result)
    elif args.command == 'compare':
        if not args.capture:
            parser.error('compare requires --capture pointing to an existing swing directory')
        from lite6lab.analysis.docker_comparison import export_comparison
        result = export_comparison(args.capture, output)
    else:
        with connect_docker(args.container) as session:
            if args.command in ('diagnose', 'plan'):
                output.mkdir(parents=True, exist_ok=False)
                diagnostic = diagnose(session)
                write_new(output/'diagnostic.json', diagnostic)
                if not diagnostic['passed']:
                    raise RuntimeError('Read-only frame diagnostics failed; inspect diagnostic.json')
                result = diagnostic
                if args.command == 'plan':
                    result = make_plan(session.verify()['q_measured_rad'], args.command_profile, args.blend_mm, args.sampling_nodes)
                    write_new(output/'plan.json', result)
                    print('Commands:', len(result['commands']), 'Digest:', result['command_sha256'])
                    if not result['passed']:
                        raise RuntimeError('Plan failed: '+str(result['failures']))
            elif args.command == 'ik':
                result = acquire_ik(session, output)
            else:
                result = execute_swing(session, output, args.command_profile, args.blend_mm, args.sampling_nodes)
    print(json.dumps({k:v for k,v in result.items() if k not in ('commands', 'rows', 'samples', 'records')}, indent=2))
    print('Output:', output)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
