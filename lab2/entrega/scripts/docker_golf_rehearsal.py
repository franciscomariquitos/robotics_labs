"""One fully automatic rehearsal of the Windows-style queue, local Docker only."""
import argparse
from pathlib import Path
import sys
import json

LAB=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(LAB))
from lite6lab.robot.docker_controller import connect_docker
from lite6lab.robot.golf_candidate import native_plan,native_realism
from lite6lab.robot.native_capture import capture
from lite6lab.robot.session import Journal
from lite6lab.io import write_new
from scripts.studio_standby import prepare,return_to_address


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--execute',action='store_true')
    args=p.parse_args()
    if not args.execute:p.error('Explicit --execute is required for virtual motion')
    args.output.mkdir(parents=True,exist_ok=False)
    with connect_docker() as session:
        current=session.verify()['q_measured_rad']
        plan=native_plan(current,duration=20.,total_budget=45.)
        # Capture at address; a separate simulated reposition is not a physical approach.
        session.reconnect_before_motion(current)
        journal=Journal(args.output/'session.jsonl','docker_golf_mode0','DOCKER_VIRTUAL_MOTION')
        try:
            prepare(session.arm,session.config,journal)
            return_to_address(session.arm,session.config,journal,plan['address_rad'],speed=.05,acceleration=.1)
            if max(abs(a-b) for a,b in zip(plan['start_rad'],plan['address_rad']))>.001:
                plan=native_plan(plan['address_rad'],duration=20.,total_budget=45.)
            write_new(args.output/'plan.json',plan)
            result=capture(session.arm,session.config,plan,args.output/'capture.json',journal,
                input_fn=lambda _: 'SIMULATE '+session.config['robot_serial'],diagnostic=True,
                capture_timeout_s=90.,docker_session=session,controller_clock=True)
            raw=json.loads((args.output/'capture.json').read_bytes())
            try:
                criterion=native_realism(raw,plan,raw['q_rad'])
            except ValueError as exc:
                criterion=dict(passed=False,error=str(exc))
            write_new(args.output/'phase-audit.json',criterion)
            write_new(args.output/'final-state.json',session.verify())
            print(json.dumps(dict(capture=result,golf_phase=criterion,physical_execution_ready=False),indent=2))
        finally:journal.close()


if __name__=='__main__':main()
