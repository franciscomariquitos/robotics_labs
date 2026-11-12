"""Automatic local-Docker native queue qualification; no physical connection."""
import argparse,json,sys
from pathlib import Path
import numpy as np
LAB=(Path(__file__).resolve().parents[2] / 'entrega');sys.path.insert(0,str(LAB))
from lite6lab.robot.docker_controller import connect_docker
from lite6lab.robot.continuous_swing import build_plan
from lite6lab.robot.fast_swing import build_plan as approach_plan
from lite6lab.robot.native_capture import capture
from lite6lab.robot.session import Journal
from lite6lab.swing.approved_swing import load_approved
from lite6lab.io import write_new
from scripts.studio_standby import prepare,return_to_address

def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--output',type=Path,required=True);p.add_argument('--execute',action='store_true')
 p.add_argument('--speed',type=float,default=.6);p.add_argument('--acceleration',type=float,default=1.)
 p.add_argument('--tcp',type=float,default=.45);p.add_argument('--blend',type=float,default=50.)
 p.add_argument('--plan',type=Path)
 p.add_argument('--minimum-clearance-mm',type=float,default=8.,help='Extra modeled clearance; contacts are always rejected')
 args=p.parse_args()
 if not args.execute:p.error('Virtual motion requires --execute')
 if not np.isfinite(args.minimum_clearance_mm) or not 0<=args.minimum_clearance_mm<=8:p.error('Use extra clearance in 0..8 mm')
 if not 0<args.speed<=.64 or not 0<args.acceleration<=1 or not 0<args.tcp<=.5:p.error('Configured caps exceeded')
 args.output.mkdir(parents=True,exist_ok=False)
 from lite6lab.robot.selected_swing import load
 swing,curve,identity=load(LAB/'experiments/docker_virtual/20261111-speed-priority-configured');reference=(swing,curve)
 with connect_docker() as session:
  current=np.asarray(session.verify()['q_measured_rad'])
  journal=Journal(args.output/'session.jsonl','docker_native_qualification','DOCKER_VIRTUAL_MOTION')
  try:
   write_new(args.output/'docker-proof.json',session.proof)
   factory=bool(np.max(abs(current))<1e-6)
   if factory:
    from lite6lab.robot.docker_controller import factory_zero_initialization,move_factory_zero
    recovery=factory_zero_initialization(current,curve.at(0),swing.ball)
    write_new(args.output/'factory-initialization.json',recovery)
    if not recovery['passed']:raise RuntimeError('Virtual factory initialization failed')
   else:
    recovery=approach_plan(current,25.,30.,.15,.3,.125,reference=reference,nodes=5,
        minimum_clearance_m=args.minimum_clearance_mm/1000)
    write_new(args.output/'approach-plan.json',recovery)
    if recovery['approach_audit']['failures']:raise RuntimeError('Approach failed: '+str(recovery['approach_audit']['failures']))
   session.reconnect_before_motion(current);prepare(session.arm,session.config,journal,recover_stop=True)
   if factory:move_factory_zero(session,curve.at(0),recovery,journal)
   else:
    for row in [r for r in recovery['segments'] if r['stage']=='approach']:
     return_to_address(session.arm,session.config,journal,row['target_rad'],speed=.15,acceleration=.3)
   plan=json.loads(args.plan.read_bytes()) if args.plan else build_plan(curve.at(0),duration=30.,total_budget=90.,speed=args.speed,acceleration=args.acceleration,tcp_speed=args.tcp,reference=reference,command_profile='continuous_fast_adaptive',blend_mm=args.blend)
   if args.plan:
    from lite6lab.robot.continuous_swing import command_digest
    if plan['command_sha256']!=command_digest(plan):raise ValueError('Changed plan')
   plan.update(environment='docker_virtual',reference=identity)
   write_new(args.output/'plan.json',plan)
   if not plan['passed']:raise ValueError('Plan failed: '+str(plan['failures']))
   result=capture(session.arm,session.config,plan,args.output/'capture.json',journal,input_fn=lambda _: 'SIMULATE '+session.config['robot_serial'],diagnostic=True,capture_timeout_s=120.,docker_session=session,controller_clock=True)
   write_new(args.output/'capture-summary.json',result);write_new(args.output/'final-state.json',session.verify())
   print(json.dumps(result,indent=2))
  finally:journal.close()
if __name__=='__main__':main()

