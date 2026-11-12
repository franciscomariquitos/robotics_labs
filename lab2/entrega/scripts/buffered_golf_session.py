"""Windows/Linux mode-0 golf queue: offline plan, assigned-controller Sim review, guarded real run.

The simulated address is prepared automatically. A physical approach is always
rebuilt and checked from actual feedback by the existing continuous executor.
"""
import argparse
import json
from pathlib import Path
import sys

LAB=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(LAB))
from lite6lab.robot.selected_swing import load,native_plan,DEFAULT,DEFAULT_CONFIG,require_limits
from lite6lab.robot import diagnostics as diag,continuous_swing,native_capture
from lite6lab.robot.fast_swing import validate_fast_config
from lite6lab.robot.hardware import preflight
from lite6lab.robot.session import Journal
from lite6lab.io import write_new
from scripts.studio_standby import prepare,return_to_address


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__,epilog='run --connect --execute authorizes physical motion after preflight; no interactive MOVE prompt.')
    p.add_argument('action',choices=('plan','record-sim','run'))
    p.add_argument('--trajectory','--candidate',dest='trajectory',type=Path,default=DEFAULT,
                   help='Verified trajectory package; defaults to the selected swing')
    p.add_argument('--config',type=Path,default=DEFAULT_CONFIG)
    p.add_argument('--ip')
    p.add_argument('--connect',action='store_true')
    p.add_argument('--execute',action='store_true')
    p.add_argument('--review',type=Path)
    p.add_argument('--start-deg',nargs=6,type=float)
    p.add_argument('--duration',type=float,default=20.)
    p.add_argument('--max-total-s',type=float,default=45.)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args(argv)
    if args.output.exists():raise FileExistsError(args.output)
    if args.execute and args.action=='plan':p.error('plan never sends motion')
    if args.action in ('record-sim','run') and not (args.connect and args.execute):
        p.error('Motion requires --connect --execute')
    if args.action=='run' and not args.review:p.error('run requires a matching approved --review')
    if args.connect and not args.ip:p.error('Supply the controller IP confirmed at the bench')
    config=json.loads(args.config.read_text(encoding='utf-8-sig')) if args.config.is_file() else None
    if args.connect and (not config or config['robot_ip']!=args.ip):p.error('Confirmed IP and measured configuration must agree')
    if args.action in ('record-sim','run'):validate_fast_config(config)
    swing,curve,identity=load(args.trajectory)
    if config:require_limits(args.trajectory,config)
    from lite6lab.robot.active_tcp import planning_tcp_cap
    from lite6lab.robot.session_limits import command_joint_speed
    limits=([command_joint_speed(config),config['joint_acc_limit_rad_s2'],planning_tcp_cap(config)]
            if config else [3.141592653589793,12.,.5])
    def build(start):
        return native_plan(start,args.duration,args.max_total_s,*limits,folder=args.trajectory,
            minimum_clearance_m=config.get('minimum_clearance_m', .008) if config else .008)
    if not args.connect:
        import numpy as np
        start=np.deg2rad(args.start_deg) if args.start_deg else curve.at(0)
        plan=build(start);plan['offline_start_assumed_address']=args.start_deg is None
        if args.review:
            metrics,_=continuous_swing.load_review(args.review,plan,config)
            plan.update(native_review=metrics,execution_ready=plan['passed'])
        write_new(args.output,plan)
        print(json.dumps(dict(output=str(args.output),commands=len(plan['commands']),passed=plan['passed'],
            failures=plan['failures'],execution_ready=plan['execution_ready'],command_sha256=plan['command_sha256']),indent=2))
        return 0 if plan['passed'] else 2
    log_path=args.output.with_suffix('.jsonl')
    if log_path.exists():raise FileExistsError(log_path)
    journal=Journal(log_path,'golf_buffered_'+args.action,'ASSIGNED_CONTROLLER')
    arm=None
    try:
        arm=diag.connect_readonly(args.ip);preflight(arm,config)
        if args.action=='run':
            result=continuous_swing.execute(arm,config,journal,args.duration,args.max_total_s,
                review_path=args.review,command_profile='continuous_fast_adaptive',blend_mm=50.,trajectory_folder=args.trajectory,
                confirm_motion=False)
            write_new(args.output,result)
            print(json.dumps(dict(output=str(args.output),journal=str(log_path)),indent=2))
            return 0
        info=diag.inspect(arm)
        if args.action=='plan':
            start=diag.read_value(arm,'get_servo_angle',is_radian=True,is_real=True)[:6] if not info['simulation_robot'] else info['q_measured_rad']
            plan=build(start);write_new(args.output,plan)
            journal.write('golf_plan_no_motion',plan=plan)
            return 0 if plan['passed'] else 2
        if not info['simulation_robot']:raise RuntimeError('record-sim requires Simulate Robot already selected; physical motion is refused')
        # This virtual reposition is not evidence for any physical approach.
        # The real executor independently audits its actual starting pose.
        journal.write('simulation_authorization',reason='explicit_cli_connect_execute',simulation_robot=True)
        prepare(arm,config,journal,recover_stop=True)
        return_to_address(arm,config,journal,curve.at(0),speed=.05,acceleration=.1)
        plan=build(curve.at(0));write_new(args.output.with_name(args.output.stem+'.plan.json'),plan)
        result=native_capture.capture(arm,config,plan,args.output,journal,controller_clock=True,confirm_simulation=False)
        print(json.dumps(result,indent=2));return 0
    finally:
        if arm is not None:arm.disconnect()
        journal.close()


if __name__=='__main__':
    result=main()
    raise SystemExit(result if isinstance(result,int) else 0)
