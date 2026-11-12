"""Explicitly request Ready from Stop only with a fault-free empty real controller."""
import argparse
import json
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from lite6lab.robot import diagnostics as diag
from lite6lab.robot.hardware import preflight, checked


def prepare(arm,config,clock=time.monotonic,sleep=time.sleep):
    preflight(arm,config)
    def inspect_empty():
        info=diag.inspect(arm)
        if (info['robot_serial']!=config['robot_serial'] or
                info['firmware_version']!=config['firmware_version'] or
                info['simulation_robot'] or info['mode']!=0 or
                info['error_code'] or info['warning_code'] or
                diag.read_value(arm,'get_cmdnum')!=0):
            raise RuntimeError('Fault, identity mismatch, Sim, wrong mode or occupied queue; no recovery permitted')
        return info
    info=inspect_empty()
    if info['state']==2:return dict(state=2,changed=False,motion_commands_sent=0)
    if info['state'] not in (4,5):raise RuntimeError('Only an empty Stop(4/5) can be prepared')
    inspect_empty()
    checked(arm.set_state(0),'prepare empty controller, no motion')
    deadline=clock()+3.
    while clock()<deadline:
        info=inspect_empty()
        if info['state']==2:return dict(state=2,changed=True,motion_commands_sent=0)
        if info['state'] not in (0,4,5):raise RuntimeError('Unexpected state after Ready request')
        sleep(.05)
    raise TimeoutError('Controller did not report Ready(2); no motion commands were sent')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,required=True)
    p.add_argument('--ip',required=True)
    p.add_argument('--prepare-ready',action='store_true',required=True)
    args=p.parse_args()
    config=json.loads(args.config.read_text(encoding='utf-8-sig'))
    if args.ip!=config['robot_ip']:p.error('IP differs from measured configuration')
    arm=diag.connect_readonly(args.ip)
    try:print(json.dumps(prepare(arm,config),indent=2))
    finally:arm.disconnect()


if __name__=='__main__':main()
