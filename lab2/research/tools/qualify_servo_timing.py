"""Non-motion qualification of a Linux PREEMPT_RT servo sender's local clock.

No SDK import, socket, controller state change or motion. This is one required
test, not a complete qualification of network, controller or physical tracking.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import sys
import time

LAB=(Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0,str(LAB))
from lite6lab.io import write_new


def environment():
    marker=Path('/sys/kernel/realtime')
    linux=platform.system()=='Linux'
    rt=linux and marker.is_file() and marker.read_text().strip()=='1'
    policy=os.sched_getscheduler(0) if linux and hasattr(os,'sched_getscheduler') else None
    priority=os.sched_getparam(0).sched_priority if linux and hasattr(os,'sched_getparam') else None
    fifo=linux and policy==getattr(os,'SCHED_FIFO',-1) and priority is not None and priority>=40
    boot=Path('/proc/sys/kernel/random/boot_id')
    return dict(system=platform.system(),kernel=platform.release(),preempt_rt=bool(rt),
        fifo_priority_at_least_40=bool(fifo),scheduler=policy,priority=priority,
        machine=platform.node(),python=sys.version.split()[0],
        boot_id_sha256=hashlib.sha256(boot.read_bytes()).hexdigest() if boot.is_file() else None)


def summarize(env,sends,lateness):
    gaps=[b-a for a,b in zip(sends[:-1],sends[1:])]
    failures=[]
    if not env['preempt_rt']:failures.append('linux_preempt_rt_required')
    if not env['fifo_priority_at_least_40']:failures.append('fifo_priority_at_least_40_required')
    if len(sends)<501:failures.append('insufficient_local_timing_samples')
    if gaps and min(gaps)<.005:failures.append('short_send_interval')
    if gaps and max(gaps)>.02:failures.append('long_send_interval')
    if lateness and max(lateness)>.002:failures.append('deadline_lateness_over_2ms')
    return dict(source='NONMOTION_LINUX_SERVO_CLOCK_QUALIFICATION',environment=env,
        local_clock_qualified=not failures,failures=failures,
        samples=len(sends),minimum_send_gap_s=min(gaps) if gaps else None,
        maximum_send_gap_s=max(gaps) if gaps else None,
        maximum_lateness_s=max(lateness) if lateness else None,
        physical_motion=False,physical_execution_ready=False,
        limitation='Network/SDK round trips, native controller behavior, same-target review and real joint tracking remain required')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--seconds',type=float,default=10.)
    p.add_argument('--measure-anyway',action='store_true',help='Diagnostic timing on an unqualified OS; never makes it qualified')
    args=p.parse_args()
    if not 5.<=args.seconds<=30.:p.error('Use 5..30 seconds')
    if args.output.exists():raise FileExistsError(args.output)
    env=environment();sends=[];late=[]
    if (env['preempt_rt'] and env['fifo_priority_at_least_40']) or args.measure_anyway:
        origin=time.perf_counter()+.05
        for i in range(int(args.seconds*100)+1):
            due=origin+i*.01;wait=due-time.perf_counter()
            if wait>.0003:time.sleep(wait-.0003)
            while time.perf_counter()<due:pass
            stamp=time.perf_counter();sends.append(stamp);late.append(stamp-due)
    result=summarize(env,sends,late)
    result.update(utc_timestamp_s=time.time(),sends_s=sends,lateness_s=late,
                  script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    write_new(args.output,result)
    print(json.dumps({k:v for k,v in result.items() if k not in ('sends_s','lateness_s')},indent=2))
    return 0 if result['local_clock_qualified'] else 2


if __name__=='__main__':raise SystemExit(main())
