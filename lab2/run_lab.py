"""Run from the repository root with lab2/.venv/Scripts/python.exe lab2/run_lab.py."""
import argparse
import json
from pathlib import Path
from lite6lab.experiments import *
from lite6lab.research import search_research

def main():
    p=argparse.ArgumentParser(description="Offline Lite6 laboratory pipeline; default hardware commands are dry-runs")
    p.add_argument("command",choices=["kinematics","search","simulate","figures","all","dry-run","acquire-ik","analyze-ik","execute","preservation","report"])
    p.add_argument("--config",type=Path)
    p.add_argument("--record",type=Path)
    p.add_argument("--output",type=Path)
    p.add_argument("--allow-controller",action="store_true",help="Explicit future controller access; never needed for offline work")
    p.add_argument("--allow-motion",action="store_true",help="Explicit future supervised motion; measured configuration also required")
    p.add_argument("--animation",action="store_true")
    a=p.parse_args()
    if a.command=="kinematics":audit_kinematics()
    elif a.command=="search":search_research()
    elif a.command=="simulate":run_final()
    elif a.command=="report":
        from lite6lab.reporting import generate_report
        generate_report()
    elif a.command=="preservation":print(verify_preservation())
    elif a.command in ("all","figures"):
        if a.command=="all":audit_kinematics();run_final(search_research())
        from lite6lab.figures import generate_figures
        generate_figures(animation=a.animation)
        from lite6lab.reporting import generate_report
        generate_report()
    elif a.command=="dry-run":
        from lite6lab.hardware import run_motion
        s,plan=load_final();result=run_motion(plan)
        print(json.dumps(result,indent=2))
        if a.output:save_json(a.output,result)
    elif a.command=="acquire-ik":
        from lite6lab.task4 import acquire
        requests=json.loads((FINAL/"task4_pose_requests.json").read_text())
        config=json.loads(a.config.read_text()) if a.config else None
        if a.allow_controller and a.output is None:p.error("Live acquisition requires --output for genuine records")
        try:result=acquire(requests,config,execute=a.allow_controller)
        except Exception as exc:
            if a.output:save_json(a.output,getattr(exc,"acquisition_record",{"error":str(exc),"complete":False}))
            raise
        print(json.dumps({k:v for k,v in result.items() if k not in ("records","requests")},indent=2))
        if a.output:save_json(a.output,result)
    elif a.command=="analyze-ik":
        from lite6lab.task4 import analyze
        if not a.record:p.error("--record is required")
        result=analyze(json.loads(a.record.read_text()))
        save_json(a.output or FINAL/"task4_analysis.json",result)
        print({k:v for k,v in result.items() if k!="rows"})
    elif a.command=="execute":
        from lite6lab.hardware import run_motion
        if not a.allow_motion:
            s,plan=load_final();print(json.dumps(run_motion(plan),indent=2));return
        p.error("Live streaming is not commissioned; use robot_lab.py and docs/PHYSICAL_LAB_GUIDE.md")

if __name__=="__main__":main()
