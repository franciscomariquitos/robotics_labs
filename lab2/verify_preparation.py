"""Public documentation/source audit, optional fresh in-memory simulation. Offline only."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
from urllib.parse import unquote
from lite6lab.experiments import LAB, FINAL, load_final, verify_preservation


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--simulate",action="store_true")
    p.add_argument("--output",type=Path,default=LAB/"verification/preparation_audit.json")
    a=p.parse_args()
    report={"source":"OFFLINE_PREPARATION_AUDIT","preservation":verify_preservation()}
    documents=[LAB/"README.md",LAB/"START_HERE.md",LAB/"approved/README.md",LAB/"REFERENCE_ANALYSIS.md",*sorted((LAB/"docs").glob("*.md"))]
    links=[];broken=[];unpublished=[]
    for doc in documents:
        for target in re.findall(r'!?\[[^\]]*\]\(([^)]+)\)',doc.read_text(encoding="utf-8-sig")):
            target=target.split("#")[0]
            if not target or re.match(r"[a-z]+://",target):continue
            path=(doc.parent/unquote(target)).resolve()
            links.append(str(path.relative_to(LAB.parent)))
            if not path.exists():
                # Root README also links Lab 1, deliberately absent from a Windows
                # sparse checkout because its historical aux.py is reserved.
                relative=path.relative_to(LAB.parent).as_posix()
                exists_in_git=subprocess.run(["git","cat-file","-e","HEAD:"+relative],cwd=LAB.parent,capture_output=True).returncode==0
                if not exists_in_git:broken.append(f"{doc.name}: {target}")
            elif subprocess.run(["git","check-ignore","-q",str(path)],cwd=LAB.parent).returncode==0:
                unpublished.append(f"{doc.name}: {target}")
    assert not broken and not unpublished,(broken,unpublished)
    report["markdown"]={"documents":len(documents),"local_links":len(links),"broken":broken,"ignored_targets":unpublished,
                         "scope":"Current public documentation; historical archived session docs retain original local paths"}
    text=(LAB/"report/main.tex").read_text(encoding="utf-8")
    cited=set(k.strip() for group in re.findall(r"\\cite\{([^}]+)\}",text) for k in group.split(","))
    bib=set(re.findall(r"\\bibitem\{([^}]+)\}",text))
    labels=set(re.findall(r"\\label\{([^}]+)\}",text))
    refs=set(re.findall(r"\\(?:eqref|ref)\{([^}]+)\}",text))
    assert cited<=bib,(cited-bib)
    assert refs<=labels,(refs-labels)
    figures=re.findall(r"\\includegraphics(?:\[[^]]*\])?\{([^}]+)\}",text)
    assert all((LAB/"report"/f).exists() for f in figures)
    assert "Physical measurements pending" in text
    assert r'\label{sec:validation-strategy}' in text
    report["latex"]={"citations_resolved":len(cited),"references_resolved":len(refs),"figures":len(figures),"compiled":False}
    tree=ast.parse((LAB/"lite6lab/diagnostics.py").read_text())
    forbidden={"motion_enable","set_mode","set_state","reset","clean_error","clean_warn","set_servo_angle","set_servo_angle_j","set_position","move_gohome"}
    calls={node.func.attr for node in ast.walk(tree) if isinstance(node,ast.Call) and isinstance(node.func,ast.Attribute)}
    assert not calls & forbidden,calls & forbidden
    report["diagnostic_forbidden_motion_or_state_calls"]=[]
    from PIL import Image
    report["gifs"]={}
    for name in ("swing_side.gif","swing_three_quarter.gif"):
        path=FINAL/name
        with Image.open(path) as im:
            total=0
            for frame in range(im.n_frames):im.seek(frame);total+=im.info["duration"]
            report["gifs"][name]={"frames":im.n_frames,"size":list(im.size),"playback_s":total/1000,"bytes":path.stat().st_size}
    if a.simulate:
        import numpy as np
        from lite6lab.simulation import simulate
        swing,plan=load_final()
        metrics,arrays=simulate(plan,swing,feedforward=True,control_period=.002,record_period=.002)
        saved=np.load(FINAL/"simulation.npz")
        equal={key:bool(np.array_equal(value,saved[key])) for key,value in arrays.items()}
        assert metrics["passed"] and all(equal.values()),equal
        report["fresh_simulation"]={"passed":True,"identical_saved_arrays":equal,"duration_s":swing.duration,
                                    "frozen_results_overwritten":False}
    report["passed"]=True
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(report,indent=2))


if __name__=="__main__":main()
