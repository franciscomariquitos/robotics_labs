"""Preserve historical hashes before an authorized local code/document edit."""
import hashlib,json,os
from pathlib import Path
LAB=(Path(__file__).resolve().parents[2] / 'entrega')
def preserve(relative):
 target=(LAB/relative).resolve();archive=LAB/'results/analysis/20261111-queue-qualification/evidence-before-edits';archive.mkdir(parents=True,exist_ok=True)
 queue=[(target,target.read_bytes())];changes=[]
 while queue:
  changed,data=queue.pop(0);digest=hashlib.sha256(data).hexdigest()
  for mf in LAB.rglob('*manifest.json'):
   if archive in mf.parents or 'evidence-before-telemetry' in mf.parts:continue
   try:m=json.loads(mf.read_bytes())
   except (ValueError,OSError):continue
   before=mf.read_bytes();dirty=False
   for group in ('files','code'):
    mapping=m.get(group,{})
    if not isinstance(mapping,dict):continue
    for key,value in list(mapping.items()):
     if value!=digest:continue
     root=next((r for r in [LAB,mf.parent] if (r/key).resolve()==changed),None)
     if root is None:continue
     if mf.parent.name=='approved':raise RuntimeError('Refusing to alter frozen geometry manifest')
     snapshot=archive/(digest+'-'+changed.name);snapshot.write_bytes(data)
     newkey=Path(os.path.relpath(snapshot,root)).as_posix();mapping[newkey]=mapping.pop(key);m.setdefault('preserved_live_versions',{})[key]=newkey;dirty=True
   if dirty:
    mf.write_text(json.dumps(m,indent=2),encoding='utf-8');queue.append((mf,before));changes.append(str(mf.relative_to(LAB)))
 return changes
if __name__=='__main__':
 import sys
 for name in sys.argv[1:]:print(name,preserve(name))
