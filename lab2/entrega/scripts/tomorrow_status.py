"""Read-only readiness matrix: never connects to a controller or approves motion."""
import argparse,hashlib,json,sys,importlib.metadata
from pathlib import Path
LAB=Path(__file__).resolve().parents[1]
def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 if a.output.exists():raise FileExistsError(a.output)
 folder=LAB/'results/lab_day/20261112-queue-package'
 profiles=json.loads((folder/'profiles.json').read_bytes())['profiles'];integrity=True;failures=[]
 manifest=folder/'manifest.json'
 if manifest.exists():
  for name,digest in json.loads(manifest.read_bytes()).get('files',{}).items():
   target=(LAB/name).resolve()
   if not target.is_relative_to(LAB) or not target.is_file() or hashlib.sha256(target.read_bytes()).hexdigest()!=digest:failures.append('Changed artifact: '+name)
 else:failures.append('Package manifest missing')
 if sys.version_info[:2]!=(3,12):failures.append('Use Python 3.12 in the validated environment')
 for line in (LAB/'requirements-lock.txt').read_text().splitlines():
  if '==' not in line or line.startswith('#'):continue
  name,expected=line.strip().split('==',1)
  try:
   if importlib.metadata.version(name)!=expected:failures.append('Dependency version mismatch: '+name)
  except importlib.metadata.PackageNotFoundError:failures.append('Missing dependency: '+name)
 approved=[]
 for profile in profiles:
  passed=False
  if profile.get('trial') and profile.get('audit'):
   report=LAB/profile['trial']/profile['audit']
   if report.exists():
    audit=json.loads(report.read_bytes());passed=audit.get('passed',audit.get('native_dynamic_review_passed',False)) and all(audit.get('checks',{}).values())
  if passed:approved.append(profile['id'])
 continuous=[profile['id'] for profile in profiles if profile['kind']=='native_continuous_queue' or profile['kind'].startswith('servo_linux_rt')]
 all_continuous=bool(continuous) and all(name in approved for name in continuous)
 result=dict(source='READ_ONLY_TOMORROW_STATUS',offline_package_intact=not failures,integrity_failures=failures,docker_approved_profiles=approved,all_continuous_profiles_docker_approved=all_continuous,profiles=profiles,physical_execution_ready=False,robot_connections=0,meaning='Docker approval is profile-specific; no automatic physical authorization')
 a.output.parent.mkdir(parents=True,exist_ok=True)
 with a.output.open('x',encoding='utf-8') as f:json.dump(result,f,indent=2)
 print(json.dumps(dict(offline_package_intact=not failures,docker_approved_profiles=approved,all_continuous_profiles_docker_approved=all_continuous,physical_execution_ready=False,output=str(a.output)),indent=2))
 return 0 if not failures and approved else 2
if __name__=='__main__':raise SystemExit(main())
