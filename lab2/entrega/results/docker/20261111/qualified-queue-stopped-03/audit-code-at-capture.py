"""Independent raw native queue audit: no filtering and no synthetic feedback."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
import mujoco
LAB=Path(__file__).resolve().parents[1];sys.path.insert(0,str(LAB))
from lite6lab.robot.continuous_swing import command_digest,project_trace,assess_fluidity
from lite6lab.core.kinematics import Kinematics,LIMITS
from lite6lab.simulation.simulation import make_model,CollisionAudit,set_configuration
from lite6lab.analysis.positive_acceleration import tangential_acceleration
from lite6lab.io import write_new
from lite6lab.robot.queue_qualification import dynamic_checks

def audit(folder,commissioning=False):
 folder=Path(folder);plan=json.loads((folder/'plan.json').read_bytes());raw=json.loads((folder/'capture.json').read_bytes())
 if raw.get('source')!='UFACTORY_DOCKER_VIRTUAL_FEEDBACK' or raw.get('physical_motion') is not False:raise ValueError('Actual Docker virtual capture required')
 if raw.get('command_sha256')!=command_digest(plan):raise ValueError('Command identity changed')
 if commissioning and (not plan.get('expected_intermediate_stops') or any(r['radius_mm']>=0 or r['speed_rad_s']>.45 or r['acceleration_rad_s2']>.5 for r in plan['commands'])):raise ValueError('Not a bounded stopped commissioning plan')
 rows=raw['raw_controller_telemetry'];q=np.array(raw['q_rad']);qd=np.array(raw['target_qd_rad_s']);qdd=np.array(raw['target_qdd_rad_s2']);t=np.array(raw['t_s'])
 if len(q)<101 or q.shape!=qd.shape or q.shape!=qdd.shape or not np.isfinite(np.r_[q.ravel(),qd.ravel(),qdd.ravel()]).all():raise ValueError('Incomplete native arrays')
 points=np.array([plan['address_rad'],*[r['target_rad'] for r in plan['commands']]])
 distance,progress=project_trace(q,points)
 phase=np.interp(progress,np.linspace(0,1,len(points)),np.r_[0.,[r['source_time_s'] for r in plan['commands']]])
 # Phase labels are read from the unchanged approved mathematical curve.
 from lite6lab.swing.approved_swing import load_approved
 from lite6lab.robot.golf_candidate import load
 _,curve,identity=load(LAB/'experiments/docker_virtual/20261111-speed-priority-configured')
 top,ball=[curve.times[curve.path.phase_indices[n]]/curve.duration*plan['target_swing_duration_s'] for n in ['top','passage']]
 down=(phase>=top)&(phase<=ball)
 kin=Kinematics('mjcf');speed=np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a,b in zip(q,qd)])
 flange=np.array([np.linalg.norm(kin.jacobian(a,tcp=False)[:3]@b) for a,b in zip(q,qd)])
 at=tangential_acceleration(kin,q,qd,qdd)
 model=make_model(plan['ball_m']);data=mujoco.MjData(model);collision=CollisionAudit(model)
 clearance=1.;contacts=0
 for a,b in zip(q[:-1],q[1:]):
  for qi in np.linspace(a,b,max(2,int(np.ceil(abs(b-a).max()/.002))+1)):
   set_configuration(model,data,qi);gap,_,bad=collision.measure(data);clearance=min(clearance,gap);contacts+=len(bad)
 fluidity=assess_fluidity(t,q)
 jointcap=.64;acccap=1.;tcpcap=.5
 checks=dict(complete=bool(raw.get('capture_complete')),matching_commands=True,phase_coverage=bool(down.sum()>=20),
  native_sample_gap=bool(0<np.diff(t).min() and np.diff(t).max()<=(.1 if commissioning else .02)+1e-9),
  endpoints=bool(max(abs(q[0]-plan['address_rad']).max(),abs(q[-1]-plan['final_rad']).max())<=.001),
  joint_speed=bool(abs(qd).max()<=jointcap+.001),joint_acceleration=bool(abs(qdd).max()<=acccap+.001),
  tcp_speed=bool(max(speed.max(),flange.max())<=tcpcap+.001),
  path_tube=bool(distance.max()<=.01),path_order=bool(np.diff(progress).min()>=-.01),
  joint_margin=bool(np.min(np.minimum(q-LIMITS[:,0],LIMITS[:,1]-q))>=np.deg2rad(5)),
  clearance=bool(clearance>=.008),no_contacts=contacts==0,no_sustained_standstill=fluidity['passed'],
  smooth_downswing_braking=bool(down.any() and at[down].min()>=-.5))
 checks.update(dynamic_checks(qd,qdd,speed,flange,dict(joint_speed=jointcap,acceleration=acccap,tcp_speed=tcpcap)))
 down_time=float(t[down][-1]-t[down][0]) if down.any() else None
 result=dict(source='RAW_NATIVE_DOCKER_QUEUE_QUALIFICATION',passed=all(checks.values()),checks=checks,
  command_sha256=plan['command_sha256'],capture_sha256=hashlib.sha256((folder/'capture.json').read_bytes()).hexdigest(),
  duration_s=float(t[-1]),downswing_duration_s=down_time,downswing_mean_tcp_cm_s=float(np.trapezoid(speed[down],t[down])/down_time*100) if down_time else None,
  max_tcp_cm_s=float(speed.max()*100),max_flange_cm_s=float(flange.max()*100),max_joint_speed_rad_s=float(abs(qd).max()),max_joint_acceleration_rad_s2=float(abs(qdd).max()),
  minimum_downswing_tangential_acceleration_m_s2=float(at[down].min()) if down.any() else None,
  minimum_clearance_m=float(clearance),forbidden_contacts=contacts,max_path_distance_rad=float(distance.max()),fluidity=fluidity,
  native_velocity_source='Unfiltered port 30000 target_qd and target_qdd; actual motors are not simulated',
  criterion=dict(joint_speed_rad_s=jointcap,joint_acceleration_rad_s2=acccap,tcp_speed_m_s=tcpcap,minimum_downswing_tangential_acceleration_m_s2=-.5),
  approval_scope='Stopped commissioning only' if commissioning else 'Continuous native queue',
  maximum_allowed_native_feedback_gap_s=.1 if commissioning else .02,
  hardware_qualified=False,physical_execution_ready=False,scope='Approval only of exact native queue on this isolated virtual controller; not transferable physical approval')
 write_new(folder/('qualification-commissioning.json' if commissioning else 'qualification.json'),result);print(json.dumps(result,indent=2));return result
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--trial',type=Path,required=True);p.add_argument('--commissioning',action='store_true');a=p.parse_args();audit(a.trial,a.commissioning)
