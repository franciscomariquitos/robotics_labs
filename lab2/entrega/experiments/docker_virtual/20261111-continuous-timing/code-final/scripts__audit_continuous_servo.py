"""Audit saved mode-1 Docker targets without borrowing mode-0 acceptance rules."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.spatial import cKDTree

LAB=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(LAB))
from lite6lab.core.kinematics import Kinematics, LIMITS
from lite6lab.simulation.simulation import make_model, CollisionAudit, set_configuration
from lite6lab.swing.approved_swing import load_approved
from lite6lab.robot.path_retiming import RetimedPath
from lite6lab.io import write_new


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture-folder',type=Path,required=True)
    parser.add_argument('--timing-folder',type=Path,required=True)
    args=parser.parse_args()
    capture_path=args.capture_folder/'capture.json'
    capture=json.loads(capture_path.read_bytes())
    worker=json.loads((args.capture_folder/'worker-result.json').read_bytes())
    targets_raw=(args.timing_folder/'servo-targets.json').read_bytes()
    if (capture.get('execution_method')!='MODE1_C2_SERVO' or not capture.get('capture_complete')
            or capture.get('physical_motion') is not False
            or capture['command_sha256']!=hashlib.sha256(targets_raw).hexdigest()
            or worker['command_sha256']!=capture['command_sha256']):
        raise ValueError('Expected completed saved virtual servo experiment matching exact targets')
    retiming=json.loads((args.timing_folder/'retiming.json').read_bytes())
    (swing,original),identity=load_approved()
    path=RetimedPath(original,retiming['nodes'],retiming['slowness'])
    t=np.asarray(capture['t_s']); q=np.asarray(capture['q_rad'])
    dt=np.diff(t); v=np.diff(q,axis=0)/dt[:,None]
    a=np.diff(v,axis=0)/((dt[1:]+dt[:-1])/2)[:,None]
    dense_t=np.linspace(0,path.duration,15001)
    dense_q=path.at(dense_t)
    distance,nearest=cKDTree(dense_q).query(q)
    kin=Kinematics('mjcf'); model=make_model(swing.ball)
    data=mujoco.MjData(model); collision=CollisionAudit(model)
    clearance,contacts,tcp,tracking_tcp=.5,0,0.,0.
    checked=0
    for i,qi in enumerate(q):
        set_configuration(model,data,qi)
        gap,_,bad=collision.measure(data)
        clearance=min(clearance,gap); contacts+=len(bad); checked+=1
        tracking_tcp=max(tracking_tcp,float(np.linalg.norm(kin.fk(qi)[:3,3]-kin.fk(dense_q[nearest[i]])[:3,3])))
    for i,(first,last) in enumerate(zip(q[:-1],q[1:])):
        for qi in np.linspace(first,last,max(2,int(np.ceil(np.max(abs(last-first))/.002))+1)):
            set_configuration(model,data,qi)
            gap,_,bad=collision.measure(data)
            clearance=min(clearance,gap); contacts+=len(bad); checked+=1
            tcp=max(tcp,float(np.linalg.norm(kin.jacobian(qi)[:3]@v[i])))
    margin=np.min(np.minimum(q-LIMITS[:,0],LIMITS[:,1]-q))
    raw_qd=float(abs(np.asarray(capture['target_qd_rad_s'])).max())
    raw_qdd=float(abs(np.asarray(capture['target_qdd_rad_s2'])).max())
    metrics=dict(source='DOCKER_C2_SERVO_DIAGNOSTIC_AUDIT',hardware_qualified=False,
        physical_execution_ready=False,native_dynamics_review_passed=False,
        limits=retiming['metrics']['limits'],reference=identity,
        planned_duration_s=path.duration,captured_motion_window_s=float(t[-1]),
        recorded_samples=len(t),maximum_native_sample_gap_s=float(dt.max()),
        maximum_native_target_joint_speed_rad_s=raw_qd,maximum_native_target_joint_acceleration_rad_s2=raw_qdd,
        raw_finite_difference_joint_speed_rad_s=float(abs(v).max()),
        raw_finite_difference_joint_acceleration_rad_s2=float(abs(a).max()),
        raw_finite_difference_tcp_speed_m_s=float(tcp),
        nearest_dense_curve_joint_distance_rad=float(distance.max()),
        nearest_dense_curve_tcp_distance_mm=tracking_tcp*1000,
        minimum_model_clearance_m=float(clearance),forbidden_model_contacts=int(contacts),
        minimum_joint_margin_deg=float(np.rad2deg(margin)),configurations_checked=checked,
        endpoint_error_rad=capture['endpoint_error_rad'],
        geometry_checks_passed=bool(clearance>=.008 and contacts==0 and margin>=np.deg2rad(5)
                                    and distance.max()<=.01 and capture['endpoint_error_rad']<=.001),
        raw_dynamic_failures=[name for name,value,cap in
            [('reported_joint_speed',raw_qd,.64),('reported_joint_acceleration',raw_qdd,1.),
             ('finite_difference_joint_speed',float(abs(v).max()),.64),
             ('finite_difference_joint_acceleration',float(abs(a).max()),1.),
             ('finite_difference_tcp_speed',float(tcp),.5)] if value>cap+.001],
        limitations=['Raw target derivatives include all spikes; none are removed for acceptance.',
                     'Joint positions are virtual controller targets, not physical motor measurements.',
                     '100 Hz Linux command scheduling is measured but not hard-real-time qualified.',
                     'Nearest dense path matching removes timing differences and does not prove tracking at scheduled times.',
                     'The virtual target stream cannot qualify physical motion.'],
        capture_sha256=hashlib.sha256(capture_path.read_bytes()).hexdigest())
    write_new(args.timing_folder/'docker-audit.json',metrics)
    print(json.dumps(metrics,indent=2))


if __name__=='__main__':main()
