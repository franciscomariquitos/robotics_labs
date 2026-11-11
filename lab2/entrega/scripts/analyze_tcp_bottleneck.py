"""Velocity-only geometric TCP bounds; no SDK, network or dynamics integration."""
import argparse,json,sys
from pathlib import Path
import numpy as np
LAB=Path(__file__).resolve().parents[1];sys.path.insert(0,str(LAB))
from lite6lab.swing.approved_swing import load_approved
from lite6lab.core.kinematics import Kinematics
from lite6lab.io import write_new

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    (_,path),identity=load_approved();kin=Kinematics('mjcf')
    top,impact=[float(path.times[path.phase_indices[n]]) for n in ('top','passage')]
    s=np.unique(np.r_[np.linspace(top,impact,2001),top,impact])
    q=path.at(s);direction=path.at(s,1)
    gain=np.array([np.linalg.norm(kin.jacobian(a)[:3]@b) for a,b in zip(q,direction)])
    cap=.64*gain/np.max(abs(direction),axis=1)
    i=int(np.flatnonzero(s==impact)[0]);required=direction[i]*(.5/gain[i])
    cfg=json.loads((LAB/'config/fast_session_config.local.json').read_text(encoding='utf-8-sig'))
    result=dict(source='GEOMETRIC_VELOCITY_ONLY_UPPER_BOUND',reference=identity,
        configured_joint_speed_rad_s=cfg['joint_speed_limit_rad_s'],
        impact_tcp_bound_at_joint_064_m_s=float(cap[i]),
        joint_velocity_required_at_50cm_s_rad_s=required.tolist(),
        largest_required_joint_speed_rad_s=float(abs(required).max()),
        limiting_joint_at_impact=int(abs(direction[i]).argmax())+1,
        tcp_cap_m_s=.5,
        interpretation='Instantaneous upper bound for the unchanged six-joint geometric tangent. Acceleration, jerk and tracking may reduce it further.',
        manual_nominal_joint_speed_rad_s=float(np.pi),
        nominal_limit_source='https://docs.lite6.ufactory.cc/9.technical_specifications.html',
        physical_controller_limit_change_requested=False,physical_execution_ready=False)
    write_new(args.output,result);print(json.dumps(result,indent=2))

if __name__=='__main__':main()
