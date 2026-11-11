"""Phase-aware golf criterion: continuous velocity alone does not forbid braking."""
import numpy as np
from ..core.kinematics import Kinematics


def audit_realism(curve,phase_indices=None,period=.003,tolerance=2e-5,impact_peak=True):
    indices=phase_indices or getattr(curve,'phase_indices',None) or curve.path.phase_indices
    top,impact=(float(curve.times[indices[name]]) for name in ('top','passage'))
    t=np.unique(np.r_[np.linspace(0,curve.duration,int(np.ceil(curve.duration/period))+1),curve.times,top,impact])
    q,qd,qdd=(curve.at(t,i) for i in (0,1,2))
    kin=Kinematics('mjcf');h=1e-4
    v=np.array([kin.jacobian(a)[:3]@b for a,b in zip(q,qd)])
    a=np.array([kin.jacobian(qi)[:3]@ai+
                ((kin.jacobian(qi+h*vi)[:3]-kin.jacobian(qi-h*vi)[:3])/(2*h))@vi
                for qi,vi,ai in zip(q,qd,qdd)])
    speed=np.linalg.norm(v,axis=1)
    tangential=np.sum(v*a,axis=1)/np.maximum(speed,1e-10)
    down=(t>=top)&(t<=impact);after=t>=impact;backswing=t<=top
    crossing=int(np.flatnonzero(t==impact)[0]);top_index=int(np.flatnonzero(t==top)[0])
    violation=tangential[down]<-tolerance
    failures=[]
    if np.any(violation):failures.append('downswing_deceleration')
    if np.min(speed[down])<1e-5:failures.append('downswing_standstill')
    if impact_peak and np.max(speed[after])>speed[crossing]+tolerance:
        failures.append('follow_through_faster_than_impact')
    if impact_peak and np.max(speed[backswing])>speed[crossing]+tolerance:
        failures.append('backswing_faster_than_impact')
    if speed.max()>.5+1e-8:failures.append('tcp_speed_limit')
    result=dict(source='OFFLINE_GOLF_REALISM_AUDIT',passed=not failures,failures=failures,
        downswing_interval_s=[top,impact],virtual_ball_passage_s=impact,
        top_tcp_speed_cm_s=float(speed[top_index]*100),impact_tcp_speed_cm_s=float(speed[crossing]*100),
        maximum_backswing_tcp_speed_cm_s=float(speed[backswing].max()*100),
        maximum_downswing_tcp_speed_cm_s=float(speed[down].max()*100),
        maximum_follow_through_tcp_speed_cm_s=float(speed[after].max()*100),
        minimum_downswing_tangential_acceleration_m_s2=float(tangential[down].min()),
        downswing_deceleration_sample_fraction=float(np.mean(violation)),
        maximum_downswing_drop_from_running_peak_cm_s=float(np.max(np.maximum.accumulate(speed[down])-speed[down])*100),
        tangential_acceleration_tolerance_m_s2=tolerance,samples=len(t),
        acceleration_definition='v dot a / norm(v); distinguishes tangential braking from centripetal acceleration',
        physical_execution_ready=False,hardware_qualified=False,
        scope='Analytic reference on nominal TCP; not a physical impact or measured controller acceptance')
    return result,dict(t=t,speed=speed,tangential=tangential)
