"""Pure acceptance gates for unfiltered native controller feedback."""
import numpy as np

def dynamic_checks(qd,qdd,tcp_speed,flange_speed,limits):
 qd=np.asarray(qd,float);qdd=np.asarray(qdd,float);tcp_speed=np.asarray(tcp_speed,float);flange_speed=np.asarray(flange_speed,float)
 if qd.ndim!=2 or qd.shape[1]!=6 or qdd.shape!=qd.shape or len(qd)<2 or tcp_speed.shape!=(len(qd),) or flange_speed.shape!=(len(qd),):raise ValueError('Complete synchronized native derivatives required')
 if not np.isfinite(np.r_[qd.ravel(),qdd.ravel(),tcp_speed,flange_speed]).all():raise ValueError('Nonfinite native feedback')
 if not 0<limits['tcp_speed']<=.5 or min(limits.values())<=0:raise ValueError('Invalid physical caps')
 return dict(joint_speed=bool(abs(qd).max()<=limits['joint_speed']+.001),joint_acceleration=bool(abs(qdd).max()<=limits['acceleration']+.001),tcp_speed=bool(max(tcp_speed.max(),flange_speed.max())<=limits['tcp_speed']+.001))
