"""A positive tangential acceleration is stronger than absence of braking."""
import numpy as np


def tangential_acceleration(kin,q,qd,qdd):
    q,qd,qdd=[np.asarray(a,dtype=float) for a in (q,qd,qdd)]
    if q.ndim!=2 or q.shape[1]!=6 or q.shape!=qd.shape or q.shape!=qdd.shape or not np.isfinite(np.r_[q,qd,qdd]).all():
        raise ValueError('Finite matching six-joint position, velocity and acceleration required')
    h=1e-4
    v=np.array([kin.jacobian(a)[:3]@b for a,b in zip(q,qd)])
    acc=np.array([kin.jacobian(a)[:3]@c+
        ((kin.jacobian(a+h*b)[:3]-kin.jacobian(a-h*b)[:3])/(2*h))@b
        for a,b,c in zip(q,qd,qdd)])
    return np.sum(v*acc,axis=1)/np.maximum(np.linalg.norm(v,axis=1),1e-10)


def assess_positive_acceleration(values,minimum,tolerance=2e-5):
    a=np.asarray(values,dtype=float)
    if minimum<=0 or len(a)<2 or not np.isfinite(a).all():raise ValueError('A positive floor and finite acceleration samples required')
    return dict(passed=bool(a.min()>=minimum-tolerance),minimum_required_m_s2=float(minimum),
        minimum_observed_m_s2=float(a.min()),fraction_below_floor=float(np.mean(a<minimum-tolerance)),
        tolerance_m_s2=tolerance,filtered=False)
