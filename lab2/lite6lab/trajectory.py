"""Explicit circular swing with C2 time scaling, SO(3) orientation and bounded IK."""
from dataclasses import asdict, dataclass
import numpy as np
from scipy.optimize import least_squares
from scipy.interpolate import CubicSpline
from .kinematics import Kinematics, LIMITS, joint_vector, rx, transform, pose_error, validate_transform, scaled_singular_values

@dataclass(frozen=True)
class Swing:
    name: str = "balanced"
    x: float = .28
    z: float = .24
    radius: float = .11
    amplitude: float = 1.05
    tilt_gain: float = .55
    duration_scale: float = 1.
    # Hold address; backswing; continuous downswing + follow-through; return; rest.
    @property
    def knots(self):
        return self.duration_scale * np.array([0., .7, 3.2, 6.7, 9.7, 10.4])
    @property
    def duration(self): return float(self.knots[-1])
    @property
    def passage_time(self): return float((self.knots[2]+self.knots[3])/2)
    @property
    def ball(self): return np.array([self.x, 0., self.z-.070])
    def to_dict(self): return asdict(self)

def smoothstep5(u):
    return u**3*(10+u*(-15+6*u))

def angle_state(t, swing):
    """theta, theta_dot, theta_ddot. Each endpoint has zero velocity/acceleration."""
    if not np.isfinite(t) or t < -1e-12 or t > swing.duration+1e-12:
        raise ValueError("Time outside swing interval")
    knots=swing.knots
    values=[0.,0.,-swing.amplitude,swing.amplitude,0.,0.]
    i=min(max(int(np.searchsorted(knots,t,side="right")-1),0),len(knots)-2)
    dt=knots[i+1]-knots[i]; u=np.clip((t-knots[i])/dt,0,1)
    delta=values[i+1]-values[i]
    th=values[i]+delta*smoothstep5(u)
    vel=delta*30*u*u*(1-u)**2/dt
    acc=delta*60*u*(1-u)*(1-2*u)/dt**2
    return th,vel,acc

def reference(t, swing):
    """p(theta) = [x, r sin(theta), z+r(1-cos(theta))].
    R(theta)=Rx(g*theta) Rx(pi), a deliberate wrist rotation in the swing plane.
    Spatial omega=[g*theta_dot,0,0]. Returns T, twist and linear acceleration.
    """
    if hasattr(swing,"reference"):return swing.reference(t)
    th,w,a=angle_state(float(t),swing)
    r=swing.radius
    p=np.array([swing.x,r*np.sin(th),swing.z+r*(1-np.cos(th))])
    R=rx(swing.tilt_gain*th)@rx(np.pi)
    v=np.array([0.,r*np.cos(th)*w,r*np.sin(th)*w])
    acc=np.array([0.,r*(np.cos(th)*a-np.sin(th)*w*w),
                  r*(np.sin(th)*a+np.cos(th)*w*w)])
    return transform(R,p),np.r_[v,swing.tilt_gain*w,0.,0.],acc

@dataclass
class IKResult:
    q: np.ndarray
    position_error_m: float
    orientation_error_rad: float
    evaluations: int
    success: bool

def solve_ik(kin, target, seed, margin=np.deg2rad(5), max_nfev=90):
    target=validate_transform(target)
    seed=joint_vector(seed)
    lo,hi=LIMITS[:,0]+margin,LIMITS[:,1]-margin
    if np.any(lo>=hi): raise ValueError("Invalid joint margin")
    if np.any(seed<lo) or np.any(seed>hi): seed=np.clip(seed,lo+1e-9,hi-1e-9)
    # Metres / 0.25 m and radians: dimensionless balanced six-dimensional residual.
    scale=np.array([4.,4.,4.,1.,1.,1.])
    result=least_squares(lambda q: pose_error(kin.fk(q),target)*scale,seed,
                         bounds=(lo,hi),xtol=2e-12,ftol=2e-12,gtol=2e-12,
                         max_nfev=max_nfev)
    error=pose_error(kin.fk(result.x),target)
    pe,oe=np.linalg.norm(error[:3]),np.linalg.norm(error[3:])
    return IKResult(result.x,pe,oe,result.nfev,bool(result.success and pe<2e-7 and oe<2e-6))

class JointPlan:
    def __init__(self, times, q):
        self.times=np.asarray(times,dtype=float); self.q=np.asarray(q,dtype=float)
        if self.times.ndim!=1 or self.q.shape!=(len(self.times),6) or len(self.times)<3:
            raise ValueError("Invalid trajectory dimensions")
        if not np.isfinite(self.times).all() or not np.isfinite(self.q).all() or np.any(np.diff(self.times)<=0):
            raise ValueError("Trajectory must have finite, strictly increasing timestamps")
        self.spline=CubicSpline(self.times,self.q,axis=0,bc_type=((1,np.zeros(6)),(1,np.zeros(6))))
    def at(self,t,derivative=0):
        if np.any(np.asarray(t)<self.times[0]-1e-10) or np.any(np.asarray(t)>self.times[-1]+1e-10):
            raise ValueError("Interpolation outside recorded time interval")
        return self.spline(t,nu=derivative)

def plan_swing(swing, dt=.04, model="mjcf"):
    if getattr(swing,"kind",None)=="research_swing_v3":
        from .research_swing import plan_research_swing
        return plan_research_swing(swing,dt,model)
    if getattr(swing,"kind",None)=="arm_swing_v2":
        from .arm_swing import plan_arm_swing
        return plan_arm_swing(swing,dt,model)
    kin=Kinematics(model)
    times=np.unique(np.r_[np.linspace(0,swing.duration,int(np.ceil(swing.duration/dt))+1),swing.knots,swing.passage_time])
    seeds=[np.deg2rad([0,15,80,0,65,0]), np.deg2rad([0,-20,100,0,60,0]),
           np.deg2rad([0,40,120,0,80,0])]
    target=reference(0,swing)[0]
    initial=[solve_ik(kin,target,q) for q in seeds]
    good=[r for r in initial if r.success]
    if not good: raise ValueError("Address pose IK failed for all deterministic seeds")
    # Select the initial solution closest to a modest, non-wrapped elbow posture.
    seed=min(good,key=lambda r:np.linalg.norm(r.q-seeds[0])).q
    rows=[]; residual=[]; nfev=[]
    for t in times:
        result=solve_ik(kin,reference(t,swing)[0],seed)
        if not result.success: raise ValueError(f"IK failed at t={t:.4f}: {result}")
        if rows and np.max(abs(result.q-seed))>.15:
            raise ValueError(f"IK branch discontinuity at t={t:.4f}")
        seed=result.q; rows.append(seed.copy())
        residual.append([result.position_error_m,result.orientation_error_rad]); nfev.append(result.evaluations)
    return JointPlan(times,np.array(rows)), {"ik_residuals":np.array(residual),"ik_evaluations":np.array(nfev)}
