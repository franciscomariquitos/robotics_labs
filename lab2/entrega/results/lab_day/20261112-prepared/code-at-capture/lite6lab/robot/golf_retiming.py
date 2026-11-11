"""C2 golf timing with nondecreasing TCP speed from top to virtual ball passage.

Uses the approved geometry, not Lab 1's human speeds. Physical execution still
requires a qualified temporal executor and measurements on the assigned robot.
"""
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize,linprog

from .path_retiming import RetimedPath,RetimingLimits


def optimize_golf(path,tcp_gain,limits=None,grid_size=801):
    limits=limits or RetimingLimits()
    if not hasattr(tcp_gain,'derivative'):
        raise ValueError('A differentiable geometric TCP gain is required')
    top,impact=(float(path.times[path.phase_indices[name]]) for name in ('top','passage'))
    nodes=np.unique(np.r_[np.linspace(0,path.duration,29),path.times,np.linspace(top,impact,17)])
    grid=np.unique(np.r_[np.linspace(0,path.duration,grid_size),nodes])
    basis=CubicSpline(nodes,np.eye(len(nodes)),axis=0,bc_type='natural')
    b0,b1,b2=(basis(grid,i) for i in (0,1,2))
    weights=basis.integrate(0.,path.duration)
    q1,q2,q3=(path.at(grid,i) for i in (1,2,3))
    gain=np.asarray(tcp_gain(grid));gain_d=np.asarray(tcp_gain.derivative()(grid))
    down=(grid>=top)&(grid<=impact)
    after=grid>impact
    outside=(grid<top)|after
    if np.min(gain[down])<1e-7:
        raise ValueError('The geometry contains a stationary TCP inside downswing; retiming alone cannot fix it')
    impact_basis=basis(impact);impact_basis_d=basis(impact,1)
    gi=float(tcp_gain(impact));gdi=float(tcp_gain.derivative()(impact))
    # d||v_tcp||/dt >= 0 iff g' p - g p' >= 0, with p=dt/ds.
    # Small interior reserve protects against interpolation errors. It vanishes
    # at impact, where a smooth speed maximum must have zero tangential acceleration.
    reserve_slope=.003*np.minimum(1.,np.maximum(0.,(impact-grid[down])/.15))
    monotonic=(gain_d[down]/gain[down]-reserve_slope)[:,None]*b0[down]-b1[down]
    # Every follow-through speed <= the speed at the virtual ball crossing.
    cap_grid=np.unique(np.r_[np.linspace(0,path.duration,2401),nodes])
    cap_mask=(cap_grid<top)|(cap_grid>impact)
    cap_s=cap_grid[cap_mask];cap_g=np.asarray(tcp_gain(cap_s))
    cap_fraction=np.where(cap_s<top,.999,1.-.001*np.minimum(1.,((cap_s-impact)/.2)**2))
    follow=(gi*cap_fraction[:,None]*basis(cap_s)-cap_g[:,None]*impact_basis[None,:])/max(gi,1e-6)
    linear=np.vstack([monotonic,follow])
    peak_equality=(gdi*impact_basis-gi*impact_basis_d)/max(gi,1e-6)
    reserve=.98
    floor=np.maximum(np.max(abs(q1),axis=1)/(limits.joint_speed*reserve),gain/(limits.tcp_speed*reserve))

    def dynamic(x):
        p,dp,ddp=(b@x for b in (b0,b1,b2))
        pc,dpc,ddpc=p[:,None],dp[:,None],ddp[:,None]
        a=q2/pc**2-q1*dpc/pc**3
        j=q3/pc**3-3*q2*dpc/pc**4-q1*ddpc/pc**4+3*q1*dpc**2/pc**5
        return np.r_[p-floor,p-.1,(1.-abs(a)/(limits.acceleration*reserve)).ravel(),
                     (1.-abs(j)/(limits.jerk*reserve)).ravel()]

    def dynamic_jac(x):
        p,dp,ddp=(b@x for b in (b0,b1,b2))
        pc,dpc,ddpc=p[:,None],dp[:,None],ddp[:,None]
        a=q2/pc**2-q1*dpc/pc**3
        j=q3/pc**3-3*q2*dpc/pc**4-q1*ddpc/pc**4+3*q1*dpc**2/pc**5
        da=(-2*q2/pc**3+3*q1*dpc/pc**4)[:,:,None]*b0[:,None,:]-(q1/pc**3)[:,:,None]*b1[:,None,:]
        dj=(-3*q3/pc**4+12*q2*dpc/pc**5+4*q1*ddpc/pc**5-15*q1*dpc**2/pc**6)[:,:,None]*b0[:,None,:]
        dj+=(-3*q2/pc**4+6*q1*dpc/pc**5)[:,:,None]*b1[:,None,:]
        dj-=(q1/pc**4)[:,:,None]*b2[:,None,:]
        return np.vstack([b0,b0,(-np.sign(a)[:,:,None]*da/(limits.acceleration*reserve)).reshape(-1,len(nodes)),
                          (-np.sign(j)[:,:,None]*dj/(limits.jerk*reserve)).reshape(-1,len(nodes))])

    # Starting with p proportional to TCP gain makes TCP speed nearly constant
    # in the downswing. End segments retain a positive minimum time density.
    feasible=linprog(weights,A_ub=np.vstack([-linear,-b0]),b_ub=np.r_[np.zeros(len(linear)),-np.maximum(floor,.1)],
                     A_eq=peak_equality[None,:],b_eq=[0.],bounds=[(.1,None)]*len(nodes),method='highs')
    if not feasible.success:raise RuntimeError('Golf timing linear constraints are infeasible: '+feasible.message)
    initial=RetimedPath(path,nodes,feasible.x)
    scale=max(1.,np.sqrt(abs(initial.at_parameter(grid,2)).max()/(limits.acceleration*reserve)),
              np.cbrt(abs(initial.at_parameter(grid,3)).max()/(limits.jerk*reserve)))*1.02
    x0=feasible.x*scale
    constraints=[dict(type='ineq',fun=dynamic,jac=dynamic_jac),
                 dict(type='ineq',fun=lambda x:linear@x,jac=lambda x:linear),
                 dict(type='eq',fun=lambda x:peak_equality@x,jac=lambda x:peak_equality)]
    result=minimize(lambda x:weights@x,x0,jac=lambda x:weights,
                    method='SLSQP',bounds=[(.1,None)]*len(nodes),constraints=constraints,
                    options=dict(maxiter=100,ftol=2e-8))
    if (not result.success or dynamic(result.x).min()<-1e-5
            or np.min(linear@result.x)<-1e-5 or abs(peak_equality@result.x)>1e-5):
        raise RuntimeError('Golf timing optimization failed: '+str(result.message))
    candidate=RetimedPath(path,nodes,result.x)
    dense=np.unique(np.r_[np.linspace(0,path.duration,16001),nodes])
    g=np.asarray(tcp_gain(dense));gd=np.asarray(tcp_gain.derivative()(dense))
    p=candidate.slowness(dense);pd=candidate.slowness(dense,1)
    speed=g/p;tangential=(gd*p-g*pd)/p**3
    down_dense=(dense>=top)&(dense<=impact)
    velocity=float(abs(candidate.at_parameter(dense,1)).max())
    acceleration=float(abs(candidate.at_parameter(dense,2)).max())
    jerk=float(abs(candidate.at_parameter(dense,3)).max())
    scale=max(1.,velocity/limits.joint_speed,np.sqrt(acceleration/limits.acceleration),
              np.cbrt(jerk/limits.jerk),float(speed.max())/limits.tcp_speed)
    if scale>1.:
        candidate=RetimedPath(path,nodes,result.x*scale*1.001)
        velocity/=scale*1.001;acceleration/=(scale*1.001)**2;jerk/=(scale*1.001)**3
        p=candidate.slowness(dense);pd=candidate.slowness(dense,1)
        speed=g/p;tangential=(gd*p-g*pd)/p**3
    if tangential[down_dense].min()<-2e-5:
        raise RuntimeError('Dense downswing validation found deceleration')
    impact_speed=gi/float(candidate.slowness(impact))
    if speed.max()>impact_speed+2e-5:
        raise RuntimeError('Dense whole-swing validation found a speed above impact: '+str(float(speed.max()-impact_speed)))
    metrics=dict(source='OFFLINE_GOLF_C2_RETIMING',duration_s=candidate.duration,limits=vars(limits),
        phase_times_s={name:float(candidate.times[path.phase_indices[name]]) for name in ('top','passage','exit')},
        maximum_joint_speed_rad_s=velocity,maximum_joint_acceleration_rad_s2=acceleration,
        maximum_joint_jerk_rad_s3=jerk,maximum_tcp_speed_m_s=float(speed.max()),
        impact_tcp_speed_m_s=impact_speed,
        minimum_downswing_tangential_acceleration_m_s2=float(tangential[down_dense].min()),
        follow_through_maximum_tcp_speed_m_s=float(speed[dense>impact].max()),
        dense_samples=len(dense),optimization_iterations=int(result.nit),
        monotonic_downswing_required=True,impact_peak_required=True,
        geometry_preserved=True,time_optimality_proven=False,hardware_qualified=False,
        physical_execution_ready=False)
    return candidate,metrics
