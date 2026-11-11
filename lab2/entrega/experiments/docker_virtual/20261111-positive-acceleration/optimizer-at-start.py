"""Offline golf retiming with a positive tangential-acceleration floor.

No whole-swing speed cap tied to impact and no artificial zero acceleration at
impact. The independent joint and TCP ceilings remain enforced. No SDK calls.
"""
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import linprog,minimize
from .path_retiming import RetimedPath,RetimingLimits


def optimize_accelerating(path,gain,limits=None,minimum_acceleration=.01,grid_size=601):
    limits=limits or RetimingLimits()
    if minimum_acceleration<=0:raise ValueError('A positive acceleration floor is required')
    top,impact=[float(path.times[path.phase_indices[n]]) for n in ('top','passage')]
    nodes=np.unique(np.r_[np.linspace(0,path.duration,29),path.times,np.linspace(top,impact,19)])
    grid=np.unique(np.r_[np.linspace(0,path.duration,grid_size),nodes])
    basis=CubicSpline(nodes,np.eye(len(nodes)),axis=0,bc_type='natural')
    b0,b1,b2=[basis(grid,i) for i in (0,1,2)];weights=basis.integrate(0,path.duration)
    q1,q2,q3=[path.at(grid,i) for i in (1,2,3)]
    g=np.asarray(gain(grid));gd=np.asarray(gain.derivative()(grid));down=(grid>=top)&(grid<=impact)
    if g[down].min()<1e-7:raise ValueError('Stationary TCP inside downswing')
    reserve=.98
    floor=np.maximum(abs(q1).max(axis=1)/(limits.joint_speed*reserve),g/(limits.tcp_speed*reserve))
    linear=(gd[down]/g[down]-.3)[:,None]*b0[down]-b1[down]
    lp=linprog(weights,A_ub=np.vstack([-linear,-b0]),b_ub=np.r_[np.zeros(len(linear)),-np.maximum(floor,.1)],bounds=[(.1,None)]*len(nodes),method='highs')
    if not lp.success:raise RuntimeError('No accelerating initial clock: '+lp.message)
    initial=RetimedPath(path,nodes,lp.x)
    scale=max(1.,np.sqrt(abs(initial.at_parameter(grid,2)).max()/(limits.acceleration*reserve)),np.cbrt(abs(initial.at_parameter(grid,3)).max()/(limits.jerk*reserve)))*1.01

    def quantities(x):
        p,dp,ddp=[b@x for b in (b0,b1,b2)];pc=p[:,None];dc=dp[:,None]
        a=q2/pc**2-q1*dc/pc**3
        j=q3/pc**3-3*q2*dc/pc**4-q1*ddp[:,None]/pc**4+3*q1*dc**2/pc**5
        tangential=gd/p**2-g*dp/p**3
        return p,dp,ddp,a,j,tangential

    def constraints(x):
        p,dp,ddp,a,j,tangential=quantities(x)
        return np.r_[p-floor,p-.1,(1-abs(a)/(limits.acceleration*reserve)).ravel(),
            (1-abs(j)/(limits.jerk*reserve)).ravel(),tangential[down]/minimum_acceleration-1.02]

    def jac(x):
        p,dp,ddp,a,j,tangential=quantities(x);pc=p[:,None];dc=dp[:,None]
        da=(-2*q2/pc**3+3*q1*dc/pc**4)[:,:,None]*b0[:,None,:]-(q1/pc**3)[:,:,None]*b1[:,None,:]
        dj=(-3*q3/pc**4+12*q2*dc/pc**5+4*q1*ddp[:,None]/pc**5-15*q1*dc**2/pc**6)[:,:,None]*b0[:,None,:]
        dj+=(-3*q2/pc**4+6*q1*dc/pc**5)[:,:,None]*b1[:,None,:]
        dj-=(q1/pc**4)[:,:,None]*b2[:,None,:]
        dt=(-2*gd/p**3+3*g*dp/p**4)[:,None]*b0-(g/p**3)[:,None]*b1
        return np.vstack([b0,b0,(-np.sign(a)[:,:,None]*da/(limits.acceleration*reserve)).reshape(-1,len(nodes)),
            (-np.sign(j)[:,:,None]*dj/(limits.jerk*reserve)).reshape(-1,len(nodes)),dt[down]/minimum_acceleration])

    result=minimize(lambda x:weights@x,lp.x*scale,jac=lambda x:weights,method='SLSQP',bounds=[(.1,None)]*len(nodes),
        constraints=[dict(type='ineq',fun=constraints,jac=jac)],options=dict(maxiter=140,ftol=2e-8))
    if not result.success or constraints(result.x).min()<-1e-5:raise RuntimeError('Accelerating optimization failed: '+result.message)
    curve=RetimedPath(path,nodes,result.x)
    dense=np.unique(np.r_[np.linspace(0,path.duration,16001),nodes]);p=curve.slowness(dense);dp=curve.slowness(dense,1)
    v=np.asarray(gain(dense))/p;at=np.asarray(gain.derivative()(dense))/p**2-np.asarray(gain(dense))*dp/p**3
    d=(dense>=top)&(dense<=impact)
    maxima=np.array([abs(curve.at_parameter(dense,1)).max(),abs(curve.at_parameter(dense,2)).max(),abs(curve.at_parameter(dense,3)).max(),v.max()])
    bounds=np.array([limits.joint_speed,limits.acceleration,limits.jerk,limits.tcp_speed])
    factor=max(1.,maxima[0]/bounds[0],np.sqrt(maxima[1]/bounds[1]),np.cbrt(maxima[2]/bounds[2]),maxima[3]/bounds[3])
    if factor>1:
        factor*=1.001;curve=RetimedPath(path,nodes,result.x*factor)
        maxima/=np.array([factor,factor**2,factor**3,factor]);at/=factor**2
    if at[d].min()<minimum_acceleration-2e-5:raise RuntimeError('Dense audit rejects the acceleration floor')
    metrics=dict(source='OFFLINE_POSITIVE_ACCELERATION_RETIMING',duration_s=curve.duration,limits=vars(limits),
        minimum_required_downswing_acceleration_m_s2=minimum_acceleration,
        minimum_downswing_tangential_acceleration_m_s2=float(at[d].min()),
        maximum_joint_speed_rad_s=float(maxima[0]),maximum_joint_acceleration_rad_s2=float(maxima[1]),
        maximum_joint_jerk_rad_s3=float(maxima[2]),maximum_tcp_speed_m_s=float(maxima[3]),
        phase_times_s={n:float(curve.times[path.phase_indices[n]]) for n in ('top','passage','exit')},
        optimization_iterations=int(result.nit),impact_peak_required=False,whole_swing_capped_at_impact=False,
        geometry_preserved=True,time_optimality_proven=False,physical_execution_ready=False,hardware_qualified=False)
    return curve,metrics
