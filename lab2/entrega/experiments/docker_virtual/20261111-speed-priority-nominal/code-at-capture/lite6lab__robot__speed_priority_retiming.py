"""Offline speed-priority retiming with smooth, bounded braking.

Joint acceleration and tangential-acceleration constraints are linear in squared
path speed. No artificial whole-swing speed cap tied to impact. No SDK calls.
"""
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import linprog,minimize
from .path_retiming import RetimedPath,RetimingLimits


def stable_grid(values):
    values=np.unique(np.asarray(values,dtype=float))
    return values[np.r_[True,np.diff(values)>1e-9]]


def optimize_speed_priority(path,gain,limits=None,minimum_acceleration=.01,grid_size=1001,checkpoint=None,solution=None,impact_speed=0.):
    limits=limits or RetimingLimits()
    minimum_acceleration=-.5  # Allow gradual braking, not an always-positive floor.
    top,impact=[float(path.times[path.phase_indices[n]]) for n in ('top','passage')]
    nodes=stable_grid(np.r_[np.linspace(0,path.duration,41),path.times,np.linspace(top,impact,25)])
    grid=stable_grid(np.r_[np.linspace(0,path.duration,grid_size),nodes])
    basis=CubicSpline(nodes,np.eye(len(nodes)),axis=0,bc_type='natural')
    b0,b1,b2=[basis(grid,i) for i in (0,1,2)]
    q1,q2,q3=[path.at(grid,i) for i in (1,2,3)]
    g=np.asarray(gain(grid));gd=np.asarray(gain.derivative()(grid));down=(grid>=top)&(grid<=impact)
    reserve=.97
    vmax=np.minimum(limits.joint_speed*reserve/np.maximum(abs(q1).max(axis=1),1e-8),limits.tcp_speed*reserve/np.maximum(g,1e-8))
    upper=np.minimum(vmax**2,25.)
    amat=q2[:,:,None]*b0[:,None,:]+.5*q1[:,:,None]*b1[:,None,:]
    amat=amat.reshape(-1,len(nodes));tmat=gd[:,None]*b0+.5*g[:,None]*b1
    mat=np.vstack([b0,-b0,amat,-amat,-tmat[down]])
    bound=np.r_[upper,np.full(len(grid),-1e-5),np.full(2*len(amat),limits.acceleration*reserve),np.full(down.sum(),-minimum_acceleration*1.03)]
    if impact_speed:
        mat=np.vstack([mat,-basis(impact)])
        bound=np.r_[bound,-(impact_speed/float(gain(impact)))**2]
    weights=np.r_[np.diff(grid)[0]/2,(grid[2:]-grid[:-2])/2,np.diff(grid)[-1]/2]
    weights=weights*np.where(down,4.,1.)
    initial=linprog(-(weights@b0),A_ub=mat,b_ub=bound,bounds=[(1e-5,25.)]*len(nodes),method='highs')
    if not initial.success:raise RuntimeError('Acceleration constraints infeasible: '+initial.message)

    def objective(x):
        z=np.maximum(b0@x,1e-9)
        return float(weights@(1/np.sqrt(z)))
    def objective_jac(x):
        z=np.maximum(b0@x,1e-9)
        return (-.5*weights/z**1.5)@b0
    def jerk(x):
        z=np.maximum(b0@x,1e-9);dz=b1@x;ddz=b2@x
        term=q3*z[:,None]+1.5*q2*dz[:,None]+.5*q1*ddz[:,None]
        return np.sqrt(z)[:,None]*term
    def jerk_jac(x):
        z=np.maximum(b0@x,1e-9);dz=b1@x;ddz=b2@x
        term=q3*z[:,None]+1.5*q2*dz[:,None]+.5*q1*ddz[:,None]
        derivative=(.5/np.sqrt(z))[:,None,None]*term[:,:,None]*b0[:,None,:]
        derivative+=np.sqrt(z)[:,None,None]*(q3[:,:,None]*b0[:,None,:]+1.5*q2[:,:,None]*b1[:,None,:]+.5*q1[:,:,None]*b2[:,None,:])
        return (-np.sign(jerk(x))[:,:,None]*derivative/(limits.jerk*reserve)).reshape(-1,len(nodes))
    if solution is None:
        result=minimize(objective,initial.x,jac=objective_jac,method='SLSQP',bounds=[(1e-5,25.)]*len(nodes),
            constraints=[dict(type='ineq',fun=lambda x:bound-mat@x,jac=lambda x:-mat),
                dict(type='ineq',fun=lambda x:(1-abs(jerk(x))/(limits.jerk*reserve)).ravel(),jac=jerk_jac)],
            options=dict(maxiter=180,ftol=2e-8))
    else:
        from types import SimpleNamespace
        if not np.array_equal(nodes,solution['nodes']):raise ValueError('Saved solver nodes differ')
        result=SimpleNamespace(x=np.asarray(solution['squared_speed']),nit=solution['iterations'],success=True,message='Saved solver solution; fully revalidated')
    if not result.success or (bound-mat@result.x).min()<-1e-5:
        raise RuntimeError('Accelerating optimization failed: '+result.message)
    if checkpoint is not None:
        import json
        checkpoint.write_text(json.dumps(dict(nodes=nodes.tolist(),squared_speed=result.x.tolist(),iterations=int(result.nit))),encoding='utf-8')
    squared=CubicSpline(nodes,result.x,bc_type='natural')
    # Export the same positive C2 slowness format used by both guarded adapters.
    export=stable_grid(np.r_[np.linspace(0,path.duration,4001),nodes])
    if squared(export).min()<=0:raise RuntimeError('Nonpositive squared speed between optimization samples')
    curve=RetimedPath(path,export,1/np.sqrt(squared(export)))
    dense=stable_grid(np.r_[np.linspace(0,path.duration,16001),export]);p=curve.slowness(dense);dp=curve.slowness(dense,1)
    v=np.asarray(gain(dense))/p;at=np.asarray(gain.derivative()(dense))/p**2-np.asarray(gain(dense))*dp/p**3
    d=(dense>=top)&(dense<=impact)
    maxima=np.array([abs(curve.at_parameter(dense,1)).max(),abs(curve.at_parameter(dense,2)).max(),abs(curve.at_parameter(dense,3)).max(),v.max()])
    factor=max(1.,maxima[0]/limits.joint_speed,np.sqrt(maxima[1]/limits.acceleration),np.cbrt(maxima[2]/limits.jerk),maxima[3]/limits.tcp_speed)
    print('Dense derivative maxima:',maxima.tolist(),'required scale:',factor,flush=True)
    if factor>1:
        factor*=1.001;curve=RetimedPath(path,export,curve.slowness(export)*factor)
        maxima/=np.array([factor,factor**2,factor**3,factor]);at/=factor**2
    if at[d].min()<minimum_acceleration-2e-5:raise RuntimeError('Dense audit rejects braking bound: '+str(float(at[d].min())))
    metrics=dict(source='OFFLINE_SPEED_PRIORITY_RETIMING',duration_s=curve.duration,limits=vars(limits),
        minimum_allowed_downswing_acceleration_m_s2=minimum_acceleration,
        minimum_requested_impact_speed_m_s=impact_speed,
        minimum_downswing_tangential_acceleration_m_s2=float(at[d].min()),
        maximum_joint_speed_rad_s=float(maxima[0]),maximum_joint_acceleration_rad_s2=float(maxima[1]),
        maximum_joint_jerk_rad_s3=float(maxima[2]),maximum_tcp_speed_m_s=float(maxima[3]),
        phase_times_s={n:float(curve.times[path.phase_indices[n]]) for n in ('top','passage','exit')},
        optimization_iterations=int(result.nit),impact_peak_required=False,whole_swing_capped_at_impact=False,
        geometry_preserved=True,time_optimality_proven=False,physical_execution_ready=False,hardware_qualified=False)
    return curve,metrics
