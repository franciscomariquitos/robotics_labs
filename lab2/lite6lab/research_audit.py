"""Additional sampled uncertainty and temporal-refinement evidence; not certification."""
import itertools
import numpy as np
import mujoco
from .experiments import FINAL,save_json,load_final
from .simulation import make_model,CollisionAudit,set_configuration
from .kinematics import Kinematics,scaled_singular_values,LIMITS

def audit_research():
    s,p=load_final();data=np.load(FINAL/'simulation.npz')
    m=make_model(s.ball);d=mujoco.MjData(m);audit=CollisionAudit(m);kin=Kinematics('mjcf')
    # Assumed bounds, not measured robot calibration. Enumerate all 64 joint
    # offset corners at 101 time points plus every semantic phase.
    times=np.unique(np.r_[np.linspace(0,s.duration,101),[t for t,_ in s.phase_samples()]])
    offsets=np.deg2rad(.25)*np.array(list(itertools.product([-1,1],repeat=6)))
    minimum=np.inf;worst=None;contacts=[];sigma=1.;margin=np.inf
    for t in times:
        q=np.array([np.interp(t,data['t'],data['q'][:,j]) for j in range(6)])
        for off in offsets:
            qi=q+off;set_configuration(m,d,qi);gap,pair,bad=audit.measure(d)
            if gap<minimum:minimum=gap;worst={'t_s':float(t),'offset_deg':np.rad2deg(off).tolist(),'pair':pair}
            contacts.extend(bad)
            sigma=min(sigma,scaled_singular_values(kin.jacobian(qi))[-1])
            margin=min(margin,float(np.minimum(qi-LIMITS[:,0],LIMITS[:,1]-qi).min()))
    # Each surface within 1 mm of modeled shape => pair distance may shrink 2 mm.
    eroded=minimum-.002
    uncertainty={'joint_offset_bound_deg':.25,'surface_displacement_per_body_m':.001,
        'time_count':len(times),'corners_per_time':64,'configuration_count':len(times)*64,
        'minimum_perturbed_gap_m':float(minimum),'gap_after_assumed_surface_erosion_m':float(eroded),
        'remaining_above_original_5mm_m':float(eroded-.005),'worst':worst,
        'minimum_scaled_singular_value':float(sigma),'minimum_joint_margin_rad':float(margin),
        'forbidden_contacts':contacts,'passed':bool(eroded>=.005 and not contacts and sigma>=.08 and margin>=np.deg2rad(5)),
        'limitations':'Assumed bounded perturbations, sampled time/corners. Interior offset extrema and continuous swept volumes are not certified. No payload/dynamic/calibration uncertainty claim.'}
    critical=float(data['t'][np.argmin(data['clearance'])])
    fine=np.unique(np.r_[np.linspace(max(0,critical-.1),min(s.duration,critical+.1),1001),s.knots])
    gap_min=1.;step_max=0.
    for t in fine:
        set_configuration(m,d,p.at(t));gap_min=min(gap_min,audit.measure(d)[0])
        step_max=max(step_max,float(np.max(abs(p.at(t)-s.joint_state(t)))))
    result={'uncertainty':uncertainty,'critical_clearance_refinement':{'samples':len(fine),
        'window_step_s':.0002,'reference_min_gap_m':float(gap_min),'authored_to_ik_plan_max_joint_difference_rad':step_max,
        'passed':bool(gap_min>=.008 and step_max<1e-5)},'physical_validation':False}
    result['passed']=uncertainty['passed'] and result['critical_clearance_refinement']['passed']
    save_json(FINAL/'research_audit.json',result)
    if not result['passed']:raise AssertionError(result)
    print('Research uncertainty and critical-time refinement passed',flush=True)
    return result

if __name__=='__main__':audit_research()
