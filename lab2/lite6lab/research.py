"""Evidence for research-driven full-arm candidates; physical measures, no score."""
import json
import numpy as np
from .research_swing import concepts,retime,plan_research_swing,optimize_high_landmarks
from .arm_swing import load_swing
from .trajectory import JointPlan,reference
from .kinematics import Kinematics
from .experiments import RESULTS,save_json
from .validation import evaluate_plan
from .simulation import simulate

OUT=RESULTS/'research'
BASELINE=RESULTS/'baseline_diagonal'/'final'

def motion_metrics(s,plan,data=None):
    """Base-frame link origins (not human anatomy) and actual/reference TCP path."""
    kin=Kinematics('mjcf')
    t=np.linspace(0,s.duration,1201) if data is None else data['t'][::5]
    q=plan.at(t) if data is None else data['q'][::5]
    states=[kin.state(qi) for qi in q]
    xyz=np.array([st.tcp[:3,3] for st in states]);links=np.array([st.origins for st in states])
    phase=[]
    for ti,label in s.phase_samples():
        qi=plan.at(ti) if data is None else np.array([np.interp(ti,data['t'],data['q'][:,j]) for j in range(6)])
        st=kin.state(qi)
        phase.append({'phase':label,'t_s':float(ti),'q_deg':np.rad2deg(qi).tolist(),
            'tcp_m':st.tcp[:3,3].tolist(),'link_origins_m':st.origins.tolist(),
            'distal_origins_mean_height_m':float(st.origins[3:,2].mean())})
    def pose(ti):
        qi=plan.at(ti) if data is None else np.array([np.interp(ti,data['t'],data['q'][:,j]) for j in range(6)])
        return kin.state(qi)
    a,b,f=pose(0),pose(s.knots[2]),pose(s.duration)
    def peak(lo,hi):
        return max(np.linalg.norm(reference(ti,s)[1][:3]) for ti in np.linspace(lo,hi,301))
    back=peak(s.knots[1],s.knots[2]);down=peak(s.knots[2],s.passage_time)
    travel=np.sum(abs(np.diff(q,axis=0)),axis=0)
    return {'source':'ACTUAL_SIMULATION' if data is not None else 'REFERENCE',
        'maximum_tcp_height_m':float(xyz[:,2].max()),'maximum_link_origin_heights_m':links[:,:,2].max(axis=0).tolist(),
        'top_tcp_height_m':float(b.tcp[2,3]),'finish_tcp_height_m':float(f.tcp[2,3]),
        'top_link_origin_heights_m':b.origins[:,2].tolist(),'finish_link_origin_heights_m':f.origins[:,2].tolist(),
        'top_distal_mean_height_m':float(b.origins[3:,2].mean()),'finish_distal_mean_height_m':float(f.origins[3:,2].mean()),
        'backswing_rise_m':float(b.tcp[2,3]-a.tcp[2,3]),'finish_rise_m':float(f.tcp[2,3]-a.tcp[2,3]),
        'backswing_displacement_m':float(np.linalg.norm(b.tcp[:3,3]-a.tcp[:3,3])),
        'followthrough_displacement_m':float(np.linalg.norm(f.tcp[:3,3]-a.tcp[:3,3])),
        'top_to_finish_span_m':float(np.linalg.norm(f.tcp[:3,3]-b.tcp[:3,3])),
        'tcp_path_length_m':float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).sum()),
        'joint_excursion_deg':np.rad2deg(np.ptp(q,axis=0)).tolist(),'joint_travel_rad':travel.tolist(),
        'wrist_to_proximal_travel_ratio':float(travel[3:].sum()/travel[:3].sum()),
        'duration_s':s.duration,'backswing_s':float(s.knots[2]-s.knots[1]),
        'downswing_s':float(s.passage_time-s.knots[2]),'followthrough_s':float(s.knots[5]-s.passage_time),
        'backswing_peak_speed_m_s':back,'downswing_peak_speed_m_s':down,'downswing_speed_ratio':down/back,
        'passage_speed_m_s':float(np.linalg.norm(reference(s.passage_time,s)[1][:3])),
        'phase_landmarks':phase}

def design_failures(v):
    tests={'backswing_height':v['top_tcp_height_m']>=.52,'finish_height':v['finish_tcp_height_m']>=.55,
           'forearm_elevation':v['top_link_origin_heights_m'][3]>=.48,
           'broad_swing':v['top_to_finish_span_m']>=.40,
           'downswing_speed_contrast':v['downswing_speed_ratio']>=1.4,
           'elbow_joint_participation':v['joint_excursion_deg'][2]>=40,
           'proximal_participation':v['wrist_to_proximal_travel_ratio']<=1.}
    return [name for name,passed in tests.items() if not passed]

def search_research(resume=True):
    OUT.mkdir(exist_ok=True)
    save_json(OUT/'landmark_optimization.json',optimize_high_landmarks()[1])
    rows=json.loads((OUT/'candidate_comparison.json').read_text()) if resume and (OUT/'candidate_comparison.json').exists() else []
    for raw in concepts():
        s=retime(raw)
        if any(r['parameters']==json.loads(json.dumps(s.to_dict())) for r in rows):continue
        print('Research candidate',s.name,'duration',s.duration,flush=True)
        r={'parameters':s.to_dict()}
        try:
            p,ik=plan_research_swing(s)
            pm,pa=evaluate_plan(p,s,dt=.01);r['planning']=pm
            np.savez_compressed(OUT/(s.name+'_plan.npz'),t=p.times,q=p.q,**ik)
            r['visual']=motion_metrics(s,p);r['design_failures']=design_failures(r['visual'])
            print('Reference',pm['passed'],pm['failures'],'visual',r['design_failures'],flush=True)
            if pm['passed']:
                sm,sa=simulate(p,s,control_period=.002,record_period=.002)
                r['simulation']=sm;r['actual_visual']=motion_metrics(s,p,sa)
                np.savez_compressed(OUT/(s.name+'_simulation.npz'),**sa)
                print('Simulation',sm['passed'],sm['failures'],'gap',sm['minimum_clearance_m'],'acc',sm['max_joint_acceleration_rad_s2'],flush=True)
            r['eligible']=bool(pm['passed'] and r.get('simulation',{}).get('passed') and not r['design_failures'])
        except (ValueError,FloatingPointError,np.linalg.LinAlgError) as exc:
            r['failure']=str(exc);r['eligible']=False;print('Failed',exc,flush=True)
        rows=[old for old in rows if old['parameters']['name']!=s.name]+[r]
        save_json(OUT/'candidate_comparison.json',rows)
    feasible=[r for r in rows if r.get('planning',{}).get('passed') and r.get('simulation',{}).get('passed')]
    eligible=[r for r in rows if r.get('eligible')]
    if len(feasible)<3:raise RuntimeError('At least three distinct physically feasible research candidates required')
    # Explicit priorities: near-ball speed >= .17 m/s, then greatest lower of
    # top/finish heights. Gated clearance/conditioning/tracking remain mandatory.
    good_pass=[r for r in eligible if r['visual']['passage_speed_m_s']>=.17]
    if not good_pass:raise RuntimeError('No candidate has the required continuous fast ball passage')
    best=max(good_pass,key=lambda r:min(r['actual_visual']['top_tcp_height_m'],r['actual_visual']['finish_tcp_height_m']))
    save_json(OUT/'selection.json',{'selected':best['parameters'],'candidate_count':len(rows),
        'feasible_count':len(feasible),'design_eligible_count':len(eligible),'criterion':'All original and added gates; passage speed >=0.17 m/s; maximize min(top TCP height, finish TCP height). No weighted score.',
        'visual_review':'Pending actual-state matched-camera review.'})
    return load_swing(best['parameters'])

if __name__=='__main__':search_research()
