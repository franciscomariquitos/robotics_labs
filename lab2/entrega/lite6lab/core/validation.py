r"""
Numerical evidence and explicit, fail-closed project acceptance gates.

Notas de leitura (PT)
Critérios de aceitação de projeto: amostragem das juntas, resíduos de pose, singularidades,
velocidades e folgas. Estes critérios são verificações numéricas nominais; uma margem amostrada
não constitui uma medição da bancada nem uma prova contínua de ausência de colisões.
"""
import numpy as np
from .kinematics import LIMITS, Kinematics, pose_error, scaled_singular_values
from .trajectory import reference
from ..simulation.simulation import make_model, CollisionAudit, set_configuration, CLEARANCE
import mujoco

JOINT_MARGIN=np.deg2rad(5.)
JOINT_SPEED=1.0  # conservative project cap, manufacturer nominal pi rad/s
TCP_SPEED=.25    # conservative project cap, manufacturer nominal .5 m/s
MIN_SIGMA=.08
MAX_BRANCH_STEP=.08  # rad on the verification time grid (10 ms)

def summary(values):
    r"""
    Notas de leitura (PT)
    Resume uma amostra finita e não vazia por média, RMS, máximo e percentil 95. Mantém as
    unidades dos valores recebidos; dados vazios ou NaN/Inf não produzem uma estatística
    enganadora.
    """
    a=np.asarray(values,dtype=float)
    if not a.size or not np.isfinite(a).all():raise ValueError("Metrics require nonempty finite data")
    return {"mean":float(a.mean()),"rms":float(np.sqrt(np.mean(a*a))),
            "max":float(a.max()),"p95":float(np.percentile(a,95))}

def check_joint_samples(q,qd):
    r"""
    Notas de leitura (PT)
    Verifica arrays (N,6) de posições e velocidades. Compara todas as juntas com limites, margem
    e cap de velocidade; devolve causas de rejeição e menor margem, sem corrigir os dados.
    """
    q,qd=np.asarray(q),np.asarray(qd)
    if q.ndim!=2 or q.shape[1]!=6 or qd.shape!=q.shape or not np.isfinite(q).all() or not np.isfinite(qd).all():
        raise ValueError("Expected finite joint positions and velocities (n,6)")
    margin=np.minimum(q-LIMITS[:,0],LIMITS[:,1]-q)
    failures=[]
    if margin.min()<JOINT_MARGIN-1e-10:failures.append("joint_limit_margin")
    if np.max(abs(qd))>JOINT_SPEED+1e-9:failures.append("joint_velocity")
    return failures,float(margin.min())

def evaluate_plan(plan,swing,dt=.01):
    r"""
    Notas de leitura (PT)
    Amostra a trajetória incluindo eventos de fase e avalia resíduos, condicionamento,
    velocidades e todos os pares relevantes da cena. Devolve métricas e arrays científicos; a
    aprovação continua limitada à resolução de amostragem.
    """
    times=np.unique(np.r_[np.linspace(0,swing.duration,int(np.ceil(swing.duration/dt))+1),swing.knots,swing.passage_time])
    q=plan.at(times);qd=plan.at(times,1);qdd=plan.at(times,2)
    failures,margin=check_joint_samples(q,qd)
    kin=Kinematics("mjcf");m=make_model(swing.ball);d=mujoco.MjData(m);audit=CollisionAudit(m)
    ballclear=[];selfclear=[];envclear=[]
    pe=[];oe=[];sigma=[];condition=[];clear=[];pairs=[];contacts=[];speed=[];omega=[];ref=[];twists=[]
    for i,t in enumerate(times):
        T,twist,_=reference(t,swing)
        err=pose_error(kin.fk(q[i]),T);pe.append(np.linalg.norm(err[:3]));oe.append(np.linalg.norm(err[3:]))
        sv=scaled_singular_values(kin.jacobian(q[i]));sigma.append(sv[-1]);condition.append(sv[0]/max(sv[-1],1e-16))
        set_configuration(m,d,q[i]);gap,pair,bad,gaps=audit.measure(d,details=True)
        ballclear.append(gaps['ball']);selfclear.append(gaps['self']);envclear.append(gaps['environment'])
        clear.append(gap);pairs.append(pair);contacts.extend([{"t":float(t),"contact":c} for c in bad])
        speed.append(np.linalg.norm(twist[:3]));omega.append(np.linalg.norm(twist[3:]));ref.append(T);twists.append(twist)
    if max(speed)>TCP_SPEED+1e-9:failures.append("tcp_velocity")
    if min(sigma)<MIN_SIGMA:failures.append("singularity_margin")
    if min(clear)<CLEARANCE:failures.append("clearance")
    if contacts:failures.append("forbidden_contact")
    if max(pe)>2e-6 or max(oe)>2e-5:failures.append("interpolated_ik_residual")
    if np.max(abs(np.diff(q,axis=0)))>MAX_BRANCH_STEP:failures.append("branch_continuity")
    research=getattr(swing,'kind',None)=='research_swing_v3'
    if research:
        if abs(qdd).max()>1.:failures.append('reference_acceleration')
        if abs(plan.at(times,3)).max()>6.:failures.append('reference_jerk')
        if min(clear)<.008:failures.append('research_clearance_reserve')
    worst=int(np.argmin(clear))
    metrics={"passed":not failures,"failures":failures,"sample_count":len(times),"max_interval_s":float(np.diff(times).max()),
             "minimum_joint_margin_rad":margin,"max_joint_speed_rad_s":float(abs(qd).max()),
             "max_joint_acceleration_rad_s2":float(abs(qdd).max()),"max_tcp_speed_m_s":max(speed),
             "max_angular_speed_rad_s":max(omega),"minimum_scaled_singular_value":min(sigma),
             "maximum_scaled_condition":max(condition),"minimum_clearance_m":min(clear),
             "minimum_ball_clearance_m":min(ballclear),"minimum_environment_clearance_m":min(envclear),
             "minimum_self_clearance_m":min(selfclear),
             "closest_pair":pairs[worst],"closest_time_s":float(times[worst]),"forbidden_contacts":contacts,
             "position_residual_m":summary(pe),"orientation_residual_rad":summary(oe),
             "max_joint_sample_step_rad":float(abs(np.diff(q,axis=0)).max()),
             "collision_policy":audit.policy(),
             "limitations":"Finite full-geometry checks with interpolation refinement; no continuous swept-volume certificate. Acceleration is measured; manufacturer acceleration/jerk limits unverified."}
    arrays={"t":times,"q_ref":q,"qd_ref":qd,"qdd_ref":qdd,"T_ref":np.array(ref),"twist_ref":np.array(twists),
            "sigma_min":np.array(sigma),"condition":np.array(condition),"clearance":np.array(clear),"ball_clearance":np.array(ballclear),
            "self_clearance":np.array(selfclear),"environment_clearance":np.array(envclear)}
    if research:
        metrics['max_joint_jerk_rad_s3']=float(abs(plan.at(times,3)).max())
        metrics['research_criteria']={'reference_acceleration_rad_s2':1.,'reference_jerk_rad_s3':6.,
            'clearance_m':.008,'uncertainty_reserve_above_original_5mm_m':.003,
            'scope':'Additional engineering project caps, not verified manufacturer acceleration/jerk limits.'}
    return metrics,arrays
