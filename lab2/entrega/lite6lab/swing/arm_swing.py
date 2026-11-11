r"""
Bare-arm swing: inclined planar arcs, asymmetric C2 timing and branch optimization.

The six-axis arm is not redundant for a six-dimensional pose. Secondary costs
rank complete exact-pose branches and candidate geometries; they never imply a
nonexistent null-space degree of freedom.

Notas de leitura (PT)
Modelo parametrizado anterior do movimento do braço, mantido para comparação e reprodução
histórica. Define fases e geometria em coordenadas explícitas e usa FK/IK offline. Os seus dados
não se tornam evidência do swing atual apenas por serem carregados.
"""
from dataclasses import asdict, dataclass
import numpy as np
from scipy.spatial.transform import Rotation
from ..core.kinematics import Kinematics, LIMITS, transform, pose_error, scaled_singular_values
from ..core.trajectory import JointPlan, solve_ik

@dataclass(frozen=True)
class ArmSwing:
    r"""
    Notas de leitura (PT)
    Modelo geométrico anterior do braço com marcos e fases explícitos. Mantido para
    estudos/reprodução do baseline e não como substituição da curva selecionada.
    """
    name: str = "inclined"
    kind: str = "arm_swing_v2"
    reach: float = .30
    height: float = .115
    radius: float = .21
    azimuth: float = 0.
    inclination: float = .35
    backswing: float = 1.65
    followthrough: float = 1.8
    orientation_gain: float = .75
    gripper_pitch: float = .20
    grip_roll: float = .0
    roll_gain: float = .0
    backswing_s: float = 3.6
    downswing_s: float = 2.6
    followthrough_s: float = 3.0
    passage_rate: float = 1.10
    address_s: float = .6
    transition_s: float = .16
    finish_s: float = .8
    ball_gap: float = .055
    posture_weight: float = 1.

    def __post_init__(self):
        r"""
        Notas de leitura (PT)
        Validação imediatamente após construir a dataclass. Rejeita parâmetros não
        finitos/incoerentes antes de permitir que o modelo ou os limites sejam usados na geração
        e auditoria.
        """
        vals=[v for k,v in asdict(self).items() if k not in ("kind","name")]
        if not np.isfinite(vals).all(): raise ValueError("Finite swing parameters required")
        if min(self.reach,self.height,self.radius,self.backswing,self.followthrough,
               self.backswing_s,self.downswing_s,self.followthrough_s,self.passage_rate,
               self.address_s,self.transition_s,self.finish_s,self.ball_gap)<=0:
            raise ValueError("Positive lengths, sweep angles and durations required")
        if self.kind!="arm_swing_v2":raise ValueError("Unknown swing schema")
        if max(self.backswing,self.followthrough)>2.6:raise ValueError("Arc exceeds design bound")
    @property
    def basis(self):
        r"""
        Notas de leitura (PT)
        Base ortonormal que orienta a geometria do swing no espaço. Mantém a definição de
        lateral/frente independente da posição da câmara.
        """
        a,b=self.azimuth,self.inclination
        radial=np.array([np.cos(a),np.sin(a),0.])
        u=np.array([-np.sin(a),np.cos(a),0.])
        v=-np.sin(b)*radial+np.array([0.,0.,np.cos(b)])
        n=np.cross(u,v)
        return u,v,n
    @property
    def address(self):
        r"""
        Notas de leitura (PT)
        Configuração/pose de address do modelo. Deve distinguir-se das juntas reais lidas antes
        de uma aproximação no laboratório.
        """
        return np.array([self.reach*np.cos(self.azimuth),self.reach*np.sin(self.azimuth),self.height])
    @property
    def ball(self):
        r"""
        Notas de leitura (PT)
        Centro da bola virtual nas coordenadas do mundo, em metros. A bola não inclui um modelo
        de impacto nem define a posição de uma bola física medida.
        """
        return self.address-np.array([0,0,self.ball_gap])
    @property
    def knots(self):
        r"""
        Notas de leitura (PT)
        Tempos dos nós de fase, em segundos e por ordem de percurso. Servem para incluir eventos
        autorados na amostragem e não perder transições entre pontos uniformes.
        """
        return np.cumsum([0.,self.address_s,self.backswing_s,self.transition_s,
                          self.downswing_s,self.followthrough_s,self.finish_s])
    @property
    def passage_time(self):
        r"""
        Notas de leitura (PT)
        Instante da passagem pela bola na referência. É um evento do movimento, e não um alvo
        onde o braço deva parar.
        """
        return float(self.knots[4])
    @property
    def duration(self):
        r"""
        Notas de leitura (PT)
        Duração total da referência, em segundos. É tempo do modelo matemático, não uma duração
        medida no controlador.
        """
        return float(self.knots[-1])
    def to_dict(self):
        r"""
        Notas de leitura (PT)
        Exporta os parâmetros do modelo para um dicionário reproduzível. Não inclui uma
        autorização atual de hardware ou valores adivinhados de calibração.
        """
        return asdict(self)
    def phase_samples(self):
        r"""
        Notas de leitura (PT)
        Amostras dos eventos de fase usados na documentação e auditoria. Não substituem a
        validação densa dos segmentos entre eventos.
        """
        k=self.knots
        return [(0.,"Address"),(k[1]+.72*self.backswing_s,"Backswing"),
                (k[2]+self.transition_s/2,"Transition"),(k[3]+.65*self.downswing_s,"Downswing"),
                (k[4],"Ball passage"),(k[4]+.65*self.followthrough_s,"Follow-through"),
                (k[5]+self.finish_s*.8,"Finish")]
    def angle_state(self,t):
        r"""
        Notas de leitura (PT)
        Determina a fase temporal e devolve ângulo, velocidade e aceleração da referência. Os
        intervalos são definidos pelos nós do swing; tempos fora do domínio são rejeitados.
        """
        if not np.isfinite(t) or t < -1e-12 or t > self.duration+1e-12:
            raise ValueError("Time outside swing interval")
        k=self.knots
        values=[0,0,-self.backswing,-self.backswing,0,self.followthrough,self.followthrough]
        rates=[0,0,0,0,self.passage_rate,0,0]
        i=min(max(int(np.searchsorted(k,t,side="right")-1),0),len(k)-2)
        T=k[i+1]-k[i];u=np.clip((t-k[i])/T,0,1)
        D=values[i+1]-values[i];v0=T*rates[i];v1=T*rates[i+1]
        a3=10*D-6*v0-4*v1;a4=-15*D+8*v0+7*v1;a5=6*D-3*v0-3*v1
        p=values[i]+v0*u+a3*u**3+a4*u**4+a5*u**5
        vel=(v0+3*a3*u**2+4*a4*u**3+5*a5*u**4)/T
        acc=(6*a3*u+12*a4*u**2+20*a5*u**3)/T**2
        return p,vel,acc
    def reference(self,t):
        r"""
        Notas de leitura (PT)
        Pose homogénea, twist e aceleração da referência no tempo pedido. As unidades lineares
        são SI e as angulares são radianos, com orientação coerente com a curva.
        """
        th,w,a=self.angle_state(float(t));u,v,n=self.basis;r=self.radius
        p=self.address+r*np.sin(th)*u+r*(1-np.cos(th))*v
        tangent=np.cos(th)*u+np.sin(th)*v
        vel=r*w*tangent;acc=r*(a*tangent+w*w*(-np.sin(th)*u+np.cos(th)*v))
        # z points approximately radially outwards; y follows the opposite tangent.
        radial=np.array([np.cos(self.azimuth),np.sin(self.azimuth),0.])
        v0=np.sin(self.gripper_pitch)*radial+np.array([0.,0.,np.cos(self.gripper_pitch)])
        R0=np.column_stack([np.cross(u,v0),-u,-v0])
        Rplane=Rotation.from_rotvec(n*self.orientation_gain*th).as_matrix()@R0
        roll=self.grip_roll+self.roll_gain*th
        R=Rplane@Rotation.from_rotvec([0,0,roll]).as_matrix()
        omega=self.orientation_gain*w*n+self.roll_gain*w*Rplane[:,2]
        return transform(R,p),np.r_[vel,omega],acc

def load_swing(values):
    r"""
    Notas de leitura (PT)
    Reconstitui o tipo de swing descrito pelo dicionário, incluindo modelos históricos. Preserva
    parâmetros/versão para reproduzir o baseline correto.
    """
    if values.get("kind")=="research_swing_v3":
        from .research_swing import ResearchSwing
        return ResearchSwing(**values)
    if values.get("kind")=="arm_swing_v2":return ArmSwing(**values)
    if "kind" in values:raise ValueError(f"Unknown swing schema: {values['kind']!r}")
    from ..core.trajectory import Swing
    return Swing(**values)

def correct_pose(kin,target,predicted,previous):
    r"""
    Bounded, regularized predictor-corrector followed by exact pose projection.

    Notas de leitura (PT)
    Corrige uma pose com IK local sem aceitar mudança de ramo ou resíduos excessivos. Atua
    offline sobre uma semente conhecida e mantém limites articulares.
    """
    lo,hi=LIMITS[:,0]+np.deg2rad(5),LIMITS[:,1]-np.deg2rad(5)
    q=np.clip(predicted,lo+1e-9,hi-1e-9)
    preferred=np.deg2rad([0,5,85,0,55,0]);weights=np.array([.2,.4,.8,1.,.6,1.])
    scale=np.diag([4.,4.,4.,1.,1.,1.])
    for iteration in range(18):
        e=pose_error(kin.fk(q),target)
        if np.linalg.norm(e[:3])<1e-10 and np.linalg.norm(e[3:])<1e-9:return q,iteration+1
        J=scale@kin.jacobian(q);err=scale@e
        # Vanishing secondary regularization assists correction; exact residual
        # is restored as e tends to zero. Full-branch ranking determines posture.
        lam=min(1e-5,float(err@err)*1e-3)
        dq=np.linalg.solve(J.T@J+max(lam,1e-12)*np.diag(weights),
                           J.T@err+lam*weights*(.8*predicted+.2*preferred-q))
        dq*=min(1.,.20/max(np.max(abs(dq)),1e-12))
        old=float(err@err)
        for factor in [1.,.5,.25,.125,.0625]:
            test=np.clip(q+factor*dq,lo+1e-9,hi-1e-9)
            ee=scale@pose_error(kin.fk(test),target)
            if ee@ee<old:q=test;break
        else:break
    result=solve_ik(kin,target,q,max_nfev=60)
    if not result.success:raise ValueError("Bounded IK projection failed")
    return result.q,18+result.evaluations

def whole_arm_metrics(plan,swing,dt=.02):
    r"""
    Notas de leitura (PT)
    Avalia posições e movimento do braço completo, não apenas o ponto TCP. Ajuda a detetar
    posturas rígidas ou geometrias indesejadas que um traço cartesiano isolado esconderia.
    """
    t=np.linspace(0,swing.duration,int(np.ceil(swing.duration/dt))+1)
    q=plan.at(t);v=plan.at(t,1);a=plan.at(t,2)
    center=np.mean(LIMITS,axis=1);half=(LIMITS[:,1]-LIMITS[:,0])/2
    travel=np.sum(abs(np.diff(q,axis=0)),axis=0);excursion=np.ptp(q,axis=0)
    # Excess over the two purposeful monotone legs: address -> top -> finish.
    top=plan.at(swing.knots[2]);first=plan.at(0);last=plan.at(swing.duration)
    purposeful=abs(top-first)+abs(last-top)
    oscillation=np.maximum(travel-purposeful,0)
    preferred=np.deg2rad([0,5,85,0,55,0])
    posture=float(np.mean(np.sum((q-preferred)**2*np.array([.2,.4,.8,1.,.6,1.]),axis=1)))
    m={"joint_excursion_deg":np.rad2deg(excursion).tolist(),
       "joint_travel_rad":travel.tolist(),"excess_joint_travel_rad":oscillation.tolist(),
       "wrist_travel_rad":float(travel[3:].sum()),
       "wrist_peak_abs_rad":float(abs(q[:,[3,5]]).max()),
       "joint_center_cost":float(np.mean(((q-center)/half)**2)),
       "posture_cost":posture,"velocity_cost":float(np.mean(np.sum(v*v,axis=1))),
       "acceleration_cost":float(np.mean(np.sum(a*a,axis=1))),
       "total_joint_travel_rad":float(travel.sum()),
       "wrist_to_arm_travel_ratio":float(travel[3:].sum()/max(travel[:3].sum(),1e-10))}
    m["secondary_score"]=float(.15*m["joint_center_cost"]+.12*swing.posture_weight*posture+
          .15*m["velocity_cost"]+.08*m["acceleration_cost"]+
          .08*m["wrist_travel_rad"]+.4*oscillation.sum())
    return m

def plan_arm_swing(swing,dt=.04,model="mjcf"):
    r"""
    Notas de leitura (PT)
    Amostra o modelo anterior do braço e resolve a sequência articular com continuidade. Mantém
    as condições geométricas e as métricas usadas na comparação histórica.
    """
    kin=Kinematics(model)
    times=np.unique(np.r_[np.linspace(0,swing.duration,int(np.ceil(swing.duration/dt))+1),swing.knots,swing.passage_time])
    # Deterministic alternative elbow/wrist seeds; exact duplicate roots removed.
    seeds=np.deg2rad([[0,10,80,0,60,0],[0,-30,80,0,-65,0],
                      [0,25,170,100,70,-100],[0,0,240,0,70,0],
                      [0,30,80,150,-65,-150],[-90,20,95,-40,80,30]])
    seeds[:,0]+=swing.azimuth
    roots=[]
    for seed in seeds:
        sol=solve_ik(kin,swing.reference(0)[0],seed,max_nfev=80)
        if sol.success:
            q=sol.q.copy()
            # Equivalent revolutions are recentered only at initial state.
            for j in [0,3,5]:q[j]=(q[j]+np.pi)%(2*np.pi)-np.pi
            if all(np.linalg.norm(q-root)>.01 for root in roots):roots.append(q)
    if not roots:raise ValueError("All deterministic address branches failed")
    valid=[];reports=[]
    for branch,q0 in enumerate(roots):
        row={"branch":branch,"initial_q_rad":q0.tolist()}
        try:
            q=q0.copy();qs=[];evals=[];errors=[]
            for i,t in enumerate(times):
                predicted=q if i==0 else q+np.linalg.solve(kin.jacobian(q),swing.reference(times[i-1])[1])*(t-times[i-1])
                result,n=correct_pose(kin,swing.reference(t)[0],predicted,q)
                if i and abs(result-q).max()>.15:raise ValueError("Branch discontinuity")
                q=result;qs.append(q.copy());evals.append(n);e=pose_error(kin.fk(q),swing.reference(t)[0])
                errors.append([np.linalg.norm(e[:3]),np.linalg.norm(e[3:])])
            plan=JointPlan(times,np.array(qs))
            # Full geometry and conditioning reject an attractive but invalid branch.
            from ..core.validation import evaluate_plan
            pm,_=evaluate_plan(plan,swing,dt=.05)
            row.update(whole_arm_metrics(plan,swing));row["planning_failures"]=pm["failures"];row["diagnostics"]={k:pm[k] for k in ["minimum_clearance_m","closest_pair","minimum_scaled_singular_value","max_joint_speed_rad_s"]}
            if pm["passed"]:
                valid.append((row["secondary_score"],plan,{"ik_residuals":np.array(errors),"ik_evaluations":np.array(evals)},branch))
        except (ValueError,np.linalg.LinAlgError) as exc:row["failure"]=str(exc)
        reports.append(row)
    if not valid:raise ValueError("No continuous feasible branch: "+str(reports))
    score,plan,extra,branch=min(valid,key=lambda v:v[0])
    extra["branch_selection_json"]=np.array(__import__("json").dumps({"branches":reports,"selected_branch":branch}))
    return plan,extra
