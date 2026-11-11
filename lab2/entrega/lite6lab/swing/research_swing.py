r"""
Whole-arm retargeting with authored orientation and C3 phase polynomials.

Posture freedom is used while DESIGNING the task, never as a null space of a
fixed 6D pose. Afterwards T(t)=FK(q_design(t)) specifies all six pose coordinates.
The execution plan is recovered by continuity-aware full-pose IK and checked
against the independent MuJoCo geometry/dynamics.

Notas de leitura (PT)
Geradores, marcos e otimização do swing de investigação high_open. São mantidos para reproduzir
estudos/fixtures anteriores; o resultado selecionado atual é carregado pelo manifest e pela
composição em swing_profile, sem repetir uma pesquisa de candidatos.
"""
from dataclasses import dataclass, asdict, replace
from functools import cached_property
import numpy as np
from scipy.interpolate import BPoly
from scipy.optimize import least_squares, minimize
from ..core.kinematics import Kinematics, LIMITS, scaled_singular_values
from ..core.trajectory import JointPlan

@dataclass(frozen=True)
class ResearchSwing:
    r"""
    Notas de leitura (PT)
    Modelo histórico high_open com eventos, marcos e curvas articulares reproduzíveis. As suas
    propriedades em cache evitam repetir cálculos offline dispendiosos.
    """
    name: str
    address_deg: tuple
    top_deg: tuple
    finish_deg: tuple
    kind: str = 'research_swing_v3'
    scale: float = 1.
    azimuth: float = .2
    inclination: float = 0.
    backswing_s: float = 6.
    downswing_s: float = 2.9
    followthrough_s: float = 3.2
    address_s: float = .4
    finish_s: float = .6
    ball_gap: float = .055
    top_velocity: tuple = (0., .025, .01, .07, .015, .03)
    top_acceleration: tuple = (.12, .025, -.20, .05, .015, .03)
    passage_velocity: tuple = (.50, 0., 0., .10, 0., .06)

    def __post_init__(self):
        r"""
        Notas de leitura (PT)
        Validação imediatamente após construir a dataclass. Rejeita parâmetros não
        finitos/incoerentes antes de permitir que o modelo ou os limites sejam usados na geração
        e auditoria.
        """
        if self.kind != 'research_swing_v3': raise ValueError('Unknown research swing schema')
        for field in ('address_deg','top_deg','finish_deg','top_velocity','top_acceleration','passage_velocity'):
            a=np.asarray(getattr(self,field),dtype=float)
            if a.shape!=(6,) or not np.isfinite(a).all():raise ValueError('Finite six-joint phase data required')
            object.__setattr__(self,field,tuple(a.tolist()))
        for field in ('scale','backswing_s','downswing_s','followthrough_s','address_s','finish_s','ball_gap'):
            v=getattr(self,field)
            if not np.isfinite(v) or v<=0:raise ValueError('Positive finite timing/length required')
        if not np.isfinite([self.azimuth,self.inclination]).all():raise ValueError('Finite angles required')

    @cached_property
    def kin(self):
        r"""
        Notas de leitura (PT)
        Instância de cinemática independente reutilizada pelo modelo histórico. O cache evita
        repetir a leitura da cadeia sem alterar as poses calculadas.
        """
        return Kinematics('mjcf')
    @property
    def base_events(self):
        r"""
        Notas de leitura (PT)
        Instantes-base que definem as fases antes da escala temporal. Permitem comparar
        candidatos sem confundir geometria e distribuição do tempo.
        """
        return np.cumsum([0.,self.address_s,self.backswing_s,self.downswing_s,self.followthrough_s,self.finish_s])
    @property
    def knots(self):
        r"""
        Notas de leitura (PT)
        Tempos dos nós de fase, em segundos e por ordem de percurso. Servem para incluir eventos
        autorados na amostragem e não perder transições entre pontos uniformes.
        """
        k=self.base_events*self.scale
        return np.r_[k[:3],k[2]+.12*(k[3]-k[2]),k[3:]]
    @property
    def duration(self):
        r"""
        Notas de leitura (PT)
        Duração total da referência, em segundos. É tempo do modelo matemático, não uma duração
        medida no controlador.
        """
        return float(self.base_events[-1]*self.scale)
    @property
    def passage_time(self):
        r"""
        Notas de leitura (PT)
        Instante da passagem pela bola na referência. É um evento do movimento, e não um alvo
        onde o braço deva parar.
        """
        return float(self.base_events[3]*self.scale)
    @property
    def address(self):
        r"""
        Notas de leitura (PT)
        Configuração/pose de address do modelo. Deve distinguir-se das juntas reais lidas antes
        de uma aproximação no laboratório.
        """
        return self.kin.fk(np.deg2rad(self.address_deg))[:3,3]
    @property
    def ball(self):
        r"""
        Notas de leitura (PT)
        Centro da bola virtual nas coordenadas do mundo, em metros. A bola não inclui um modelo
        de impacto nem define a posição de uma bola física medida.
        """
        return self.address-np.array([0.,0.,self.ball_gap])
    def to_dict(self):
        r"""
        Notas de leitura (PT)
        Exporta os parâmetros do modelo para um dicionário reproduzível. Não inclui uma
        autorização atual de hardware ou valores adivinhados de calibração.
        """
        return asdict(self)

    @cached_property
    def curve(self):
        r"""
        Notas de leitura (PT)
        Interpolante articular do modelo histórico calculado a partir das condições autoradas.
        As condições nos eventos devem manter a mesma proveniência do baseline.
        """
        a,b,f=np.deg2rad([self.address_deg,self.top_deg,self.finish_deg]);z=np.zeros(6)
        # A zero derivative at the top in one joint is a reversal, not a hold.
        # Other joints continue moving. All boundaries share position through jerk.
        derivatives=[[a,z,z,z],[a,z,z,z],
                     [b,np.array(self.top_velocity),np.array(self.top_acceleration),z],
                     [a,np.array(self.passage_velocity),z,z],[f,z,z,z],[f,z,z,z]]
        return BPoly.from_derivatives(self.base_events,derivatives)

    def joint_state(self,t,derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia juntas e derivadas do modelo de investigação no tempo indicado. Os resultados
        continuam no domínio offline do planeamento.
        """
        t=np.asarray(t,dtype=float)
        if not np.isfinite(t).all() or np.any(t< -1e-10) or np.any(t>self.duration+1e-10):
            raise ValueError('Time outside research swing')
        return self.curve(t/self.scale,nu=derivative)/self.scale**derivative

    def reference(self,t):
        r"""
        Notas de leitura (PT)
        Pose homogénea, twist e aceleração da referência no tempo pedido. As unidades lineares
        são SI e as angulares são radianos, com orientação coerente com a curva.
        """
        q=self.joint_state(t);qd=self.joint_state(t,1);qdd=self.joint_state(t,2)
        state=self.kin.state(q);T=state.tcp;p=T[:3,3];axes=state.axes;orig=state.origins
        Jp=np.cross(axes,p-orig).T;J=np.vstack([Jp,axes.T]);twist=J@qd
        # Exact serial-chain spatial Jdot, with fixed rotations already in state.
        Jpdot=np.empty((3,6))
        for i in range(6):
            wp=axes[:i].T@qd[:i]
            odot=np.cross(axes[:i],orig[i]-orig[:i]).T@qd[:i]
            Jpdot[:,i]=np.cross(np.cross(wp,axes[i]),p-orig[i])+np.cross(axes[i],twist[:3]-odot)
        return T,twist,Jp@qdd+Jpdot@qd

    def phase_samples(self):
        r"""
        Notas de leitura (PT)
        Amostras dos eventos de fase usados na documentação e auditoria. Não substituem a
        validação densa dos segmentos entre eventos.
        """
        k=self.knots;b=k[2]-k[1];d=k[4]-k[2];f=k[5]-k[4]
        return [(0.,'Address'),(k[1]+.25*b,'Takeaway'),(k[1]+.65*b,'Mid-backswing'),
                (k[2],'Top'),(k[2]+.12*d,'Transition'),(k[2]+.65*d,'Downswing'),
                (k[4],'Ball passage'),(k[4]+.48*f,'Follow-through'),(k[5]+.5*(k[6]-k[5]),'Finish')]

def address_posture(wrist_deg=-35.):
    r"""
    Position-constrained design with free orientation, same old ball location.

    Notas de leitura (PT)
    Determina uma postura de address para os estudos de investigação. É uma construção offline;
    não manda o robô regressar a uma postura assumida.
    """
    kin=Kinematics('mjcf');p=np.array([.3*np.cos(.2),.3*np.sin(.2),.15]);tail=np.deg2rad([0,wrist_deg,0])
    sol=least_squares(lambda x:kin.fk(np.r_[x,tail])[:3,3]-p,[.2,.25,.5],
                      bounds=([-1,-1,.04],[1,1,2.]),xtol=1e-13,gtol=1e-13,ftol=1e-13)
    if np.linalg.norm(sol.fun)>1e-9:raise ValueError('Address design unreachable')
    return tuple(np.rad2deg(np.r_[sol.x,tail]))

def optimize_high_landmarks():
    r"""
    Bounded robot posture optimization, not human-angle retargeting.

        Maximize each endpoint's TCP height with >=270 mm lateral reach and
        scaled sigma >=0.16. These are endpoint design constraints; a candidate
        remains unqualified until full-path geometry and dynamics also pass.

    Notas de leitura (PT)
    Otimiza marcos geométricos do estudo high_open sob as restrições explícitas. Mantido para
    reprodução de investigação, sem voltar a selecionar automaticamente o swing atual.
    """
    kin=Kinematics('mjcf');poses=[];evidence=[]
    for q1,q4,q5,q6 in [(-75,-22,-45,-15),(105,25,-42,22)]:
        def q(x):
            r"""
            Notas de leitura (PT)
            Monta a configuração articular usada na avaliação do candidato. Conserva as
            componentes fixadas pelo estudo e altera apenas as variáveis da otimização.
            """
            return np.deg2rad([q1,x[0],x[1],q4,q5,q6])
        def objective(x):
            r"""
            Notas de leitura (PT)
            Função de custo dos marcos de investigação. Quantifica os objetivos explicitados no
            estudo; uma redução do custo não elimina os requisitos de limites/colisões.
            """
            return -kin.fk(q(x))[2,3]
        def constraints(x):
            r"""
            Notas de leitura (PT)
            Restrições geométricas/numéricas passadas ao otimizador. Condicionam o candidato,
            mas não qualificam a cena física ou o controlador.
            """
            qi=q(x);p=kin.fk(qi)[:3,3]
            return [np.linalg.norm(p[:2])-.27,scaled_singular_values(kin.jacobian(qi))[-1]-.16]
        result=minimize(objective,[0.,110.],method='SLSQP',bounds=[(-20,25),(70,145)],
            constraints={'type':'ineq','fun':constraints},options={'ftol':1e-11,'maxiter':100})
        if not result.success or min(constraints(result.x))< -1e-8:raise ValueError('Landmark optimization failed')
        poses.append(tuple(np.rad2deg(q(result.x))))
        evidence.append({'method':'SLSQP','success':bool(result.success),'objective':'maximize TCP height',
            'height_m':float(-result.fun),'q_deg':poses[-1],'constraint_slack':constraints(result.x),
            'constraint_definitions':['TCP radial distance minus 0.27 m','scaled sigma minus 0.16'],
            'iterations':int(result.nit),'global_optimum_claimed':False})
    return poses,evidence

def concepts():
    r"""
    Notas de leitura (PT)
    Enumera candidatos autorados para o estudo comparativo. Os candidatos não são referências
    aprovadas nem autorizam movimento.
    """
    address=address_posture()
    # Different spatial families: high and compact; broad and oblique; open and
    # asymmetric. These are robot configurations, not copied human joint angles.
    poses,_=optimize_high_landmarks()
    return [
        ResearchSwing('upright_loop',address,(-35,-10,90,-15,-45,-12),(65,-8,94,20,-40,18),
                      passage_velocity=(.7,0,0,.10,0,.06)),
        ResearchSwing('wide_oblique',address,(-65,5,85,-30,-40,-18),(100,15,105,30,-40,25),
                      passage_velocity=(1.,0,0,.10,0,.06)),
        ResearchSwing('high_open',address,(-75,-5,94,-22,-45,-15),(105,-8,98,25,-42,22),
                      passage_velocity=(1.15,0,0,.10,0,.06)),
        ResearchSwing('height_optimized',address,poses[0],poses[1],
                      passage_velocity=(1.15,0,0,.10,0,.06)),
    ]

def retime(swing):
    r"""
    Conservative dilation; path is invariant, no claim of TOPP optimality.

    Notas de leitura (PT)
    Ajusta a duração do candidato de investigação mantendo os seus parâmetros geométricos. Os
    limites devem voltar a ser avaliados após a mudança temporal.
    """
    ts=np.linspace(0,swing.duration,2401)
    qd=abs(swing.joint_state(ts,1)).max();qdd=abs(swing.joint_state(ts,2)).max()
    jerk=abs(swing.joint_state(ts,3)).max()
    speed=max(np.linalg.norm(swing.reference(t)[1][:3]) for t in ts)
    factor=max(1.,qd/.85,speed/.235,np.sqrt(qdd/.8),(jerk/4.)**(1/3))*1.015
    return replace(swing,scale=swing.scale*factor)

def plan_research_swing(swing,dt=.02,model='mjcf'):
    r"""
    Notas de leitura (PT)
    Constrói o plano e resíduos do modelo histórico de investigação. Permite repetir comparações
    anteriores sem confundir os resultados com a seleção congelada atual.
    """
    from .arm_swing import correct_pose
    kin=Kinematics(model)
    times=np.unique(np.r_[np.linspace(0,swing.duration,int(np.ceil(swing.duration/min(dt,.02)))+1),swing.knots])
    q=np.deg2rad(swing.address_deg);rows=[];errors=[];evals=[]
    from ..core.kinematics import pose_error
    for i,t in enumerate(times):
        target=swing.reference(t)[0]
        pred=q if i==0 else q+swing.joint_state(times[i-1],1)*(t-times[i-1])
        result,n=correct_pose(kin,target,pred,q)
        if i and np.max(abs(result-q))>.08:raise ValueError('Research IK branch jump')
        q=result;rows.append(q.copy());evals.append(n)
        e=pose_error(kin.fk(q),target);errors.append([np.linalg.norm(e[:3]),np.linalg.norm(e[3:])])
    return JointPlan(times,np.array(rows)),{'ik_residuals':np.array(errors),'ik_evaluations':np.array(evals)}
