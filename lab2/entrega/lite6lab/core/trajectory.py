r"""
Explicit circular swing with C2 time scaling, SO(3) orientation and bounded IK.

Notas de leitura (PT)
Trajetória cartesiana de referência, IK numérica local e interpolação de juntas. O resolvedor
local serve o planeamento/simulação; não substitui as queries IK do fabricante exigidas na Task
4. Os tempos crescem estritamente e as seis juntas usam radianos.
"""
from dataclasses import asdict, dataclass
import numpy as np
from scipy.optimize import least_squares
from scipy.interpolate import CubicSpline
from .kinematics import Kinematics, LIMITS, joint_vector, rx, transform, pose_error, validate_transform, scaled_singular_values

@dataclass(frozen=True)
class Swing:
    r"""
    Notas de leitura (PT)
    Parâmetros da referência cartesiana elementar e nós temporais das fases. A dataclass
    imutável permite reproduzir exatamente o mesmo problema de planeamento.
    """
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
        r"""
        Notas de leitura (PT)
        Tempos dos nós de fase, em segundos e por ordem de percurso. Servem para incluir eventos
        autorados na amostragem e não perder transições entre pontos uniformes.
        """
        return self.duration_scale * np.array([0., .7, 3.2, 6.7, 9.7, 10.4])
    @property
    def duration(self):
        r"""
        Notas de leitura (PT)
        Duração total da referência, em segundos. É tempo do modelo matemático, não uma duração
        medida no controlador.
        """
        return float(self.knots[-1])
    @property
    def passage_time(self):
        r"""
        Notas de leitura (PT)
        Instante da passagem pela bola na referência. É um evento do movimento, e não um alvo
        onde o braço deva parar.
        """
        return float((self.knots[2]+self.knots[3])/2)
    @property
    def ball(self):
        r"""
        Notas de leitura (PT)
        Centro da bola virtual nas coordenadas do mundo, em metros. A bola não inclui um modelo
        de impacto nem define a posição de uma bola física medida.
        """
        return np.array([self.x, 0., self.z-.070])
    def to_dict(self):
        r"""
        Notas de leitura (PT)
        Exporta os parâmetros do modelo para um dicionário reproduzível. Não inclui uma
        autorização atual de hardware ou valores adivinhados de calibração.
        """
        return asdict(self)

def smoothstep5(u):
    r"""
    Notas de leitura (PT)
    Polinómio quíntico 10u³ - 15u⁴ + 6u⁵. Nos extremos 0/1, a primeira e a segunda derivadas
    anulam-se, permitindo junções C2 entre fases.
    """
    return u**3*(10+u*(-15+6*u))

def angle_state(t, swing):
    r"""
    theta, theta_dot, theta_ddot. Each endpoint has zero velocity/acceleration.

    Notas de leitura (PT)
    Determina a fase temporal e devolve ângulo, velocidade e aceleração da referência. Os
    intervalos são definidos pelos nós do swing; tempos fora do domínio são rejeitados.
    """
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
    r"""
    p(theta) = [x, r sin(theta), z+r(1-cos(theta))].
        R(theta)=Rx(g*theta) Rx(pi), a deliberate wrist rotation in the swing plane.
        Spatial omega=[g*theta_dot,0,0]. Returns T, twist and linear acceleration.

    Notas de leitura (PT)
    Pose homogénea, twist e aceleração da referência no tempo pedido. As unidades lineares são
    SI e as angulares são radianos, com orientação coerente com a curva.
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
    r"""
    Notas de leitura (PT)
    Resultado explícito do resolvedor local: juntas, resíduos métricos/angulares, esforço
    numérico e flag de aceitação. Não é um retorno do SDK do fabricante.
    """
    q: np.ndarray
    position_error_m: float
    orientation_error_rad: float
    evaluations: int
    success: bool

def solve_ik(kin, target, seed, margin=np.deg2rad(5), max_nfev=90):
    r"""
    Notas de leitura (PT)
    Resolve IK local por mínimos quadrados com limites articulares e semente de continuidade.
    Equilibra resíduos lineares e angulares e aceita apenas tolerâncias explícitas; falha de
    convergência não é convertida em pose válida.
    """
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
    r"""
    Notas de leitura (PT)
    Interpolante articular cúbico sobre tempos crescentes e seis juntas. Usa velocidades nulas
    nos extremos; a avaliação fora do intervalo registado é rejeitada.
    """
    def __init__(self, times, q):
        r"""
        Notas de leitura (PT)
        Inicializa JointPlan.

                Interpolante articular cúbico sobre tempos crescentes e seis juntas. Usa
        velocidades nulas nos extremos; a avaliação fora do intervalo registado é rejeitada.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        self.times=np.asarray(times,dtype=float); self.q=np.asarray(q,dtype=float)
        if self.times.ndim!=1 or self.q.shape!=(len(self.times),6) or len(self.times)<3:
            raise ValueError("Invalid trajectory dimensions")
        if not np.isfinite(self.times).all() or not np.isfinite(self.q).all() or np.any(np.diff(self.times)<=0):
            raise ValueError("Trajectory must have finite, strictly increasing timestamps")
        self.spline=CubicSpline(self.times,self.q,axis=0,bc_type=((1,np.zeros(6)),(1,np.zeros(6))))
    def at(self,t,derivative=0):
        r"""
        Notas de leitura (PT)
        Avalia a spline cúbica das seis juntas ou a derivada pedida. Recusa tempos fora do
        intervalo registado, com tolerância de fronteira 1e-10 s. As juntas usam radianos e as
        derivadas rad/s, rad/s² e rad/s³; as condições de fronteira foram fixadas no construtor.
        """
        if np.any(np.asarray(t)<self.times[0]-1e-10) or np.any(np.asarray(t)>self.times[-1]+1e-10):
            raise ValueError("Interpolation outside recorded time interval")
        return self.spline(t,nu=derivative)

def plan_swing(swing, dt=.04, model="mjcf"):
    r"""
    Notas de leitura (PT)
    Constrói uma sequência de juntas ao longo da trajetória, escolhendo a implementação do tipo
    de swing. Reutiliza a solução anterior como semente e rejeita resíduos/variações que
    indiquem uma mudança de ramo.
    """
    if getattr(swing,"kind",None)=="research_swing_v3":
        from ..swing.research_swing import plan_research_swing
        return plan_research_swing(swing,dt,model)
    if getattr(swing,"kind",None)=="arm_swing_v2":
        from ..swing.arm_swing import plan_arm_swing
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
