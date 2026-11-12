r"""
Local MuJoCo scene and simulation-only geometry policy; vendor files are immutable.

Notas de leitura (PT)
Construção da cena MuJoCo, política explícita de pares de colisão e simulação. O XML upstream é
lido sem edição; mesa, chão e bola são hipóteses locais. As isenções mecânicas são enumeradas e
a geometria completa relevante é auditada.
"""
from pathlib import Path
import itertools
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
from ..core.kinematics import MODEL, LAB

FINGERS=np.array([-.006,.006])
CLEARANCE=.005  # project margin for forbidden pairs, not a manufacturer rating

def make_model(ball=(.28,0,.17), timestep=.002):
    r"""
    Notas de leitura (PT)
    Lê o modelo fixado e acrescenta a cena nominal em memória. Timestep em segundos, geometrias
    em metros; não escreve no XML upstream nem incorpora obstáculos reais não medidos.
    """
    root=ET.parse(MODEL).getroot()
    root.find("compiler").set("meshdir",str(MODEL.parent/"assets"))
    root.find("option").set("timestep",str(timestep))
    visual=ET.SubElement(root,"visual")
    ET.SubElement(visual,"global",offwidth="960",offheight="720",azimuth="130",elevation="-20")
    ET.SubElement(visual,"headlight",ambient=".45 .45 .45",diffuse=".65 .65 .65")
    asset=root.find("asset")
    ET.SubElement(asset,"texture",name="grid",type="2d",builtin="checker",width="256",height="256",
                  rgb1=".18 .23 .29",rgb2=".23 .29 .35")
    ET.SubElement(asset,"material",name="ground",texture="grid",texrepeat="8 8",texuniform="true")
    w=root.find("worldbody")
    ET.SubElement(w,"light",pos="0 -1 2",dir="0 0 -1",directional="true")
    # Assumed 1.3 x 1.3 m support surface, top coincides with base z=0.
    ET.SubElement(w,"geom",name="table",type="box",pos="0 0 -.025",size=".65 .65 .025",
                  rgba=".35 .4 .45 1",material="ground")
    ET.SubElement(w,"geom",name="floor",type="plane",pos="0 0 -.70",size="1.5 1.5 .01",
                  rgba=".13 .16 .20 1")
    ET.SubElement(w,"geom",name="ball_reference",type="sphere",pos=" ".join(map(str,ball)),
                  size=".02135",rgba=".9 .73 .15 1")
    # Ball is a fixed virtual marker floating above the assumed surface; no impact.
    return mujoco.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))

class CollisionAudit:
    r"""
    Check every relevant collision geom pair, including MuJoCo-filtered pairs.

        Exempt only same rigid cluster, directly neighbouring kinematic clusters,
        base/table mounting interface and environment/environment pairs. Welded
        gripper body belongs to link6's cluster. Finger/finger remains checked.
        Exemptions are enumerated in policy(), not silently discarded.

    Notas de leitura (PT)
    Política explícita para pares de geometrias, incluindo pares filtrados pelo motor. Só isenta
    interfaces mecânicas declaradas, o mesmo cluster rígido e relações ambientais fixas.
    """
    def __init__(self,m):
        r"""
        Notas de leitura (PT)
        Inicializa CollisionAudit.

                Política explícita para pares de geometrias, incluindo pares filtrados pelo
        motor. Só isenta interfaces mecânicas declaradas, o mesmo cluster rígido e relações
        ambientais fixas.
                Argumentos geométricos usam metros/radianos e tempos usam segundos, salvo campos
        explicitamente sufixados _deg ou _mm.
        """
        self.m=m
        self.geoms=[i for i in range(m.ngeom) if m.geom_contype[i] or m.geom_conaffinity[i]]
        def cluster(b):
            r"""
            Notas de leitura (PT)
            Agrupa bodies rigidamente soldados no mesmo conjunto cinemático. Distingue a base do
            ambiente para não excluir indevidamente contactos braço/mesa.
            """
            while b and m.body_jntnum[b]==0:
                b=int(m.body_parentid[b])
            return b
        # Keep fixed base distinct from the world/environment.
        base=m.body("link_base").id
        def grouping(g):
            r"""
            Notas de leitura (PT)
            Associa uma geom ao ambiente ou ao cluster robótico. Essa associação determina as
            isenções explícitas da política de colisões.
            """
            b=int(m.geom_bodyid[g])
            if b==0:return ("env",g)
            if b==base:return ("robot",base)
            c=cluster(b)
            return ("robot",c)
        groups={g:grouping(g) for g in self.geoms}
        self.pairs=[]; self.exempt=[]
        for a,b in itertools.combinations(self.geoms,2):
            ga,gb=groups[a],groups[b]; reason=None
            if ga[0]==gb[0]=="env":reason="fixed environment pair"
            elif ga==gb:reason="same rigid cluster"
            elif (m.geom(a).name=="table" and gb==("robot",base)) or (m.geom(b).name=="table" and ga==("robot",base)):
                reason="base mounting interface"
            elif ga[0]==gb[0]=="robot":
                names=frozenset((m.geom(a).name,m.geom(b).name))
                links=["link_base_c"]+[f"link{i}_c" for i in range(1,7)]
                direct={frozenset((links[i],links[i+1])) for i in range(6)}
                direct.update(frozenset(("gripper_lite_body_c",f)) for f in
                              ["gripper_left_finger","gripper_right_finger"])
                if names in direct:reason="direct mechanical joint interface"
            if reason:self.exempt.append((a,b,reason))
            else:self.pairs.append((a,b))
        self.allowed={frozenset((a,b)) for a,b,_ in self.exempt}
    def name(self,g):
        r"""
        Notas de leitura (PT)
        Obtém o nome legível da geom, com identificador alternativo para geometrias sem nome.
        Torna pares/contactos do relatório rastreáveis ao modelo.
        """
        return self.m.geom(g).name or f"geom_{g}"
    def policy(self):
        r"""
        Notas de leitura (PT)
        Devolve os pares proibidos, as isenções mecânicas e o método de distância. Torna
        explícito que partes da geometria estão excluídas e por que razão.
        """
        return {"margin_m":CLEARANCE,
                "forbidden_pairs":[[self.name(a),self.name(b)] for a,b in self.pairs],
                "exemptions":[[self.name(a),self.name(b),r] for a,b,r in self.exempt],
                "method":"mj_geomDistance, all forbidden collision geoms; finite samples, not a swept-volume proof"}
    def measure(self,d,details=False):
        r"""
        Notas de leitura (PT)
        Mede a menor distância entre pares relevantes e recolhe contactos não isentos.
        Opcionalmente separa self/bola/ambiente; distâncias pertencem à cena nominal e à amostra
        recebida.
        """
        best=.5; pair=None
        categories={"self":.5,"ball":.5,"environment":.5}
        for a,b in self.pairs:
            dist=mujoco.mj_geomDistance(self.m,d,a,b,.5,None)
            names=[self.name(a),self.name(b)]
            category="ball" if "ball_reference" in names else "environment" if any(n in ("table","floor") for n in names) else "self"
            categories[category]=min(categories[category],float(dist))
            if dist<best:best=float(dist); pair=names
        bad=[]
        for c in d.contact:
            a,b=int(c.geom1),int(c.geom2)
            if frozenset((a,b)) not in self.allowed:
                bad.append([self.name(a),self.name(b),float(c.dist)])
        return (best,pair,bad,categories) if details else (best,pair,bad)

def set_configuration(m,d,q):
    r"""
    Notas de leitura (PT)
    Repõe o estado MuJoCo e instala juntas/garra abertas antes do forward. Permite auditorias
    determinísticas e evita herdar velocidades ou contactos de uma amostra anterior.
    """
    mujoco.mj_resetData(m,d)
    d.qpos[:6]=q
    d.qpos[6:8]=FINGERS
    d.ctrl[:6]=q
    # Fingers are initialized open and no pneumatic command is sent during swing.
    d.ctrl[6]=0.
    mujoco.mj_forward(m,d)

def simulate(plan,swing,feedforward=True,control_period=.01,record_period=.01):
    r"""
    Position servo tracking. Velocity + gravity feedforward is simulation-only.

        Stock torque = 2000*(u-q)-200*qdot. Set u=qref+0.1*qdotref+bias/2000.
        This compensation is never exported as a hardware position command.

    Notas de leitura (PT)
    Integra o estado MuJoCo com a mesma referência e controlador apenas de modelo.

        Em cada passo aplica q_ref, velocidade e compensação de bias, mede limites/contactos e
    grava amostras. O último passo pode ser fracionário para terminar exatamente na duração, sem
    duplicar o extremo. As métricas não qualificam o timing ou controlo físico.
    """
    from ..core.trajectory import reference
    from ..core.kinematics import pose_error
    from ..core.validation import summary,check_joint_samples,TCP_SPEED
    m=make_model(swing.ball);d=mujoco.MjData(m);audit=CollisionAudit(m)
    set_configuration(m,d,plan.at(0))
    dt=float(m.opt.timestep)
    ratio=control_period/dt; rec_ratio=record_period/dt
    if abs(ratio-round(ratio))>1e-9 or abs(rec_ratio-round(rec_ratio))>1e-9:
        raise ValueError("Control and record periods must be integer physics steps")
    stride=int(round(ratio));record_stride=int(round(rec_ratio))
    nsteps=int(round(swing.duration/dt))
    sid=m.site("end_effector").id
    records={k:[] for k in ["t","q","qd","qdd","q_ref","qd_ref","ctrl","T_actual","T_ref",
                           "position_error","orientation_error","clearance","tcp_speed","torque","finger_q","ball_clearance","self_clearance","environment_clearance"]}
    contacts=[];warns=[];closest=(1.,None,None)
    maxspeed=0.; max_tcp_speed=0.;minmargin=1e6;min_finger_margin=1e6;max_torque_fraction=0.
    for step in range(nsteps+1):
        mujoco.mj_forward(m,d)
        t=min(step*dt,swing.duration)
        qr=plan.at(t); qdr=plan.at(t,1)
        if step%stride==0:
            d.ctrl[:6]=qr
            if feedforward:d.ctrl[:6]+=.1*qdr+d.qfrc_bias[:6]/2000.
            if np.any(d.ctrl[:6]<m.actuator_ctrlrange[:6,0]) or np.any(d.ctrl[:6]>m.actuator_ctrlrange[:6,1]):
                raise ValueError("Compensated actuator target outside control range")
            mujoco.mj_forward(m,d)
        jp=np.zeros((3,m.nv));jr=jp.copy();mujoco.mj_jacSite(m,d,jp,jr,sid)
        v=jp@d.qvel;max_tcp_speed=max(max_tcp_speed,float(np.linalg.norm(v)))
        maxspeed=max(maxspeed,float(np.max(abs(d.qvel[:6]))))
        from ..core.kinematics import LIMITS
        minmargin=min(minmargin,float(np.minimum(d.qpos[:6]-LIMITS[:,0],LIMITS[:,1]-d.qpos[:6]).min()))
        min_finger_margin=min(min_finger_margin,float(np.minimum(d.qpos[6:]-m.jnt_range[6:,0],m.jnt_range[6:,1]-d.qpos[6:]).min()))
        max_torque_fraction=max(max_torque_fraction,float(np.max(abs(d.actuator_force[:6])/m.actuator_forcerange[:6,1])))
        for c in d.contact:
            a,b=int(c.geom1),int(c.geom2)
            if frozenset((a,b)) not in audit.allowed:
                contacts.append({"t":t,"pair":[audit.name(a),audit.name(b)],"distance":float(c.dist)})
        if step%record_stride==0 or step==nsteps:
            gap,pair,_,gaps=audit.measure(d,details=True)
            if gap<closest[0]:closest=(gap,pair,t)
            target=reference(t,swing)[0]
            actual=np.eye(4);actual[:3,:3]=d.site_xmat[sid].reshape(3,3);actual[:3,3]=d.site_xpos[sid]
            err=pose_error(actual,target)
            vals=[t,d.qpos[:6].copy(),d.qvel[:6].copy(),d.qacc[:6].copy(),qr,qdr,d.ctrl.copy(),
                  actual,target,np.linalg.norm(err[:3]),np.linalg.norm(err[3:]),gap,np.linalg.norm(v),
                  d.actuator_force[:6].copy(),d.qpos[6:].copy(),gaps["ball"],gaps["self"],gaps["environment"]]
            for k,val in zip(records,vals):records[k].append(val)
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise FloatingPointError("Nonfinite simulation state")
        if step<nsteps:mujoco.mj_step(m,d)
    arrays={k:np.array(v) for k,v in records.items()}
    failures=[]
    from ..core.validation import JOINT_MARGIN,JOINT_SPEED
    if minmargin<JOINT_MARGIN:failures.append("actual_joint_margin")
    if maxspeed>JOINT_SPEED:failures.append("actual_joint_speed")
    if max_tcp_speed>TCP_SPEED:failures.append("actual_tcp_speed")
    if closest[0]<CLEARANCE:failures.append("actual_clearance")
    if contacts:failures.append("actual_forbidden_contacts")
    if np.any(d.warning.number):failures.append("mujoco_warnings")
    if min_finger_margin < -1e-5:failures.append("finger_limit")
    if arrays["position_error"].max()>.003:failures.append("position_tracking")
    if arrays["orientation_error"].max()>np.deg2rad(1.):failures.append("orientation_tracking")
    if getattr(swing,'kind',None)=='research_swing_v3':
        if abs(arrays['qdd']).max()>3.:failures.append('actual_acceleration')
        if closest[0]<.008:failures.append('actual_clearance_reserve')
        if max_torque_fraction>.8:failures.append('modeled_torque_reserve')
    metrics={"passed":not failures,"failures":failures,"source":"SIMULATION_ONLY",
             "feedforward":feedforward,"physics_timestep_s":dt,"control_period_s":control_period,
             "record_period_s":record_period,"steps":nsteps,"integrator":"implicitfast",
             "minimum_joint_margin_rad":minmargin,"max_joint_speed_rad_s":maxspeed,
             "max_tcp_speed_m_s":max_tcp_speed,"minimum_clearance_m":closest[0],
             "minimum_ball_clearance_m":float(arrays["ball_clearance"].min()),
             "minimum_environment_clearance_m":float(arrays["environment_clearance"].min()),
             "minimum_self_clearance_m":float(arrays["self_clearance"].min()),
             "end_joint_speed_rad_s":float(abs(arrays["qd"][-1]).max()),
             "closest_pair":closest[1],"closest_time_s":closest[2],"forbidden_contacts":contacts,
             "min_finger_margin_m":min_finger_margin,"max_torque_fraction":max_torque_fraction,
             "warnings":d.warning.number.tolist(),"position_error_m":summary(arrays["position_error"]),
             "orientation_error_rad":summary(arrays["orientation_error"]),
             "max_joint_acceleration_rad_s2":float(abs(arrays["qdd"]).max()),
             "velocity_tracking_max_rad_s":float(abs(arrays["qd"]-arrays["qd_ref"]).max()),
             "finite_difference_acceleration_max_rad_s2":float(abs(np.gradient(arrays["qd"],arrays["t"],axis=0)).max()),
             "criteria":{"tracking_position_max_m":.003,"tracking_orientation_max_deg":1.,
                         "clearance_m":CLEARANCE,"joint_speed_rad_s":JOINT_SPEED,"tcp_speed_m_s":TCP_SPEED},
             "scope":"Contacts/finite state/joint and TCP speeds at every physics step; distances at record_period. No hardware fidelity claim."}
    return metrics,arrays

