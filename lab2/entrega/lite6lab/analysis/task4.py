r"""
Task 4 pose requests, gated SDK acquisition and independent DH reconstruction.

Notas de leitura (PT)
Task 4: pedidos de poses, aquisição explicitamente autorizada de IK do fabricante e reconstrução
com DH independente. Preserva códigos SDK, falhas e registos parciais. Distingue resultados
reais de dados sintéticos; não ativa motores nem envia movimentos durante a aquisição.
"""
import json
import numpy as np
from scipy.spatial.transform import Rotation
from ..core.kinematics import Kinematics,LIMITS,validate_transform,pose_error,transform
from ..core.trajectory import reference,JointPlan,Swing
from ..swing.arm_swing import load_swing
from ..core.validation import summary
from ..robot.hardware import (SOURCE_REAL,SOURCE_SIM,SOURCE_DOCKER,MOTION_KEYS,config_hash,validate_config,
                       preflight,connect_real,sdk_pose,sdk_joints,checked)

def prepare_requests(swing,extra_times=()):
    r"""
    Notas de leitura (PT)
    Amostra poses de referência em pelo menos 201 instantes e nos eventos relevantes. Guarda
    unidades e frames de forma explícita; só prepara pedidos, sem fabricar códigos de sucesso
    SDK.
    """
    times=np.unique(np.r_[np.linspace(0,swing.duration,201),swing.knots,swing.passage_time,extra_times])
    return {"schema_version":1,"source":"REFERENCE_POSES_ONLY","units":"m,rad,s",
            "frame":"world","swing":swing.to_dict(),"T_flange_tcp_simulation":transform(p=[0,0,.0811]).tolist(),
            "samples":[{"index":i,"t_s":float(t),"T_world_tcp":reference(t,swing)[0].tolist()} for i,t in enumerate(times)]}

def validate_requests(requests):
    r"""
    Notas de leitura (PT)
    Valida quantidade mínima, tempos estritamente crescentes e matrizes homogéneas dos pedidos.
    A associação à seleção e a cobertura exata do swing atual são verificadas adicionalmente no
    adaptador current_swing.
    """
    if requests.get("units")!="m,rad,s" or requests.get("frame")!="world":
        raise ValueError("Requests must use SI units in world coordinates")
    samples=requests.get("samples",[])
    if len(samples)<101:raise ValueError("At least 101 full-trajectory requests required by this workflow")
    t=np.array([s["t_s"] for s in samples])
    if not np.isfinite(t).all() or np.any(np.diff(t)<=0):raise ValueError("Invalid request timestamps")
    for s in samples:validate_transform(s["T_world_tcp"])
    return samples

def acquire(requests,config=None,execute=False,factory=None):
    r"""
    Notas de leitura (PT)
    No modo seco apenas descreve a aquisição. Com autorização explícita, valida
    configuração/identidade e consulta IK pose a pose, guardando retornos brutos, falhas e
    feedback estacionário; preserva o parcial em exceção e desliga no fim.
    """
    from ..robot.diagnostics import utc_now, snapshot
    from importlib.metadata import version
    samples=validate_requests(requests)
    if not execute:
        return {"source":"ACQUISITION_DRY_RUN","connected":False,"requested_count":len(samples),
                "hardware_results_available":False}
    validate_config(config)
    # No enabling, reset, mode/state changes or motion are used during acquisition.
    base={k:v for k,v in config.items() if k not in MOTION_KEYS}
    arm=(factory or connect_real)(config)
    rows=[]
    metadata={"schema_version":1,"source":SOURCE_REAL,"configuration":base,
              "configuration_sha256":config_hash(base),"units":"m,rad,s","requests":requests,"records":rows,
              "started_utc":utc_now(),"sdk_version":version("xarm-python-sdk"),"test_mode":"READ_ONLY_IK"}
    try:
        metadata["controller"]=preflight(arm,config)
        B=np.asarray(config["T_world_base"]);F=np.asarray(config["T_flange_tcp"])
        for sample in samples:
            measured=snapshot(arm)
            if measured["error_code"] or measured["warning_code"] or measured["state"]==1:
                raise RuntimeError("IK acquisition requires a stationary, fault-free robot")
            target=np.linalg.inv(B)@np.asarray(sample["T_world_tcp"])
            if config["ik_pose_frame"]=="flange":target=target@np.linalg.inv(F)
            pose=sdk_pose(target)
            # Use basic signature common to older firmware; do not assume newer ref_angles/limited support.
            code,angles=arm.get_inverse_kinematics(pose,input_is_radian=True,return_is_radian=True)
            row={"index":sample["index"],"t_s":sample["t_s"],"sdk_requested_pose_mm_rad":pose,
                 "status_code":int(code),"raw_returned_angles":list(angles) if angles is not None else None,
                 "q_rad":None,"validation_error":None,"timestamp_utc":utc_now(),"measured_stationary_state":measured}
            if code==0:
                try:
                    q=sdk_joints(angles)
                    if np.any(q<LIMITS[:,0]) or np.any(q>LIMITS[:,1]):raise ValueError("Joint limits violated")
                    row["q_rad"]=q.tolist()
                except ValueError as exc:row["validation_error"]=str(exc)
            rows.append(row)
        metadata["complete"]=True
        metadata["completed_utc"]=utc_now()
    except BaseException as exc:
        metadata["acquisition_error"]=str(exc);metadata["complete"]=False
        exc.acquisition_record=metadata
        raise
    finally:
        arm.disconnect()
    return metadata

def synthetic_records(requests,plan):
    r"""
    Exercise analysis with exact model-matched simulation q, never fake SDK status.

    Notas de leitura (PT)
    Cria dados claramente marcados SIMULATION_ONLY para testar a análise. As juntas vêm do
    modelo e nenhum código de sucesso do controlador é inventado; estes registos não podem
    autorizar um movimento real.
    """
    validate_requests(requests)
    return {"schema_version":1,"source":SOURCE_SIM,"units":"m,rad,s","requests":requests,
            "configuration":{"T_world_base":np.eye(4).tolist(),"T_flange_tcp":transform(p=[0,0,.0811]).tolist()},
            "records":[{"index":s["index"],"t_s":s["t_s"],"q_rad":plan.at(s["t_s"]).tolist(),
                        "status_code":None,"simulation_valid":True} for s in requests["samples"]]}

def analyze(record):
    r"""
    Notas de leitura (PT)
    Reconstrói cada solução IK com DH nominal e os frames registados. Reporta falhas, índices em
    falta/duplicados, saltos de ramo e resíduos métricos/angulares; distingue origem real de
    simulação.
    """
    source=record.get("source")
    if source not in (SOURCE_REAL,SOURCE_SIM,SOURCE_DOCKER):raise ValueError("Unrecognized provenance")
    if record.get("units")!="m,rad,s":raise ValueError("Record units must be explicit SI")
    requests={s["index"]:s for s in validate_requests(record["requests"])}
    if len(requests)!=len(record["requests"]["samples"]):raise ValueError("Duplicate requested indices")
    c=record["configuration"];B=validate_transform(c["T_world_base"]);F=validate_transform(c["T_flange_tcp"])
    kin=Kinematics("nominal"); rows=[];failed=[];seen=set();previous=None;jumps=[]
    for r in sorted(record["records"],key=lambda r:r["t_s"]):
        idx=r["index"]
        if idx not in requests or idx in seen:raise ValueError("Invalid/duplicate result index")
        if not np.isfinite(r["t_s"]) or abs(r["t_s"]-requests[idx]["t_s"])>1e-10:
            raise ValueError("Result timestamp differs from requested pose")
        seen.add(idx)
        success=(r.get("status_code")==0 if source in (SOURCE_REAL,SOURCE_DOCKER) else r.get("simulation_valid") is True)
        if not success or r.get("q_rad") is None:
            failed.append({"index":idx,"code":r.get("status_code"),"reason":r.get("validation_error")});continue
        q=sdk_joints(r["q_rad"])
        if np.any(q<LIMITS[:,0]) or np.any(q>LIMITS[:,1]):
            failed.append({"index":idx,"code":r.get("status_code"),"reason":"joint_limits"});continue
        wanted=np.asarray(requests[idx]["T_world_tcp"])
        actual=B@kin.fk(q,tcp=False)@F
        error=pose_error(actual,wanted)
        if previous is not None and abs(q-previous).max()>.3:jumps.append(idx)
        previous=q
        rows.append({"index":idx,"t_s":requests[idx]["t_s"],"q_rad":q.tolist(),"T_reconstructed":actual.tolist(),
                     "position_error_vector_m":error[:3].tolist(),"orientation_error_vector_rad":error[3:].tolist(),
                     "position_error_m":float(np.linalg.norm(error[:3])),"orientation_error_rad":float(np.linalg.norm(error[3:]))})
    missing=sorted(set(requests)-seen)
    result={"source":source,"fulfills_controller_acquisition":source==SOURCE_REAL,
            "hardware_pending":source!=SOURCE_REAL,"virtual_controller_acquisition":source==SOURCE_DOCKER,
            "requested_count":len(requests),"successful_count":len(rows),
            "failed":failed,"missing_indices":missing,"branch_jump_indices":jumps,"rows":rows,
            "reconstruction":"Manufacturer nominal standard DH, then explicit calibrated/base transforms"}
    if rows:
        result["position_error_m"]=summary([r["position_error_m"] for r in rows])
        result["orientation_error_rad"]=summary([r["orientation_error_rad"] for r in rows])
    return result

def controller_plan(record):
    r"""
    Notas de leitura (PT)
    Só interpola respostas genuínas de IK completas e contínuas. Rejeita dados sintéticos,
    falhas, amostras em falta e saltos de ramo antes de produzir um plano de juntas.
    """
    a=analyze(record)
    if record.get("source")!=SOURCE_REAL or a["failed"] or a["missing_indices"] or a["branch_jump_indices"]:
        raise ValueError("Complete, continuous genuine controller IK is required for motion")
    rows=sorted(record["records"],key=lambda r:r["t_s"])
    return JointPlan(np.array([r["t_s"] for r in rows]),np.array([r["q_rad"] for r in rows]))

def validate_controller_motion(record,plan,c,check_timing=True):
    r"""
    Nominal model check is additional evidence, not a measured-scene certificate.

    Notas de leitura (PT)
    Audita a interpolação das juntas obtidas por IK na cena nominal e nos frames declarados.
    Verifica resíduos, limites e folgas; esta auditoria numérica acrescenta evidência, mas não
    certifica a montagem física.
    """
    from ..core.validation import check_joint_samples
    from ..simulation.simulation import make_model,set_configuration,CollisionAudit,CLEARANCE
    import mujoco
    swing=load_swing(record["requests"]["swing"])
    t=np.linspace(0,swing.duration,int(np.ceil(swing.duration/.005))+1)
    q=plan.at(t);qd=plan.at(t,1)*c["execution_speed_scale"] if check_timing else np.zeros_like(q)
    failures,_=check_joint_samples(q,qd)
    if failures:raise ValueError(str(failures))
    B=np.asarray(c["T_world_base"]);F=np.asarray(c["T_flange_tcp"])
    # The local collision model only represents the declared model/tool/world placement.
    if not np.allclose(B,np.eye(4),atol=1e-8) or not np.allclose(F,transform(p=[0,0,.0811]),atol=.001):
        raise ValueError("Revalidate scene for this measured base/tool transform before execution")
    m=make_model(swing.ball);d=mujoco.MjData(m);audit=CollisionAudit(m);kin=Kinematics("nominal")
    previous=None
    for ti,qi in zip(t,q):
        actual=B@kin.fk(qi,False)@F
        err=pose_error(actual,reference(ti,swing)[0])
        if np.linalg.norm(err[:3])>.003 or np.linalg.norm(err[3:])>np.deg2rad(1):
            raise ValueError("Controller-plan reconstruction exceeds commissioned pose tolerance")
        if check_timing and previous is not None:
            speed=np.linalg.norm(actual[:3,3]-previous[:3,3])/(t[1]-t[0])*c["execution_speed_scale"]
            if speed>c["tcp_speed_limit_m_s"]:raise ValueError("Reduced TCP speed exceeded")
        previous=actual
        set_configuration(m,d,qi);gap,_,bad=audit.measure(d)
        if gap<.008 or bad:raise ValueError("Controller plan failed 8 mm model collision review")
    return True


def export_analysis(record, output):
    r"""
    JSON, per-request CSV (including failures) and provenance-labelled plot.

    Notas de leitura (PT)
    Grava análise JSON, tabela CSV por pedido e gráfico de erros. Inclui linhas falhadas e
    identifica a proveniência; cria uma pasta nova para não substituir medições anteriores.
    """
    from pathlib import Path
    import csv
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    output=Path(output)
    output.mkdir(parents=True,exist_ok=False)
    result=analyze(record)
    (output/"analysis.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
    good={r["index"]:r for r in result["rows"]}
    raw={r["index"]:r for r in record["records"]}
    with (output/"errors.csv").open("w",newline="",encoding="utf-8") as f:
        writer=csv.writer(f)
        writer.writerow(["source","index","reference_t_s","status_code","position_error_mm","orientation_error_deg","q_rad","validation_error"])
        for request in record["requests"]["samples"]:
            i=request["index"];row=good.get(i);r=raw.get(i,{})
            writer.writerow([record["source"],i,request["t_s"],r.get("status_code"),
                             row["position_error_m"]*1000 if row else None,
                             float(np.rad2deg(row["orientation_error_rad"])) if row else None,
                             json.dumps(r.get("q_rad")),r.get("validation_error") or ("missing/failed" if not row else "")])
    fig,axes=plt.subplots(2,1,sharex=True,figsize=(8,5))
    rows=result["rows"]
    axes[0].plot([r["t_s"] for r in rows],[1000*r["position_error_m"] for r in rows],".")
    axes[1].plot([r["t_s"] for r in rows],[np.rad2deg(r["orientation_error_rad"]) for r in rows],".")
    axes[0].set_ylabel("Position error (mm)");axes[1].set_ylabel("Orientation error (deg)")
    axes[1].set_xlabel("Task 2 reference time (s)")
    fig.suptitle(f'{record["source"]}: {len(rows)}/{result["requested_count"]} valid reconstructions')
    fig.tight_layout();fig.savefig(output/"errors.png",dpi=160);plt.close(fig)
    return {"source":record["source"],"successful":len(rows),"requested":result["requested_count"],"output":str(output)}
