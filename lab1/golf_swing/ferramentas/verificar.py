"""Mede a dinâmica real; não escreve posições nem velocidades da simulação."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import os
os.environ["OPENBLAS_NUM_THREADS"] = os.environ.get("GOLF_BLAS_THREADS", "1")
import argparse, json, time, copy
from simular import Simulacao
from pathlib import Path
import numpy as np
import mujoco
from arco_taco import pares_corpo
from dados import DADOS, ficheiro_dados, preparar_outputs
from dados import Telemetria, COLUNAS, avaliar_impacto
P = Path(__file__).resolve().parents[1]

# Executa o swing e valida o resultado a partir das medições do MuJoCo.
# O desvio desloca a bola em X; fator_velocidade altera a rapidez pretendida.

def verificar(
    segundos=15.0,
    visual=False,
    desvio=0.0,
    prefixo="verificacao",
    fator_velocidade=1.0,
):
    s = Simulacao(
        visual=visual, bola_dx=desvio, fator_velocidade=fator_velocidade
    )
    m, d = s.m, s.d
    floor = m.geom("chao").id
    head = m.geom("cabeca").id
    left = m.geom("sola_esq").id
    right = {m.geom("sola_dir").id, m.geom("sola_dir_traseira").id}

    # Guardar estados completos para reprodução e gráficos, além das
    # medições específicas de cinemática, equilíbrio e contactos.
    rows = []
    metrics = []
    cinematica = []
    telemetria = Telemetria(s)
    fases = ["ESTABILIZAR", "SUBIR", "DESCER", "ACOMPANHAR", "FINALIZAR", "CONCLUIDO"]
    contacto_fisico_s = None
    minsole = 10.0
    minhead = 10.0
    external_forces = False
    limit_violation = 0.0
    shaft = m.geom("haste_taco").id
    clubgeoms = {s.clubgeom, shaft, m.geom("punho_taco").id}

    # MuJoCo pode trocar a ordem dos geoms ao compilar. Procurar nos dois
    # lados evita ignorar silenciosamente os contactos cabeça–membros.
    headpairs = list(
        {
            (
                int(m.pair_geom2[k])
                if int(m.pair_geom1[k]) == head
                else int(m.pair_geom1[k])
            )
            for k in range(m.npair)
            if head in (int(m.pair_geom1[k]), int(m.pair_geom2[k]))
        }
        | clubgeoms
    )
    bodypairs = pares_corpo(m)
    bodysets = {frozenset(pair) for pair in bodypairs}
    bodyminimum = {pair: float("inf") for pair in bodypairs}
    bodytouch = 0
    anatomy = []
    bracos = []
    elbow_top = None
    minroot = 10.0
    maxweld = 0.0
    hits = 0
    ground = 0
    headtouch = 0
    impulse = 0.0
    maxball = 0.0
    ball_at_peak = np.zeros(3)
    maxcontrol = 0.0
    force = np.zeros(6)
    impact_velocity = None
    J = np.zeros((3, m.nv))
    start = time.perf_counter()
    previous = ""
    count = int(round(segundos / m.opt.timestep))
    warn0 = sum(w.number for w in d.warning)

    # Separar a preparação do estado (mj_step1) da integração posterior
    # para medir a velocidade imediatamente antes de cada passo físico.
    for i in range(count):

        # Medições e controlador usam o mesmo estado, antes da integração.
        mujoco.mj_step1(m, d)
        mujoco.mj_jac(m, d, J, None, d.geom("cabeca_taco").xpos, s.club)
        tipvelocity = J @ d.qvel

        # Alta resolução durante o gesto; 100 Hz no repouso prolongado.
        # Os tempos explícitos permitem integrar mesmo com intervalo variável.
        telemetria.antes(tipvelocity, fases.index(s.fase), d.time < 8 or i % 20 == 0)

        # Medir ANTES de integrar evita confundir a perda de velocidade
        # causada pelo choque com uma travagem anterior ao impacto.
        cinematica.append(
            [
                d.time,
                float(np.linalg.norm(tipvelocity)),
                float(
                    np.linalg.norm(
                        d.geom("cabeca_taco").xpos - d.geom("tronco_geom").xpos
                    )
                ),
                float(d.geom("cabeca_taco").xpos[2]),
                fases.index(s.fase),
            ]
        )
        s.passo(estado_preparado=True)

        # Caracterizar a posição do cotovelo direito no referencial do tronco,
        # sem a confundir com a orientação global do golfista.
        if s.fase == "SUBIR":
            relative = d.body("tronco").xmat.reshape(3, 3).T @ (
                d.body("cotovelo_body_dir").xpos - d.body("braco_dir").xpos
            )
            elbow_top = {
                "flexao_graus": float(np.rad2deg(d.joint("cotovelo_dir").qpos[0])),
                "altura_relativa_ombro_m": float(relative[2]),
                "altura_abaixo_pega_m": float(
                    d.body("taco").xpos[2] - d.body("cotovelo_body_dir").xpos[2]
                ),
                "afastamento_lateral_m": float(-relative[1]),
                "abducao_graus": float(
                    np.rad2deg(np.arcsin(np.clip(-relative[1] / 0.35, -1, 1)))
                ),
            }

        # Confirmar que o ensaio nominal não recebeu forças externas impostas
        # através de qfrc_applied ou xfrc_applied.
        external_forces |= bool(np.any(d.qfrc_applied) or np.any(d.xfrc_applied))
        q = d.qpos[s.qi]
        ranges = m.jnt_range[s.ids]

        # Guardar o maior excesso relativamente aos limites definidos no XML,
        # considerando ambos os extremos de cada articulação.
        limit_violation = max(
            limit_violation,
            float(np.max(ranges[:, 0] - q)),
            float(np.max(q - ranges[:, 1])),
        )
        minroot = min(minroot, float(d.qpos[2]))
        ball_speed = float(np.linalg.norm(d.qvel[s.ballv : s.ballv + 3]))
        if ball_speed > maxball:
            maxball = ball_speed
            ball_at_peak = d.qvel[s.ballv : s.ballv + 3].copy()

        # Estimar a menor altura da caixa do taco a partir da sua orientação
        # e sem depender apenas da posição do seu centro.
        g = d.geom("cabeca_taco")
        sole = g.xpos[2] - abs(g.xmat.reshape(3, 3)[2]) @ m.geom_size[s.clubgeom]
        minsole = min(minsole, float(sole))
        totalL = 0.0
        totalR = 0.0
        strike = 0.0
        forca_bola = np.zeros(3)
        forca_chao_bola = np.zeros(3)
        penetracao = 0.0

        # Analisar os contactos resolvidos pelo MuJoCo: impacto taco–bola,
        # apoio da bola e dos pés, e eventuais contactos indesejados.
        for k, c in enumerate(d.contact):
            pair = {int(c.geom1), int(c.geom2)}
            if pair == {s.clubgeom, s.ballgeom}:
                hits += 1
                mujoco.mj_contactForce(m, d, k, force)
                strike += float(force[0])

                # Converter a força do referencial local de contacto para o global;
                # o sinal depende da posição da bola no par geom1/geom2.
                mundial = c.frame.reshape(3, 3).T @ force[:3]
                forca_bola += mundial if c.geom2 == s.ballgeom else -mundial
                penetracao = max(penetracao, -float(c.dist))
                impulse += float(force[0]) * m.opt.timestep
                if impact_velocity is None:
                    impact_velocity = tipvelocity.tolist()
                    contacto_fisico_s = d.time - m.opt.timestep
            if floor in pair and bool(pair.intersection(clubgeoms)):
                ground += 1
            if head in pair:
                headtouch += 1
            if frozenset(pair) in bodysets:
                bodytouch += 1

            # Somar as reações normais de apoio para quantificar a
            # transferência de peso entre os pés.
            if floor in pair:
                mujoco.mj_contactForce(m, d, k, force)
                if s.ballgeom in pair:
                    mundial = c.frame.reshape(3, 3).T @ force[:3]
                    forca_chao_bola += mundial if c.geom2 == s.ballgeom else -mundial
                if left in pair:
                    totalL += force[0]
                if right.intersection(pair):
                    totalR += force[0]
        telemetria.depois(strike, forca_bola, forca_chao_bola, totalL, totalR, penetracao)

        # Medir o erro geométrico das igualdades (pega bilateral),
        # que devem manter as mãos ligadas ao taco.
        eq = np.asarray(d.efc_type) == 0
        if np.any(eq):
            maxweld = max(maxweld, float(np.linalg.norm(d.efc_pos[eq][:3])))

        # Registar a maior fração do limite de comando utilizada
        # por qualquer motor ao longo do ensaio.
        maxcontrol = max(
            maxcontrol,
            float(
                np.max(
                    abs(d.ctrl)
                    / np.maximum(
                        abs(m.actuator_ctrlrange[:, 0]), abs(m.actuator_ctrlrange[:, 1])
                    )
                )
            ),
        )

        # Verificação geométrica a 250 Hz e contagem de contactos a 2000 Hz.
        # Inclui braço, cotovelo, antebraço e mão, em ambos os lados.
        if i % 8 == 0:
            for gid in headpairs:
                minhead = min(
                    minhead, float(mujoco.mj_geomDistance(m, d, head, gid, 0.5, None))
                )
            distances = []
            for pair in bodypairs:
                dist = float(mujoco.mj_geomDistance(m, d, *pair, 0.5, None))
                bodyminimum[pair] = min(bodyminimum[pair], dist)
                distances.append(dist)
            anatomy.append([d.time, *distances])

        # Amostragem reduzida dos estados e ângulos articulares,
        # sem alterar a integração física feita a cada passo.
        if i % 20 == 0:
            rows.append(np.r_[d.time, d.qpos, d.qvel, d.ctrl])
            bracos.append([
                d.time, fases.index(s.fase),
                float(np.rad2deg(d.joint("cotovelo_esq").qpos[0])),
                float(np.rad2deg(d.joint("cotovelo_dir").qpos[0])),
            ])
            yaws = [
                np.rad2deg(np.arctan2(d.body(n).xmat[3], d.body(n).xmat[0]))
                for n in ["pelvis", "tronco", "pe_esq", "pe_dir"]
            ]
            metrics.append(
                [
                    d.time,
                    *g.xpos,
                    *tipvelocity,
                    sole,
                    totalL,
                    totalR,
                    *yaws,
                    *d.qpos[:3],
                    float(np.linalg.norm(d.qvel[:3])),
                    float(np.linalg.norm(d.qvel[s.vi])),
                    *d.qvel[s.ballv : s.ballv + 3],
                ]
            )
        if s.fase != previous:
            print("fase", s.fase, "t", round(d.time, 3), flush=True)
            previous = s.fase
        if not np.isfinite(d.qpos).all() or minroot < 0.55:
            break

    # Resumir as séries temporais e calcular as métricas finais,
    # incluindo a estabilidade da base nos últimos dois segundos.
    a = np.array(metrics)
    tail = a[a[:, 0] > d.time - 2]
    result = {
        "mujoco": mujoco.__version__,
        "segundos_simulados": float(d.time),
        "segundos_calculo": time.perf_counter() - start,
        "visual": visual,
        "desvio_bola_m": desvio,
        "fase": s.fase,
        "eventos": s.eventos,
        "impacto_s": s.impacto,
        "primeiro_contacto_fisico_s": contacto_fisico_s,
        "velocidade_bola_max_m_s": maxball,
        "velocidade_bola_no_pico_xyz_m_s": ball_at_peak.tolist(),
        "desvio_direcao_bola_graus": float(
            np.rad2deg(np.arctan2(ball_at_peak[0], ball_at_peak[1]))
        ),
        "velocidade_taco_contacto_m_s": impact_velocity,
        "contactos_taco_bola": hits,
        "impulso_normal_bola_Ns": impulse,
        "contactos_taco_chao": ground,
        "folga_taco_chao_min_m": minsole,
        "contactos_cabeca": headtouch,
        "erro_pega_max_m": maxweld,
        "altura_bacia_min_m": minroot,
        "fracao_limite_motor_max": maxcontrol,
        "avisos_mujoco": int(sum(w.number for w in d.warning) - warn0),
        "falhas_qp": s.ctrl.failures,
        "velocidade_base_final_m_s": float(np.linalg.norm(d.qvel[:3])),
        "velocidade_base_max_ultimos_2s": float(tail[:, 17].max()),
        "yaw_final_graus": dict(
            zip(["bacia", "tronco", "pe_esq", "pe_dir"], map(float, a[-1, 10:14]))
        ),
        "forca_media_ultimos_2s_N": {
            "esquerda": float(tail[:, 8].mean()),
            "direita": float(tail[:, 9].mean()),
        },
        "posicao_bola_final_m": d.qpos[s.ballq : s.ballq + 3].tolist(),
    }
    result["folga_cabeca_min_m"] = minhead
    result["contactos_bracos_corpo"] = bodytouch
    result["folga_bracos_corpo_min_m"] = min(bodyminimum.values())
    result["folgas_corpo_por_par_m"] = {
        m.geom(a).name + "/" + m.geom(b).name: dist
        for (a, b), dist in bodyminimum.items()
    }
    result["cotovelo_direito_topo"] = elbow_top
    a_bracos = np.array(bracos)
    descida = a_bracos[a_bracos[:, 1] == fases.index("DESCER")]
    result["flexao_esquerda_25_descida_graus"] = None
    result["tempo_ate_flexao_esquerda_60_graus_s"] = None
    if len(descida):
        t_quarto = descida[0, 0] + 0.25 * (descida[-1, 0] - descida[0, 0])
        result["flexao_esquerda_25_descida_graus"] = float(
            descida[np.argmin(abs(descida[:, 0] - t_quarto)), 2]
        )
        dobrado = descida[descida[:, 2] >= 60]
        if len(dobrado):
            result["tempo_ate_flexao_esquerda_60_graus_s"] = float(
                dobrado[0, 0] - descida[0, 0]
            )

    # Validar a geometria dos cotovelos no topo e no início da descida,
    # com limites quantitativos para a flexão e posição do braço direito.
    result["cotovelos_corrigidos"] = bool(
        elbow_top is not None
        and elbow_top["flexao_graus"] > 95
        and elbow_top["altura_relativa_ombro_m"] < -0.06
        and elbow_top["altura_abaixo_pega_m"] > 0.06
        and result["flexao_esquerda_25_descida_graus"] is not None
        and result["flexao_esquerda_25_descida_graus"] > 55
    )
    result["intervalo_medicao_folgas_s"] = 8 * m.opt.timestep
    result["forcas_externas_aplicadas"] = external_forces
    result["excesso_limite_articular_graus"] = float(
        np.rad2deg(max(0.0, limit_violation))
    )

    # Estimar a distribuição média das forças verticais de apoio
    # nos últimos dois segundos da simulação.
    result["apoio_esquerdo_percentagem"] = (
        100
        * result["forca_media_ultimos_2s_N"]["esquerda"]
        / max(1e-6, sum(result["forca_media_ultimos_2s_N"].values()))
    )
    result["altura_calcanhar_direito_m"] = float(
        (
            d.body("pe_dir").xpos
            + d.body("pe_dir").xmat.reshape(3, 3) @ np.array([-0.095, 0, -0.09])
        )[2]
    )
    result["altura_pega_relativa_cabeca_m"] = float(
        d.body("taco").xpos[2] - d.geom("cabeca").xpos[2]
    )
    result["articulacoes_finais_graus"] = {
        name: float(np.rad2deg(d.joint(name).qpos[0]))
        for name in [
            "joelho_esq",
            "joelho_dir",
            "cotovelo_esq",
            "cotovelo_dir",
            "dedos_dir_pitch",
        ]
    }
    from dados import avaliar_swing

    # Avaliar a progressão da rapidez e a estabilidade do raio com dados
    # medidos, não apenas com os objetivos pedidos ao controlador.
    result.update(avaliar_swing(np.array(cinematica), contacto_fisico_s, s.raio_saida))
    result.update(avaliar_impacto(cinematica, telemetria.rows, contacto_fisico_s, m.opt.timestep))

    # Aprovar apenas se todos os critérios forem cumpridos: impacto,
    # trajetória, equilíbrio, folgas, limites e ausência de falhas.
    result["aprovado"] = bool(
        result["cotovelos_corrigidos"]
        and result["descida_progressiva"]
        and result["raio_saida_estavel"]
        and not external_forces
        and limit_violation < np.deg2rad(2)
        and minhead > 0.005
        and s.fase == "CONCLUIDO"
        and d.time >= 12
        and hits > 0
        and maxball > 6.0
        and abs(result["desvio_direcao_bola_graus"]) < 15
        and ground == 0
        and headtouch == 0
        and bodytouch == 0
        and min(bodyminimum.values()) > 0.005
        and minroot > 0.75
        and result["altura_pega_relativa_cabeca_m"] > -0.12
        and result["altura_calcanhar_direito_m"] > 0.03
        and result["velocidade_base_max_ultimos_2s"] < 0.06
        and maxweld < 0.015
        and not result["avisos_mujoco"]
        and not result["falhas_qp"]
    )

    # Guardar no NPZ as séries numéricas completas para gráficos e
    # análises; o JSON seguinte contém o resumo legível do ensaio.
    np.savez_compressed(
        ficheiro_dados(prefixo + ".npz"),
        telemetria=np.asarray(telemetria.rows),
        colunas_telemetria=np.array(COLUNAS),
        nomes_articulacoes=np.array([m.joint(int(j)).name for j in s.ids]),
        indices_qpos=s.qi,
        indices_qvel=s.vi,
        limites_motores=m.actuator_ctrlrange.copy(),
        amostras=np.array(rows),
        bracos=a_bracos,
        colunas_bracos=np.array([
            "tempo_s", "fase", "flexao_esquerda_graus", "flexao_direita_graus"
        ]),
        metricas=a,
        cinematica=np.array(cinematica),
        colunas_cinematica=np.array(
            [
                "tempo_s",
                "velocidade_taco_m_s",
                "distancia_peito_m",
                "altura_taco_m",
                "fase",
            ]
        ),
        fases_cinematica=np.array(fases),
        anatomia=np.array(anatomy),
        pares_anatomia=np.array(
            [m.geom(a).name + "/" + m.geom(b).name for a, b in bodypairs]
        ),
        nq=m.nq,
        nv=m.nv,
        nu=m.nu,
    )
    ficheiro_dados(prefixo + ".json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return result

# Testes auxiliares anteriormente distribuídos por três scripts

# Executar com --integridade, --diagnostico-impacto ou --calibrar-contacto.
# Estes testes são independentes de verificar() e não modificam o swing nominal.
# Verifica compatibilidade física e reinício determinístico; não requer janela.

def testar_integridade():
    """Verifica compatibilidade física e reinício determinístico; não requer janela."""

    # Um único ficheiro XML contém tanto colisores como malhas MakeHuman.
    s = Simulacao(visual=False)
    visual = Simulacao(visual=True)
    assert s.m.nq == visual.m.nq and s.m.nv == visual.m.nv
    assert np.array_equal(s.m.body_mass, visual.m.body_mass)
    assert np.array_equal(s.m.jnt_axis, visual.m.jnt_axis)
    assert np.array_equal(s.m.actuator_ctrlrange, visual.m.actuator_ctrlrange)
    assert s.m.nskin >= 1, "Malhas MakeHuman não encontradas."
    assert np.any(s.m.geom_group == 3), "Corpos físicos do grupo 3 não encontrados."
    from aux import aplicar_modo
    opt = mujoco.MjvOption()
    aplicar_modo(opt, True)
    assert opt.geomgroup[3] == 0 and opt.geomgroup[2] == 1
    assert opt.flags[mujoco.mjtVisFlag.mjVIS_SKIN] == 1
    aplicar_modo(opt, False)
    assert opt.geomgroup[3] == 1 and opt.geomgroup[2] == 0
    assert opt.flags[mujoco.mjtVisFlag.mjVIS_SKIN] == 0
    for pair in pares_corpo(s.m):
        nomes = frozenset(s.m.geom(gid).name for gid in pair)
        assert nomes in {
            frozenset((s.m.geom(int(s.m.pair_geom1[i])).name,
                       s.m.geom(int(s.m.pair_geom2[i])).name))
            for i in range(s.m.npair)
        }, nomes

    # Todos os vértices visuais devem ter pesos finitos e normalizados.
    for skin in range(visual.m.nskin):
        total = np.zeros(visual.m.skin_vertnum[skin])
        start = visual.m.skin_boneadr[skin]
        for bone in range(start, start + visual.m.skin_bonenum[skin]):
            off = visual.m.skin_bonevertadr[bone]
            end = off + visual.m.skin_bonevertnum[bone]
            ids = visual.m.skin_bonevertid[off:end]
            weights = visual.m.skin_bonevertweight[off:end]
            assert np.all(np.isfinite(weights)) and np.all(weights >= 0)
            np.add.at(total, ids, weights)
        assert np.allclose(total, 1, rtol=0, atol=2e-6), skin

    # Percorrer o impacto, a troca do ponto de controlo e a finalização.
    # O reinício deve limpar o campo do arco, o raio capturado e os Jacobianos.
    initial = s.d.qpos.copy()
    percurso = []
    for i in range(12000):
        s.passo()
        if i % 20 == 19:
            percurso.append(s.d.qpos.copy())
    first = s.d.qpos.copy()
    s.reiniciar()
    assert np.array_equal(initial, s.d.qpos)
    assert s.d.time == 0 and s.count == 0 and not s.eventos
    for i in range(12000):
        s.passo()
        if i % 20 == 19:

            # Recalcular o estado como faz a sincronização da janela não
            # deve mudar o swing. O controlo prepara sempre o passo atual.
            mujoco.mj_forward(s.m, s.d)
            assert np.allclose(percurso[i // 20], s.d.qpos, rtol=0, atol=1e-10)
    assert np.allclose(first, s.d.qpos, rtol=0, atol=1e-10)
    assert not np.any(s.d.qfrc_applied) and not np.any(s.d.xfrc_applied)
    print(
        "APROVADO: XML único, grupos de desenho, skins, reinício e sincronização durante 6 s."
    )

def diagnosticar_impacto():
    """Compara o choque normal com os motores mantidos no comando pré-contacto.
    """
    preparar_outputs();s=Simulacao(False);m,d=s.m,s.d
    J=np.zeros((3,m.nv));rows=[];fixed=None;t0=None
    for _ in range(12000):
        mujoco.mj_step1(m,d)
        mujoco.mj_jac(m,d,J,None,d.geom('cabeca_taco').xpos,s.club)
        v=float(np.linalg.norm(J@d.qvel));t=d.time
        hit=any({c.geom1,c.geom2}=={s.clubgeom,s.ballgeom} for c in d.contact)
        if hit and fixed is None:

            # Criar um segundo estado no instante do primeiro contacto,
            # para comparar o controlo normal com um comando de motores constante.
            fixed=copy.copy(d);ctrl=d.ctrl.copy();t0=d.time
        s.passo(estado_preparado=True)
        if fixed is not None:
            mujoco.mj_step1(m,fixed)
            mujoco.mj_jac(m,fixed,J,None,fixed.geom('cabeca_taco').xpos,s.club)
            vf=float(np.linalg.norm(J@fixed.qvel))
            rows.append([t,t-t0,v,vf,float(np.linalg.norm(d.ctrl-ctrl))])
            fixed.ctrl[:]=ctrl;mujoco.mj_step2(m,fixed)
            if t>=t0+.03:break
    if not rows:raise RuntimeError('Não ocorreu contacto no ensaio de diagnóstico.')
    a=np.asarray(rows);critical=a[a[:,1]<=.004+1e-10]
    r=dict(metodo=diagnosticar_impacto.__doc__.strip(),impacto_s=t0,
           velocidade_antes_m_s=float(a[0,2]),
           minima_normal_primeiros_4ms_m_s=float(critical[:,2].min()),
           minima_comando_constante_primeiros_4ms_m_s=float(critical[:,3].min()),
           diferenca_max_velocidade_primeiros_4ms_m_s=float(np.max(abs(critical[:,2]-critical[:,3]))),
           interpretacao='A perda no choque persiste com o comando dos motores congelado. A diferença entre as curvas mede o efeito da atualização do comando neste intervalo, incluindo a resposta às restrições.')
    np.savetxt(DADOS/'diagnostico_impacto.csv',a,delimiter=',',header='tempo_s,tempo_apos_contacto_s,velocidade_normal_m_s,velocidade_comando_constante_m_s,alteracao_comando_Nm',comments='')
    (DADOS/'diagnostico_impacto.json').write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(r,ensure_ascii=False,indent=2))


def ensaio_contacto_isolado(solref):
    """Ensaio isolado de restituição; não representa o swing nem altera o seu estado."""

    # Dois corpos livres, impacto normal centrado
    xml = f'''<mujoco><option timestep=".0005" gravity="0 0 0" integrator="implicitfast"/>

    <worldbody><body><freejoint/><geom name="face" type="box" size=".014 .055 .016" mass=".35"/></body>

    <body pos=".06535 0 0"><freejoint/><geom name="bola" type="sphere" size=".02135" mass=".0459"/></body></worldbody>

    <contact><pair geom1="face" geom2="bola" condim="3" friction=".25 .25 .001 .0001 .0001"

    solref="{solref}" solimp=".95 .99 .001"/></contact></mujoco>'''
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    d.qvel[0] = 8.0  # Condição inicial deste ensaio, não um impulso no golfista.
    for _ in range(600):
        mujoco.mj_step(m, d)
    v1, v2 = float(d.qvel[0]), float(d.qvel[6])
    return {"solref": solref, "restituicao": (v2-v1)/8,
            "velocidade_bola_m_s": v2, "velocidade_taco_m_s": v1,
            "fracao_energia_cinetica_final": (.35*v1*v1+.0459*v2*v2)/(.35*64)}

# Comparar dois parâmetros de contacto num choque isolado,
# sem introduzir alterações no modelo principal.

def calibrar_contacto():
    result = {"timestep_s": .0005, "original": ensaio_contacto_isolado(".002 .6"),
              "corrigido": ensaio_contacto_isolado("-1000000 -200")}
    assert 0 < result["corrigido"]["restituicao"] < 1
    assert result["corrigido"]["fracao_energia_cinetica_final"] <= 1.001
    output = json.dumps(result, indent=2, ensure_ascii=False)
    ficheiro_dados("calibracao.json").write_text(output, encoding="utf-8")
    print(output)

# Escolher entre a validação completa e os diagnósticos opcionais.
# O código de saída indica se o ensaio principal foi aprovado.

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--segundos", type=float, default=15.0)
    p.add_argument("--fator-velocidade", type=float, default=1.0)
    p.add_argument("--visual", action="store_true")
    p.add_argument("--desvio", type=float, default=0.0)
    p.add_argument("--saida", default="verificacao")

    # Modos opcionais: os ensaios originais continuam acessíveis pelo mesmo script.
    modos = p.add_mutually_exclusive_group()
    modos.add_argument("--integridade", action="store_true",
                       help="Verificar o XML, skins e reinício determinístico.")
    modos.add_argument("--diagnostico-impacto", action="store_true",
                       help="Comparar o impacto normal com comandos de motor constantes.")
    modos.add_argument("--calibrar-contacto", action="store_true",
                       help="Executar o ensaio isolado de restituição.")
    a = p.parse_args()
    if a.integridade:
        testar_integridade()
        raise SystemExit(0)
    if a.diagnostico_impacto:
        diagnosticar_impacto()
        raise SystemExit(0)
    if a.calibrar_contacto:
        calibrar_contacto()
        raise SystemExit(0)
    if not np.isfinite(a.fator_velocidade) or a.fator_velocidade <= 0:
        p.error("--fator-velocidade tem de ser positivo e finito.")
    resultado = verificar(
        segundos=a.segundos, visual=a.visual, desvio=a.desvio,
        prefixo=a.saida, fator_velocidade=a.fator_velocidade,
    )
    raise SystemExit(0 if resultado["aprovado"] else 1)
