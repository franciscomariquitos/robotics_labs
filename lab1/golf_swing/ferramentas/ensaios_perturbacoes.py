"""Task 2: perturbar, separadamente, os 39 graus de liberdade do golfista.

Aplica forças/binários físicos durante a descida. Não altera qpos/qvel.
A bola tem mais seis DOF livres, mas não pertence ao robô jogador+taco.
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import argparse, contextlib, io, json, csv
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco
from simular import Simulacao
from protecao_corpo import pares_corpo
from caminhos import DADOS, preparar_outputs


def casos():
    s = Simulacao(visual=False)
    names = ['base_tx', 'base_ty', 'base_tz', 'base_rx', 'base_ry', 'base_rz']
    result = [dict(nome=n, indice=i, amplitude=20.0 if i<3 else 3.0,
                   unidade='N' if i<3 else 'N.m') for i,n in enumerate(names)]
    for j, vi, lim in zip(s.ids, s.vi, s.m.actuator_ctrlrange):
        result.append(dict(nome=s.m.joint(int(j)).name, indice=int(vi),
                           amplitude=float(.05*max(abs(lim))), unidade='N.m'))
    return result


def executar(caso):
    with contextlib.redirect_stdout(io.StringIO()):
        s = Simulacao(visual=False)
        m, d = s.m, s.d
        floor, head = m.geom('chao').id, m.geom('cabeca').id
        clubs = {m.geom(x).id for x in ['cabeca_taco','haste_taco','punho_taco']}
        pairs = {frozenset(x) for x in pares_corpo(m)}
        start = None
        bad = 0
        minheight = 10.0
        maxball = 0.0
        tail = []
        rows = []
        erro = None
        vi = caso['indice'] if caso else 0
        dt = float(m.opt.timestep)
        for i in range(round(8.0/dt)):
            if start is None and s.fase == 'DESCER':
                start = d.time+.15
            u = 0.0
            if caso and start is not None:
                x = (d.time-start)/.25
                if 0 <= x <= 1:
                    # Dois ciclos a 8 Hz com envelope suave, amplitude nominal
                    # de 5% do limite do motor; os apoios livres usam N / N.m.
                    u = caso['amplitude']*np.sin(4*np.pi*x)*np.sin(np.pi*x)**2
            d.qfrc_applied[:] = 0
            d.qfrc_applied[vi] = u
            try:
                s.passo()
            except RuntimeError as exc:
                erro = str(exc)
                break
            minheight = min(minheight, float(d.qpos[2]))
            maxball = max(maxball, float(np.linalg.norm(d.qvel[s.ballv:s.ballv+3])))
            for c in d.contact:
                p = {int(c.geom1), int(c.geom2)}
                if head in p or frozenset(p) in pairs or (floor in p and clubs.intersection(p)):
                    bad += 1
            if i % 20 == 0:
                rows.append(np.r_[d.time, u, d.qpos, d.qvel])
                if d.time >= 7.5:
                    tail.append(float(np.linalg.norm(d.qvel[:3])))
            if not np.isfinite(d.qpos).all() or minheight < .55:
                break
        d.qfrc_applied[:] = 0
        ballv = d.qvel[s.ballv:s.ballv+3]
        avisos = int(sum(w.number for w in d.warning))
        concluiu = s.fase == 'CONCLUIDO'
        seguro = minheight > .75 and bad == 0 and not avisos
        result = dict(
            **(caso or dict(nome='sem_perturbacao',indice=0,amplitude=0,unidade='N')),
            inicio_perturbacao_s=start, duracao_perturbacao_s=.25, frequencia_Hz=8,
            duracao_ensaio_s=float(d.time), impacto_s=s.impacto,
            atingiu_bola=s.impacto is not None, concluiu=concluiu, fase_final=s.fase,
            altura_bacia_min_m=minheight, velocidade_bola_max_m_s=maxball,
            posicao_bola_final_m=d.qpos[s.ballq:s.ballq+3].tolist(),
            velocidade_base_max_ultimos_05s_m_s=max(tail) if tail else None,
            contactos_indesejados=bad, falhas_qp=s.ctrl.failures, avisos_mujoco=avisos, erro=erro,
            seguro=bool(seguro),
            passou=bool(seguro and concluiu and s.impacto is not None and
                        s.ctrl.failures==0 and tail and max(tail)<.08),
        )
    return result, np.asarray(rows)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trabalhadores',type=int,default=1)
    p.add_argument('--articulacao',help='Opcional: um dos nomes da tabela de DOF.')
    args=p.parse_args()
    preparar_outputs()
    selected=casos()
    if args.articulacao:
        selected=[c for c in selected if c['nome']==args.articulacao]
        if not selected:p.error('Articulação desconhecida.')
    ref, base = executar(None)
    results=[]; registos={'sem_perturbacao':base}
    sm=Simulacao(False); m=sm.m
    with ProcessPoolExecutor(max_workers=args.trabalhadores) as pool:
        for r,a in pool.map(executar, selected):
            n=min(len(a),len(base)); dq=np.zeros(m.nv); error=[]
            for aa,bb in zip(a[:n],base[:n]):
                # Diferença geométrica no mesmo instante, sem alinhar fases.
                mujoco.mj_differentiatePos(m,dq,1.,bb[2:2+m.nq],aa[2:2+m.nq])
                error.append(dq[r['indice']])
            r['desvio_max_dof_vs_nominal']=float(np.max(abs(np.asarray(error))))
            r['unidade_desvio']='m' if r['indice']<3 else 'rad'
            results.append(r);registos[r['nome']]=a
            (DADOS/"perturbacoes_em_curso.json").write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding="utf-8")
            print(r['nome'], 'PASSOU' if r['passou'] else 'LIMITACAO',
                  'bola',round(r['velocidade_bola_max_m_s'],2),'QP',r['falhas_qp'],flush=True)
    name='perturbacoes_'+args.articulacao if args.articulacao else 'perturbacoes_dof'
    report=dict(mujoco=mujoco.__version__,graus_liberdade_golfista=39,
                graus_liberdade_bola=6,criterio='Contacto real; fase concluída em 8 s; sem contactos indesejados, avisos ou falhas QP; altura bacia >0,75 m; velocidade base <0,08 m/s nos últimos 0,5 s.',
                metodo='Um DOF de cada vez, na descida. Força generalizada externa; dois ciclos a 8 Hz em 0,25 s, janela sin². Não demonstra robustez a perturbações simultâneas ou maiores.',
                referencia=ref,ensaios=results,passaram=sum(r['passou'] for r in results),total=len(results))
    (DADOS/(name+'.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    np.savez_compressed(DADOS/(name+'.npz'),**registos,nq=m.nq,nv=m.nv,
                        colunas=np.array(['tempo_s','perturbacao','qpos...','qvel...']))
    fields=[x for x in results[0] if x!='posicao_bola_final_m']
    with (DADOS/(name+'.csv')).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(results)
    (DADOS/"perturbacoes_em_curso.json").unlink(missing_ok=True)
    print(f"Concluídos {len(results)} ensaios: {report['passaram']} passaram; todas as limitações ficaram registadas.")


if __name__=='__main__':main()
