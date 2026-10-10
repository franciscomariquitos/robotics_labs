"""Compara o choque normal com os motores mantidos no comando pré-contacto.

É uma bifurcação curta de diagnóstico (30 ms), iniciada no mesmo estado.
Não modifica o controlador nem o resultado do swing principal.
"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import copy,json
import numpy as np,mujoco
from simular import Simulacao
from caminhos import DADOS,preparar_outputs


def main():
    preparar_outputs();s=Simulacao(False);m,d=s.m,s.d
    J=np.zeros((3,m.nv));rows=[];fixed=None;t0=None
    for _ in range(12000):
        mujoco.mj_step1(m,d)
        mujoco.mj_jac(m,d,J,None,d.geom('cabeca_taco').xpos,s.club)
        v=float(np.linalg.norm(J@d.qvel));t=d.time
        hit=any({c.geom1,c.geom2}=={s.clubgeom,s.ballgeom} for c in d.contact)
        if hit and fixed is None:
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
    r=dict(metodo=__doc__,impacto_s=t0,
           velocidade_antes_m_s=float(a[0,2]),
           minima_normal_primeiros_4ms_m_s=float(critical[:,2].min()),
           minima_comando_constante_primeiros_4ms_m_s=float(critical[:,3].min()),
           diferenca_max_velocidade_primeiros_4ms_m_s=float(np.max(abs(critical[:,2]-critical[:,3]))),
           interpretacao='A perda no choque persiste com o comando dos motores congelado. A diferença entre as curvas mede o efeito da atualização do comando neste intervalo, incluindo a resposta às restrições.')
    np.savetxt(DADOS/'diagnostico_impacto.csv',a,delimiter=',',header='tempo_s,tempo_apos_contacto_s,velocidade_normal_m_s,velocidade_comando_constante_m_s,alteracao_comando_Nm',comments='')
    (DADOS/'diagnostico_impacto.json').write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(r,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
