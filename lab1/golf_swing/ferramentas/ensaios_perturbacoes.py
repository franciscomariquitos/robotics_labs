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
from arco_taco import pares_corpo
from dados import DADOS, GRAFICOS, preparar_outputs


def preparar_matplotlib_3d():
    """Evita misturar o Matplotlib do utilizador com mplot3d do Ubuntu.

    Não instala, apaga ou substitui pacotes; corrige apenas o caminho
    de pesquisa dos módulos durante a execução deste processo Python.
    """
    import site
    import mpl_toolkits
    caminho = Path(site.getusersitepackages()) / 'mpl_toolkits'
    if (caminho / 'mplot3d' / 'axes3d.py').is_file():
        anterior = list(mpl_toolkits.__path__)
        mpl_toolkits.__path__ = [str(caminho)] + [
            p for p in anterior if p != str(caminho)
        ]


preparar_matplotlib_3d()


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






def gerar_trajetorias_3d(relatorio, registos, pasta, interativo=False,
                          selecionados=None):
    """Gera dois PNG 3D independentes, a partir dos estados reais do NPZ.

    Com interativo=True, permite rodar, ampliar e guardar a perspetiva com
    a tecla S (ou com o botão Guardar da barra do Matplotlib).
    A rotina não executa, altera ou substitui os ensaios físicos.
    """
    preparar_matplotlib_3d()
    import matplotlib
    if interativo:
        # WSLg/X11 e Tkinter são necessários para abrir janelas interativas.
        try:
            matplotlib.use('TkAgg', force=True)
        except (ImportError, ValueError) as exc:
            raise RuntimeError(
                'O backend TkAgg não está disponível. Verifica python3-tk '
                'e a existência de um servidor gráfico WSLg/X11.'
            ) from exc
    else:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    pasta.mkdir(parents=True, exist_ok=True)
    casos_padrao = [
        'sem_perturbacao',
        'anca_dir_pitch',
        'tornozelo_dir_pitch',
        'anca_dir_yaw',
        'joelho_esq',
    ]
    nomes = casos_padrao if selecionados is None else selecionados
    nomes = list(dict.fromkeys(nomes))
    desconhecidos = [nome for nome in nomes if nome not in registos]
    if desconhecidos:
        raise ValueError('Ensaios não encontrados no NPZ: ' + ', '.join(desconhecidos))
    if len(nomes) < 2:
        raise ValueError('É necessário comparar pelo menos dois ensaios.')

    # Rótulos em inglês, adequados ao relatório. Casos extra têm rótulo legível.
    rotulos = {
        'sem_perturbacao': 'Nominal',
        'anca_dir_pitch': 'Right hip pitch',
        'tornozelo_dir_pitch': 'Right ankle pitch',
        'anca_dir_yaw': 'Right hip yaw (QP limitation)',
        'joelho_esq': 'Left knee',
        'anca_dir_roll': 'Right hip roll',
        'ombro_esq_pitch': 'Left shoulder pitch',
        'joelho_dir': 'Right knee',
        'tornozelo_dir_roll': 'Right ankle roll',
    }
    resultados = {r['nome']: r for r in relatorio['ensaios']}
    resultados['sem_perturbacao'] = relatorio['referencia']
    s = Simulacao(visual=False)
    m, d = s.m, s.d
    nq, nv = int(relatorio['nq']), int(relatorio['nv'])
    if (m.nq, m.nv) != (nq, nv):
        raise RuntimeError('Modelo MuJoCo diferente do NPZ utilizado.')

    gid = int(m.geom('cabeca_taco').id)
    jacp = np.zeros((3, nv))
    jacr = np.zeros((3, nv))
    cores = plt.rcParams['axes.prop_cycle'].by_key()['color']
    trajetorias_taco = []
    trajetorias_bola = []
    legendas_taco = []
    legendas_bola = []
    marcadores_taco = []
    marcadores_bola = []

    for numero, nome in enumerate(nomes):
        resultado = resultados[nome]
        impacto = resultado['impacto_s']
        if impacto is None:
            print('Sem contacto, trajetória omitida:', nome, flush=True)
            continue
        amostras = registos[nome]
        tempos = amostras[:, 0]
        cor = cores[numero % len(cores)]
        rotulo = rotulos.get(nome, nome.replace('_', ' '))

        # Taco: do downswing à parte inicial do follow-through.
        seletor = (tempos >= 1.60) & (tempos <= impacto + .45)
        amostras_taco = amostras[seletor]
        if len(amostras_taco) < 3:
            continue
        pos_taco = np.empty((len(amostras_taco), 3))
        speed_taco = np.empty(len(amostras_taco))
        for j, linha in enumerate(amostras_taco):
            d.time = float(linha[0])
            d.qpos[:] = linha[2:2+nq]
            d.qvel[:] = linha[2+nq:2+nq+nv]
            mujoco.mj_forward(m, d)  # Só cinemática; NÃO integra a dinâmica.
            pos_taco[j] = d.geom_xpos[gid].copy()
            mujoco.mj_jacGeom(m, d, jacp, jacr, gid)
            speed_taco[j] = np.linalg.norm(jacp @ d.qvel)
        i_pre = np.flatnonzero(amostras_taco[:, 0] < impacto)
        i_pre = int(i_pre[-1]) if len(i_pre) else 0
        trajetorias_taco.append((pos_taco, cor, rotulo))
        marcadores_taco.append((pos_taco[i_pre], cor))
        legendas_taco.append(Line2D(
            [0], [0], color=cor, lw=2.0, marker='o', markersize=4,
            label=f'{rotulo}: {speed_taco[i_pre]:.2f} m/s'
        ))

        # Bola: posições reais, do impacto de cada caso até +0,90 s.
        seletor_bola = (tempos >= impacto) & (tempos <= impacto + .90)
        bola = amostras[seletor_bola, 2+s.ballq:2+s.ballq+3]
        if len(bola) >= 3:
            trajetorias_bola.append((bola, cor, rotulo))
            marcadores_bola.append((bola[0], cor))
            legendas_bola.append(Line2D(
                [0], [0], color=cor, lw=2.0, marker='o', markersize=4,
                label=f'{rotulo}: {resultado["velocidade_bola_max_m_s"]:.2f} m/s'
            ))

    if len(trajetorias_taco) < 2 or len(trajetorias_bola) < 2:
        raise RuntimeError('O NPZ não contém trajetórias suficientes para comparar.')

    def criar_figura(titulo, trajetorias, marcadores, legendas, destino,
                     elevacao, azimute, vista_bola=False):
        fig = plt.figure(figsize=(10.0, 7.7))
        ax = fig.add_subplot(111, projection='3d')
        for pontos, cor, _ in trajetorias:
            ax.plot(pontos[:, 0], pontos[:, 1], pontos[:, 2],
                    color=cor, lw=2.1, alpha=.95)
        for ponto, cor in marcadores:
            ax.scatter(*ponto, color=cor, s=28, depthshade=False)

        todos = np.vstack([p for p, _, _ in trajetorias])
        menor, maior = todos.min(axis=0), todos.max(axis=0)
        extensão = np.maximum(maior-menor, 1e-4)
        margem = np.maximum(.06*extensão, [.015,.015,.003])
        ax.set(xlim=(menor[0]-margem[0], maior[0]+margem[0]),
               ylim=(menor[1]-margem[1], maior[1]+margem[1]),
               zlim=(menor[2]-margem[2], maior[2]+margem[2]))
        ax.set_xlabel('X (m)', labelpad=8)
        ax.set_ylabel('Y (m)', labelpad=8)
        ax.set_zlabel('Z (m)', labelpad=8)
        ax.view_init(elev=elevacao, azim=azimute)
        # Relação de aspeto apenas visual, mantendo valores reais dos eixos.
        ax.set_box_aspect((1, 1.8, .65) if vista_bola else (1, 1.15, 1.25))
        ax.grid(alpha=.22)
        ax.set_title(titulo, pad=15)
        fig.legend(handles=legendas, loc='lower center', ncol=2,
                   bbox_to_anchor=(.5,.055), frameon=False, fontsize=9)
        fig.text(.5, .020,
                 'Dot: first recorded post-impact position; Z visually enlarged.'
                 if vista_bola else
                 'Dot: last recorded pre-impact position (10 ms sampling).',
                 ha='center', fontsize=8)
        fig.subplots_adjust(left=.02, right=.98, top=.93, bottom=.20)

        def guardar():
            fig.savefig(destino, dpi=220, bbox_inches='tight', facecolor='white')
            print('Figura:', destino, flush=True)

        # No modo interativo, guardar (tecla S) conserva a perspetiva escolhida.
        if interativo:
            def tecla(event):
                if event.key == 's':
                    guardar()
            fig.canvas.mpl_connect('key_press_event', tecla)
        else:
            guardar()
            plt.close(fig)
        return fig

    fig_taco = criar_figura(
        'Club-head trajectory: selected DoF disturbances',
        trajetorias_taco, marcadores_taco, legendas_taco,
        pasta/'14_perturbacoes_taco_3d.png',
        elevacao=24, azimute=-68,
    )
    fig_bola = criar_figura(
        'Ball trajectory: selected DoF disturbances',
        trajetorias_bola, marcadores_bola, legendas_bola,
        pasta/'15_perturbacoes_bola_3d.png',
        elevacao=28, azimute=-67, vista_bola=True,
    )
    if interativo:
        print('Arrasta com o rato para rodar, roda a roda para ampliar.')
        print('Carrega em S na janela escolhida para guardar a perspetiva em PNG.')
        print('Também podes usar o ícone Guardar na barra do Matplotlib.')
        plt.show(block=True)
        plt.close(fig_taco)
        plt.close(fig_bola)


def gerar_graficos(relatorio, registos, pasta):
    """Produz figuras finais, sem avançar a dinâmica de MuJoCo."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.lines import Line2D

    pasta.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False,
                         'axes.spines.right': False})
    ensaios = relatorio['ensaios']
    por_nome = {r['nome']: r for r in ensaios}
    referencia = relatorio['referencia']
    vref = referencia['velocidade_bola_max_m_s']
    impacto = referencia['impacto_s']
    nq, nv = int(relatorio['nq']), int(relatorio['nv'])
    az = '#24668a'
    laranja = '#d97435'
    vermelho = '#b74045'

    def traduzir(nome):
        palavras={'base':'pelvis','anca':'hip','esq':'left','dir':'right',
                  'joelho':'knee','tornozelo':'ankle','tronco':'torso',
                  'ombro':'shoulder','cotovelo':'elbow','pronacao':'pronation',
                  'pulso':'wrist','dedos':'toes','pescoco':'neck',
                  'flex':'flexion','desvio':'deviation'}
        w=[palavras.get(x,x) for x in nome.split('_')]
        if len(w)>1 and w[1] in ('left','right'):
            w[0],w[1]=w[1],w[0]
        return ' '.join(w)

    def guardar(fig, nome):
        fig.tight_layout()
        destino = pasta / (nome + '.png')
        fig.savefig(destino, dpi=220, bbox_inches='tight', facecolor='white')
        plt.close(fig)
        print('Figura:', destino, flush=True)

    # 01: Sensibilidade - seleção legível para o relatório.
    classificados = sorted(ensaios,
        key=lambda r: abs(r['velocidade_bola_max_m_s'] / vref - 1), reverse=True)
    destaques = classificados[:10]
    for r in ensaios:
        if not r['passou'] and r not in destaques:
            destaques.append(r)
    destaques.sort(key=lambda r: r['velocidade_bola_max_m_s'] / vref - 1)
    y = np.arange(len(destaques))
    valores = np.array([100 * (r['velocidade_bola_max_m_s'] / vref - 1)
                       for r in destaques])
    fig, ax = plt.subplots(figsize=(9, max(4.0, .37 * len(destaques) + 1.4)))
    cores = [az if r['passou'] else vermelho for r in destaques]
    ax.barh(y, valores, color=cores, height=.7)
    ax.set_yticks(y, [traduzir(r['nome']) for r in destaques])
    ax.invert_yaxis()
    ax.axvline(0, color='black', linewidth=.8)
    ax.grid(axis='x', alpha=.2)
    ax.set_axisbelow(True)
    ax.set_xlabel('Change in maximum ball speed vs. nominal (%)')
    ax.set_title(f'DoF perturbations: {relatorio["passaram"]}/{relatorio["total"]} passed all criteria')
    ax.legend(handles=[Line2D([0],[0],color=az,lw=7,label='Passed'),
                       Line2D([0],[0],color=vermelho,lw=7,label='Limitation')],
              loc='lower right', bbox_to_anchor=(1,1.015), ncol=2, frameon=False)
    guardar(fig, '09_perturbacoes_sensibilidade')

    # Anexo: resultados completos dos 39 DoF e respetivos critérios.
    y = np.arange(len(ensaios))
    fig, axes = plt.subplots(1, 2, figsize=(12, 12),
                             gridspec_kw={'width_ratios': [1.6, 1]})
    valores = [100 * (r['velocidade_bola_max_m_s']/vref-1) for r in ensaios]
    axes[0].barh(y, valores, height=.7,
                 color=[az if r['passou'] else vermelho for r in ensaios])
    axes[0].set_yticks(y,[traduzir(r['nome']) for r in ensaios],fontsize=8)
    axes[0].set_ylim(len(ensaios)-.5,-.5)
    axes[0].set_xlabel('Change in max. ball speed (%)')
    axes[0].axvline(0,color='black',lw=.8)
    axes[0].grid(axis='x',alpha=.2)
    axes[0].set_axisbelow(True)
    crit = np.array([
        [bool(r['atingiu_bola']), bool(r['concluiu']),
         bool(r['seguro']), r['falhas_qp']==0,
         r['velocidade_base_max_ultimos_05s_m_s'] is not None and
         r['velocidade_base_max_ultimos_05s_m_s'] < .08]
        for r in ensaios],dtype=bool)
    axes[1].imshow(crit.astype(int),aspect='auto',interpolation='nearest',
                   cmap=ListedColormap(['#c95b59','#75a78e']),vmin=0,vmax=1)
    axes[1].set_xticks(range(5),['Ball\ncontact','Finished', 'Safe',
                                   'QP\nvalid','At rest'],fontsize=8)
    axes[1].set_yticks([])
    axes[1].set_title(f'{relatorio["passaram"]} / {relatorio["total"]} passed')
    for i in range(len(ensaios)):
        for j in range(5):
            axes[1].text(j,i,'✓' if crit[i,j] else '×',color='white',
                         ha='center',va='center',fontsize=9)
    fig.suptitle('All 39 individual DoF perturbation tests',fontsize=15)
    guardar(fig,'10_perturbacoes_39dof')

    # 02: Oscilação aplicada ao pulso e efeito na coordenada articular.
    nome = 'pulso_esq_flex'
    if nome in registos and nome in por_nome:
        s = Simulacao(visual=False)
        m = s.m
        if (m.nq,m.nv) != (nq,nv):
            raise RuntimeError('XML/modelo atual não corresponde ao NPZ dos ensaios.')
        a, b = registos[nome], registos['sem_perturbacao']
        n = min(len(a),len(b))
        qi = int(m.joint(nome).qposadr[0])
        diff = np.rad2deg(a[:n,2+qi]-b[:n,2+qi])
        fig, axes = plt.subplots(2,1,figsize=(9,5.5),sharex=True)
        axes[0].plot(a[:n,0],a[:n,1],color=az)
        axes[0].set_ylabel('External torque (N·m)')
        axes[1].plot(a[:n,0],diff,color=laranja)
        axes[1].set_ylabel('Angular difference (°)')
        axes[1].set_xlabel('Simulation time (s)')
        begin = por_nome[nome]['inicio_perturbacao_s']
        end = begin+por_nome[nome]['duracao_perturbacao_s']
        for ax in axes:
            ax.axvspan(begin,end,color='gray',alpha=.17)
            if impacto is not None:
                ax.axvline(impacto,color='black',ls=':',lw=1,label='Nominal impact')
            ax.set_xlim(1.5,3.1)
            ax.grid(alpha=.2)
        axes[0].legend(loc='upper right',frameon=False)
        fig.suptitle('Left wrist flexion: imposed shake and response')
        guardar(fig,'11_perturbacoes_pulso')
    else:
        print('Gráfico do pulso omitido: faltam dados.', flush=True)

    # 03: Velocidade cartesiana da cabeça do taco reconstruída pelo Jacobiano.
    selecionados = ['sem_perturbacao','anca_dir_pitch',
                    'tornozelo_dir_pitch','joelho_dir']
    nomes = [nome for nome in selecionados if nome in registos]
    if len(nomes)>1:
        s=Simulacao(visual=False);m,d=s.m,s.d
        if (m.nq,m.nv)!=(nq,nv):
            raise RuntimeError('XML/modelo atual não corresponde ao NPZ dos ensaios.')
        jid=int(m.geom('cabeca_taco').id)
        Jp=np.zeros((3,nv));Jr=np.zeros((3,nv))
        fig,axes=plt.subplots(2,1,figsize=(9,6.3),sharex=True)
        labels={'sem_perturbacao':'Nominal','anca_dir_pitch':'Right hip (pitch)',
                'tornozelo_dir_pitch':'Right ankle (pitch)',
                'joelho_dir':'Right knee'}
        for nome in nomes:
            a=registos[nome];vt=[];vb=[]
            for linha in a:
                d.time=float(linha[0]);d.qpos[:]=linha[2:2+nq]
                d.qvel[:]=linha[2+nq:2+nq+nv]
                mujoco.mj_forward(m,d)
                mujoco.mj_jacGeom(m,d,Jp,Jr,jid)
                vt.append(float(np.linalg.norm(Jp @ d.qvel)))
                vb.append(float(np.linalg.norm(d.qvel[s.ballv:s.ballv+3])))
            axes[0].plot(a[:,0],vt,label=labels[nome],lw=1.5)
            axes[1].plot(a[:,0],vb,label=labels[nome],lw=1.5)
        axes[0].set_ylabel('Club-head centre speed (m/s)')
        axes[1].set_ylabel('Ball speed (m/s)')
        axes[1].set_xlabel('Simulation time (s)')
        for ax in axes:
            if impacto is not None:
                ax.axvline(impacto,color='black',ls=':',lw=1)
            ax.set_xlim(1.55,3.2)
            ax.grid(alpha=.2)
        axes[0].legend(fontsize=8,frameon=False)
        fig.suptitle('Nominal swing and selected disturbances (10 ms samples)')
        guardar(fig,'12_perturbacoes_velocidades')

    # 04: Diagnóstico da estabilidade / eventual interrupção do joelho direito.
    if 'joelho_dir' in registos:
        a=registos['joelho_dir'];b=registos['sem_perturbacao']
        result=por_nome['joelho_dir']
        fig,ax=plt.subplots(figsize=(9,4.4))
        ax.plot(b[:,0],b[:,4],label='Nominal',lw=1.6)
        ax.plot(a[:,0],a[:,4],label='Right knee disturbance',lw=1.6)
        ax.axhline(.75,color='black',ls='--',label='Safety threshold (0.75 m)')
        if result['duracao_ensaio_s'] < 7.99:
            ax.axvline(result['duracao_ensaio_s'],ls=':',color='gray',label='Interruption')
        ax.set(xlabel='Simulation time (s)',ylabel='Pelvis height (m)',
               title='Right knee: balance and final phase')
        ax.grid(alpha=.2);ax.legend(frameon=False,fontsize=8)
        guardar(fig,'13_perturbacoes_joelho')

    # Figura complementar de trajetórias 3D.
    gerar_trajetorias_3d(relatorio, registos, pasta)


def main():
    import hashlib
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trabalhadores',type=int,default=1)
    p.add_argument('--articulacao',help='Opcional: um dos nomes da tabela de DOF.')
    p.add_argument('--graficos',action='store_true',help='Gerar gráficos após ensaios.')
    p.add_argument('--apenas-graficos',action='store_true',
                   help='Gerar gráficos a partir de JSON/NPZ sem repetir os ensaios.')
    p.add_argument('--apenas-3d',action='store_true',
                   help='Gerar só os dois PNG de trajetórias 3D.')
    p.add_argument('--interativo-3d', action='store_true',
                   help='Rodar as duas figuras 3D e guardar a perspetiva com S.')
    p.add_argument('--casos-3d', nargs='+', default=None, metavar='NOME',
                   help='Nomes de ensaios a comparar, incluindo sem_perturbacao.')
    args=p.parse_args()
    if (args.apenas_3d or args.interativo_3d) and args.apenas_graficos:
        p.error('Usa apenas uma das opções --apenas-3d ou --apenas-graficos.')
    preparar_outputs()
    # Diretórios comuns a todo o projeto, definidos em dados.py.
    dados = DADOS
    graficos = GRAFICOS
    dados.mkdir(parents=True, exist_ok=True)
    graficos.mkdir(parents=True, exist_ok=True)
    name='perturbacoes_'+args.articulacao if args.articulacao else 'perturbacoes_dof'
    if args.casos_3d and not (args.apenas_3d or args.interativo_3d):
        p.error('--casos-3d requer --apenas-3d ou --interativo-3d.')
    if args.apenas_graficos or args.apenas_3d or args.interativo_3d:
        with (dados/(name+'.json')).open(encoding='utf-8') as f:
            relatorio=json.load(f)
        with np.load(dados/(name+'.npz')) as z:
            registos={k:z[k] for k in z.files if k not in ('nq','nv','colunas')}
            relatorio['nq']=int(z['nq']);relatorio['nv']=int(z['nv'])
        if args.apenas_3d or args.interativo_3d:
            gerar_trajetorias_3d(relatorio,registos,graficos,
                                  interativo=args.interativo_3d,
                                  selecionados=args.casos_3d)
        else:
            gerar_graficos(relatorio,registos,graficos)
        return
    selected=casos()
    if args.articulacao:
        selected=[c for c in selected if c['nome']==args.articulacao]
        if not selected:p.error('Articulação desconhecida.')
    if name=='perturbacoes_dof' and len(selected)!=39:
        raise RuntimeError('Esperados 39 GDL no modelo atual.')
    ref,base=executar(None)
    results=[];registos={'sem_perturbacao':base}
    sm=Simulacao(False);m=sm.m
    with ProcessPoolExecutor(max_workers=args.trabalhadores) as pool:
        for r,a in pool.map(executar,selected):
            n=min(len(a),len(base));dq=np.zeros(m.nv);error=[]
            for aa,bb in zip(a[:n],base[:n]):
                mujoco.mj_differentiatePos(m,dq,1.,bb[2:2+m.nq],aa[2:2+m.nq])
                error.append(dq[r['indice']])
            r['desvio_max_dof_vs_nominal']=float(np.max(abs(np.asarray(error))))
            r['unidade_desvio']='m' if r['indice']<3 else 'rad'
            results.append(r);registos[r['nome']]=a
            (dados/'perturbacoes_em_curso.json').write_text(
                json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
            print(r['nome'],'PASSOU' if r['passou'] else 'LIMITACAO',
                  'bola',round(r['velocidade_bola_max_m_s'],2),
                  'QP',r['falhas_qp'],flush=True)
    manifest={}
    for arq in ['simular.py','controlo_corpo.py','arco_taco.py','golfista.xml',
                'ferramentas/ensaios_perturbacoes.py']:
        caminho=Path(__file__).resolve().parents[1]/arq
        if caminho.is_file():
            manifest[arq]=hashlib.sha256(caminho.read_bytes()).hexdigest()
    report=dict(mujoco=mujoco.__version__,graus_liberdade_golfista=39,
                graus_liberdade_bola=6,
                criterio='Contacto real; fase concluída em 8 s; sem contactos indesejados, avisos ou falhas QP; altura bacia >0,75 m; velocidade base <0,08 m/s nos últimos 0,5 s.',
                metodo='Um DOF de cada vez, na descida. Força generalizada externa; dois ciclos a 8 Hz em 0,25 s, janela sin². Não demonstra robustez a perturbações simultâneas ou maiores.',
                hash_ficheiros=manifest,
                referencia=ref,ensaios=results,
                passaram=sum(r['passou'] for r in results),total=len(results))
    (dados/(name+'.json')).write_text(
        json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    np.savez_compressed(dados/(name+'.npz'),**registos,nq=m.nq,nv=m.nv,
                        colunas=np.array(['tempo_s','perturbacao','qpos...','qvel...']))
    fields=[x for x in results[0] if x!='posicao_bola_final_m']
    with (dados/(name+'.csv')).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore')
        w.writeheader();w.writerows(results)
    (dados/'perturbacoes_em_curso.json').unlink(missing_ok=True)
    print(f"Concluídos {len(results)} ensaios: {report['passaram']} passaram.")
    if args.graficos:
        report['nq'],report['nv']=m.nq,m.nv
        gerar_graficos(report,registos,graficos)


if __name__=='__main__':
    main()
