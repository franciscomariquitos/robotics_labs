"""Task 2: perturbar, separadamente, os 39 graus de liberdade do golfista.
Aplica forças/binários físicos durante a descida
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
    import site
    import mpl_toolkits
    # Constrói o caminho onde se espera encontrar o pacote 3D do Matplotlib.
    caminho = Path(site.getusersitepackages()) / 'mpl_toolkits'
    # Só reordena os caminhos se realmente existir esse ficheiro.
    if (caminho / 'mplot3d' / 'axes3d.py').is_file():
        # Guarda os caminhos existentes para não perder alternativas válidas.
        anterior = list(mpl_toolkits.__path__)
        mpl_toolkits.__path__ = [str(caminho)] + [
            p for p in anterior if p != str(caminho)
        ]

# Executa esta configuração uma vez, antes da importação dos gráficos.
preparar_matplotlib_3d()


# Constrói a lista de perturbações: seis coordenadas livres da bacia
# e uma perturbação para cada um dos 33 motores articulares.
def casos():
    # Cria um modelo sem janela gráfica apenas para consultar os seus GDL.
    s = Simulacao(visual=False)
    # As três primeiras coordenadas da base são translações (m);
    # as três seguintes representam rotações generalizadas (rad).
    names = ['base_tx', 'base_ty', 'base_tz', 'base_rx', 'base_ry', 'base_rz']
    # Para a base não atuada usam-se forças de 20 N nas translações
    # e binários de 3 N·m nas rotações.
    result = [dict(nome=n, indice=i, amplitude=20.0 if i<3 else 3.0,
                   unidade='N' if i<3 else 'N.m') for i,n in enumerate(names)]
    # Percorre identificadores de articulações, índices em qvel e limites
    # de comando dos atuadores correspondentes.
    for j, vi, lim in zip(s.ids, s.vi, s.m.actuator_ctrlrange):
        # Cada articulação motorizada recebe uma perturbação com amplitude
        # igual a 5% do maior módulo dos seus limites de comando.
        result.append(dict(nome=s.m.joint(int(j)).name, indice=int(vi),
                           amplitude=float(.05*max(abs(lim))), unidade='N.m'))
    # Devolve os nomes, índices físicos, amplitudes e unidades de todos os casos.
    return result


# Executa um ensaio completo de 8 s. O argumento caso seleciona um GDL;
# caso=None executa a referência nominal, sem força externa.
def executar(caso):
    with contextlib.redirect_stdout(io.StringIO()):
        # Cada teste cria um estado MuJoCo novo e independente dos restantes.
        s = Simulacao(visual=False)
        
        m, d = s.m, s.d
        # Identifica chão e cabeça do golfista para inspecionar contactos.
        floor, head = m.geom('chao').id, m.geom('cabeca').id
        # Reúne as três geometrias do taco: cabeça, haste e punho.
        clubs = {m.geom(x).id for x in ['cabeca_taco','haste_taco','punho_taco']}
        # Representa cada par proibido sem depender da ordem geom1/geom2.
        pairs = {frozenset(x) for x in pares_corpo(m)}
        # A perturbação só é agendada depois de começar a fase DESCER.
        start = None
        # Conta ocorrências de contactos considerados indesejados;
        # não equivale necessariamente ao número de impactos distintos.
        bad = 0
        # Valor inicial elevado para procurar a menor altura da bacia.
        minheight = 10.0
        # Acumula a maior rapidez da bola ao longo de todo o ensaio.
        maxball = 0.0
        # Guarda amostras da velocidade translacional final da base.
        tail = []
        # Guarda séries temporais de tempo, perturbação, qpos e qvel.
        rows = []
        # Regista uma exceção de execução, caso o passo falhe.
        erro = None
        # Índice em velocidades generalizadas ao qual se aplica a força;
        # a referência nominal usa índice 0 com amplitude nula.
        vi = caso['indice'] if caso else 0
        dt = float(m.opt.timestep)
        # Percorre um número de passos equivalente a 8 s de tempo simulado.
        for i in range(round(8.0/dt)):
            # Deteta a primeira entrada na fase de descida do taco.
            if start is None and s.fase == 'DESCER':
                # Começa a perturbação 0,15 s depois dessa transição.
                start = d.time+.15
            # Sem perturbação ativa, o esforço externo é zero.
            u = 0.0
            if caso and start is not None:
                # Normaliza o tempo numa janela de 0,25 s: x=0 no início e x=1 no fim.
                x = (d.time-start)/.25
                # Só injeta esforço dentro dessa janela; fora dela u mantém-se zero.
                if 0 <= x <= 1:
                    # Dois ciclos a 8 Hz com envelope suave, amplitude nominal
                    # de 5% do limite do motor; os apoios livres usam N / N.m.
                    # sin(4*pi*x) executa duas oscilações em 0,25 s (8 Hz);
                    # sin(pi*x)^2 faz a amplitude começar e terminar suavemente em zero.
                    u = caso['amplitude']*np.sin(4*np.pi*x)*np.sin(np.pi*x)**2
            d.qfrc_applied[:] = 0
            # qfrc_applied recebe uma força generalizada (N ou N·m).
            # Não altera diretamente as posições qpos nem as velocidades qvel.
            d.qfrc_applied[vi] = u
            try:
                # Avança um passo da dinâmica: motores, restrições e contactos
                # são resolvidos pela implementação existente de Simulacao.passo().
                s.passo()
            except RuntimeError as exc:
                erro = str(exc)
                break
            # d.qpos[2] corresponde à coordenada vertical da base livre;
            # regista a menor altura observada durante o movimento.
            minheight = min(minheight, float(d.qpos[2]))
            # A norma das três componentes translacionais de qvel da bola
            # fornece a rapidez instantânea; guarda-se o máximo do ensaio.
            maxball = max(maxball, float(np.linalg.norm(d.qvel[s.ballv:s.ballv+3])))
            # Examina os contactos que o MuJoCo detetou neste passo.
            for c in d.contact:
                # Obtém os IDs das duas geometrias envolvidas
                p = {int(c.geom1), int(c.geom2)}
                # Sinaliza contacto da cabeça com outra geometria, pares de
                # proteção do corpo ou contacto entre taco e chão.
                if head in p or frozenset(p) in pairs or (floor in p and clubs.intersection(p)):
                    # Acumula o número de contactos indesejados observados em passos.
                    bad += 1
            # Regista apenas de 20 em 20 passos. Com dt=0,0005 s
            if i % 20 == 0:
                # Empilha numa linha: instante, amplitude aplicada, todas as
                # posições generalizadas e todas as velocidades generalizadas.
                rows.append(np.r_[d.time, u, d.qpos, d.qvel])
                # Na janela final de 7,5 a 8 s, mede se a bacia fica praticamente imóvel.
                if d.time >= 7.5:
                    # Mede a rapidez translacional das três primeiras velocidades da base.
                    tail.append(float(np.linalg.norm(d.qvel[:3])))
            # Interrompe perante valores não finitos ou descida crítica da bacia
            # abaixo de 0,55 m, evitando continuar um ensaio manifestamente instável.
            if not np.isfinite(d.qpos).all() or minheight < .55:
                break
        # Garante que não fica força externa aplicada após o ensaio.
        d.qfrc_applied[:] = 0
        # Obtém a velocidade final da bola
        ballv = d.qvel[s.ballv:s.ballv+3]
        avisos = int(sum(w.number for w in d.warning))
        # Confirma se a máquina de estados terminou na fase CONCLUIDO.
        concluiu = s.fase == 'CONCLUIDO'
        # Critério parcial de segurança: bacia acima de 0,75 m
        seguro = minheight > .75 and bad == 0 and not avisos
        result = dict(
            **(caso or dict(nome='sem_perturbacao',indice=0,amplitude=0,unidade='N')),
            # Guarda o início e os parâmetros definidos para a perturbação.
            inicio_perturbacao_s=start, duracao_perturbacao_s=.25, frequencia_Hz=8,
            # Guarda a duração simulada e o instante de impacto detetado.
            duracao_ensaio_s=float(d.time), impacto_s=s.impacto,
            # Distingue três informações: contacto com a bola, conclusão do swing e estado em que a máquina de fases terminou.
            atingiu_bola=s.impacto is not None, concluiu=concluiu, fase_final=s.fase,
            # Regista altura mínima da bacia e rapidez máxima da bola.
            altura_bacia_min_m=minheight, velocidade_bola_max_m_s=maxball,
            # Conserva as coordenadas finais da bola para analisar a sua trajetória.
            posicao_bola_final_m=d.qpos[s.ballq:s.ballq+3].tolist(),
            # Regista a pior rapidez da base na última meia-segundo disponível.
            velocidade_base_max_ultimos_05s_m_s=max(tail) if tail else None,
            # Inclui diagnósticos de colisão, falhas do QP, avisos e exceções.
            contactos_indesejados=bad, falhas_qp=s.ctrl.failures, avisos_mujoco=avisos, erro=erro,
            seguro=bool(seguro),
            # Um teste só passa se: for seguro, terminar, atingir a bola,
            # não tiver falhas QP e a rapidez final da base ficar abaixo de 0,08 m/s.
            passou=bool(seguro and concluiu and s.impacto is not None and
                        s.ctrl.failures==0 and tail and max(tail)<.08),
        )
    return result, np.asarray(rows)


# Constrói duas figuras separadas: trajetória do centro da cabeça do taco
# e trajetória do centro da bola, para ensaios selecionados.
def gerar_trajetorias_3d(relatorio, registos, pasta, interativo=False,
                          selecionados=None):
    """Gera dois PNG 3D independentes, a partir dos estados reais do NPZ.
    Com interativo=True, permite rodar, ampliar e guardar a perspetiva com
    a tecla S
    """
    # As figuras são geradas a partir de estados já gravados no NPZ
    preparar_matplotlib_3d()
    import matplotlib
    if interativo:
        try:
            matplotlib.use('TkAgg', force=True)
        except (ImportError, ValueError) as exc:
            raise RuntimeError(
                'O backend TkAgg não está disponível. Verifica python3-tk '
                'e a existência de um servidor gráfico WSLg/X11.'
            ) from exc
    else:
        # Agg desenha diretamente para ficheiros PNG
        matplotlib.use('Agg')
    # Importa a interface de criação das figuras após escolher o backend.
    import matplotlib.pyplot as plt
    # Line2D fornece objetos de legenda independentes das curvas desenhadas.
    from matplotlib.lines import Line2D
    pasta.mkdir(parents=True, exist_ok=True)
    casos_padrao = [
        'sem_perturbacao',
        'anca_dir_pitch',
        'tornozelo_dir_pitch',
        'anca_dir_yaw',
        'joelho_esq',
    ]
    # Usa os casos padrão ou a seleção explícita do utilizador.
    nomes = casos_padrao if selecionados is None else selecionados
    nomes = list(dict.fromkeys(nomes))
    # Verifica se todos os casos selecionados estão nos dados carregados.
    desconhecidos = [nome for nome in nomes if nome not in registos]
    if desconhecidos:
        raise ValueError('Ensaios não encontrados no NPZ: ' + ', '.join(desconhecidos))
    # São necessários pelo menos dois ensaios para uma comparação.
    if len(nomes) < 2:
        raise ValueError('É necessário comparar pelo menos dois ensaios.')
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
    # Inclui também a simulação nominal, guardada separadamente no JSON.
    resultados['sem_perturbacao'] = relatorio['referencia']
    # Carrega o mesmo modelo físico para reconstruir estados geométricos.
    s = Simulacao(visual=False)
    # m contém geometria e articulações; d recebe estados gravados.
    m, d = s.m, s.d
    # nq: dimensão de qpos; nv: dimensão de qvel, guardadas no NPZ.
    nq, nv = int(relatorio['nq']), int(relatorio['nv'])
    if (m.nq, m.nv) != (nq, nv):
        raise RuntimeError('Modelo MuJoCo diferente do NPZ utilizado.')
    # ID da geometria usada para obter a posição da cabeça do taco.
    gid = int(m.geom('cabeca_taco').id)
    # Matriz Jacobiana translacional: relaciona qvel com velocidade 3D
    jacp = np.zeros((3, nv))
    # Matriz Jacobiana rotacional exigida pela chamada mj_jacGeom;
    # a velocidade linear é calculada com jacp.
    jacr = np.zeros((3, nv))
    cores = plt.rcParams['axes.prop_cycle'].by_key()['color']
    trajetorias_taco = []
    trajetorias_bola = []
    legendas_taco = []
    legendas_bola = []
    marcadores_taco = []
    marcadores_bola = []

    for numero, nome in enumerate(nomes):
        # Recupera o resumo numérico correspondente ao nome atual.
        resultado = resultados[nome]
        impacto = resultado['impacto_s']
        # Sem impacto não existe intervalo pós-impacto a comparar.
        if impacto is None:
            print('Sem contacto, trajetória omitida:', nome, flush=True)
            continue
        # Cada registo contém colunas [tempo, perturbação, qpos..., qvel...].
        amostras = registos[nome]
        tempos = amostras[:, 0]
        cor = cores[numero % len(cores)]
        rotulo = rotulos.get(nome, nome.replace('_', ' '))
        # Taco: do downswing à parte inicial do follow-through.
        # Seleciona o intervalo da descida até 0,45 s após o impacto.
        seletor = (tempos >= 1.60) & (tempos <= impacto + .45)
        amostras_taco = amostras[seletor]
        if len(amostras_taco) < 3:
            continue
        # Reserva uma linha (X,Y,Z) por amostra da posição da cabeça do taco.
        pos_taco = np.empty((len(amostras_taco), 3))
        # Reserva uma rapidez escalar por amostra para a legenda do taco.
        speed_taco = np.empty(len(amostras_taco))
        # Reconstrói uma configuração do modelo por cada estado guardado.
        for j, linha in enumerate(amostras_taco):
            d.time = float(linha[0])
            # Repõe as posições generalizadas gravadas no NPZ.
            d.qpos[:] = linha[2:2+nq]
            # Repõe as velocidades generalizadas do mesmo instante.
            d.qvel[:] = linha[2+nq:2+nq+nv]
            # Recalcula posições de geometrias e grandezas derivadas para esse estado
            mujoco.mj_forward(m, d)
            # Lê as coordenadas globais do centro da geometria cabeca_taco.
            pos_taco[j] = d.geom_xpos[gid].copy()
            # Calcula o Jacobiano dessa geometria
            mujoco.mj_jacGeom(m, d, jacp, jacr, gid)
            speed_taco[j] = np.linalg.norm(jacp @ d.qvel)
        # Procura as amostras que ocorreram antes do instante de contacto
        i_pre = np.flatnonzero(amostras_taco[:, 0] < impacto)
        # Marca a última amostra disponível antes do impacto
        i_pre = int(i_pre[-1]) if len(i_pre) else 0
        trajetorias_taco.append((pos_taco, cor, rotulo))
        # Guarda a posição pre-impacto marcada por um ponto.
        marcadores_taco.append((pos_taco[i_pre], cor))
        legendas_taco.append(Line2D(
            [0], [0], color=cor, lw=2.0, marker='o', markersize=4,
            label=f'{rotulo}: {speed_taco[i_pre]:.2f} m/s'
        ))
        # Bola: posições reais, do impacto de cada caso até +0,90 s.
        seletor_bola = (tempos >= impacto) & (tempos <= impacto + .90)
        # As três posições da bola são obtidas diretamente de qpos
        bola = amostras[seletor_bola, 2+s.ballq:2+s.ballq+3]
        if len(bola) >= 3:
            # Mantém para a bola a mesma cor atribuída ao taco daquele caso.
            trajetorias_bola.append((bola, cor, rotulo))
            # Marca o primeiro ponto registado após o instante de impacto.
            marcadores_bola.append((bola[0], cor))
            legendas_bola.append(Line2D(
                [0], [0], color=cor, lw=2.0, marker='o', markersize=4,
                label=f'{rotulo}: {resultado["velocidade_bola_max_m_s"]:.2f} m/s'
            ))
    # Interrompe se não existirem pelo menos duas trajetórias válidas
    # para ambas as figuras.
    if len(trajetorias_taco) < 2 or len(trajetorias_bola) < 2:
        raise RuntimeError('O NPZ não contém trajetórias suficientes para comparar.')
    def criar_figura(titulo, trajetorias, marcadores, legendas, destino,
                     elevacao, azimute, vista_bola=False):
        fig = plt.figure(figsize=(10.0, 7.7))
        # Cria os eixos tridimensionais da figura.
        ax = fig.add_subplot(111, projection='3d')
        # Cada trajetória possui uma matriz de pontos X,Y,Z e uma cor.
        for pontos, cor, _ in trajetorias:
            # Desenha a curva real correspondente a cada ensaio.
            ax.plot(pontos[:, 0], pontos[:, 1], pontos[:, 2],
                    color=cor, lw=2.1, alpha=.95)
        # Assinala posições importantes com pontos visíveis em 3D.
        for ponto, cor in marcadores:
            ax.scatter(*ponto, color=cor, s=28, depthshade=False)
        # Concatena os pontos de todas as trajetórias para obter limites comuns.
        todos = np.vstack([p for p, _, _ in trajetorias])
        # Calcula os mínimos e máximos de X, Y e Z.
        menor, maior = todos.min(axis=0), todos.max(axis=0)
        # Evita extensões nulas em eixos quase constantes.
        extensão = np.maximum(maior-menor, 1e-4)
        margem = np.maximum(.06*extensão, [.015,.015,.003])
        ax.set(xlim=(menor[0]-margem[0], maior[0]+margem[0]),
               ylim=(menor[1]-margem[1], maior[1]+margem[1]),
               zlim=(menor[2]-margem[2], maior[2]+margem[2]))
        ax.set_xlabel('X (m)', labelpad=8)
        ax.set_ylabel('Y (m)', labelpad=8)
        ax.set_zlabel('Z (m)', labelpad=8)
        # Define a orientação da câmara virtual
        ax.view_init(elev=elevacao, azim=azimute)
        # Relação de aspeto apenas visual, mantendo valores reais dos eixos.
        # A caixa dos eixos tem proporções VISUAIS diferentes.
        # Na figura da bola, Z é ampliado para tornar os ressaltos visíveis.
        ax.set_box_aspect((1, 1.8, .65) if vista_bola else (1, 1.15, 1.25))
        ax.grid(alpha=.22)
        ax.set_title(titulo, pad=15)
        fig.legend(handles=legendas, loc='lower center', ncol=2,
                   bbox_to_anchor=(.5,.055), frameon=False, fontsize=9)
        # Distingue o significado do marcador de acordo com a figura:
        # primeiro ponto pós-impacto (bola) ou último pré-impacto (taco).
        fig.text(.5, .020,
                 'Dot: first recorded post-impact position; Z visually enlarged.'
                 if vista_bola else
                 'Dot: last recorded pre-impact position (10 ms sampling).',
                 ha='center', fontsize=8)
        # Ajusta as margens para reservar espaço para legenda e nota.
        fig.subplots_adjust(left=.02, right=.98, top=.93, bottom=.20)
        def guardar():
            fig.savefig(destino, dpi=220, bbox_inches='tight', facecolor='white')
            print('Figura:', destino, flush=True)
        # No modo com janela, o utilizador pode escolher a perspetiva antes de gravar.
        # No modo interativo, guardar (tecla S) conserva a perspetiva escolhida.
        if interativo:
            def tecla(event):
                # A tecla S desencadeia a gravação da perspetiva atual.
                if event.key == 's':
                    guardar()
            fig.canvas.mpl_connect('key_press_event', tecla)
        # Em modo não interativo, guarda automaticamente e fecha a figura.
        else:
            guardar()
            plt.close(fig)
        return fig
    # Cria a figura da trajetória do centro da cabeça do taco.
    fig_taco = criar_figura(
        'Club-head trajectory: selected DoF disturbances',
        trajetorias_taco, marcadores_taco, legendas_taco,
        pasta/'14_perturbacoes_taco_3d.png',
        elevacao=24, azimute=-68,
    )
    # Cria a segunda figura, com a trajetória da bola após o impacto.
    fig_bola = criar_figura(
        'Ball trajectory: selected DoF disturbances',
        trajetorias_bola, marcadores_bola, legendas_bola,
        pasta/'15_perturbacoes_bola_3d.png',
        elevacao=28, azimute=-67, vista_bola=True,
    )
    # Se foi pedido controlo manual, mantém abertas as duas janelas.
    if interativo:
        print('Arrasta com o rato para rodar, roda a roda para ampliar.')
        print('Carrega em S na janela escolhida para guardar a perspetiva em PNG.')
        print('Também podes usar o ícone Guardar na barra do Matplotlib.')
        plt.show(block=True)
        plt.close(fig_taco)
        plt.close(fig_bola)


# Gera os gráficos de perturbações usando os resultados já calculados
def gerar_graficos(relatorio, registos, pasta):
    """Produz figuras finais, sem avançar a dinâmica de MuJoCo."""
    # Escolhe backend sem janelas para produção automática de PNG.
    import matplotlib
    matplotlib.use('Agg')
    # plt constrói gráficos; ListedColormap define cores de aprovado/reprovado;
    # Line2D permite criar entradas de legenda.
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.lines import Line2D
    pasta.mkdir(parents=True, exist_ok=True)
    # Define tamanho de letra e simplifica as molduras dos eixos.
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False,
                         'axes.spines.right': False})
    # Recupera os ensaios perturbados do relatório carregado.
    ensaios = relatorio['ensaios']
    # Permite consultar os resultados pelo nome da articulação.
    por_nome = {r['nome']: r for r in ensaios}
    # A referência nominal é usada em todas as comparações percentuais.
    referencia = relatorio['referencia']
    # Velocidade máxima da bola sem perturbação: denominador de referência.
    vref = referencia['velocidade_bola_max_m_s']
    # Instante de impacto do ensaio nominal, usado como marcador temporal.
    impacto = referencia['impacto_s']
    # Verifica a dimensionalidade esperada para decifrar os arrays NPZ.
    nq, nv = int(relatorio['nq']), int(relatorio['nv'])
    # Define três cores fixas para gráficos: aprovado, destaque e limitação.
    az = '#24668a'
    laranja = '#d97435'
    vermelho = '#b74045'
    # Traduz nomes de articulações para rótulos ingleses do relatório.
    def traduzir(nome):
        palavras={'base':'pelvis','anca':'hip','esq':'left','dir':'right',
                  'joelho':'knee','tornozelo':'ankle','tronco':'torso',
                  'ombro':'shoulder','cotovelo':'elbow','pronacao':'pronation',
                  'pulso':'wrist','dedos':'toes','pescoco':'neck',
                  'flex':'flexion','desvio':'deviation'}
        # Divide o nome da articulação pelos separadores de palavras.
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
    # Ordena os casos pela magnitude da variação relativa da rapidez da bola.
    classificados = sorted(ensaios,
        # O indicador |v/vref - 1| mede afastamento relativo, independentemente
        # do sentido positivo ou negativo da variação.
        key=lambda r: abs(r['velocidade_bola_max_m_s'] / vref - 1), reverse=True)
    # Mostra inicialmente os dez casos de maior variação absoluta.
    destaques = classificados[:10]
    for r in ensaios:
        if not r['passou'] and r not in destaques:
            destaques.append(r)
    # Ordena os destaques por alteração assinada da velocidade,
    # do maior decréscimo para o maior aumento.
    destaques.sort(key=lambda r: r['velocidade_bola_max_m_s'] / vref - 1)
    y = np.arange(len(destaques))
    # Converte a alteração relativa da velocidade máxima em percentagem.
    valores = np.array([100 * (r['velocidade_bola_max_m_s'] / vref - 1)
                       for r in destaques])
    # Dimensiona a figura de acordo com o número de linhas desenhadas.
    fig, ax = plt.subplots(figsize=(9, max(4.0, .37 * len(destaques) + 1.4)))
    # Identifica os casos reprovados pela cor de limitação.
    cores = [az if r['passou'] else vermelho for r in destaques]
    ax.barh(y, valores, color=cores, height=.7)
    ax.set_yticks(y, [traduzir(r['nome']) for r in destaques])
    # Inverte o eixo para apresentar o primeiro caso no topo.
    ax.invert_yaxis()
    # Assinala 0%, isto é, ausência de diferença perante a referência.
    ax.axvline(0, color='black', linewidth=.8)
    ax.grid(axis='x', alpha=.2)
    ax.set_axisbelow(True)
    ax.set_xlabel('Change in maximum ball speed vs. nominal (%)')
    ax.set_title(f'DoF perturbations: {relatorio["passaram"]}/{relatorio["total"]} passed all criteria')
    # A legenda distingue aprovação e limitações sem sugerir
    # que a cor traduz o sinal da alteração da velocidade.
    ax.legend(handles=[Line2D([0],[0],color=az,lw=7,label='Passed'),
                       Line2D([0],[0],color=vermelho,lw=7,label='Limitation')],
              loc='lower right', bbox_to_anchor=(1,1.015), ncol=2, frameon=False)
    guardar(fig, '09_perturbacoes_sensibilidade')
    # Anexo: resultados completos dos 39 DoF e respetivos critérios.
    # Cria um gráfico adicional com TODOS os 39 ensaios.
    y = np.arange(len(ensaios))
    # Divide a figura em barras de variação e matriz de critérios de aprovação.
    fig, axes = plt.subplots(1, 2, figsize=(12, 12),
                             gridspec_kw={'width_ratios': [1.6, 1]})
    # Calcula a alteração percentual em cada perturbação individual.
    valores = [100 * (r['velocidade_bola_max_m_s']/vref-1) for r in ensaios]
    # Painel esquerdo: um gráfico horizontal por cada um dos 39 casos.
    axes[0].barh(y, valores, height=.7,
                 color=[az if r['passou'] else vermelho for r in ensaios])
    # Os nomes das articulações aparecem com letra reduzida para caberem.
    axes[0].set_yticks(y,[traduzir(r['nome']) for r in ensaios],fontsize=8)
    # Ordena o eixo vertical pela ordem dos resultados recebidos.
    axes[0].set_ylim(len(ensaios)-.5,-.5)
    axes[0].set_xlabel('Change in max. ball speed (%)')
    axes[0].axvline(0,color='black',lw=.8)
    axes[0].grid(axis='x',alpha=.2)
    axes[0].set_axisbelow(True)
    # Constrói cinco condições booleanas por ensaio: contacto com a bola,
    # conclusão, segurança, validade QP e repouso final da base.
    crit = np.array([
        [bool(r['atingiu_bola']), bool(r['concluiu']),
         bool(r['seguro']), r['falhas_qp']==0,
         r['velocidade_base_max_ultimos_05s_m_s'] is not None and
         r['velocidade_base_max_ultimos_05s_m_s'] < .08]
        for r in ensaios],dtype=bool)
    # Painel direito: matriz vermelha/verde dos cinco critérios.
    axes[1].imshow(crit.astype(int),aspect='auto',interpolation='nearest',
                   cmap=ListedColormap(['#c95b59','#75a78e']),vmin=0,vmax=1)
    # Define os títulos ingleses das cinco colunas da matriz.
    axes[1].set_xticks(range(5),['Ball\ncontact','Finished', 'Safe',
                                   'QP\nvalid','At rest'],fontsize=8)
    axes[1].set_yticks([])
    axes[1].set_title(f'{relatorio["passaram"]} / {relatorio["total"]} passed')
    for i in range(len(ensaios)):
        for j in range(5):
            axes[1].text(j,i,'✓' if crit[i,j] else '×',color='white',
                         ha='center',va='center',fontsize=9)
    # Identifica o conjunto completo de 39 perturbações.
    fig.suptitle('All 39 individual DoF perturbation tests',fontsize=15)
    guardar(fig,'10_perturbacoes_39dof')
    # 02: Oscilação aplicada ao pulso e efeito na coordenada articular.
    # Seleciona o ensaio em que é perturbada a flexão do pulso esquerdo.
    nome = 'pulso_esq_flex'
    if nome in registos and nome in por_nome:
        # Abre o modelo apenas para descobrir o índice de posição dessa junta.
        s = Simulacao(visual=False)
        m = s.m
        # Confirma que a contagem de coordenadas coincide com o NPZ.
        if (m.nq,m.nv) != (nq,nv):
            raise RuntimeError('XML/modelo atual não corresponde ao NPZ dos ensaios.')
        # Alinha os registos do pulso perturbado e do movimento nominal.
        a, b = registos[nome], registos['sem_perturbacao']
        # Usa o comprimento comum se houver números de amostras diferentes.
        n = min(len(a),len(b))
        # qposadr dá o índice inicial da posição da articulação em qpos.
        qi = int(m.joint(nome).qposadr[0])
        # Subtrai ângulos perturbado/nominal e converte radianos em graus.
        # Esta subtração direta é apropriada aqui para uma hinge de flexão.
        diff = np.rad2deg(a[:n,2+qi]-b[:n,2+qi])
        fig, axes = plt.subplots(2,1,figsize=(9,5.5),sharex=True)
        # Painel superior: esforço externo oscilatório aplicado ao pulso.
        axes[0].plot(a[:n,0],a[:n,1],color=az)
        axes[0].set_ylabel('External torque (N·m)')
        # Painel inferior: desvio angular da articulação face ao nominal.
        axes[1].plot(a[:n,0],diff,color=laranja)
        axes[1].set_ylabel('Angular difference (°)')
        axes[1].set_xlabel('Simulation time (s)')
        # Recupera a janela temporal em que a perturbação esteve ativa.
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
    # Em caso de ausência dos dados, não inventa nem aproxima o gráfico.
    else:
        print('Gráfico do pulso omitido: faltam dados.', flush=True)
    # 03: Velocidade cartesiana da cabeça do taco reconstruída pelo Jacobiano.
    # Seleciona a referência e algumas perturbações representativas
    # para comparar as velocidades durante o swing.
    selecionados = ['sem_perturbacao','anca_dir_pitch',
                    'tornozelo_dir_pitch','joelho_dir']
    nomes = [nome for nome in selecionados if nome in registos]
    if len(nomes)>1:
        # Cria estado MuJoCo para calcular cinemática das amostras salvas.
        s=Simulacao(visual=False);m,d=s.m,s.d
        if (m.nq,m.nv)!=(nq,nv):
            raise RuntimeError('XML/modelo atual não corresponde ao NPZ dos ensaios.')
        # Identifica a geometria do taco cuja velocidade será calculada.
        jid=int(m.geom('cabeca_taco').id)
        # Reserva Jacobianos translacional e rotacional (ambos 3 por nv).
        Jp=np.zeros((3,nv));Jr=np.zeros((3,nv))
        fig,axes=plt.subplots(2,1,figsize=(9,6.3),sharex=True)
        labels={'sem_perturbacao':'Nominal','anca_dir_pitch':'Right hip (pitch)',
                'tornozelo_dir_pitch':'Right ankle (pitch)',
                'joelho_dir':'Right knee'}
        # Percorre cada série temporal que entrou na comparação.
        for nome in nomes:
            a=registos[nome];vt=[];vb=[]
            for linha in a:
                d.time=float(linha[0]);d.qpos[:]=linha[2:2+nq]
                d.qvel[:]=linha[2+nq:2+nq+nv]
                mujoco.mj_forward(m,d)
                # Obtém as derivadas da posição cartesiana do taco em função de qvel.
                mujoco.mj_jacGeom(m,d,Jp,Jr,jid)
                vt.append(float(np.linalg.norm(Jp @ d.qvel)))
                vb.append(float(np.linalg.norm(d.qvel[s.ballv:s.ballv+3])))
            # Sobrepõe as curvas do taco e da bola para cada perturbação.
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
    # Diagnostica a altura da bacia quando o joelho direito é perturbado.
    if 'joelho_dir' in registos:
        # Obtém séries temporais dos casos perturbado e nominal.
        a=registos['joelho_dir'];b=registos['sem_perturbacao']
        # Consulta a duração efetiva do teste perturbado.
        result=por_nome['joelho_dir']
        fig,ax=plt.subplots(figsize=(9,4.4))
        # A coluna 4 da linha armazenada representa qpos[2], isto é,
        # a coordenada vertical da bacia; compara-se com o ensaio nominal.
        ax.plot(b[:,0],b[:,4],label='Nominal',lw=1.6)
        ax.plot(a[:,0],a[:,4],label='Right knee disturbance',lw=1.6)
        # Marca o limite mínimo de segurança definido nos critérios (0,75 m).
        ax.axhline(.75,color='black',ls='--',label='Safety threshold (0.75 m)')

        if result['duracao_ensaio_s'] < 7.99:
            ax.axvline(result['duracao_ensaio_s'],ls=':',color='gray',label='Interruption')
        ax.set(xlabel='Simulation time (s)',ylabel='Pelvis height (m)',
               title='Right knee: balance and final phase')
        ax.grid(alpha=.2);ax.legend(frameon=False,fontsize=8)

        guardar(fig,'13_perturbacoes_joelho')

    gerar_trajetorias_3d(relatorio, registos, pasta)


# Ponto central do programa: interpreta argumentos, escolhe entre
# executar testes e aproveitar resultados gravados, e escreve os outputs.
def main():
    import hashlib

    p=argparse.ArgumentParser(description=__doc__)
    # Número de processos paralelos, por defeito um.
    p.add_argument('--trabalhadores',type=int,default=1)
    # Permite ensaiar apenas uma articulação pelo seu nome interno.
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
    dados = DADOS
    graficos = GRAFICOS
    dados.mkdir(parents=True, exist_ok=True)
    graficos.mkdir(parents=True, exist_ok=True)
    name='perturbacoes_'+args.articulacao if args.articulacao else 'perturbacoes_dof'
    if args.casos_3d and not (args.apenas_3d or args.interativo_3d):
        p.error('--casos-3d requer --apenas-3d ou --interativo-3d.')
    if args.apenas_graficos or args.apenas_3d or args.interativo_3d:
        # Abre o JSON com o resumo e os indicadores de todos os casos.
        with (dados/(name+'.json')).open(encoding='utf-8') as f:
            relatorio=json.load(f)
        # Lê as matrizes NPZ correspondentes aos registos temporais.
        with np.load(dados/(name+'.npz')) as z:
            registos={k:z[k] for k in z.files if k not in ('nq','nv','colunas')}
            # Reintroduz dimensões nq e nv no relatório para reconstrução cinemática.
            relatorio['nq']=int(z['nq']);relatorio['nv']=int(z['nv'])
        if args.apenas_3d or args.interativo_3d:
            # Para 3D, passa opções de interação e de escolha dos ensaios.
            gerar_trajetorias_3d(relatorio,registos,graficos,
                                  interativo=args.interativo_3d,
                                  selecionados=args.casos_3d)
        else:
            # No outro modo, gera todos os gráficos quantitativos e 3D.
            gerar_graficos(relatorio,registos,graficos)
        return
    # No modo de testes, constrói a lista completa de graus de liberdade.
    selected=casos()
    # Caso tenha sido pedido um GDL específico, filtra a lista pelo nome.
    if args.articulacao:
        selected=[c for c in selected if c['nome']==args.articulacao]
        if not selected:p.error('Articulação desconhecida.')
    # No teste global verifica a premissa de 39 GDL do golfista.
    if name=='perturbacoes_dof' and len(selected)!=39:
        raise RuntimeError('Esperados 39 GDL no modelo atual.')
    # Executa primeiro a referência nominal, com perturbação nula.
    ref,base=executar(None)
    results=[];registos={'sem_perturbacao':base}
    # Reabre o modelo para comparar estados perturbados e nominais.
    sm=Simulacao(False);m=sm.m
    # Distribui os casos pelos processos de trabalho configurados.
    with ProcessPoolExecutor(max_workers=args.trabalhadores) as pool:
        # Recebe de cada processo um resumo r e uma matriz de amostras a.
        for r,a in pool.map(executar,selected):
            # Compara apenas as amostras comuns à série perturbada e nominal.
            # dq terá nv coordenadas de deslocamento generalizado.
            n=min(len(a),len(base));dq=np.zeros(m.nv);error=[]
            # Percorre pares de estados temporalmente alinhados por índice.
            for aa,bb in zip(a[:n],base[:n]):
                # mj_differentiatePos calcula uma diferença de configurações em nv,
                # tratando corretamente as rotações livres/quaterniões do MuJoCo.
                mujoco.mj_differentiatePos(m,dq,1.,bb[2:2+m.nq],aa[2:2+m.nq])
                # Extrai a diferença relativa ao grau de liberdade perturbado.
                error.append(dq[r['indice']])
            # Guarda o maior desvio absoluto dessa coordenada face ao nominal.
            r['desvio_max_dof_vs_nominal']=float(np.max(abs(np.asarray(error))))
            # As três primeiras coordenadas são deslocamentos em metros;
            # as restantes diferenças são rotações expressas em radianos.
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
    # Define os campos da tabela CSV
    fields=[x for x in results[0] if x!='posicao_bola_final_m']
    with (dados/(name+'.csv')).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore')
        w.writeheader();w.writerows(results)
    # Apaga o ficheiro temporário de progresso apenas após concluir.
    (dados/'perturbacoes_em_curso.json').unlink(missing_ok=True)
    print(f"Concluídos {len(results)} ensaios: {report['passaram']} passaram.")
    # Se foi pedida a opção --graficos, gera imediatamente os PNG.
    if args.graficos:
        # Fornece as dimensões do modelo necessárias à função de gráficos.
        report['nq'],report['nv']=m.nq,m.nv
        gerar_graficos(report,registos,graficos)


if __name__=='__main__':
    main()
