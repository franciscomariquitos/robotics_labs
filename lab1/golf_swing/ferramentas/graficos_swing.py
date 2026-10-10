"""Figuras PNG/PDF e CSV a partir dos estados medidos, sem suavizar o impacto."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import json,csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from caminhos import DADOS,GRAFICOS,preparar_outputs

BLUE='#126782';ORANGE='#de7b35';GREEN='#427b55';RED='#b33f45';GRAY='#73818a'
COLORS=['#d8dfe2','#f1deb9','#c5e0ee','#cbe3d1','#ddd0e8','#e6e8e9']
LABELS=['Preparação','Subida inicial','Descida','Saída / subida','Finalização','Repouso']
NAMES=['validacao_cotovelos','validacao_rapida','validacao_desvio_positivo','validacao_desvio_negativo']
LABELRUN=['Normal','Rápido','Bola +5 mm','Bola −5 mm']


def ler(nome):
    return json.loads((DADOS/(nome+'.json')).read_text(encoding='utf-8')),np.load(DADOS/(nome+'.npz'))


def guardar(fig,nome,titulo,nota=''):
    bottom=.35/fig.get_figheight()
    fig.set_layout_engine('constrained',rect=(0,bottom,1,1-bottom))
    fig.suptitle(titulo,fontsize=17,fontweight='bold',x=.06,ha='left')
    if nota:fig.text(.06,.08/fig.get_figheight(),nota,fontsize=8.5,color='#45545d',va='bottom')
    fig.savefig(GRAFICOS/(nome+'.png'),dpi=180,bbox_inches='tight',facecolor='white')
    plt.close(fig)
    print(nome,flush=True)

def decorar(ax,xlabel,ylabel,title=''):
    ax.set(xlabel=xlabel,ylabel=ylabel,title=title)
    ax.grid(alpha=.2,linewidth=.7)


def fases(ax,r,fim=6.5):
    ev=[dict(fase='ESTABILIZAR',instante_s=0)]+r['eventos']
    ordem=['ESTABILIZAR','SUBIR','DESCER','ACOMPANHAR','FINALIZAR','CONCLUIDO']
    for i,e in enumerate(ev):
        a=e['instante_s'];b=ev[i+1]['instante_s'] if i+1<len(ev) else fim
        if a<fim:ax.axvspan(a,min(b,fim),color=COLORS[ordem.index(e['fase'])],alpha=.55,zorder=0)
    ax.axvline(r['impacto_s'],color=RED,ls=':',lw=1.2)
    ax.set_xlim(0,fim)


def csv_dados(r,z):
    a=z['telemetria'];cols=z['colunas_telemetria']
    # Registo de leitura fácil a aproximadamente 100 Hz; o NPZ conserva
    # os 2000 Hz até 8 s, e o CSV do impacto mantém toda essa resolução.
    take=np.r_[True,np.diff(np.floor((a[:,0]+1e-8)*100))>0]
    np.savetxt(DADOS/'serie_temporal_normal.csv',a[take],delimiter=',',header=','.join(cols),comments='')
    mask=abs(a[:,0]-r['impacto_s'])<=.025
    np.savetxt(DADOS/'impacto_normal_2000Hz.csv',a[mask],delimiter=',',header=','.join(cols),comments='')
    q=z['amostras'];nq=int(z['nq']);nv=int(z['nv']);names=z['nomes_articulacoes']
    angles=np.rad2deg(q[:,1+z['indices_qpos']])
    torques=q[:,1+nq+nv:]
    np.savetxt(DADOS/'articulacoes_motores_normal.csv',np.c_[q[:,0],angles,torques],delimiter=',',
               header=','.join(['tempo_s']+[str(n)+'_graus' for n in names]+[str(n)+'_Nm' for n in names]),comments='')


def main():
    preparar_outputs()
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
                         'axes.spines.right':False,'axes.titleweight':'bold','axes.titlepad':12,
                         'pdf.fonttype':42,'savefig.pad_inches':.2})
    records=[ler(n) for n in NAMES];r,z=records[0];a=z['telemetria'];c=z['cinematica'];b=z['bracos'];m=z['metricas']
    ti=r['impacto_s'];fim=6.5
    csv_dados(r,z)
    fig,axes=plt.subplots(2,1,figsize=(11,8.2),layout='constrained')
    ax=axes[0];fases(ax,r,fim);mask=a[:,0]<=fim
    ax.plot(a[mask,0],a[mask,2],color=BLUE,label='Cabeça do taco',lw=1.8)
    ax.plot(a[mask,0],a[mask,3],color=ORANGE,label='Bola',lw=1.6)
    ax.legend(frameon=False,ncol=2,loc='upper right');decorar(ax,'Tempo (s)','Velocidade (m/s)','Movimento completo · ensaio normal')
    for e in r['eventos'][:4]:
        ax.text(e['instante_s']+.015,.97,e['fase'].capitalize(),transform=ax.get_xaxis_transform(),va='top',fontsize=8)
    ax=axes[1]
    for (rr,zz),label,col in zip(records[:2],LABELRUN[:2],[BLUE,ORANGE]):
        cc=zz['cinematica'];mask=(cc[:,4]==2)&(cc[:,0]<=rr['impacto_s']+1e-9)
        ax.plot(cc[mask,0]-rr['impacto_s'],cc[mask,1],color=col,label=label,lw=1.6)
    ax.axvline(0,color=RED,ls=':',lw=1);ax.legend(frameon=False)
    decorar(ax,'Tempo relativamente ao primeiro contacto (s)','Velocidade do taco (m/s)','Aproximação à bola · todas as amostras da descida')
    guardar(fig,'01_velocidade_tempo','Velocidade ao longo do tempo',
            'Dados físicos; a queda de velocidade no choque é visível. As cores de fundo indicam as fases do ensaio normal.')

    fig,axes=plt.subplots(2,2,figsize=(12,8.2),layout='constrained');ms=1000*(a[:,0]-ti);mask=(ms>=-10)&(ms<=22)
    ax=axes[0,0];ax.plot(ms[mask],a[mask,2],label='Taco',color=BLUE);ax.plot(ms[mask],a[mask,3],label='Bola',color=ORANGE)
    diag=np.loadtxt(DADOS/'diagnostico_impacto.csv',delimiter=',',skiprows=1)
    ax.plot(diag[:,1]*1000,diag[:,3],color=GRAY,ls='--',label='Comando pré-contacto mantido',lw=1.3)
    ax.set_xlim(-10,22);ax.legend(frameon=False,fontsize=8)
    decorar(ax,'Tempo relativamente ao contacto (ms)','Velocidade (m/s)',f"Perda no choque: {r['analise_impacto']['perda_no_contacto_percentagem']:.1f}%")
    ax=axes[0,1];ax.plot(ms[mask],a[mask,17],color=RED,label='Taco–bola: normal')
    ax.plot(ms[mask],a[mask,23],color=GRAY,label='Chão–bola: vertical',ls='--');ax.legend(frameon=False,fontsize=8)
    decorar(ax,'Tempo relativamente ao contacto (ms)','Força (N)','Pulso de contacto medido')
    ax=axes[1,0];ax.plot(ms[mask],a[mask,10],color=ORANGE,label='Translação');ax.plot(ms[mask],a[mask,11],color=BLUE,label='Rotação')
    ax.legend(frameon=False);decorar(ax,'Tempo relativamente ao contacto (ms)','Energia cinética da bola (J)','Energia transferida à bola')
    ax=axes[1,1];ax.plot(ms[mask],1000*a[mask,31],color=RED)
    decorar(ax,'Tempo relativamente ao contacto (ms)','Interpenetração geométrica (mm)','Contacto macio: limitação do modelo')
    for ax in axes.flat:ax.axvline(0,color=GRAY,ls=':',lw=1)
    guardar(fig,'02_impacto','O que acontece nos milissegundos do choque',
            'A curva tracejada repete 30 ms com os motores no comando anterior ao impacto. A deformação real da bola não é modelada.')

    fig,axes=plt.subplots(2,1,figsize=(11,8.2),layout='constrained')
    for ax in axes:fases(ax,r,fim)
    axes[0].plot(b[:,0],b[:,2],color=BLUE,label='Cotovelo esquerdo');axes[0].plot(b[:,0],b[:,3],color=ORANGE,label='Cotovelo direito')
    decorar(axes[0],'Tempo (s)','Flexão (°)','Os cotovelos dobram em momentos diferentes');axes[0].legend(frameon=False)
    for j,(label,col) in enumerate([('Bacia',BLUE),('Tronco',ORANGE),('Pé esquerdo',GRAY),('Pé direito',GREEN)]):
        axes[1].plot(m[:,0],m[:,10+j],color=col,label=label)
    decorar(axes[1],'Tempo (s)','Rotação em torno da vertical (°)','Rotação do corpo e dos apoios');axes[1].legend(frameon=False,ncol=4)
    guardar(fig,'03_cotovelos_rotacoes','Coordenação dos braços e do corpo',
            'Flexões articulares em graus; rotações dos corpos medidas no referencial global. Registo a 100 Hz.')

    fig,axes=plt.subplots(3,1,figsize=(11,9),layout='constrained')
    for ax in axes:fases(ax,r,fim)
    mask=a[:,0]<=fim
    axes[0].plot(a[mask,0],a[mask,24],color=BLUE,label='Pé esquerdo',lw=1)
    axes[0].plot(a[mask,0],a[mask,25],color=ORANGE,label='Pé direito',lw=1)
    axes[0].axhline(73.15*9.81,color=GRAY,ls=':',label='Peso jogador + taco')
    decorar(axes[0],'Tempo (s)','Reação normal (N)','Distribuição do apoio no chão');axes[0].legend(frameon=False,ncol=3)
    axes[1].plot(a[mask,0],a[mask,16],color=GREEN,label='Centro de massa')
    axes[1].plot(m[:,0],m[:,16],color=BLUE,label='Bacia');axes[1].legend(frameon=False)
    decorar(axes[1],'Tempo (s)','Altura (m)','Elevação durante a finalização')
    axes[2].plot(m[:,0],m[:,17],color=BLUE,label='Velocidade da bacia')
    axes[2].axhline(.06,color=GRAY,ls=':',label='Limiar de repouso do teste')
    axes[2].legend(frameon=False);decorar(axes[2],'Tempo (s)','Velocidade linear (m/s)','Movimento da base livre')
    guardar(fig,'04_equilibrio','Equilíbrio e transferência do apoio',
            'As reações resultam dos contactos MuJoCo. O limiar de repouso só é exigido no fim do ensaio, não durante o swing.')

    fig=plt.figure(figsize=(12,12),layout='constrained');gs=fig.add_gridspec(3,1,height_ratios=[1.1,1.1,3.8])
    ax1=fig.add_subplot(gs[0]);ax2=fig.add_subplot(gs[1]);ax3=fig.add_subplot(gs[2]);mask=a[:,0]<=fim
    for ax in [ax1,ax2]:fases(ax,r,fim)
    ax1.plot(a[mask,0],a[mask,26],color=BLUE,label='Potência líquida')
    ax1.fill_between(a[mask,0],0,a[mask,27],color=ORANGE,alpha=.2,label='Soma das potências positivas')
    ax1.legend(frameon=False,fontsize=8,ncol=2);decorar(ax1,'Tempo (s)','Potência mecânica (W)')
    dt=np.diff(a[:,0]);work=np.r_[0,np.cumsum(a[:-1,26]*dt)]
    ax2.plot(a[mask,0],work[mask],color=ORANGE,label='Trabalho líquido dos motores')
    mechanical=a[:,12]+a[:,13];ax2.plot(a[mask,0],mechanical[mask]-mechanical[0],color=BLUE,label='Variação de energia mecânica')
    ax2.legend(frameon=False,fontsize=8,ncol=2);decorar(ax2,'Tempo (s)','Energia / trabalho (J)')
    samples=z['amostras'];q=samples[samples[:,0]<=fim];nq=int(z['nq']);nv=int(z['nv']);names=z['nomes_articulacoes']
    frac=abs(q[:,1+nq+nv:])/np.max(abs(z['limites_motores']),axis=1)
    im=ax3.imshow(frac.T,origin='upper',aspect='auto',interpolation='nearest',extent=[q[0,0],q[-1,0],len(names)-.5,-.5],vmin=0,vmax=1,cmap='YlOrRd')
    ax3.set_yticks(np.arange(len(names)),[str(n).replace('_',' ') for n in names],fontsize=8)
    ax3.set_xlabel('Tempo (s)');ax3.set_title('Binário absoluto / limite de cada motor · 33 motores')
    fig.colorbar(im,ax=ax3,label='Fração do limite',pad=.015,shrink=.65)
    guardar(fig,'05_motores_energia','Esforço dos motores e balanço energético',
            'Potência = Σ τ·q̇. Trabalho integrado com os tempos reais. Atrito, amortecimento e contactos impedem a conservação isolada da energia mecânica.')

    fig,axes=plt.subplots(1,3,figsize=(14,5.7),layout='constrained')
    times=m[:,0];phase=np.zeros(len(m),int)
    for j,e in enumerate(r['eventos'],1):phase[times>=e['instante_s']]=j
    for j in [1,2,3,4]:
        keep=(phase==j)&(times<fim)
        axes[0].plot(m[keep,2],m[keep,3],color=[GRAY,ORANGE,BLUE,GREEN,'#895ba3'][j],label=LABELS[j],lw=1.7)
    axes[0].scatter([0],[.02135],color=RED,s=25,label='Bola inicial');axes[0].set_aspect('equal',adjustable='box');axes[0].legend(frameon=False,fontsize=8)
    decorar(axes[0],'y global (m)','z global (m)','Arco do centro da cabeça do taco')
    for (rr,zz),label,col in zip(records[:2],LABELRUN[:2],[BLUE,ORANGE]):
        cc=zz['cinematica'];keep=cc[:,4]==3
        axes[1].plot(cc[keep,0]-rr['impacto_s'],1000*(cc[keep,2]-rr['raio_saida_alvo_m']),color=col,label=label)
    axes[1].axhline(15,color=GRAY,ls=':',label='Tolerância do teste');axes[1].legend(frameon=False,fontsize=8)
    decorar(axes[1],'Tempo após contacto (s)','Variação da distância ao peito (mm)','Conservação do raio na saída')
    keep=(a[:,0]>=ti)&(a[:,0]<=ti+.18)
    axes[2].plot(a[keep,8],100*a[keep,9],color=ORANGE,label='Centro da bola')
    axes[2].axhline(2.135,color=GRAY,ls=':',label='Raio da bola');axes[2].legend(frameon=False,fontsize=8)
    decorar(axes[2],'Avanço da bola, y (m)','Altura do centro (cm)','Trajetória inicial da bola')
    guardar(fig,'06_trajetoria_raio','Geometria do gesto e saída da bola',
            'O raio constante aplica-se à fase ACOMPANHAR. O modelo não inclui aerodinâmica; a trajetória da bola não prevê a distância de um drive real.')

    pert=json.loads((DADOS/'perturbacoes_dof.json').read_text());tests=pert['ensaios'];vref=pert['referencia']['velocidade_bola_max_m_s']
    names=[t['nome'].replace('_',' ') for t in tests];y=np.arange(len(tests));dv=[100*(t['velocidade_bola_max_m_s']/vref-1) for t in tests]
    fig,axes=plt.subplots(1,2,figsize=(13,13),gridspec_kw={'width_ratios':[1.9,1]},layout='constrained')
    axes[0].barh(y,dv,color=[BLUE if t['passou'] else RED for t in tests],height=.65)
    axes[0].set_yticks(y,names,fontsize=9);axes[0].set_ylim(len(tests)-.5,-.5);axes[0].axvline(0,color=GRAY,lw=1)
    decorar(axes[0],'Variação do pico de velocidade da bola (%)','','Efeito face ao ensaio sem perturbação')
    axes[0].legend(handles=[Line2D([0],[0],color=BLUE,lw=6,label='Passou todos os critérios'),Line2D([0],[0],color=RED,lw=6,label='Pelo menos uma limitação')],loc='upper left',fontsize=8,frameon=True)
    matrix=np.array([[t['atingiu_bola'],t['concluiu'],t['seguro'],t['falhas_qp']==0,t['velocidade_base_max_ultimos_05s_m_s'] is not None and t['velocidade_base_max_ultimos_05s_m_s']<.08] for t in tests])
    from matplotlib.colors import ListedColormap
    axes[1].imshow(matrix,aspect='auto',cmap=ListedColormap(['#c95656','#70a285']),vmin=0,vmax=1,interpolation='nearest')
    axes[1].set_xticks(range(5),['Acertou\nna bola','Concluiu','Sem queda/\ncolisão','QP sem\nfalhas','Repouso'],fontsize=8)
    axes[1].set_yticks([]);axes[1].set_title(f"{pert['passaram']} / {pert['total']} passaram todos os critérios")
    for i in range(len(tests)):
        for j in range(5):axes[1].text(j,i,'✓' if matrix[i,j] else '×',color='white',ha='center',va='center',fontsize=10)
    guardar(fig,'07_perturbacoes_dof','Perturbações: resultados e limites de robustez',
            'Um DOF de cada vez; impulso oscilante a 8 Hz durante 0,25 s. Ensaios de 8 s. Vermelho inclui interrupção por inviabilidade do controlador.')

    fig,axes=plt.subplots(2,2,figsize=(11,8),layout='constrained');x=np.arange(4)
    metrics=[('velocidade_taco_pre_impacto_m_s','Velocidade do taco antes do contacto','m/s',1),('velocidade_bola_max_m_s','Pico de velocidade da bola','m/s',1),('erro_raio_saida_max_m','Erro máximo do raio de saída','mm',1000),('perda','Perda de velocidade durante o choque','%',1)]
    for ax,(key,title,unit,scale) in zip(axes.flat,metrics):
        values=[(rr['analise_impacto']['perda_no_contacto_percentagem'] if key=='perda' else rr[key])*scale for rr,_ in records]
        bars=ax.bar(x,values,color=[BLUE,ORANGE,GREEN,GRAY],width=.6)
        ax.bar_label(bars,fmt='%.2f',padding=4,fontsize=10);ax.set_xticks(x,LABELRUN,fontsize=9)
        ax.set_ylim(0,max(values)*1.2);decorar(ax,'',unit,title)
    guardar(fig,'08_comparacao_ensaios','Comparação dos quatro ensaios de validação',
            'Normal: 60 s. Restantes: 15 s. Os critérios de aprovação e todas as medições estão nos JSON; a perda no choque não é ocultada.')


if __name__=='__main__':main()
