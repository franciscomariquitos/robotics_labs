"""Compare before/after downswing clocks without hiding braking."""
import json,sys
from pathlib import Path
import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg
BASE=Path(__file__).resolve().parents[1]
out=BASE/'results/analysis/20261111-speed-priority';out.mkdir(exist_ok=False)
fig=Figure(figsize=(12,8),layout='constrained');FigureCanvasAgg(fig);axes=fig.subplots(2,2)
report={}
for row,(kind,old) in enumerate([('configured','accelerating-configured-final'),('nominal','accelerating-nominal-v3')]):
 report[kind]={}
 for label,name in [('Anterior',old),('Novo','speed-priority-'+kind)]:
  folder=BASE/'experiments/docker_virtual'/('20261111-'+name)
  audit=json.loads((folder/'realism-audit.json').read_bytes());data=np.genfromtxt(folder/'speed-and-acceleration.csv',delimiter=',',names=True)
  top,impact=audit['downswing_interval_s'];down=(data['t_s']>=top)&(data['t_s']<=impact)
  t=data['t_s'][down]-impact;v=data['tcp_speed_m_s'][down];a=data['tangential_acceleration_m_s2'][down]
  report[kind][label]=dict(total_duration_s=float(data['t_s'][-1]),downswing_duration_s=impact-top,mean_downswing_cm_s=float(np.trapezoid(v,t)/(t[-1]-t[0])*100),peak_downswing_cm_s=audit['maximum_downswing_tcp_speed_cm_s'],impact_cm_s=audit['impact_tcp_speed_cm_s'],minimum_tangential_acceleration_m_s2=float(a.min()))
  axes[row,0].plot(t,v*100,label=label);axes[row,1].plot(t,a,label=label)
 axes[row,0].axhline(50,color='red',ls='--',label='Limite 50 cm/s');axes[row,0].set_ylabel(kind+' TCP (cm/s)');axes[row,1].set_ylabel('Aceleracao tangencial (m/s?)')
 for ax in axes[row]:ax.grid(alpha=.25);ax.legend();ax.set_xlabel('Tempo ate passagem pela bola (s)')
fig.suptitle('Downswing: prioridade a rapidez; travagem suave permitida | referencia analitica')
fig.savefig(out/'comparison.png',dpi=150)
(out/'comparison.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
