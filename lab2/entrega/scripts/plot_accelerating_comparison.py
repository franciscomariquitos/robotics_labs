"""Saved dynamic evidence: TCP speed and tangential acceleration, no rerun."""
import argparse,json,sys
from pathlib import Path
import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg
LAB=Path(__file__).resolve().parents[1];sys.path.insert(0,str(LAB))
from lite6lab.core.kinematics import Kinematics
from lite6lab.io import write_new

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    kin=Kinematics('mjcf');fig=Figure(figsize=(14,8),layout='constrained');FigureCanvasAgg(fig);axes=fig.subplots(2,2)
    reports={}
    for col,(name,label) in enumerate([('20261111-accelerating-configured-final','Saved joint cap 0.64 rad/s'),('20261111-accelerating-nominal-v3','CONDITIONAL higher joint limits')]):
        folder=LAB/'experiments/docker_virtual'/name
        ref=np.genfromtxt(folder/'speed-and-acceleration.csv',delimiter=',',names=True)
        a=np.load(folder/'simulation-motion.npz');t=a['t']
        v=np.array([np.linalg.norm(kin.jacobian(q)[:3]@qd) for q,qd in zip(a['q'],a['qd'])])
        at=np.diff(v)/np.diff(t);ta=(t[1:]+t[:-1])/2
        audit=json.loads((folder/'realism-audit.json').read_bytes());top,impact=audit['downswing_interval_s']
        down=(t>=top)&(t<=impact);da=(ta>=top)&(ta<=impact)
        report=dict(source='SAVED_MUJOCO_ACTUAL_VELOCITY_AUDIT',duration_s=float(t[-1]),
            reference_top_tcp_speed_cm_s=audit['top_tcp_speed_cm_s'],reference_impact_tcp_speed_cm_s=audit['impact_tcp_speed_cm_s'],
            minimum_measured_downswing_acceleration_m_s2=float(at[da].min()),
            maximum_measured_downswing_acceleration_m_s2=float(at[da].max()),
            downswing_negative_acceleration_fraction=float(np.mean(at[da]<-2e-5)),
            maximum_measured_downswing_drop_cm_s=float(np.max(np.maximum.accumulate(v[down])-v[down])*100),
            maximum_simulated_tcp_speed_cm_s=float(v.max()*100),
            passed=bool(at[da].min()>0),filtered=False,physical_execution_ready=False,
            scope='500 Hz dynamic model velocities, not Docker targets or physical motor measurements')
        reports[name]=report
        np.savetxt(args.output/(name+'-speed.csv'),np.column_stack([t,v]),delimiter=',',header='t_s,tcp_speed_m_s',comments='')
        np.savetxt(args.output/(name+'-acceleration.csv'),np.column_stack([ta,at]),delimiter=',',header='t_s,tangential_acceleration_m_s2',comments='')
        axes[0,col].plot(ref['t_s'],ref['tcp_speed_m_s']*100,label='Analytic reference',alpha=.65)
        axes[0,col].plot(t,v*100,label='Dynamic simulation',ls='--')
        axes[0,col].axhline(50,color='#b03030',ls=':',label='TCP ceiling 50 cm/s')
        axes[0,col].set(title=label+'; '+format(t[-1],'.2f')+' s',ylabel='TCP speed (cm/s)',ylim=(0,52))
        axes[1,col].plot(ref['t_s'],ref['tangential_acceleration_m_s2'],label='Analytic reference',alpha=.65)
        axes[1,col].plot(ta,at,label='Dynamic simulation, no filtering',ls='--')
        axes[1,col].axhline(0,color='black',lw=.8);axes[1,col].set(xlabel='Time (s)',ylabel='Tangential acceleration (m/s^2)')
        for ax in axes[:,col]:
            ax.axvspan(top,impact,color='#4baf70',alpha=.12,label='Downswing')
            ax.axvline(impact,color='#b03030',ls='--',label='Virtual ball passage');ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('Positive downswing acceleration: reference AND dynamic simulation; no physical approval')
    fig.savefig(args.output/'speed-and-acceleration.png',dpi=150)
    write_new(args.output/'dynamics-downswing-audit.json',reports)
    print(json.dumps(reports,indent=2))

if __name__=='__main__':main()
