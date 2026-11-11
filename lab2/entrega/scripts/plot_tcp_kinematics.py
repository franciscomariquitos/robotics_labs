"""Plot linear TCP speed and acceleration from saved evidence; no SDK or dynamics."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg

LAB=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(LAB))
from lite6lab.core.kinematics import Kinematics
from lite6lab.io import write_new


def tcp_vectors(kin,q,qd,qdd=None):
    velocity=np.array([kin.jacobian(a)[:3]@b for a,b in zip(q,qd)])
    if qdd is None:
        return velocity
    # Directional derivative of the translational Jacobian along qdot.
    # This includes centripetal acceleration: it is NOT d||v||/dt.
    h=1e-4
    acceleration=np.array([
        kin.jacobian(a)[:3]@c+
        ((kin.jacobian(a+h*b)[:3]-kin.jacobian(a-h*b)[:3])/(2*h))@b
        for a,b,c in zip(q,qd,qdd)])
    return velocity,acceleration


def export_csv(path,t,v,ta,a):
    with path.open('x',newline='',encoding='utf-8') as stream:
        writer=csv.writer(stream)
        writer.writerow(['quantity','t_s','x_SI','y_SI','z_SI','magnitude_SI','unit'])
        for name,times,values,unit in [('velocity',t,v,'m/s'),('acceleration',ta,a,'m/s^2')]:
            writer.writerows([name,float(stamp),*map(float,row),float(np.linalg.norm(row)),unit]
                             for stamp,row in zip(times,values))


def axes_pair(title):
    figure=Figure(figsize=(11,7),layout='constrained');FigureCanvasAgg(figure)
    axes=figure.subplots(2,1,sharex=True)
    axes[0].set_ylabel('Velocidade linear TCP (cm/s)')
    axes[1].set_ylabel('Aceleracao linear TCP (m/s²)')
    axes[1].set_xlabel('Tempo (s)')
    for ax in axes:
        ax.grid(alpha=.25)
    axes[0].axhline(50.,color='#b02a35',linestyle='--',label='Teto TCP: 50 cm/s')
    figure.suptitle(title)
    return figure,axes


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timing',type=Path,default=LAB/'experiments/docker_virtual/20261111-continuous-timing')
    parser.add_argument('--capture',type=Path,default=LAB/'results/docker/20261111/c2-servo-100hz-02/capture.json')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    planned=np.load(args.timing/'trajectory.npz');simulation=np.load(args.timing/'simulation-motion.npz')
    capture=json.loads(args.capture.read_bytes())
    if capture.get('execution_method')!='MODE1_C2_SERVO' or not capture.get('capture_complete'):
        raise ValueError('Expected saved complete virtual servo capture')
    kin=Kinematics('mjcf')
    tp,ts=planned['t'],simulation['t']
    vp,ap=tcp_vectors(kin,planned['q'],planned['qd'],planned['qdd'])
    vs=tcp_vectors(kin,simulation['q'],simulation['qd'])
    tas=(ts[1:]+ts[:-1])/2
    acc_sim=np.diff(vs,axis=0)/np.diff(ts)[:,None]
    # Validate Jdot*qdot against independent FK second differences at interior
    # knots of the analytic retimed curve. No motion or new integration occurs.
    from lite6lab.swing.approved_swing import load_approved
    from lite6lab.robot.path_retiming import RetimedPath
    (swing,original),identity=load_approved()
    timing=json.loads((args.timing/'retiming.json').read_bytes())
    curve=RetimedPath(original,timing['nodes'],timing['slowness'])
    check_t=np.linspace(.05,curve.duration-.05,31)
    _,check_a=tcp_vectors(kin,curve.at(check_t),curve.at(check_t,1),curve.at(check_t,2))
    h=1e-4
    fk=lambda t: np.array([kin.fk(q)[:3,3] for q in curve.at(t)])
    check_fd=(fk(check_t+h)-2*fk(check_t)+fk(check_t-h))/h**2
    derivative_error=float(np.max(np.linalg.norm(check_a-check_fd,axis=1)))
    if derivative_error>1e-3:
        raise RuntimeError('Independent TCP acceleration calculation disagrees with FK')
    t=np.asarray(capture['t_s']);q=np.asarray(capture['q_rad'])
    if not np.isfinite(q).all() or not np.all(np.diff(t)>0):
        raise ValueError('Invalid saved Docker positions/timestamps')
    position=np.array([kin.fk(row)[:3,3] for row in q])
    tv=(t[1:]+t[:-1])/2
    vd=np.diff(position,axis=0)/np.diff(t)[:,None]
    ta=(tv[1:]+tv[:-1])/2
    ad=np.diff(vd,axis=0)/np.diff(tv)[:,None]
    fig,axes=axes_pair('TCP | curva de 12,70 s e simulacao guardada | modelo nominal')
    axes[0].plot(tp,np.linalg.norm(vp,axis=1)*100,label='Planeado',color='#1766a3')
    axes[0].plot(ts,np.linalg.norm(vs,axis=1)*100,label='MuJoCo guardado',color='#dc7900',alpha=.8)
    axes[1].plot(tp,np.linalg.norm(ap,axis=1),label='Planeado: J qdd + Jdot qd',color='#1766a3')
    axes[1].plot(tas,np.linalg.norm(acc_sim,axis=1),label='MuJoCo: derivada vetorial de v, ~100 Hz',color='#dc7900',alpha=.8)
    for ax in axes:
        ax.relim();ax.autoscale_view();ax.set_ylim(bottom=0);ax.legend(fontsize=9)
    fig.savefig(args.output/'tcp_planeado_simulacao.png',dpi=160)
    fig,axes=axes_pair('TCP | Docker: diferencas finitas brutas dos alvos | sem qualificacao fisica')
    axes[0].plot(tv,np.linalg.norm(vd,axis=1)*100,label='Docker bruto; todos os picos',color='#7352a3',linewidth=.7)
    axes[1].plot(ta,np.linalg.norm(ad,axis=1),label='Docker bruto; todos os picos',color='#7352a3',linewidth=.7)
    for ax in axes:
        ax.relim();ax.autoscale_view();ax.set_ylim(bottom=0);ax.legend(fontsize=9)
    fig.savefig(args.output/'tcp_docker_bruto.png',dpi=160)
    export_csv(args.output/'tcp_planeado.csv',tp,vp,tp,ap)
    export_csv(args.output/'tcp_simulacao.csv',ts,vs,tas,acc_sim)
    export_csv(args.output/'tcp_docker_bruto.csv',tv,vd,ta,ad)
    metrics=dict(source='SAVED_TCP_LINEAR_KINEMATICS',physical_joint_measurements=False,
        definitions=dict(speed='Norm of the TCP linear velocity vector, cm/s in plots, m/s in CSV',
            acceleration='Norm of the TCP linear acceleration vector, m/s²; includes change of direction',
            tcp='TCP point of the pinned nominal model',docker='FK of raw controller TARGET positions; no smoothing'),
        planned=dict(max_speed_cm_s=float(np.linalg.norm(vp,axis=1).max()*100),
                     max_acceleration_m_s2=float(np.linalg.norm(ap,axis=1).max())),
        simulation_sampled=dict(max_speed_cm_s=float(np.linalg.norm(vs,axis=1).max()*100),
                                max_acceleration_m_s2=float(np.linalg.norm(acc_sim,axis=1).max()),
                                period_s=float(np.diff(ts).max())),
        docker_raw=dict(max_speed_cm_s=float(np.linalg.norm(vd,axis=1).max()*100),
                        max_acceleration_m_s2=float(np.linalg.norm(ad,axis=1).max())),
        validation=dict(independent_acceleration_max_error_m_s2=derivative_error,checks=31),
        tcp_acceleration_limit_m_s2=None,
        limitations=['No physical TCP acceleration limit was inferred from the 50 cm/s speed limit.',
                     'Sampled maxima may differ from the full 500 Hz dynamics metrics.',
                     'Docker differences include timing/sample artefacts and are not physical motor measurements.'])
    write_new(args.output/'metrics.json',metrics)
    inputs=[args.timing/'trajectory.npz',args.timing/'simulation-motion.npz',args.timing/'retiming.json',args.capture]
    write_new(args.output/'manifest.json',dict(source=metrics['source'],hardware_qualified=False,
        inputs={str(p.resolve().relative_to(LAB)):hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs},
        code_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in args.output.iterdir() if p.is_file()}))
    print(json.dumps(metrics,indent=2))


if __name__=='__main__':main()
