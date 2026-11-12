"""Plot saved controller Sim targets; never connects or moves a robot."""
import argparse
import json
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

sys.path.insert(0,str((Path(__file__).resolve().parents[2] / 'entrega')))
from lite6lab.core.kinematics import Kinematics
from lite6lab.analysis.positive_acceleration import tangential_acceleration


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('review',type=Path)
    args=parser.parse_args()
    review=json.loads(args.review.read_bytes())
    if review['source']!='UFACTORY_STUDIO_SIMULATION' or not review['capture_complete']:
        raise ValueError('Complete controller Sim capture required')
    t,q,qd,qdd=[np.asarray(review[k]) for k in ('t_s','q_rad','target_qd_rad_s','target_qdd_rad_s2')]
    kin=Kinematics('mjcf',tcp_offset=[0,0,0])
    speed=np.array([np.linalg.norm(kin.jacobian(x)[:3]@v) for x,v in zip(q,qd)])
    acceleration=tangential_acceleration(kin,q,qd,qdd)
    median=np.array([np.median(speed[np.searchsorted(t,x-.04):np.searchsorted(t,x+.04,side='right')]) for x in t])
    fig,axes=plt.subplots(3,1,figsize=(12,10),sharex=True,layout='constrained')
    axes[0].plot(t,100*speed,lw=.7,alpha=.5,label='Alvo nativo sem filtro')
    axes[0].plot(t,100*median,lw=1,label='Mediana 80 ms: apenas visualização')
    axes[0].axhline(50,color='red',ls='--',label='Limite configurado 50 cm/s')
    axes[0].set_ylabel('Velocidade TCP (cm/s)')
    axes[1].plot(t,acceleration,lw=.6,label='Aceleração tangencial alvo sem filtro')
    axes[1].set_ylabel('Aceleração TCP (m/s²)')
    for i in range(6):axes[2].plot(t,np.rad2deg(qd[:,i]),lw=.8,label=f'J{i+1}')
    axes[2].set_ylabel('Velocidade articular (°/s)');axes[2].set_xlabel('Tempo do controlador (s)')
    for ax in axes:ax.grid(alpha=.25);ax.legend(fontsize=8)
    fig.suptitle(f'{args.review.stem}: {t[-1]-t[0]:.2f} s\nAlvos Studio Sim do controlador; não é medição física')
    for suffix in ('.png','.pdf'):
        output=args.review.with_name(args.review.stem+'-tcp-juntas'+suffix)
        if output.exists():raise FileExistsError(output)
        fig.savefig(output,dpi=150)
    plt.close(fig)


if __name__=='__main__':main()
