"""Generate a bounded continuous timing candidate offline; never connect to SDK."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.interpolate import PchipInterpolator

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
from lite6lab.swing.approved_swing import load_approved
from lite6lab.robot.path_retiming import optimize, RetimingLimits
from lite6lab.core.kinematics import Kinematics
from lite6lab.io import write_new


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    (swing, original), identity = load_approved()
    kin = Kinematics('mjcf')
    # Evaluate geometric TCP gain once on a dense fixed parameter grid. The
    # subsequent independent audit computes exact Jacobians at every time sample.
    s = np.unique(np.r_[np.linspace(0, original.duration, 2401), original.times])
    gain = np.array([np.linalg.norm(kin.jacobian(q)[:3]@v)
                     for q, v in zip(original.at(s), original.at(s, 1))])
    print('Optimizing continuous timing with joint 0.64 rad/s, acceleration 1, TCP 0.5 m/s', flush=True)
    path, metrics = optimize(original, PchipInterpolator(s, gain), RetimingLimits())
    t = np.linspace(0., path.duration, int(np.ceil(path.duration*100))+1)
    q, qd = path.at(t), path.at(t, 1)
    exact_tcp = max(float(np.linalg.norm(kin.jacobian(a)[:3]@b)) for a, b in zip(q, qd))
    if exact_tcp > .5:
        raise RuntimeError('Exact sampled TCP validation failed')
    metrics.update(exact_sampled_tcp_speed_m_s=exact_tcp, source='OFFLINE_C2_PATH_RETIMING',
                   reference=identity, streaming_period_s=float(np.max(np.diff(t))),
                   endpoint_velocity_rad_s=path.at(np.array([0., path.duration]), 1).tolist(),
                   endpoint_acceleration_rad_s2=path.at(np.array([0., path.duration]), 2).tolist())
    np.savez_compressed(args.output/'trajectory.npz', t=t, q=q, qd=qd, qdd=path.at(t, 2))
    write_new(args.output/'retiming.json', dict(nodes=path.slowness.x.tolist(),
              slowness=path.slowness(path.slowness.x).tolist(), metrics=metrics))
    write_new(args.output/'servo-targets.json', dict(source='OFFLINE_C2_PATH_RETIMING',
              hardware_qualified=False, limits=vars(RetimingLimits()), reference=identity,
              t_s=t.tolist(), q_rad=q.tolist(), duration_s=path.duration,
              address_rad=q[0].tolist(), final_rad=q[-1].tolist(), ball_m=swing.ball.tolist()))
    write_new(args.output/'manifest.json', dict(source='OFFLINE_C2_PATH_RETIMING',
              files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in args.output.iterdir() if p.is_file()},
              code={str(p.relative_to(LAB)):hashlib.sha256(p.read_bytes()).hexdigest() for p in
                    [Path(__file__), LAB/'lite6lab/robot/path_retiming.py']}, hardware_qualified=False))
    print(json.dumps(metrics, indent=2), flush=True)


if __name__ == '__main__':
    main()
