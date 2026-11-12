"""Reassess saved Docker speed peaks without changing the original evidence."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

LAB = (Path(__file__).resolve().parents[2] / 'entrega')
sys.path.insert(0, str(LAB))
from lite6lab.core.kinematics import Kinematics
from lite6lab.io import write_new
from lite6lab.robot.transient_speed import assess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    capture_bytes = (args.folder/'capture.json').read_bytes()
    capture = json.loads(capture_bytes)
    original = json.loads((args.folder/'experimental-qualification.json').read_bytes())
    if (capture['source'] != 'UFACTORY_DOCKER_VIRTUAL_FEEDBACK' or
            capture.get('physical_motion') is not False or
            hashlib.sha256(capture_bytes).hexdigest() != original['capture_sha256']):
        raise ValueError('Matching isolated Docker evidence required')
    kin = Kinematics('mjcf', tcp_offset=[0, 0, 0])
    speed = np.array([np.linalg.norm(kin.jacobian(q)[:3]@v)
                      for q, v in zip(capture['q_rad'], capture['target_qd_rad_s'])])
    transient = assess(capture['t_s'], speed, .5)
    checks = dict(original['checks'])
    checks.pop('raw_tcp_speed')
    checks['no_sustained_virtual_tcp_excess'] = transient['passed']
    result = dict(source='DOCKER_VIRTUAL_TRANSIENT_REASSESSMENT',
                  passed=all(checks.values()), checks=checks,
                  tcp_transients=transient, physical_execution_ready=False,
                  hardware_qualified=False, capture_sha256=original['capture_sha256'],
                  note='Only the virtual isolated-peak gate changes. Original evidence retained.')
    write_new(args.folder/'virtual-transient-assessment.json', result)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
