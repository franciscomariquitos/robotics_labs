"""Keep the mounted gripper geometry separate from a reviewed TCP coordinate.

For the 100 mm axial TCP, reserve a global rotational-offset speed bound:
|v_active| <= |v_nominal| + |r_active-r_nominal| sum(|qd|).
This is a velocity bound, not a tool-geometry or physical calibration approval.
"""
import numpy as np
from ..core.kinematics import Kinematics, transform, validate_transform

POLICY = 'axial_tcp_100mm_original_narrow_gripper'


def validate_frame(config):
    frame = validate_transform(config['T_flange_tcp'])
    legacy = (np.eye(4), transform(p=[0, 0, .0811]))
    if any(np.allclose(frame, f, atol=1e-6, rtol=0) for f in legacy):
        return frame
    if (config.get('active_tcp_policy') != POLICY or
            not np.allclose(frame, transform(p=[0, 0, .1]), atol=1e-8, rtol=0)):
        raise ValueError('Active controller TCP frame requires revalidation')
    return frame


def planning_tcp_cap(config):
    frame = validate_frame(config)
    cap = float(config['tcp_speed_limit_m_s'])
    # Preserve legacy behavior. New frame support never expands a legacy cap.
    if config.get('active_tcp_policy') != POLICY:
        return cap
    distance = float(np.linalg.norm(frame[:3, 3] - [0, 0, .0811]))
    reserve = distance * 6 * float(config['joint_speed_limit_rad_s'])
    if not np.isfinite([cap, reserve]).all() or cap <= reserve:
        raise ValueError('No positive nominal TCP speed budget after offset reserve')
    return cap - reserve


def review_kinematics(config):
    frame = validate_frame(config)
    if config.get('active_tcp_policy') != POLICY:
        return Kinematics('mjcf')
    return Kinematics('mjcf', tcp_offset=frame[:3, 3])


def review_binding(config):
    """A native review of the new TCP must bind the tool and its speed policy."""
    if config.get('active_tcp_policy') != POLICY:
        return None
    validate_frame(config)
    return {k: config[k] for k in ('active_tcp_policy', 'T_flange_tcp',
        'payload_kg', 'payload_cog_mm', 'controller_world_offset_mm_rad',
        'joint_speed_limit_rad_s', 'joint_acc_limit_rad_s2', 'tcp_speed_limit_m_s')}


def validate_reduced_caps(config, reduced):
    expected = config.get('reviewed_controller_reduced_caps')
    if (len(reduced) < 4 or reduced[0] != 1 or not isinstance(expected, dict) or
            not np.allclose([reduced[2]/1000, reduced[3]],
                [expected.get('tcp_m_s', -1), expected.get('joint_rad_s', -1)], atol=1e-6, rtol=0) or
            not 0 < config['tcp_speed_limit_m_s'] <= reduced[2]/1000+1e-8 or
            not 0 < config['joint_speed_limit_rad_s'] <= reduced[3]+1e-8):
        raise RuntimeError('Active-TCP execution needs unchanged reviewed reduced-mode caps supporting the software limits')
