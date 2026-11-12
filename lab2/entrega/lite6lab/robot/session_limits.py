"""Separate commanded speed from the manufacturer feedback acceptance limit."""
import math


def joint_acceptance_cap(config, nominal_joint_limits=False):
    policy = config.get('joint_speed_acceptance_policy', 'project')
    if policy not in ('project', 'manufacturer_180_deg_s'):
        raise ValueError('Unknown joint speed acceptance policy')
    return math.pi if nominal_joint_limits or policy == 'manufacturer_180_deg_s' else 1.


def command_joint_speed(config):
    value = config.get('command_joint_speed_limit_rad_s', config['joint_speed_limit_rad_s'])
    policy=config.get('command_limits_policy','project')
    if policy not in ('project','nominal_lite6'):raise ValueError('Unknown command limits policy')
    cap=math.pi if policy=='nominal_lite6' else 1.
    if not isinstance(value, (float, int)) or not math.isfinite(value) or not 0 < value <= min(cap, config['joint_speed_limit_rad_s']):
        raise ValueError('Invalid commanded joint speed limit')
    return value


def clearance_margin(value=.008):
    if not isinstance(value, (float, int)) or not math.isfinite(value) or value < 0:
        raise ValueError('Extra model clearance must be finite and nonnegative')
    return float(value)
