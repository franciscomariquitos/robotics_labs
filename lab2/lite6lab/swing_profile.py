"""Build the edited swing without importing study/rendering entry points."""
from .locked_finish import LockedFinish
from .open_finish import OpenFinish
from .continuous_followthrough import ContinuousFollowThrough
from .passage_smoothing import SmoothedPassage
from .swing_clock import RetimedSwing
from .upswing_timing import UpswingTiming
from .coordinated_roll import CoordinatedRoll
from .curved_finish import CurvedFinish
from .phase_clock import PhaseClock


def build(config):
    path = LockedFinish(config['base_controls'])
    path = SmoothedPassage(path, **config['passage'])
    if 'continuous_finish' in config:
        path = ContinuousFollowThrough(path, **config['continuous_finish'])
    else:
        path = OpenFinish(path, config['finish_deg'], roll_fraction=config['roll_fraction'],
                          shoulder_delta_deg=config.get('shoulder_delta_deg', 0.))
    if 'transition_bridge' in config:
        path = SmoothedPassage(path, **config['transition_bridge'])
    if 'curved_finish' in config:
        path = CurvedFinish(path, **config['curved_finish'])
    if 'phase_clock' in config:
        plan = PhaseClock(path, config['duration_s'], **config['phase_clock'])
    else:
        plan = RetimedSwing(path, config['duration_s'], **config['clock'])
    if 'upswing_timing' in config:
        plan = UpswingTiming(plan, **config['upswing_timing'])
    return CoordinatedRoll(plan, **config['coordinated_roll']) if 'coordinated_roll' in config else plan
