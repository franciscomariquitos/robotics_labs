"""Prepare a live non-motion task before pausing and filling the native queue.

The observed controller does not retain motion commands in an empty pause.
It does retain them behind an active sleep instruction, until that instruction
expires. Therefore admission and resume must finish before the hold expires.
The initial hold is not part of the swing time base.
"""
import numpy as np

from . import diagnostics as diag
from .hardware import checked

STARTUP_HOLD_S = 12.
PRELOAD_TIMEOUT_S = 10.
PRELOAD_STRATEGY = 'active_nonmotion_hold_then_owned_pause_v1'


def begin(arm, plan, journal, state, clock, sleep):
    """Start a non-motion hold, confirm it is active, then own a stationary pause."""
    if (plan.get('startup_hold_s') != STARTUP_HOLD_S
            or plan.get('preload_timeout_s') != PRELOAD_TIMEOUT_S
            or plan.get('preload_strategy') != PRELOAD_STRATEGY):
        raise ValueError('Unreviewed native preload protocol')
    value = state((2,))
    if diag.read_value(arm, 'get_cmdnum') != 0:
        raise RuntimeError('Empty queue required before non-motion startup hold')
    start_q = np.asarray(value['q_measured_rad'])
    began = clock()
    checked(arm.set_pause_time(STARTUP_HOLD_S, wait=False), 'start non-motion preload hold')
    ready_deadline = began + 1.
    while True:
        value = state((1, 2))
        queue = diag.read_value(arm, 'get_cmdnum')
        if np.max(abs(np.asarray(value['q_measured_rad']) - start_q)) > .001:
            raise RuntimeError('Robot moved during non-motion startup hold')
        if value['state'] == 1 and queue == 0:
            break
        if queue not in (0, 1) or clock() >= ready_deadline:
            raise RuntimeError('Active non-motion startup hold was not confirmed')
        sleep(.005)
    checked(arm.set_state(3), 'pause our active non-motion preload hold')
    value = state((3,))
    if diag.read_value(arm, 'get_cmdnum') != 0:
        raise RuntimeError('Unexpected queue before native motion admission')
    journal.write('nonmotion_hold_paused', **value, startup_hold_s=STARTUP_HOLD_S,
                  preload_strategy=PRELOAD_STRATEGY)
    return began


def check_resume_deadline(began, clock):
    """Leave a margin before expiry; never resume an expired preload hold."""
    if clock() - began >= PRELOAD_TIMEOUT_S:
        raise TimeoutError('Preload hold admission deadline exceeded; refusing resume')


def wait_for_motion_window(arm, plan, journal, state, began, clock, sleep,
                           allow_resume_transition=False):
    """Observe the stationary remainder after resume, before recording swing time."""
    earliest_expiry = began + STARTUP_HOLD_S
    transition_deadline = clock() + .5
    resumed = False
    while clock() < earliest_expiry:
        value = state((0, 1, 2) if allow_resume_transition and not resumed else (1, 2))
        queue = diag.read_value(arm, 'get_cmdnum')
        observed = clock()
        journal.write('startup_hold_feedback', **value, queue_count=queue,
                      time_since_hold_s=observed - began)
        # A synchronous read can straddle the earliest expiry boundary.
        if observed >= earliest_expiry:
            break
        if (queue != len(plan['commands'])
                or np.max(abs(np.asarray(value['q_measured_rad'])-plan['address_rad'])) > .001):
            raise RuntimeError('Queue or stationary pose changed before startup hold expired')
        if value['state'] == 0:
            if observed >= transition_deadline:
                raise TimeoutError('Resume transition did not reach an active state within 0.5 s')
        else:
            resumed = True
        sleep(min(.02, max(0., earliest_expiry-clock())))
    journal.write('startup_hold_window_elapsed', time_since_hold_s=clock()-began,
                  time_basis='Host monotonic time before sending hold; swing samples follow this window')
