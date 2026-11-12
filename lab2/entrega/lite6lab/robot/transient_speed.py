"""Separate isolated virtual target artifacts from sustained speed exceedance."""
import numpy as np


def assess(t, values, limit, maximum_run_s=.020, maximum_fraction=.05):
    t=np.asarray(t,dtype=float);values=np.asarray(values,dtype=float)
    if (t.ndim!=1 or values.shape!=t.shape or len(t)<2 or
            not np.isfinite(np.r_[t,values,limit,maximum_run_s,maximum_fraction]).all() or
            np.any(np.diff(t)<=0) or limit<=0 or maximum_run_s<=0 or not 0<maximum_fraction<1):
        raise ValueError('Finite ordered speed samples and positive transient criteria required')
    weights=np.r_[np.diff(t),np.diff(t)[-1]]
    over=values>limit+1e-3
    running=longest=0.
    for dt,flag in zip(weights,over):
        running=running+dt if flag else 0.
        longest=max(longest,running)
    fraction=float(weights[over].sum()/weights.sum())
    return dict(passed=bool(longest<=maximum_run_s+1e-9 and fraction<=maximum_fraction),
        raw_peak=float(values.max()),limit=float(limit),over_limit_samples=int(over.sum()),
        maximum_over_limit_run_s=float(longest),over_limit_time_fraction=fraction,
        maximum_allowed_run_s=maximum_run_s,maximum_allowed_fraction=maximum_fraction,
        filtered=False,scope='Virtual-target diagnostic convention, not a manufacturer transient rating')


def virtual_policy(review,config):
    policy=config.get('simulation_target_speed_policy','enforce')
    if policy not in ('enforce','isolated_transients_diagnostic'):
        raise ValueError('Unknown simulation target speed policy')
    return policy=='isolated_transients_diagnostic' and review.get('source')=='UFACTORY_STUDIO_SIMULATION'
