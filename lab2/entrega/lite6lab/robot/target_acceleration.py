"""Keep virtual target acceleration diagnostics distinct from physical feedback."""


def diagnostic_only(review, config):
    policy = config.get('simulation_target_acceleration_policy', 'enforce')
    if policy not in ('enforce', 'diagnostic_only'):
        raise ValueError('Unknown simulation target acceleration policy')
    return (policy == 'diagnostic_only' and
            review.get('source') == 'UFACTORY_STUDIO_SIMULATION')
