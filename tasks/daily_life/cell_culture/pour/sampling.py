"""Read particle states on the native solver clock without interpolating positions."""


def integration_step(step_of, tick):
    """Use the same integer arithmetic for capture and playback, including ties."""
    if not 0 <= tick <= 4 * (len(step_of) - 1):
        raise ValueError("Observation falls outside the source clock")
    k, q = divmod(tick, 4)
    left = int(step_of[k])
    if not q:
        return left
    right = int(step_of[k + 1])
    if right - left < 4:
        raise ValueError("Need at least four integration steps per source frame")
    return left + ((right - left) * q + 2) // 4


def sample_steps(step_of, start, stop):
    """Map inclusive quarter-frame ticks to the nearest step. Half steps round up."""
    if not 0 <= start <= stop <= 4 * (len(step_of) - 1):
        raise ValueError("Extra samples fall outside the source clock")
    result = {}
    for tick in range(start, stop + 1):
        k, q = divmod(tick, 4)
        if not q:
            continue
        step = integration_step(step_of, tick)
        if result and step <= next(reversed(result)):
            raise ValueError("Solver clock must be increasing")
        result[step] = (k, q)
    return result
