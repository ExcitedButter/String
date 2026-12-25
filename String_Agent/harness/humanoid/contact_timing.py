"""Pool simultaneous contact pads and integrate normal loads by named group."""
import math
from numbers import Integral, Real


def contact_timing(samples, dt_s, max_gap_s):
    """Summarize ordered [tick, group, normal_N] samples on a fixed solver clock.

    Groups and separation times are chosen by the task. Never infer a contact
    from proximity, a wrist height, or the display time of a slow-motion clip.
    """
    def number(x):
        return isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x)

    if not number(dt_s) or not number(max_gap_s) or dt_s <= 0 or max_gap_s < 0:
        raise ValueError("Use a positive time step and nonnegative grouping interval")
    groups = {}
    previous = -1
    for tick, group, force in samples:
        if (not isinstance(tick, Integral) or isinstance(tick, bool) or tick < 0
                or tick < previous or not isinstance(group, str) or not group.strip()
                or not number(force) or force < 0):
            raise ValueError("Expected ordered nonnegative ticks, group names and normal loads")
        tick = previous = int(tick)
        history = groups.setdefault(group, [])
        if not history or (tick - history[-1]["end"]) * dt_s > max_gap_s:
            history.append(dict(start=tick, loads={}))
        event = history[-1]
        event["end"] = tick
        loads = event["loads"]
        loads[tick] = loads.get(tick, 0.0) + float(force)
    events = []
    for group, history in groups.items():
        for event in history:
            loads = event["loads"]
            peak = max(loads, key=loads.get)
            events.append(dict(contact=group, first_tick=event["start"], last_tick=event["end"],
                               peak_s=peak * dt_s, peak_N=loads[peak], normal_Ns=sum(loads.values()) * dt_s))
    events.sort(key=lambda item: item["peak_s"])
    return dict(status="measured", events=events,
                scope="Summed normal loads by group. Task-specific thresholds and success checks are separate.")
