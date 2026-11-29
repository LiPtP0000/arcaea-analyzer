"""Low-freedom physical updates applied to canonical, label-free B contacts."""
from collections import defaultdict
import math
import numpy as np


def repeat_excess(actions, ends, seconds, threshold, power, tail):
    fingers = defaultdict(list)
    for finger, time in actions:
        fingers[finger].append(time)
    events = sorted((b, b-a) for times in fingers.values()
                    for a, b in zip(times, times[1:]) if b-a > 2000)
    times = np.array([time for time, _ in events])
    gaps = np.array([gap for _, gap in events], float)
    excess = np.maximum(0., threshold * 1e6 / gaps - 1.) ** power
    prefix = np.r_[0., np.cumsum(excess)]
    high = np.searchsorted(times, ends, 'right')
    low = np.searchsorted(times, ends - 2_000_000, 'right')
    return round(tail((prefix[high] - prefix[low]) / 2., seconds), 10)


def gated_aim(contacts, actions, r0, tail):
    fingers = defaultdict(list)
    for contact in contacts:
        fingers[contact['finger']].append(contact)
    times = np.array([time for _, time in actions])
    values = []
    for group in fingers.values():
        group.sort(key=lambda contact: contact['start'])
        for previous, current in zip(group, group[1:]):
            distance = float(np.linalg.norm((current['xy'][0] - previous['xy'][-1]) / 1e9))
            value = math.log2(1 + distance / .5) / max(.035, (current['start'] - previous['end']) / 1e6)
            time = current['start']
            rate = (np.searchsorted(times, time, 'right') - np.searchsorted(times, time - 2_000_000, 'right')) / 2.
            values.append(value * rate**3 / (rate**3 + r0**3))
    return round(tail(values, np.ones(len(values)), minimum=8), 10)


def apply_updates(raw, canonical, motor, specification):
    """Keep unmodified measurements intact; all thresholds are model-owned."""
    result = dict(raw)
    if specification.get('burstThresholdSeconds'):
        end = max(contact['end'] for contact in canonical['contacts'])
        edges = np.r_[np.arange(0, end, motor.STEP, dtype=np.int64), end]
        result['burst_same_finger'] = repeat_excess(canonical['actions'], edges[1:],
            np.diff(edges) / 1e6, specification['burstThresholdSeconds'],
            specification['burstPower'], motor.tail)
    if specification.get('aimGateNps'):
        result['aim_pure'] = gated_aim(canonical['contacts'], canonical['actions'],
                                      specification['aimGateNps'], motor.tail)
    return result
