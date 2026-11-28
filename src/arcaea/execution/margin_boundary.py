"""Independent physical non-regression keys; never clear an old margin issue.

Call with Source and fresh native reports from the same immutable chart. The
optional T003 equivalence ignores opaque contact IDs only when the full actual
expanded-window presence/path witness is unchanged. This is not game legality.
"""
from bisect import bisect_right


def _position(contact, time):
    path = contact['path']
    index = bisect_right([p['timeMs'] for p in path], time)
    if index == 0:
        return path[0]['point']
    if index == len(path):
        return path[-1]['point']
    left, right = path[index-1], path[index]
    fraction = (time-left['timeMs'])/(right['timeMs']-left['timeMs'])
    return [a+fraction*(b-a) for a, b in zip(left['point'], right['point'])]


def _freeze(value):
    if isinstance(value, dict):
        return tuple(sorted((k, _freeze(v)) for k, v in value.items()))
    if isinstance(value, list):
        return tuple(_freeze(v) for v in value)
    return value


def structural_signatures(source, plan, report, phase_ms, identity_invariant_margins=False):
    contacts = {c['id']: c for c in plan['contacts']}
    objects = {o['id']: o for o in source['objects']}
    ticks = {j['id']: j for j in source['judgments']}
    output = set()
    for issue in report['issues']:
        if issue['rule'] in ('E001', 'E006'):
            continue
        legacy = ('legacy', issue['rule'], tuple(issue['sources']))
        if not identity_invariant_margins or issue['rule'] != 'T003' or len(issue['sources']) != 2:
            output.add(legacy); continue
        object_id, contact_id = issue['sources']
        if object_id not in objects or contact_id not in contacts:
            output.add(legacy); continue
        contact = contacts[contact_id]
        witnesses = []
        for hit in report['judgmentHits']:
            if hit['source'] != object_id or hit['contact'] != contact_id or hit['timeMs'] != issue['startMs']:
                continue
            tick = ticks.get(hit['judgment'])
            if tick is None or tick['source'] != object_id:
                witnesses = []; break
            windows = []
            for window in tick['contactWindows']:
                low, high = window[0]-phase_ms, window[1]+phase_ms
                start, end = max(low, contact['startMs']), min(high, contact['endMs'])
                trace = dict(sourceWindowMs=window, expandedWindowMs=[low, high], presenceMs=None, path=[])
                if start <= end:
                    trace.update(presenceMs=[start, end], endOpen=contact['endMs'] <= high)
                    trace['path'].append(dict(timeMs=start, point=_position(contact, start)))
                    trace['path'].extend(k for k in contact['path'] if start < k['timeMs'] < end)
                    if end > start:
                        trace['path'].append(dict(timeMs=end, point=_position(contact, end)))
                windows.append(trace)
            witnesses.append(dict(judgment=hit['judgment'], hitMs=hit['timeMs'],
                                  pointAtHit=_position(contact, hit['timeMs']), windows=windows))
        if not witnesses:
            output.add(legacy); continue
        obj = objects[object_id]
        binding = {k: obj[k] for k in ('id', 'kind', 'timeMs', 'endMs', 'point', 'group', 'auxiliary')}
        if obj['kind'] == 'arc':
            binding['geometry'] = obj['geometry']
        witnesses.sort(key=lambda h: h['judgment'])
        output.add(_freeze(dict(rule='T003', reason=issue['reason'], source=binding,
            startMs=issue['startMs'], endMs=issue['endMs'], actualMarginWitnesses=witnesses)))
    return output
