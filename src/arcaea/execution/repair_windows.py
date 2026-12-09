"""Independently derive repair authorization from the verified input contacts."""


def heuristic_repair_windows(plan, regions, settings):
    if not settings.get('enabled', True) or not plan['contacts']:
        return list(regions)
    eps = 1e-7
    minimum = settings.get('minimumSpanMs', 1000)
    idle = settings.get('minimumIdleMs', 40)
    spans = sorted((c['startMs'], c['endMs']) for c in plan['contacts'])
    blocks = []
    for lo, hi in spans:
        if not blocks or lo > blocks[-1][1] + idle:
            blocks.append([lo, hi])
        else:
            blocks[-1][1] = max(blocks[-1][1], hi)
    result = []
    for seed in regions:
        lo, hi = seed['startMs'], seed['endMs']
        if hi - lo < minimum:
            pad = (minimum - (hi - lo)) / 2
            lo -= pad
            hi += pad
        lo, hi = max(lo, spans[0][0]), min(hi, blocks[-1][1])
        natural_lo, natural_hi = lo, hi
        for begin, end in blocks:
            if begin < seed['endMs'] and end > seed['startMs']:
                natural_lo, natural_hi = min(natural_lo, begin), max(natural_hi, end)
        previous, following = natural_lo, natural_hi
        for begin, end in blocks:
            if end <= natural_lo:
                previous = end
            if begin >= natural_hi:
                following = begin
                break
        natural_lo, natural_hi = previous, following
        contacts = [c for c in plan['contacts'] if c['startMs'] < natural_hi and c['endMs'] > natural_lo]
        knots = sum(natural_lo <= k['timeMs'] <= natural_hi for c in contacts for k in c['path'])
        full = len(contacts) <= settings.get('maximumContacts', 128) and knots <= settings.get('maximumPathKnots', 4096)
        if full:
            lo, hi = natural_lo, natural_hi
        else:
            ordered = sorted((c for c in plan['contacts'] if c['finger'] == seed['finger']), key=lambda c: c['startMs'])
            for a, b in zip(ordered, ordered[1:]):
                begin, end = a['endMs'], b['startMs']
                if end > begin and begin <= hi + eps and end >= lo - eps:
                    lo, hi = min(lo, begin), max(hi, end)
        members = [c['id'] for c in plan['contacts'] if c['finger'] == seed['finger'] and c['startMs'] < hi - eps and c['endMs'] > lo + eps]
        region=dict(seed, startMs=lo, endMs=hi, contacts=members or list(seed['contacts']),
                           seedWindowMs=[seed['startMs'], seed['endMs']],
                           selection='idle-boundary-dependency-closure' if full else 'bounded-seed-transfer-closure',
                           estimatedContacts=len(contacts), estimatedPathKnots=knots)
        duplicate=next((w for w in result if w['finger']==region['finger'] and abs(w['startMs']-lo)<=eps and abs(w['endMs']-hi)<=eps),None)
        if duplicate is None:
            result.append(region)
        else:
            duplicate['contacts']+= [cid for cid in region['contacts'] if cid not in duplicate['contacts']]
    return result
