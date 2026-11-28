"""Development candidate: extra inter-hand timing beyond sync/even alternation.

B supplies observed Source-to-hand assignments. Source supplies nominal task
times, so a solver's optional timing shifts do not invent rhythmic difficulty.
This candidate is not silently substituted into an already fitted A bundle.
"""
from collections import defaultdict
import math
import numpy as np

from arcaea.demands.coordination_dependency import cycle_curve, phase_cycles
from arcaea.demands.independent import tail
from arcaea.execution.selection import physical_input_consumptions

VERSION = 'source-interhand-irregular-timing/1'
PARAMETERS = dict(packetMs=2., maximumPeriodMs=2000., neutralToleranceMs=2.,
                  tailFraction=.2, minimumSupportSeconds=4.)


def deviation(phase, period_ms, tolerance_ms):
    """Zero at synchrony and equal alternation; positive for unequal spacing."""
    if not (math.isfinite(phase) and 0 <= phase <= 1 and math.isfinite(period_ms) and period_ms > 0
            and math.isfinite(tolerance_ms) and tolerance_ms >= 0):
        raise ValueError('Invalid inter-hand phase support')
    distance = min(phase, abs(phase-.5), 1-phase)
    if distance * period_ms <= tolerance_ms + 1e-9:
        return 0.
    return min(1., max(0., 4*distance))


def source_packets(source, plan, parameters):
    """Use independently replayed physical consumption, including zero score."""
    objects = {o['id']:o for o in source['objects']
               if o['kind'] in ('tap','sky') and not o.get('auxiliary',False)}
    contacts = {c['id']:c for c in plan['contacts']}
    ledger, method = physical_input_consumptions(source, plan['report'])
    actual = defaultdict(list)
    for entry in ledger:
        if entry['source'] in objects:
            actual[entry['source']].append(entry)
    events, missing = [], []
    for sid, obj in objects.items():
        consumed = actual[sid]
        contact = contacts.get(consumed[0].get('contact')) if len(consumed) == 1 else None
        finger = contact.get('finger','') if contact else ''
        if contact is None or not finger.startswith(('L.','R.')):
            missing.append(dict(source=sid,timeMs=obj['timeMs'],reason='unresolved-actual-source-hand'))
            continue
        events.append(dict(timeMs=float(obj['timeMs']), hand=0 if finger.startswith('L.') else 1,
                           sourceIds=[sid],contactIds=[contact['id']]))
    result = []
    for hand in (0,1):
        packets = []
        for event in sorted((e for e in events if e['hand']==hand),key=lambda e:e['timeMs']):
            if packets and event['timeMs']-packets[-1]['timeMs'] <= parameters['packetMs']:
                packets[-1]['sourceIds'] += event['sourceIds']
                packets[-1]['contactIds'] += event['contactIds']
            else:
                packets.append(event)
        result.extend(packets)
    return sorted(result,key=lambda e:(e['timeMs'],e['hand'])), missing, method


def measure(source, plan, local, parameters=None):
    parameters = dict(PARAMETERS if parameters is None else parameters)
    events, missing, provenance = source_packets(source,plan,parameters)
    cycles = phase_cycles(events,parameters)
    for cycle in cycles:
        period = cycle['endMs']-cycle['startMs']
        for event in cycle['events']:
            event['value'] = deviation(event['phase'],period,parameters['neutralToleranceMs'])
        cycle['value'] = float(np.mean([e['value'] for e in cycle['events']]))
    origin = source.get('timeOriginMs',0.)
    starts = np.asarray([e['startMs']-origin for e in local['evidence']])
    ends = np.asarray([e['endMs']-origin for e in local['evidence']])
    known = np.asarray([e['values']['coordination'] is not None for e in local['evidence']])
    for item in missing:
        known &= ~((starts < item['timeMs']+parameters['maximumPeriodMs'])
                   & (ends > item['timeMs']-parameters['maximumPeriodMs']))
    observed = [bool(known[(starts<c['endMs'])&(ends>c['startMs'])].all()) for c in cycles]
    for cycle, valid in zip(cycles,observed):
        cycle['observed'] = valid
        if not valid:
            known[(starts<cycle['endMs'])&(ends>cycle['startMs'])] = False
    curve = cycle_curve(cycles,starts,ends)

    def aggregate(part=None):
        part = part or {}
        begin = part.get('focusStartMs',part.get('startMs',-np.inf))-origin
        finish = part.get('focusEndMs',part.get('endMs',np.inf))-origin
        selected = (starts < finish) & (ends > begin)
        if not selected.any():
            return dict(value=None,reason='empty-fixed-clip')
        if not known[selected].all():
            return dict(value=None,reason='unknown-source-hand-or-local-support')
        values = curve
        if np.isfinite(begin+finish):
            context = part.get('contextStartMs',part.get('startMs',begin+origin))-origin
            values = cycle_curve(cycles,starts,ends,context,finish)
        seconds = np.maximum(0.,np.minimum(ends,finish)-np.maximum(starts,begin))/1000
        return dict(value=tail(values[selected],seconds[selected],parameters['tailFraction'],
                               parameters['minimumSupportSeconds']),reason=None)

    return dict(version=VERSION,parameters=parameters,packets=events,cycles=cycles,
                curve=[float(value) if valid else None for value,valid in zip(curve,known)],
                known=known.tolist(),missing=missing,
                physicalConsumptionProvenance=provenance,aggregate=aggregate,
                scope='Timing-only coordination; spatial crossing and crossing transitions are excluded',
                modelRefitted=False,productionSelected=False)
