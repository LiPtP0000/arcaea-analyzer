"""Explain the current fixed-path coordination index without changing it."""
from __future__ import annotations

from pathlib import Path
import numpy as np

from arcaea.app.pipeline import native, rule_definitions
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.demands.coordination_dependency import measure as dependency
from arcaea.demands.coordination_memory import measure as memory
from arcaea.demands.local_evidence import measure_local
from arcaea.execution.sensitivity import bare, replay_metrics
from arcaea.model.independent import point_details, read


def tail_weights(values, seconds, fraction, minimum):
    """Exact fractional weights of the existing duration-tail measurement."""
    values, seconds = np.asarray(values, float), np.asarray(seconds, float)
    if values.shape != seconds.shape or not np.isfinite(values).all() or not np.isfinite(seconds).all() or (seconds < 0).any():
        raise ValueError('Tail decomposition requires finite matched values and durations')
    budget = max(minimum, fraction * seconds.sum())
    weights = np.zeros(len(values))
    if not seconds.sum():
        return weights
    remaining = budget
    for index in np.argsort(-values, kind='stable'):
        used = min(remaining, seconds[index])
        weights[index] = used / budget
        remaining -= used
        if remaining <= 1e-12:
            break
    return weights


def trace(source, plan, local, model, baseline_features):
    """Split the winning frame value, then reuse the SAME tail weights.

    Separately pooling each component would be a different formula. A component
    here is an accounting term of the observed index, not a causal skill cost.
    """
    spec = model['formulas']
    parameters = spec['coordinationMemory']
    if parameters['variant'] not in ('visible-context', 'joint-memory'):
        raise ValueError('This trace supports current joint/visible-context whole-chart coordination')
    prior = dependency(source, plan, local, spec['coordinationDependency'])
    measured = memory(source, plan, local, prior, parameters)
    known = np.asarray(measured['known'], bool)
    cross = np.asarray(measured['continuous']).copy()
    change = np.zeros(len(cross))
    winner = [None] * len(cross)
    for event in measured['events']['joint']:
        index = event['frame']
        if event['value'] > cross[index] + change[index]:
            cross[index], change[index] = event['crossed'], event['transition']
            winner[index] = event
    phase = parameters['temporalWeight'] * np.asarray(prior['temporalCurve'])
    total = cross + change + phase
    actual = np.asarray(measured['curves'][parameters['variant']])
    reconciliation = float(np.max(np.abs(total-actual), initial=0.))
    if reconciliation > 1e-10:
        raise ValueError('Coordination frame decomposition differs from current extraction')
    seconds = np.asarray([(e['endMs']-e['startMs'])/1000 for e in local['evidence']])
    weights = tail_weights(total, seconds, parameters['tailFraction'], parameters['minimumSupportSeconds']) if known.all() else None
    raw = measured['aggregate']({}, parameters['variant'])['value']
    components = {key: float(weights @ values) for key, values in [('cross', cross), ('change', change), ('phase', phase)]} if weights is not None else None
    if raw is not None and abs(sum(components.values())-raw) > 1e-10:
        raise ValueError('Coordination tail components do not reconcile')
    features = {k: baseline_features[k] for k in model['features']}
    features['coordination'] = raw
    point = point_details(features, model)
    frames = []
    contacts = {c['id']:c for c in plan['contacts']}
    recent_only_spatial = 0.
    for i, evidence in enumerate(local['evidence']):
        event = winner[i]
        recent_only = []
        if event is not None:
            for hand in ('L','R'):
                hand_contacts = [contacts[cid] for cid in event['contactIds'] if contacts[cid]['finger'].startswith(hand+'.')]
                if not any(c['startMs'] <= event['timeMs'] < c['endMs'] for c in hand_contacts):
                    recent_only.append(hand)
            if recent_only and weights is not None:
                recent_only_spatial += weights[i]*(cross[i]+change[i])
        frames.append(dict(startMs=evidence['startMs'], endMs=evidence['endMs'], known=bool(known[i]),
                           cross=float(cross[i]) if known[i] else None,
                           change=float(change[i]) if known[i] else None,
                           phase=float(phase[i]) if known[i] else None,
                           total=float(total[i]) if known[i] else None,
                           tailWeight=float(weights[i]) if weights is not None else None,
                           winningEvent=(dict(event, rawTimeMs=event['timeMs']+source.get('timeOriginMs', 0),
                                              recentOnlyHands=recent_only)
                                         if event else None)))
    return dict(raw=raw, observed=raw is not None, components=components, normalized=point['normalizedDemands']['coordination'],
                contribution=point['axisContributions']['coordination'],
                estimateWithOnlyCoordinationChanged=point['estimate'],
                activeSlope=point['localSensitivity']['coordination'],
                frameReconciliationMaxError=reconciliation,
                tailReconciliationError=abs(float(weights @ total)-raw) if weights is not None else None,
                cycles=len(prior['cycles']), jointEvents=len(measured['events']['joint']),
                jointContextResets=len(measured['resets']),
                spatialTailFromRecentOnlyHands=float(recent_only_spatial) if weights is not None else None,
                frames=frames,
                topFrames=sorted((f for f in frames if f['tailWeight']),
                                 key=lambda f: -(f['tailWeight']*f['total']))[:12])


def factor_plan(baseline, modified, factor):
    """Isolate role or coordinate changes; the caller MUST replay each hybrid."""
    old = {c['id']: c for c in baseline['contacts']}
    new = {c['id']: c for c in modified['contacts']}
    if old.keys() != new.keys():
        raise ValueError('Factor comparison requires the same contact topology')
    result = bare(baseline)
    for contact in result['contacts']:
        a, b = old[contact['id']], new[contact['id']]
        if (a['startMs'], a['endMs'], [p['timeMs'] for p in a['path']]) != (b['startMs'], b['endMs'], [p['timeMs'] for p in b['path']]):
            raise ValueError('Factor comparison requires identical contact and path clocks')
        if factor == 'roles-only':
            contact['finger'] = b['finger']
        elif factor in ('geometry-only', 'x-only', 'y-only'):
            dimensions = (0, 1) if factor == 'geometry-only' else (0,) if factor == 'x-only' else (1,)
            for point, replacement in zip(contact['path'], b['path']):
                for dimension in dimensions:
                    point['point'][dimension] = replacement['point'][dimension]
        else:
            raise ValueError('Unknown coordination comparison factor')
    return result


def comparison(baseline, candidate):
    if baseline['raw'] is None or candidate['raw'] is None:
        return dict(rawChange=None, reason='unknown coordination support')
    before, after = baseline['frames'], candidate['frames']
    if [(f['startMs'], f['endMs']) for f in before] != [(f['startMs'], f['endMs']) for f in after]:
        raise ValueError('Coordination comparison grids differ')
    fixed_tail = sum(a['tailWeight']*(b['total']-a['total']) for a, b in zip(before, after))
    tail_switch = sum((b['tailWeight']-a['tailWeight'])*b['total'] for a, b in zip(before, after))
    raw_change = candidate['raw']-baseline['raw']
    if abs(fixed_tail+tail_switch-raw_change) > 1e-10:
        raise ValueError('Coordination tail-selection change does not reconcile')
    return dict(rawChange=raw_change, contributionChange=candidate['contribution']-baseline['contribution'],
                componentChanges={k:candidate['components'][k]-baseline['components'][k] for k in baseline['components']},
                fixedBaselineTailChange=fixed_tail, tailSelectionChange=tail_switch)


def main(args):
    guard_resources()
    directory = args.run.resolve()
    protocol = read(directory/'protocol.json')
    if args.chart_id not in protocol['chartIds']:
        raise ValueError('Chart is outside the saved development sensitivity audit')
    if rule_definitions() != protocol['rules']:
        raise ValueError('Replay rules differ from the saved sensitivity audit')
    model = protocol['frozenModel']
    if model['method'] != 'floored-spline' or protocol.get('baselineSnapshot') is None:
        raise ValueError('Trace requires a floored-spline A with a matched baseline timeline snapshot')
    folder = directory/'charts'/args.chart_id.replace(':', '--')
    saved = read(folder/'result.json')
    if saved['status'] != 'complete':
        raise ValueError('Complete the sensitivity comparison before tracing coordination')
    file = folder/'chart.aff'
    source = native('judgment', file, timeout=args.timeout, work=args.output.parent/'workers')
    if source != read(folder/'source.json.gz'):
        raise ValueError('Source differs from the saved sensitivity input')
    base_record = read(Path(protocol['baselineSnapshot'])/'features'/(args.chart_id.replace(':', '--')+'.json.gz'))
    baseline_features = saved['candidates'][0]['features']
    baseline_plan = read(directory/saved['candidates'][0]['planFile'])
    selected_plan = read(directory/next(c for c in saved['candidates'] if c['name'] == saved['selected'])['planFile'])
    jobs = [(c['name'], read(directory/c['planFile']), c) for c in saved['candidates']]
    inapplicable = []
    for name in ('roles-only', 'geometry-only', 'x-only', 'y-only'):
        try:
            jobs.append((name, factor_plan(baseline_plan, selected_plan, name), None))
        except ValueError as error:
            inapplicable.append(dict(name=name, status='factor-not-applicable', reason=str(error)))
    results = []
    for name, plan, old in jobs:
        guard_resources()
        checked = native('check', file, plan=bare(plan), timeout=args.timeout, work=args.output.parent/'workers')
        quality = replay_metrics(source, checked)
        if name == 'baseline' and not quality['legal']:
            raise ValueError('Baseline failed fresh replay; coordination comparison is not valid')
        if not quality['legal'] or not set(quality['risks']) <= set(saved['candidates'][0]['metrics']['risks']):
            results.append(dict(name=name, status='rejected-for-comparison', metrics=quality,
                                reason='Incomplete rule replay or new precision-risk judgment'))
            continue
        local = measure_local(source, checked, base_record, model['formulas'])
        result = dict(name=name, status='measured', metrics=quality,
                      **trace(source, checked, local, model, baseline_features))
        if old is not None:
            expected = old['features']['coordination']
            if ((result['raw'] is None) != (expected is None)
                    or (expected is not None and abs(result['raw']-expected) > 1e-9)):
                raise ValueError('Saved coordination feature reconstruction failed: '+name)
        results.append(result)
    baseline = results[0]
    for result in results:
        if result['status'] == 'measured':
            result['comparisonToBaseline'] = comparison(baseline, result)
    results.extend(inapplicable)
    index = model['features'].index('coordination')
    count = len(model['features'])
    report = dict(format='fixed-a-coordination-trace/1', chartId=args.chart_id,
                  modelVersion=model['modelVersion'], selected=saved['selected'],
                  parameters=model['formulas']['coordinationMemory'],
                  modelParameters=dict(scale=model['scale'][index], knot=model['knots'][index],
                                       lower=model['parameters'][1+index], hinge=model['parameters'][1+count+index],
                                       upperSlopeFloor=model['upperSlopeFloor']),
                  formulaChanged=False, modelRefitted=False, finalHeldoutRead=False,
                  interpretation='Cross and transition at the winning frame observation plus integrated press phase; components use common tail weights. Hypothetical hybrids are used only after fresh replay.',
                  variants=results)
    atomic_json(args.output, report)
    print('Coordination trace: '+str(args.output))
    return 0
