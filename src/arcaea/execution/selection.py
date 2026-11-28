"""Fixed public portfolio ordering over independently replayed native plans.

This is orchestration, not a finger-necessity proof or game validity test.
"""
import math


def physical_input_consumptions(source, report):
    """Actual native physical downs, independent of the target score ledger.

    Frozen earlier checkers expose only successful target hits and J006 for
    consumed off-target inputs. This fallback is explicit provenance, not a
    reason to trust a caller-supplied report without independent native replay.
    """
    ledger = report.get('timelineAudit', {}).get('physicalInputConsumptions')
    if ledger is not None:
        return ledger, 'actual-discrete-consumption-independent-of-target-score/1'
    kinds = {o['id']: o['kind'] for o in source['objects']}
    ticks = {j['id']: j for j in source['judgments']}
    entries = []
    for hit in report['judgmentHits']:
        key = hit.get('source', ticks.get(hit['judgment'], {}).get('source'))
        if kinds.get(key) in ('tap', 'sky'):
            entries.append(dict(source=key, judgment=hit['judgment'], contact=hit.get('contact'),
                                timeMs=hit.get('timeMs'), targetJudgmentHit=True))
    known = {p['source'] for p in entries}
    for issue in report.get('issues', []):
        if issue['rule'] == 'J006' and issue['sources'] and issue['sources'][0] not in known:
            key = issue['sources'][0]
            if kinds.get(key) in ('tap', 'sky'):
                entries.append(dict(source=key, contact=None, timeMs=issue['startMs'], targetJudgmentHit=False))
                known.add(key)
    return entries, 'legacy-native-hit-and-off-target-consumption-evidence'


def physical_input_quality(source, report):
    discrete = {o['id'] for o in source['objects'] if o['kind'] in ('tap', 'sky') and not o['auxiliary']}
    required = {j['id'] for j in source['judgments'] if j['source'] in discrete}
    actual = {h['judgment'] for h in report['judgmentHits']}
    entries, method = physical_input_consumptions(source, report)
    consumed = {p['source'] for p in entries} & discrete
    missing_sources = discrete-consumed
    missing = {j['id'] for j in source['judgments'] if j['source'] in missing_sources}
    return dict(required=len(discrete), consumed=len(consumed), missing=sorted(missing),
                missingSources=sorted(missing_sources), complete=not missing_sources,
                targetJudgmentsConsumed=len(required & actual), missingTargetJudgments=sorted(required-actual),
                physicalConsumptionEvidence=method)


def choose_portfolio(candidates, cost):
    if not candidates:
        raise ValueError('No independently replayed execution candidates')
    pool = [c for c in candidates if c['physicalInputs']['complete']]
    complete = bool(pool)
    if not pool:
        least = min(len(c['physicalInputs']['missing']) for c in candidates)
        pool = [c for c in candidates if len(c['physicalInputs']['missing']) == least]
    pool = [c for c in pool if c['metrics']['scopeSupported']] or pool
    for field in ('constraints', 'riskJudgments'):
        least = min(c['metrics'][field] for c in pool)
        pool = [c for c in pool if c['metrics'][field] == least]
    least = min(c['metrics']['W'] for c in pool)
    budget = least * cost['burdenBudget']
    pool = [c for c in pool if c['metrics']['W'] <= budget + 1e-7]
    tail = min(c['metrics']['tail2s'] for c in pool)
    limit = tail + cost['nearTieFraction'] * max(1, tail)
    pool = [c for c in pool if c['metrics']['tail2s'] <= limit + 1e-7]
    selected = min(pool, key=lambda c: (c['metrics']['W'], c['metrics']['tail2s'], c['order']))
    return selected, dict(physicalInputSelection='complete' if complete else 'unresolved',
                         minimumW=least, fixedWorkBudget=budget, minimumTail=tail, fixedTailLimit=limit,
                         gameAcceptance=False)


def choose_quality_portfolio(candidates, cost, initial_quality, *, motion_tie_break=False):
    """Experimental ordering of fresh native records, with one whole-pool budget.

    This function does not verify plans. Callers must independently replay every
    input and obtain executionQualityMeasurements from that same native checker.
    No candidate-supplied initial anchor or historical search cost sets a gate.
    """
    if not candidates:
        raise ValueError('No independently replayed execution candidates')
    anchors={a['color']:a['preferredHand'] for a in initial_quality['colorRoles']['anchors'] if a.get('preferredHand') in ('L','R')}
    def roles(c):
        owners={p['id']:p['finger'][0] for p in c['plan']['contacts'] if p['finger'] in ('L.index','R.index')}
        disagreements=handovers=0;previous={}
        for e in c['plan']['executionQualityMeasurements']['colorRoles']['acquisitions']:
            color=e['color'];hand=owners.get(e['contact'])
            if color not in anchors or hand is None:continue
            disagreements+=hand!=anchors[color]
            handovers+=color in previous and previous[color]!=hand;previous[color]=hand
        return disagreements,handovers
    pool=[c for c in candidates if c['physicalInputs']['complete']]
    complete=bool(pool)
    if not pool:
        missing=min(len(c['physicalInputs']['missing']) for c in candidates)
        pool=[c for c in candidates if len(c['physicalInputs']['missing'])==missing]
    pool=[c for c in pool if c['metrics']['scopeSupported']] or pool
    for field in ('constraints','riskJudgments','missingJudgments'):
        least=min(c['metrics'][field] for c in pool);pool=[c for c in pool if c['metrics'][field]==least]
    minimum=min(c['metrics']['W'] for c in pool);budget=minimum*cost['burdenBudget']
    feasible=[c for c in pool if c['metrics']['W']<=budget+1e-7]
    tail=min(c['metrics']['tail2s'] for c in feasible);limit=tail+cost['nearTieFraction']*max(1,tail)
    finalists=[c for c in feasible if c['metrics']['tail2s']<=limit+1e-7]
    def objective(c):
        q=c['plan']['executionQualityMeasurements'];m=c['metrics']
        prefix=(*roles(c),q['continuousJudgmentLatenessSeconds'],m['sideExposure'],m['W'])
        if motion_tie_break:
            raw=c['plan']['measurements']['ergonomics']['contactMotion']['allContacts']
            energy=raw['energyCoordinateSquaredPerSecond']
            if not raw['measurementComplete'] or not isinstance(energy,(int,float)) or not math.isfinite(energy) or energy<0:
                raise ValueError('Motion tie-break requires complete fresh actual contact measurements')
            prefix=(*prefix,energy)
        return (*prefix,c['order'])
    selected=min(finalists,key=objective)
    return selected,dict(method='fresh-fixed-anchor-quality-pool/1',physicalInputSelection='complete' if complete else 'unresolved',
        minimumW=minimum,fixedWorkBudget=budget,minimumFeasibleTail=tail,fixedTailLimit=limit,stageBudgetCompounding=False,
        initialKnownColorHands=anchors,unanchoredGlobalHandoverUsed=False,finalistOrders=[c['order'] for c in finalists],
        objective='same hard/scope/risk/input quality; fixed W/feasible-tail band; fixed known initial-color roles,D,E,W'+(',M' if motion_tie_break else ''),
        experimentalMotionTieBreak=motion_tie_break,motionTieBreakUnit='analyzer coordinate squared per second' if motion_tie_break else None,
        selectedObjective=list(objective(selected)),gameAcceptance=False,bAccepted=False)
