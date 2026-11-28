"""Replay several executions of the same AFF and score them with one frozen A.

Candidate generation and selection see neither difficulty labels nor video
answers. This is a development audit, not an activation or a human-optimality
certificate. Every saved alternative is checked again with the original rules.
"""
from __future__ import annotations

from collections import Counter
from contextlib import contextmanager
import copy
import csv
import gzip
import math
import os
from pathlib import Path
import time

import numpy as np

from arcaea.app.pipeline import configuration, native, rule_definitions
from arcaea.common import json_codec as json
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.execution.reference import reference_policy_scope
from arcaea.execution.selection import physical_input_quality
from arcaea.model.independent import point_details, read
from arcaea.model.recompute_728 import extract_features

VERSION = 'execution-a-sensitivity/2'
OPERATORS = ('roles', 'positions', 'retime')
# Separate measurements, not interchangeable estimates of human effort.
BURDENS = ('W', 'tail2s', 'sideExposure', 'motionEnergy', 'peakSpeed', 'contactPeak')


def bare(plan):
    """Do not let historical reports or search budgets authorize a new plan."""
    return dict(format='execution-plan/2', contacts=copy.deepcopy(plan['contacts']))


def physical_signature(plan):
    return tuple((c['id'], c['finger'], c['startMs'], c['endMs'],
                  tuple((p['timeMs'], *p['point']) for p in c['path']))
                 for c in plan['contacts'])


def save_plan(path, plan):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    with gzip.open(temporary, 'wb', compresslevel=1) as stream:
        stream.write(json.dumps(plan, allow_nan=False).encode())
    temporary.replace(path)


def replay_metrics(source, plan):
    report = plan['report']
    inputs = physical_input_quality(source, report)
    ledger = report['timelineAudit']['physicalInputConsumptions']
    counts = Counter(v['source'] for v in ledger)
    expected = {o['id'] for o in source['objects']
                if o['kind'] in ('tap', 'sky') and not o['auxiliary']}
    judgments = {j['id'] for j in source['judgments']}
    hits = [h['judgment'] for h in report['judgmentHits']]
    motion = plan['measurements']['ergonomics']['contactMotion']['allContacts']
    legal = (report['status'] == 'valid' and not report['issues']
             and not report['sourceIssues'] and not report['timelineAudit']['ambiguities']
             and plan['fingerPolicy']['accepted']
             and plan['fingerPolicy']['fingerScopeSupported']
             and inputs['complete'] and set(counts) == expected
             and all(v == 1 for v in counts.values())
             and set(hits) == judgments and len(hits) == len(judgments)
             and motion['measurementComplete'])
    m = plan['measurements']
    values = dict(W=m['cost']['total'], tail2s=m['tail2s'],
                  sideExposure=m['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds'],
                  motionEnergy=motion['energyCoordinateSquaredPerSecond'],
                  peakSpeed=motion['peakSpeedCoordinatesPerSecond'],
                  contactPeak=report['physicalContactPeak'])
    if not all(isinstance(v, (int, float)) and math.isfinite(v) and v >= 0
               for v in values.values()):
        raise ValueError('Incomplete or nonfinite fresh execution measurements')
    values.update(legal=bool(legal), risks=sorted({w['judgment'] for w in report['warnings']
                                                if w['rule'] == 'T002'}),
                  physicalInputs=inputs['required'], judgments=len(judgments))
    return values


def dominates(a, b):
    """An observed Pareto improvement; no scalar human-effort claim."""
    return (a['legal'] and b['legal'] and set(a['risks']) <= set(b['risks'])
            and all(a[k] <= b[k] + 1e-7 for k in BURDENS)
            and (any(a[k] < b[k] - 1e-7 for k in BURDENS)
                 or set(a['risks']) < set(b['risks'])))


def select_candidate(candidates):
    """Retain the incumbent unless a replayed alternative dominates it."""
    base = candidates[0]
    pool = [c for c in candidates if dominates(c['metrics'], base['metrics'])]
    if not pool:
        return base
    return min(pool, key=lambda c: tuple(c['metrics'][k] for k in BURDENS) + (c['name'],))


def operator_profiles(folder):
    """Only search options change; checkers and public cost weights stay fixed."""
    original = rule_definitions()
    paths = {}
    for operator in OPERATORS:
        decks = copy.deepcopy(original)
        search = decks['execution.json']['search']
        roles = search['roleOptimization']
        roles['freshInputBudget']['enabled'] = True
        roles['frozenCertifiedExtras']['enabled'] = True
        roles['adjacentWindows']['retainReplayPassingAlternatives'] = True
        if operator == 'positions':
            search['postPlacement']['enabled'] = True
            search['postPlacement']['frozenCertifiedExtras']['enabled'] = True
        if operator == 'retime':
            search['motionRetiming'].update(enabled=True, maximumNominalProposals=8,
                                           maximumReplayChecks=64)
        target = folder / operator
        for name, deck in decks.items():
            atomic_json(target / name, deck)
        config = dict(configuration(), rules=str(target.resolve()))
        paths[operator] = target / 'profile.json'
        atomic_json(paths[operator], config)
    return paths


@contextmanager
def profile(path):
    previous = os.environ.get('ANALYZER_CONFIG')
    os.environ['ANALYZER_CONFIG'] = str(path)
    try:
        yield
    finally:
        if previous is None:
            os.environ.pop('ANALYZER_CONFIG', None)
        else:
            os.environ['ANALYZER_CONFIG'] = previous


def reference_actions(source, plan, reference, chart_id):
    if reference is None:
        return []
    mapping = reference['channelToLogicalHand']['mapping']
    decks = rule_definitions()
    packet = decks['techniques.json']['taxonomy']['packetMs']
    fingers = decks['execution.json']['profile']['baseFingers']
    contacts = {c['id']: c for c in plan['contacts']}
    actual = {h['source']: h for h in plan['report']['judgmentHits']}
    rows = []
    origin = source.get('timeOriginMs', 0)
    for clip in reference['clips']:
        if clip['chartId'] != chart_id or clip['split'] != 'development':
            continue
        scope = reference_policy_scope(source, clip, mapping, packet, fingers)
        for index, action in enumerate(clip['actions']):
            key = action['sourceKey']
            found = [o for o in source['objects'] if o['kind'] == key['kind']
                     and abs(o['timeMs'] + origin - key['rawTimeMs']) < 1e-6
                     and all(abs(a-b) < 1e-6 for a, b in zip(o['point'], key['point']))]
            expected = mapping.get(action.get('channel'))
            hit = actual.get(found[0]['id']) if len(found) == 1 else None
            hand = contacts[hit['contact']]['finger'][0] if hit else None
            status = ('unmapped-source' if len(found) != 1 else 'missing-input' if not hit
                      else 'unknown-reference-hand' if expected is None
                      else 'match' if hand == expected else 'hand-conflict')
            rows.append(dict(clip=clip['id'], rawTimeMs=key['rawTimeMs'],
                             source=found[0]['id'] if len(found) == 1 else None,
                             expectedLogicalHand=expected, actualHand=hand, status=status,
                             referencePolicy=scope['actions'][index], evidence=action.get('evidence')))
    return rows


def summarize(rows):
    finished = [r for r in rows if r['status'] == 'complete']
    ranges = [r['predictionRange'] for r in finished]
    selected = [r['selectedPredictionChange'] for r in finished]
    changes = [r for r in finished if r['selected'] != 'baseline']
    witnesses = sorted(changes, key=lambda r: -abs(r['selectedPredictionChange']))
    baseline_references = [a for r in finished for a in r['candidates'][0].get('referenceActions', [])]
    clear = [a for a in baseline_references if a['expectedLogicalHand'] is not None]
    qualified = [a for a in clear if a['referencePolicy']['status'] != 'out-of-policy-reference']
    reconstruction = [r['baselineFeatureReconstructionMaxError'] for r in finished
                      if r.get('baselineFeatureReconstructionMaxError') is not None]
    return dict(requested=len(rows), complete=len(finished),
                failed=len(rows)-len(finished),
                operatorFailures=sum(a['status'] == 'failed' for r in finished for a in r.get('attempts', [])),
                chartsWithDistinctAlternatives=sum(len(r['candidates']) > 1 for r in finished),
                retainedExecutions=sum(len(r['candidates']) for r in finished),
                improvedExecutions=len(changes),
                chartsWithLowerWork=sum(any(c['metrics']['W'] < r['candidates'][0]['metrics']['W']-1e-7
                                           for c in r['candidates']) for r in finished),
                baselineFeatureReconstructionMaxError=max(reconstruction, default=None),
                reference=dict(actions=len(baseline_references), clearActions=len(clear),
                               rawConflicts=sum(a['status'] == 'hand-conflict' for a in clear),
                               outOfPolicyClearActions=len(clear)-len(qualified),
                               notExcludedClearActions=len(qualified),
                               notExcludedConflicts=sum(a['status'] == 'hand-conflict' for a in qualified),
                               unknownHandActions=len(baseline_references)-len(clear),
                               scope='Frozen development logical channels; not proof that players never use another execution'),
                meanPredictionRange=float(np.mean(ranges)) if ranges else None,
                maximumPredictionRange=max(ranges, default=None),
                meanAbsoluteSelectedPredictionChange=float(np.mean(np.abs(selected))) if selected else None,
                rangesOver005=sum(v > .05 for v in ranges), rangesOver010=sum(v > .1 for v in ranges),
                largestRanges=[dict(chartId=r['chartId'], predictionRange=r['predictionRange'],
                                    selected=r['selected'], selectedPredictionChange=r['selectedPredictionChange'])
                               for r in sorted(finished, key=lambda r: -r['predictionRange'])[:10]],
                improvementWitnesses=[dict(chartId=r['chartId'], selected=r['selected'],
                                           selectedPredictionChange=r['selectedPredictionChange']) for r in witnesses[:10]])


def write_candidate_table(directory, rows):
    """Flat values for inspecting a fixed-A comparison without parsing plans."""
    axes = ('aim', 'burst', 'arc', 'coordination', 'endurance')
    columns = ('chartId', 'candidate', 'selected', 'prediction', 'predictionChange', *BURDENS, *axes)
    with (directory / 'candidates.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            for candidate in row.get('candidates', []):
                values = dict(chartId=row['chartId'], candidate=candidate['name'],
                              selected=candidate['name'] == row['selected'],
                              prediction=candidate.get('prediction'), predictionChange=candidate.get('predictionChange'))
                values.update({k: candidate['metrics'][k] for k in BURDENS})
                values.update({k: candidate.get('features', {}).get(k) for k in axes})
                writer.writerow(values)


def audit_chart(row, b_row, directory, model, profiles, reference, timeout, max_alternatives):
    guard_resources()
    chart_id = row['id']
    slug = chart_id.replace(':', '--')
    folder = directory / 'charts' / slug
    folder.mkdir(parents=True, exist_ok=True)
    work = folder / 'workers'
    path = Path(b_row['path'])
    text = path.read_text()
    source = native('judgment', path, timeout=timeout, work=work)
    frozen = read(Path(directory / 'protocol.json'))  # small, content-based provenance
    b_run = Path(frozen['bRun'])
    saved_source = read(b_run / 'judgment' / (slug + '.json.gz'))
    if source != saved_source:
        raise ValueError('Current AFF judgment differs from frozen B Source: ' + chart_id)
    saved = read(b_run / 'plans' / (slug + '.json.gz'))
    (folder / 'chart.aff').write_text(text)
    save_plan(folder / 'source.json.gz', source)
    base = native('check', path, plan=bare(saved), timeout=timeout, work=work)
    baseline_metrics = replay_metrics(source, base)
    if not baseline_metrics['legal']:
        raise ValueError('Frozen incumbent failed fresh replay: ' + chart_id)
    candidates = []
    signatures = {}
    attempts = []

    def consider(name, candidate, operator_audit=None):
        signature = physical_signature(candidate)
        if signature in signatures:
            attempts.append(dict(name=name, status='duplicate', duplicateOf=signatures[signature]))
            return
        checked = native('check', path, plan=bare(candidate), timeout=timeout, work=work)
        metrics = replay_metrics(source, checked)
        if not metrics['legal'] or not set(metrics['risks']) <= set(baseline_metrics['risks']):
            attempts.append(dict(name=name, status='rejected', metrics=metrics))
            return
        cost = frozen['rules']['execution.json']['cost']
        if (metrics['W'] > baseline_metrics['W'] * cost['burdenBudget'] + 1e-7
                or metrics['tail2s'] > baseline_metrics['tail2s']
                + cost['nearTieFraction'] * max(1., baseline_metrics['tail2s']) + 1e-7):
            attempts.append(dict(name=name, status='outside-fixed-input-budget', metrics=metrics))
            return
        signatures[signature] = name
        plan_path = folder / (name + '.json.gz')
        save_plan(plan_path, checked)
        candidates.append(dict(name=name, metrics=metrics, plan=checked,
                               planFile=str(plan_path.relative_to(directory)), operatorAudit=operator_audit))
        attempts.append(dict(name=name, status='accepted'))

    consider('baseline', base)
    for operator in OPERATORS:
        try:
            with profile(profiles[operator]):
                proposed = native(operator, path, plan=bare(base), timeout=timeout, work=work)
            key = {'roles': 'roleOptimization', 'positions': 'positionOptimization', 'retime': 'motionRetiming'}[operator]
            audit = proposed.get(key, {})
            consider(operator, proposed, audit)
            # Retain alternative full assignments even when the native operator
            # prefers another one. Reconstruct against the SAME initial plan.
            alternatives = (proposed.get('roleOptimization', {}).get('adjacentWindows', {}).get('replayPassingAlternatives', [])
                            if operator == 'roles' else [])
            alternatives = sorted(alternatives, key=lambda a: (a['W'], a['tail2s']))[:max_alternatives]
            for index, recipe in enumerate(alternatives):
                alternate = bare(base)
                by_id = {c['id']: c for c in alternate['contacts']}
                for change in recipe['fingerChangesFromInput']:
                    by_id[change['contact']]['finger'] = change['finger']
                consider(f'{operator}-alternative-{index+1}', alternate, recipe)
        except (ValueError, RuntimeError, OSError) as error:
            attempts.append(dict(name=operator, status='failed', error=str(error)))

    # Freeze B selection before extracting A features or reading video answers.
    chosen = select_candidate(candidates)
    reading = native('aff-reading', path, timeout=timeout, work=work)
    rhythm = native('aff-rhythm', path, timeout=timeout, work=work)
    source_features = None
    for candidate in candidates:
        features, quality, _ = extract_features(source, candidate['plan'], text, model['formulas'], reading, rhythm)
        point = point_details({k: features.get(k) for k in model['features']}, model)
        candidate.update(features=features, prediction=point['estimate'],
                         contributions=point['axisContributions'], quality=quality,
                         referenceActions=reference_actions(source, candidate['plan'], reference, chart_id))
        if source_features is None:
            source_features = {k: features[k] for k in ('density', 'occupation', 'rhythm', 'reading', 'trajectory')}
        elif any(abs(features[k] - v) > 1e-9 for k, v in source_features.items()):
            raise ValueError('AFF-only measurement changed under an alternative B')
    baseline = candidates[0]
    parity = None
    if frozen['baselineSnapshot'] is not None:
        original = read(Path(frozen['baselineSnapshot']) / 'features' / (slug + '.json.gz'))
        differences = {}
        for key in model['features']:
            old, new = original['features'].get(key), baseline['features'].get(key)
            if (old is None) != (new is None):
                raise ValueError('Baseline missingness differs from deployed extraction: ' + key)
            if old is not None:
                differences[key] = abs(old-new)
        parity = max(differences.values(), default=0.)
        if parity > 1e-8:
            raise ValueError('Baseline reconstruction differs from deployed extraction: ' + str(differences))
    for candidate in candidates:
        candidate['predictionChange'] = candidate['prediction'] - baseline['prediction']
        candidate['contributionChanges'] = {k: candidate['contributions'][k] - baseline['contributions'][k]
                                            for k in baseline['contributions']}
        if abs(sum(candidate['contributionChanges'].values()) - candidate['predictionChange']) > 1e-8:
            raise ValueError('Fixed-A contribution changes do not reconcile')
        candidate['dominatesBaseline'] = dominates(candidate['metrics'], baseline['metrics'])
        candidate.pop('plan')
    predictions = [c['prediction'] for c in candidates]
    return dict(chartId=chart_id, split=row['split'], status='complete', selected=chosen['name'],
                baselineFeatureReconstructionMaxError=parity,
                predictionRange=max(predictions)-min(predictions),
                selectedPredictionChange=chosen['predictionChange'], candidates=candidates, attempts=attempts,
                pareto=[c['name'] for c in candidates
                        if not any(dominates(other['metrics'], c['metrics']) for other in candidates)],
                featureRanges={k: (max(values)-min(values)) if len(values) == len(candidates) else None
                               for k in baseline['features']
                               for values in [[c['features'][k] for c in candidates if c['features'][k] is not None]]})


def main(args):
    guard_resources()
    directory = args.output.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    contract = read(args.contract)
    rows = contract['rows']
    if len(rows) != 610 or Counter(r['split'] for r in rows) != dict(train=510, validation=100):
        raise ValueError('Use the frozen 510/100 development contract; sealed inputs are excluded')
    # Discard label values before any candidate generation or selection.
    allowed = {r['id']: dict(id=r['id'], split=r['split']) for r in rows}
    if len(allowed) != 610:
        raise ValueError('Development contract repeats chart IDs')
    if args.chart_id and not set(args.chart_id) <= allowed.keys():
        raise ValueError('Requested chart is outside the development partition')
    selected_rows = [allowed[cid] for cid in sorted(set(args.chart_id) if args.chart_id else allowed)]
    if args.limit:
        selected_rows = selected_rows[:args.limit]
    model = read(args.model)
    deployment_path = args.model.parent / 'deployment.json'
    snapshot = read(deployment_path)['snapshot'] if deployment_path.exists() else None
    if snapshot is not None:
        snapshot = str((ROOT / snapshot).resolve())
    reference = read(args.references) if args.references else None
    if reference is not None and reference.get('format') != 'execution-video-reference/1':
        raise ValueError('Unsupported video reference format')
    b_manifest = read(args.run / 'manifest.json')
    b_rows = {r['id']: r for r in b_manifest['rows']}
    if not {r['id'] for r in selected_rows} <= b_rows.keys():
        raise ValueError('B run omits requested development charts')
    protocol = dict(format=VERSION, bRun=str(args.run.resolve()), model=str(args.model.resolve()),
                    frozenModel=model, rules=rule_definitions(),
                    baselineSnapshot=snapshot,
                    chartIds=[r['id'] for r in selected_rows], timeoutSeconds=args.timeout,
                    maximumRetainedRoleAlternatives=args.max_alternatives,
                    operators=list(OPERATORS), sealedInputsRead=False, labelsUsed=False,
                    candidateSelection='Original retained unless a fresh legal candidate improves at least one burden without worsening any other burden or precision-risk set',
                    burdens=list(BURDENS), modelRefitted=False, productionModified=False,
                    referenceFile=str(args.references.resolve()) if args.references else None,
                    referenceObservations=reference,
                    limitations=['Logical video role conflicts do not prove that no player would use a plan.',
                                 'Program W, path energy and posture are proxies, not measured human effort.',
                                 'Finite candidate search does not prove a global minimum.',
                                 'The current A may omit a measured axis, including endurance.'])
    protocol_path = directory / 'protocol.json'
    if protocol_path.exists() and read(protocol_path) != protocol:
        raise ValueError('Existing audit protocol differs; use a new output directory')
    atomic_json(protocol_path, protocol)
    profiles = operator_profiles(directory / 'profiles')
    atomic_json(directory / 'process.json', dict(pid=os.getpid(), pgid=os.getpgid(0), startedEpoch=time.time()))
    results = []
    for row in selected_rows:
        path = directory / 'charts' / row['id'].replace(':', '--') / 'result.json'
        if path.exists():
            result = read(path)
        else:
            started = time.monotonic()
            try:
                result = audit_chart(row, b_rows[row['id']], directory, model, profiles, reference,
                                     args.timeout, args.max_alternatives)
            except (ValueError, RuntimeError, OSError) as error:
                result = dict(chartId=row['id'], split=row['split'], status='failed', error=str(error))
            result['seconds'] = time.monotonic() - started
            atomic_json(path, result)
        results.append(result)
        report = dict(format=VERSION, protocolFile='protocol.json', summary=summarize(results), charts=results)
        report['summary'].update(expected=len(selected_rows), pending=len(selected_rows)-len(results))
        atomic_json(directory / 'report.json', report)
        print(json.dumps(dict(chartId=row['id'], status=result['status'],
                              candidates=len(result.get('candidates', [])), selected=result.get('selected'),
                              range=result.get('predictionRange'), seconds=result.get('seconds'),
                              error=result.get('error'))), flush=True)
    write_candidate_table(directory, results)
    return 0 if all(r['status'] == 'complete'
                    and not any(a['status'] == 'failed' for a in r.get('attempts', []))
                    for r in results) else 1
