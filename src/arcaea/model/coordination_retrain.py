"""Train the requested timing-only coordination replacement on frozen B inputs.

Other raw axes, train/validation families, labels and fitting settings stay
fixed. Only training rows enter either refit. Outputs are research candidates;
the production selector and sealed inputs are outside this write path.
"""
from __future__ import annotations

from collections import Counter
import copy
import csv
import os
from pathlib import Path
import sys
import time

import numpy as np

from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.demands.coordination_irregular import PARAMETERS, VERSION, measure
from arcaea.demands.local_evidence import local_support
from arcaea.model.independent import point_details, read, write_gz
from arcaea.model.joint_combination_study import fit_joint
from arcaea.model.parta_structural_audit import metrics

FEATURE_VERSION = 'independent-demand-timeline/15'


def development_rows(contract):
    rows = contract['rows']
    if len(rows) != 610 or Counter(r['split'] for r in rows) != dict(train=510, validation=100):
        raise ValueError('Use the frozen 510/100 development contract; sealed rows are forbidden')
    if len({r['id'] for r in rows}) != 610:
        raise ValueError('Development chart IDs repeat')
    groups = [{r['group'] for r in rows if r['split']==split} for split in ('train','validation')]
    if groups[0] & groups[1]:
        raise ValueError('Training and validation song families overlap')
    return rows


def revised_parent(parent):
    result = copy.deepcopy(parent)
    result['formulas'].pop('coordinationMemory', None)
    result['formulas'].pop('coordinationDependency', None)
    result['formulas']['coordinationIrregular'] = dict(PARAMETERS, method=VERSION)
    result['anchorReferences'].pop('coordination', None)
    result['featureVersion'] = FEATURE_VERSION
    result.setdefault('inputScopes', {})['coordination'] = (
        'Source nominal task timing plus replayed B Source-to-hand assignments; '
        'deviation from synchrony/even alternation only; no spatial crossing or crossing-transition term')
    return result


def fit_training(features, rows, parent):
    selected = [r for r in rows if r['split']=='train']
    if len(selected) != 510 or any(r['id'] not in features for r in selected):
        raise ValueError('All 510 training vectors are required before fitting')
    values = [features[r['id']] for r in selected]
    # Validation labels and vectors are not passed to preprocessing or fitting.
    model = fit_joint(values, selected, np.ones(len(selected), bool), parent['features'], parent,
                      kind=parent['method'], upper_slope_floor=parent['upperSlopeFloor'],
                      knot_quantile=parent['knotQuantile'],
                      interval_official=parent.get('officialIntervalLoss',False),
                      imputation='aff-linear' if parent.get('affExpectation') else 'median')
    for key in ('ridge','auxiliaryWeight'):
        if model[key] != parent[key]:
            raise ValueError('Refit hyperparameter differs from the selected parent: '+key)
    for key in ('featureVersion','formulas','inputScopes','multiScope'):
        model[key] = copy.deepcopy(parent[key])
    model.update(trainingChartIds=[r['id'] for r in selected], trainingOnly=True,
                 finalHeldoutLabelsUsed=False, freshIndependentEvaluation=False, publicationEligible=False)
    return model


def prediction_rows(rows, features, model, baseline):
    result = []
    for row in rows:
        point = point_details({k:features[row['id']].get(k) for k in model['features']}, model)
        accounted = point['intercept']+sum(point['axisContributions'].values())
        if abs(accounted-point['estimate']) > 1e-8:
            raise ValueError('Prediction contribution ledger does not reconcile')
        target = row['community']
        result.append(dict(chartId=row['id'], title=row.get('title',row['id']),
                           difficulty=row.get('difficulty',row['id'].rsplit(':',1)[-1]), split=row['split'],
                           community=target, predicted=point['estimate'],
                           residual=point['estimate']-target if target is not None else None,
                           absoluteError=abs(point['estimate']-target) if target is not None else None,
                           baselinePrediction=baseline[row['id']],
                           coordination=features[row['id']]['coordination'],
                           coordinationContribution=point['axisContributions']['coordination'],
                           imputedAxes=point['imputedPopulationAxes'],
                           contributionReconciliationError=abs(accounted-point['estimate'])))
    return result


def worst(rows, split=None, limit=10):
    selected = [r for r in rows if r['community'] is not None and (split is None or r['split']==split)]
    return sorted(selected,key=lambda r:(-r['absoluteError'],r['chartId']))[:limit]


def extract_one(row, snapshot, output, parent):
    slug = row['id'].replace(':','--')
    record = read(snapshot/'features'/(slug+'.json.gz'))
    old = dict(record['features'])
    source = read(snapshot/'inputs'/slug/'source.json.gz')
    plan = read(snapshot/'inputs'/slug/'execution.json.gz')
    if plan['report']['status'] != 'valid' or not plan['fingerPolicy']['accepted']:
        raise ValueError('Frozen selected B is not accepted for '+row['id'])
    support = local_support(source,plan,record['evidence'])
    local = dict(evidence=[dict(startMs=f['startMs'],endMs=f['endMs'],
                               values=dict(coordination=0. if known else None))
                           for f,known in zip(record['evidence'],support['mask'])])
    measured = measure(source,plan,local,parent['formulas']['coordinationIrregular'])
    record['features']['coordination'] = measured['aggregate']()['value']
    record['version'] = FEATURE_VERSION
    for frame,value in zip(record['evidence'],measured['curve']):
        frame['values']['coordination'] = value
    record.setdefault('featureAvailability',{})['coordination'] = record['features']['coordination'] is not None
    record['coordinationDefinition'] = dict(method=VERSION,clock='Source nominal task time',
                                            spatialTermsIncluded=False,parameters=PARAMETERS)
    if any(record['features'].get(k) != v for k,v in old.items() if k!='coordination'):
        raise ValueError('A non-coordination raw axis changed')
    write_gz(output/'features'/(slug+'.json.gz'),record)
    return record,old


def main(args):
    guard_resources()
    output = args.directory.resolve()
    if args.limit < 0:
        raise ValueError('--limit must be nonnegative')
    if args.contract is None:
        raise ValueError('Coordination retraining requires an explicit --contract')
    rows = development_rows(read(args.contract))
    model_file = args.model
    if model_file is None:
        selected = read(ROOT/'models/active.json')['modelVersion']
        model_file = ROOT/'models'/selected/'model.json'
    parent = read(model_file)
    if parent['method'] != 'floored-spline' or 'coordination' not in parent['features']:
        raise ValueError('Use the selected floored-spline independent A parent')
    snapshot = args.snapshot
    if snapshot is None:
        snapshot = ROOT/read(model_file.parent/'deployment.json')['snapshot']
    snapshot = snapshot.resolve()
    changed_parent = revised_parent(parent)
    protocol = dict(format='irregular-coordination-retrain/1', parentModel=parent,
                    parentModelFile=str(model_file.resolve()), baselineSnapshot=str(snapshot),
                    contract=str(args.contract.resolve()), parameters=PARAMETERS,
                    coordinationMethod=VERSION, spatialCoordinationRemoved=True,
                    rows=[{k:r[k] for k in ('id','split','group','official','community')} for r in rows],
                    fitting='One joint refit; parent fitting settings retained; no validation hyperparameter search',
                    sealedInputsRead=False, BModified=False, productionChanged=False)
    output.mkdir(parents=True,exist_ok=True)
    if (output/'protocol.json').exists() and read(output/'protocol.json') != protocol:
        raise ValueError('Retraining protocol changed; use a new directory')
    atomic_json(output/'protocol.json',protocol)
    atomic_json(output/'process.json',dict(pid=os.getpid(),pgid=os.getpgid(0),command=sys.argv,startedEpoch=time.time()))
    prepared,features,old_features,baseline = [],{},{},{}
    extracted = 0
    started = time.monotonic()
    for index,row in enumerate(rows):
        guard_resources()
        slug = row['id'].replace(':','--')
        path = output/'features'/(slug+'.json.gz')
        if path.exists():
            record = read(path)
            old = read(snapshot/'features'/(slug+'.json.gz'))['features']
        else:
            if args.limit and extracted >= args.limit:
                break
            record,old = extract_one(row,snapshot,output,changed_parent)
            extracted += 1
        features[row['id']] = record['features']
        old_features[row['id']] = old
        baseline[row['id']] = point_details({k:old.get(k) for k in parent['features']},parent)['estimate']
        provenance = row.get('communityProvenance') or {}
        prepared.append(dict(id=row['id'],split=row['split'],group=row['group'],
                             official=row['official'],community=row['community'],
                             title=provenance.get('title',row.get('title',row['id'])),
                             difficulty=row['id'].rsplit(':',1)[-1],quality=record['quality'],
                             input=str(snapshot/'inputs'/slug),featureArtifact='features/'+slug+'.json.gz'))
        if (index+1)%25==0:
            print(f'Coordination vectors: {index+1}/{len(rows)}',flush=True)
            atomic_json(output/'summary.json',dict(status='extracting',completed=len(prepared),total=len(rows),seconds=time.monotonic()-started))
    if len(prepared) != len(rows):
        summary=dict(status='extraction-partial',completed=len(prepared),total=len(rows),newlyExtracted=extracted)
        atomic_json(output/'summary.json',summary)
        print(summary,flush=True)
        return 0
    atomic_json(output/'contract.json',dict(format='independent-a-development/1',featureVersion=FEATURE_VERSION,
                                           formulas=changed_parent['formulas'],rows=prepared,
                                           excludedHeldoutCount=118,finalPolicy='No sealed labels or artifacts opened'))
    print('Refitting matched baseline on 510 training charts',flush=True)
    control = fit_training(old_features,prepared,parent)
    print('Refitting irregular-timing coordination on 510 training charts',flush=True)
    candidate = fit_training(features,prepared,changed_parent)
    candidate.update(modelVersion=output.name,sourceBRun=parent['sourceBRun'],sourceARun=str(output),
                     sourceModelVersion=parent['modelVersion'],selectedBy='User-defined coordination semantics; one fixed-hyperparameter refit',
                     coordinationSpatialTermsRemoved=True,coordinationScaleSource='Training-only positive p90; old coordination scale not reused')
    atomic_json(output/'candidate.json',candidate)
    atomic_json(output/'model.json',candidate)
    atomic_json(output/'matched-baseline.json',control)
    predictions = prediction_rows(prepared,features,candidate,baseline)
    atomic_json(output/'predictions.json',predictions)
    with (output/'predictions.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(predictions[0]));writer.writeheader()
        for row in predictions:
            writer.writerow({k:','.join(v) if isinstance(v,list) else v for k,v in row.items()})
    points=[r['predicted'] for r in predictions]
    control_points=[point_details({k:old_features[r['id']].get(k) for k in control['features']},control)['estimate'] for r in prepared]
    control_delta=max(abs(a-baseline[r['id']]) for a,r in zip(control_points,prepared))
    coord_index=candidate['features'].index('coordination')
    coordination_fit=dict(scale=candidate['scale'][coord_index],knot=candidate['knots'][coord_index],
                          lowerCoefficient=candidate['parameters'][1+coord_index],
                          hingeCoefficient=candidate['parameters'][1+len(candidate['features'])+coord_index],
                          interpretation='Conditional fitted weight, not proof of human coordination demand or its absence')
    report=dict(format='irregular-coordination-retrain/1',modelVersion=candidate['modelVersion'],
                status='trained-candidate',partitions=dict(Counter(r['split'] for r in prepared)),
                communityLabels=dict(Counter(r['split'] for r in prepared if r['community'] is not None)),
                coordinationMethod=VERSION,spatialCoordinationRemoved=True,
                coordinationObserved=sum(f['coordination'] is not None for f in features.values()),
                coordinationFit=coordination_fit,
                parentMetrics=metrics(prepared,[baseline[r['id']] for r in prepared]),
                matchedBaselineMetrics=metrics(prepared,control_points),newMetrics=metrics(prepared,points),
                matchedBaselineMaximumPredictionDifference=control_delta,
                top10=worst(predictions),validationTop10=worst(predictions,'validation'),
                ranking='Descending absolute difference from frozen community constant; training and validation rows both shown with split',
                solver=candidate['jointSolver'],modelFile=str(output/'model.json'),predictionFile=str(output/'predictions.csv'),
                sealedInputsRead=False,BModified=False,productionChanged=False,freshIndependentEvaluation=False,
                limitations=['Development validation was reused historically; this is not fresh heldout evidence.',
                             'Only synchrony/even alternation zeros were specified; positive timing values remain construct hypotheses.',
                             'A fitted zero coordination coefficient is not evidence that uneven rhythms require no coordination.',
                             'Ranked community errors include training rows; split is explicitly retained.'],
                seconds=time.monotonic()-started)
    atomic_json(output/'report.json',report)
    atomic_json(ROOT/'docs/benchmarks/coordination-retrained.json',report)
    atomic_json(output/'summary.json',dict(status='trained-candidate',completed=len(prepared),seconds=report['seconds'],model=str(output/'model.json')))
    print('Retraining complete: '+str(output/'report.json'),flush=True)
    return 0
