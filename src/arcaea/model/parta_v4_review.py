"""Independent artifact checks for the three isolated development studies.

No model, configuration, original measurement or frozen B artifact is written.
The resulting checklist distinguishes exact checks from unvalidated constructs.
"""
import argparse
import math
from pathlib import Path

import numpy as np

from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.demands.independent import tail
from arcaea.model.coordination_retrain import development_rows
from arcaea.model.independent import read

OUT=ROOT/'runs/parta-v4-studies/review'
BASE=ROOT/'runs/a-coordination-irregular-retrain'


def cache_review(study,rows):
    directory=OUT.parent/study
    cache=read(directory/'features.json')
    if cache.get('status')!='complete':
        raise ValueError(study+' cache is not final')
    ids={r['id'] for r in rows}
    if cache['format']!='parta-v4-features/1' or set(cache['features'])!=ids:
        raise ValueError(study+' does not cover precisely the development IDs')
    keys=set(next(iter(cache['features'].values())))
    if not keys<=set(cache['definitions']):
        raise ValueError(study+' has undocumented features')
    recommendations=cache.get('recommendedReplacements')
    if recommendations is None or not set(recommendations.values())<=keys:
        raise ValueError(study+' recommended replacement definition is absent')
    max_tail_error=0.;max_cached_error=0.;curves=0;points=0;nulls=0
    maximum_baseline_delta=0.
    for row in rows:
        guard_resources()
        cid=row['id'];slug=cid.replace(':','--')+'.json.gz'
        values=cache['features'][cid]
        if set(values)!=keys:
            raise ValueError('Inconsistent feature columns: '+cid)
        for value in values.values():
            if value is None:nulls+=1
            elif not isinstance(value,(int,float)) or not math.isfinite(value) or value<0:
                raise ValueError('Invalid raw feature: '+cid)
        raw=read(directory/'frames'/slug)
        baseline=read(BASE/'features'/slug)
        expected=[[f['startMs'],f['endMs']] for f in baseline['evidence']]
        if study=='reading':
            edges=raw['frameEdges'];series=raw['curves']
        else:
            edges=[[f['startMs'],f['endMs']] for f in raw['frames']]
            series={key:[f['values'][key] for f in raw['frames']] for key in keys}
            maximum_baseline_delta=max(maximum_baseline_delta,*raw['baselineDifferences'].values())
        if edges!=expected:
            raise ValueError('Frozen physical frame grid changed: '+cid)
        dt=np.array([(b-a)/1000 for a,b in edges])
        for key,curve in series.items():
            if len(curve)!=len(edges):
                raise ValueError('Curve length differs: '+cid+' '+key)
            if key not in values:continue
            if key in raw.get('features',{}) and values[key] is not None:
                max_cached_error=max(max_cached_error,abs(values[key]-raw['features'][key]))
            # Aim is action-weighted; frame means cannot reconstruct its
            # within-frame opportunity ordering. Its independent tests and
            # canonical B re-extraction are reported by the hand study.
            if key.startswith('aim_backhand'):
                points+=1;continue
            if values[key] is None:
                if all(v is not None for v in curve):
                    raise ValueError('Missing chart value has entirely known duration curve: '+key)
                continue
            if any(v is None or not math.isfinite(v) for v in curve):
                raise ValueError('Known chart value has an unknown curve: '+key)
            delta=abs(tail(curve,dt,.2,4.)-values[key])
            max_tail_error=max(max_tail_error,delta);curves+=1
            if delta>1e-9:
                raise ValueError('Duration-tail chart/curve mismatch: '+cid+' '+key+' '+str(delta))
    if maximum_baseline_delta>1e-9 or max_cached_error>1e-9:
        raise ValueError(study+' baseline or frame/chart cache differs')
    return dict(charts=len(ids),features=len(keys),nullCells=nulls,
                durationCurvesReconciled=curves,actionWeightedChartPoints=points,
                maximumDurationTailError=max_tail_error,maximumCachedChartError=max_cached_error,
                maximumHandBaselineDifference=maximum_baseline_delta,
                recommendedReplacements=recommendations,
                actionWeightScope='Action tails checked by study tests and fresh B extraction; duration check excludes them')


def cv_review():
    report=read(ROOT/'docs/benchmarks/parta-v4-structure.json')
    fits=0;largest_stationarity=0.
    for item in report['cvTable']:
        name=item['name'];path=OUT.parent/'structure'/(name+'-cv.json')
        result=read(path)
        if result['ids']!=[r['id'] for r in development_rows(read(ROOT/'runs/a-development-20261126-r13/contract.json'))]:
            raise ValueError('CV ID ordering differs')
        if not result['complete'] or result['failedFolds'] or any(v is None for v in result['pred']):
            raise ValueError('Incomplete production CV: '+name)
        if result['metrics']['community']['n']!=156 or result['metrics']['officialOnly']['n']!=454:
            raise ValueError('CV target partition differs: '+name)
        for cert in result['solverCertificates']:
            fits+=1;largest_stationarity=max(largest_stationarity,cert['relativeStationarity'])
            if cert['relativeStationarity']>2e-5 or cert['maximumPrimalViolation']>1e-7 or cert['maximumComplementarity']>1e-6:
                raise ValueError('Invalid constrained fit certificate: '+name)
    return dict(variants=len(report['cvTable']),verifiedFits=fits,
                maximumRelativeStationarity=largest_stationarity,
                communityCharts=156,officialOnlyCharts=454)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--integration',type=Path)
    args=parser.parse_args();guard_resources()
    rows=development_rows(read(ROOT/'runs/a-development-20261126-r13/contract.json'))
    result=dict(format='parta-v4-artifact-review/1',reading=cache_review('reading',rows),
                hand=cache_review('hand',rows),productionCV=cv_review(),
                humanConstructValidity='Not established by software, proxy positivity or development CV')
    if args.integration:
        report=read(args.integration/'report.json')
        points=read(args.integration/'predictions.json')
        fold_files=sorted((args.integration/'cv').glob('seed-*-fold-*.json'))
        cv_check={}
        if fold_files:
            by_seed={};covered={}
            for path in fold_files:
                seed=int(path.stem.split('-')[1]);fold=read(path)
                if 'error' in fold:raise ValueError('Failed integrated fold: '+str(path))
                cert=fold['solver']
                if cert['relativeStationarity']>2e-5 or cert['maximumPrimalViolation']>1e-7 or cert['maximumComplementarity']>1e-6:
                    raise ValueError('Integrated fit numerical certificate differs')
                vector=by_seed.setdefault(seed,np.full(610,np.nan))
                coverage=covered.setdefault(seed,set())
                if coverage&set(fold['indices']):raise ValueError('Repeated integrated OOF chart')
                coverage.update(fold['indices']);vector[fold['indices']]=fold['predictions']
            if any(len(v)!=610 for v in covered.values()):raise ValueError('Incomplete integrated OOF chart coverage')
            p=np.mean(list(by_seed.values()),axis=0)
            observed=next(r['metrics'] for r in report['rankedCV'] if r['name']=='integrated')
            for key,wanted in [('community',True),('officialOnly',False)]:
                ii=[i for i,r in enumerate(rows) if (r['community'] is not None)==wanted]
                actual=[rows[i]['community'] if wanted else rows[i]['official'] for i in ii]
                mae=float(np.mean(np.abs(p[ii]-actual)))
                if abs(mae-observed[key]['mae'])>1e-10:raise ValueError('Integrated fold/report MAE differs')
                cv_check[key+'MAE']=mae
            cv_check.update(verifiedFoldFits=len(fold_files),seeds=len(by_seed))
        if len(points)!=610 or {p['chartId'] for p in points}!={r['id'] for r in rows}:
            raise ValueError('Integrated prediction coverage differs')
        max_error=0.
        for point in points:
            e=point['explanation'];loads=e['loads']
            if set(loads)!={'burst','endurance','aim','arc','rhythm','coordination','multi','reading'}:
                raise ValueError('Integrated eight-load keys differ')
            accounted=e['intercept']+e['baseBlock']['contribution']+sum(v['contribution'] for v in loads.values())
            max_error=max(max_error,abs(accounted-point['predicted']))
            shares=[v['marginalShare'] for v in loads.values()]
            if e['marginalShareDefined']:
                if any(v is None for v in shares) or abs(sum(shares)-1)>1e-9:
                    raise ValueError('Eight-load marginal shares differ')
            elif any(v is not None for v in shares):raise ValueError('Undefined shares must remain null')
        if max_error>=1e-9:raise ValueError('Integrated contribution ledger differs')
        expected=sorted((p for p in points if p['community'] is not None),key=lambda p:(-abs(p['residual']),p['chartId']))[:10]
        if [p['chartId'] for p in expected]!=[p['chartId'] for p in report['top10']]:
            raise ValueError('Integrated top ten ordering differs')
        result['integration']=dict(charts=610,auditCharts=len(report['audit']),
                                   maximumContributionError=max_error,top10Correct=True,
                                   productionCV=cv_check,output=str(args.integration))
    result['passed']=True
    atomic_json(OUT/'artifact-review.json',result)
    print('Independent feature, physical-frame, production-CV and contribution checks passed')


if __name__=='__main__':main()
