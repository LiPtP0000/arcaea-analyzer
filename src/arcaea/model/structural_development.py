"""Compact structural comparison on an explicit, already frozen development run.

Never prepare/read a final holdout, extract features, alter labels, or activate a
model. Run with python -m arcaea.model.structural_development --parent ... .
"""
import argparse
import copy
import os
import sys
import time
from collections import Counter
from pathlib import Path
import numpy as np
from scipy.stats import spearmanr
from arcaea.common import json_codec as json
from arcaea.common.runtime import guard_resources
from arcaea.model.independent import read, predict, point_details, matrix, normalized, report_metrics
from arcaea.model.joint_combination_study import fit_joint


def diagnostics(features, rows, bundle, mask, meta):
    predictions=predict(features,bundle);points=[point_details(f,bundle) for f in features]
    keys=bundle['features'];z=normalized(matrix(features,keys),bundle)
    result=dict(metrics=report_metrics(rows,predictions,mask,meta),axes={})
    for i,key in enumerate(keys):
        knot=bundle.get('knots',[1.]*len(keys))[i]
        scopes={
            'all':mask,
            'officialBand11Plus':mask&np.asarray([r['official']>=11 for r in rows]),
            'community':mask&np.asarray([r['community'] is not None for r in rows]),
            'observedCommunity':mask&np.asarray([r['community'] is not None and f.get(key) is not None for r,f in zip(rows,features)]),
            'imputed':mask&np.asarray([f.get(key) is None for f in features]),
            'community11Plus':mask&np.asarray([r['community'] is not None and r['community']>=11 for r in rows])}
        active=np.asarray([p['activeSlopes'][key] for p in points]);axis={}
        for label,use in scopes.items():
            n=int(use.sum());above=use&(z[:,i]>=knot)
            axis[label]=dict(n=n,aboveKnotFraction=float(np.mean(z[use,i]>=knot)) if n else None,
                zeroActiveSlopeFraction=float(np.mean(active[use]<=1e-7)) if n else None,
                upperTailClippedFraction=float(np.mean((z[use,i]>=knot)&(active[use]<=1e-7))) if n else None,
                activeSlopeQuantiles=np.quantile(active[use],[0,.5,1]).tolist() if n else None)
        observed=[f[key] for f,u in zip(features,mask) if u and f.get(key) is not None]
        axis.update(scale=bundle['scale'][i],normalizedKnot=knot,rawKnot=float(np.expm1(knot*np.log1p(bundle['scale'][i]))),
            observedRawMedian=float(np.median(observed)) if observed else None,
            lowSlope=points[0]['lowSlopes'][key],upperSlope=points[0]['upperSlopes'][key])
        result['axes'][key]=axis
    coarse=mask&np.asarray([r['community'] is None and 7<=r['official']<8 for r in rows])
    result['coarseOfficial7']=dict(n=int(coarse.sum()),predictionMean=float(predictions[coarse].mean()) if coarse.any() else None,
        outsideIntervalMean=float(np.abs(predictions[coarse]-np.clip(predictions[coarse],7,8)).mean()) if coarse.any() else None)
    return result


def run(parent,directory,replicates=24):
    directory.mkdir(parents=True,exist_ok=True)
    (directory/'process.json').write_text(json.dumps(dict(pid=os.getpid(),pgid=os.getpgid(0),startedEpoch=time.time(),command=sys.argv)))
    guard_resources()
    contract=read(parent/'contract.json');rows=contract['rows']
    if len(rows)!=610 or Counter(r['split'] for r in rows)!=dict(train=510,validation=100):
        raise ValueError('Only the frozen 510 train / 100 validation development contract is accepted')
    train_groups={r['group'] for r in rows if r['split']=='train'}
    val_groups={r['group'] for r in rows if r['split']=='validation'}
    if train_groups&val_groups:raise ValueError('Song families cross development partitions')
    # Validate partitions BEFORE reading any feature payload.
    data=read(parent/'frozen-effective-inputs.json.gz');baseline=read(parent/'candidate.json')
    primary=read(parent/'protocol.json')['primary'];features=data['values'][primary];meta=data['meta']
    train=np.asarray([r['split']=='train' for r in rows]);val=~train;keys=baseline['features']
    if len(features)!=len(rows):raise ValueError('Frozen input row count mismatch')
    settings=[dict(name='baseline',options=None),
        dict(name='convex-interval',options=dict(kind='convex-spline',knot_quantile=.75,interval_official=True)),
        dict(name='floor-interval',options=dict(kind='floored-spline',upper_slope_floor=.2,knot_quantile=.75,interval_official=True)),
        dict(name='floor-interval-aff',options=dict(kind='floored-spline',upper_slope_floor=.2,knot_quantile=.75,interval_official=True,imputation='aff-linear'))]
    def fit(ff,rr,use,setting):
        model_parent=copy.deepcopy(baseline);options=dict(setting['options'] or {});model_parent['method']=options.pop('kind',baseline['method'])
        return fit_joint(ff,rr,use,keys,model_parent,**options)
    def save(name,obj):
        (directory/name).write_text(json.dumps(obj,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    save('protocol.json',dict(parent=str(parent.resolve()),settings=settings,replicates=replicates,seed=20261127,
        selection='Structural experiment, no score-driven promotion. Candidate uses declared alpha=.2; convex alternative reported.',
        finalHeldoutUsed=False,activeChanged=False,labelsChanged=False,
        partitions=[dict(id=r['id'],group=r['group'],split=r['split']) for r in rows],
        limits='Linear AFF expectation is population extrapolation, not observed execution or validated human difficulty. Bootstrap is compact development evidence only.'))
    models={};output={}
    for setting in settings:
        guard_resources()
        name=setting['name'];bundle=copy.deepcopy(baseline) if setting['options'] is None else fit(features,rows,train,setting)
        for key in ('featureVersion','formulas','aggregation','inputScopes','multiScope'):
            if key in baseline:bundle[key]=copy.deepcopy(baseline[key])
        bundle['modelVersion']=directory.name+'-'+name
        models[name]=bundle;save(name+'-model.json',bundle)
        output[name]=dict(training=diagnostics(features,rows,bundle,train,meta),validation=diagnostics(features,rows,bundle,val,meta),allDevelopment=diagnostics(features,rows,bundle,np.ones(len(rows),bool),meta))
        print(name+': '+json.dumps(output[name]['validation']['coarseOfficial7']),flush=True)
    # Family bootstrap refits normalization, nodes, AFF expectation, and combiner.
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261127)
    samples=[Counter(rng.choice(groups,len(groups),replace=True)) for _ in range(replicates)]
    for setting in settings:
        guard_resources()
        name=setting['name'];reference=predict(features,models[name]);rank=[];slopes=[];contributions=[];failed=[]
        for rep,counts in enumerate(samples):
            rr=[];ff=[]
            for r,f,u in zip(rows,features,train):
                if u:
                    for _ in range(counts[r['group']]):rr.append(r);ff.append(f)
            try:
                b=fit(ff,rr,np.ones(len(rr),bool),setting);q=predict(features,b)
                rank.append(float(spearmanr(reference[val],q[val]).statistic))
                details=[point_details(f,b) for f,u in zip(features,val) if u]
                slopes.append([[p['activeSlopes'][k] for k in keys] for p in details])
                contributions.append([np.mean([p['axisContributions'][k] for p in details]) for k in keys])
            except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
        output[name]['bootstrap']=dict(requested=replicates,completed=len(rank),failed=failed,
            rankingSpearmanQuantiles=np.quantile(rank,[.05,.5,.95]).tolist() if rank else None,
            activeSlopeQuantiles=np.quantile(np.mean(slopes,axis=1),[.05,.5,.95],axis=0).tolist() if slopes else None,
            meanContributionQuantiles=np.quantile(contributions,[.05,.5,.95],axis=0).tolist() if contributions else None,
            largestAxisFrequency={key:float(np.mean(np.argmax(contributions,axis=1)==i)) for i,key in enumerate(keys)} if contributions else {})
        print(name+': bootstrap '+str(len(rank))+'/'+str(replicates),flush=True)
        save('diagnostics.json',output)
    save('predictions.json',dict(keys=keys,rows=[dict(id=r['id'],split=r['split'],estimates={n:float(predict([f],m)[0]) for n,m in models.items()}) for r,f in zip(rows,features)]))
    return output


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--parent',type=Path,required=True);parser.add_argument('--directory',type=Path,required=True);parser.add_argument('--replicates',type=int,default=24)
    args=parser.parse_args();run(args.parent,args.directory,args.replicates)
