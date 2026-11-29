"""Production-fitter grouped CV restricted to the 610 development IDs."""
from pathlib import Path
import copy
import numpy as np
from scipy.stats import spearmanr
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,point_details
from arcaea.model.joint_combination_study import fit_joint
from arcaea.model.coordination_retrain import development_rows

OUT=ROOT/'runs/parta-v4-studies/structure'
CONTRACT=ROOT/'runs/a-development-20261126-r13/contract.json'
CANDIDATE=ROOT/'runs/a-coordination-irregular-retrain/model.json'

def data():
    rs=copy.deepcopy(development_rows(read(CONTRACT)))
    parent=read(CANDIDATE)
    # A completed study reproduces its recorded parent, independent of later deployments.
    active=parent['sourceModelVersion']
    old=read(ROOT/'models'/active/'model.json')
    snapshot=ROOT/read(ROOT/'models'/active/'deployment.json')['snapshot']
    ff={}; prior={}
    for r in rs:
        slug=r['id'].replace(':','--')+'.json.gz'
        entry=read(CANDIDATE.parent/'features'/slug)
        ff[r['id']]=entry['features']
        prior_path=snapshot/'features'/slug
        try:prior[r['id']]=read(prior_path)['features']
        except Exception as error:
            stat=prior_path.stat()
            raise ValueError(f'Parent feature read failed: {r["id"]} {prior_path}; inode={stat.st_ino}, size={stat.st_size}, mtimeNs={stat.st_mtime_ns}; {error}') from error
        r['quality']=entry['quality']
        r['title']=(r.get('communityProvenance') or {}).get('title',r['id'])
    return rs,ff,parent,prior,old

def folds(rows,seed,n=8):
    groups=np.unique([r['group'] for r in rows])
    perm=np.random.default_rng(seed).permutation(len(groups))
    mapping={g:i%n for i,g in enumerate(groups[perm])}
    return np.array([mapping[r['group']] for r in rows])

def transform(features, keys, train_ids, spec=None):
    spec=spec or {};f=copy.deepcopy(features);keys=list(keys);state={}
    if spec.get('dropOccupation'):keys.remove('occupation')
    if spec.get('endurance') and 'endurance' not in keys:keys.append('endurance')
    if spec.get('densityCap'):
        cap=float(np.quantile([f[i]['density'] for i in train_ids],spec['densityCap']))
        state['densityCap']=cap
        for v in f.values():v['density']=min(v['density'],cap)
    # Fixed units: one raw unit for each constituent; not fitted on heldout rows.
    for axis,parts in [('arc',('arc','trajectory')),('multi',('multi_required','multi','multi_geometry'))]:
        if spec.get('combine'+axis.title()):
            for v in f.values():v[axis]=sum(np.log1p(v[p]) for p in parts) if all(v.get(p) is not None for p in parts) else None
            keys=[k for k in keys if k not in parts or k==axis]
    return f,keys,state

def fit_predict(rows,features,parent,train, spec=None):
    guard_resources();train=np.asarray(train,bool);ids=[r['id'] for r,t in zip(rows,train) if t]
    f,keys,state=transform(features,parent['features'],ids,spec)
    rr=[r for r,t in zip(rows,train) if t];vv=[f[r['id']] for r in rr]
    pp=copy.deepcopy(parent)
    for key in ('arc','multi'):
        if (spec or {}).get('combine'+key.title()):pp['anchorReferences'].pop(key,None)
    b=fit_joint(vv,rr,np.ones(len(rr),bool),keys,pp,kind='floored-spline',knot_quantile=.75,interval_official=True,imputation='aff-linear',upper_slope_floor=.2)
    b['v4Transform']=dict(spec=spec or {},state=state)
    points=[point_details({k:f[r['id']].get(k) for k in keys},b) for r in rows]
    return b,points

def metrics(rows,pred):
    y=np.array([r['community'] if r['community'] is not None else r['official'] for r in rows]);p=np.array(pred,float)
    community=np.array([r['community'] is not None for r in rows]);out={}
    for name,mask in [('community',community),('officialOnly',~community)]:
        mask=mask&np.isfinite(p);e=p[mask]-y[mask];var=np.sum((y[mask]-y[mask].mean())**2)
        out[name]=dict(n=int(mask.sum()),mae=float(np.mean(abs(e))),rmse=float(np.sqrt(np.mean(e**2))),bias=float(np.mean(e)),spearman=float(spearmanr(p[mask],y[mask]).statistic),r2=float(1-np.sum(e**2)/var)) if mask.any() else dict(n=0)
    out['communityBands']={}
    for name,lo,hi in [('<10.5',0,10.5),('10.5-11',10.5,11),('>=11',11,np.inf)]:
        mask=community&(y>=lo)&(y<hi)&np.isfinite(p);e=p[mask]-y[mask]
        out['communityBands'][name]=dict(n=int(mask.sum()),bias=float(e.mean()) if mask.any() else None,mae=float(abs(e).mean()) if mask.any() else None)
    return out

def evaluate(rows,features,parent,spec=None,seeds=range(3),directory=None):
    predictions=[];failed=[];certificates=[]
    for seed in seeds:
        assignment=folds(rows,seed);pred=np.full(len(rows),np.nan)
        for fold in range(8):
            cache=Path(directory)/f'seed-{seed}-fold-{fold}.json' if directory else None
            if cache and cache.exists():result=read(cache)
            else:
                try:
                    b,points=fit_predict(rows,features,parent,assignment!=fold,spec)
                    result=dict(indices=np.flatnonzero(assignment==fold).tolist(),predictions=[q['estimate'] for q,t in zip(points,assignment==fold) if t],solver=b['jointSolver'])
                except (ValueError,RuntimeError) as error:result=dict(error=str(error))
                if cache:atomic_json(cache,result)
            if 'error' in result:failed.append(dict(seed=int(seed),fold=fold,reason=result['error']))
            else:pred[result['indices']]=result['predictions'];certificates.append(result['solver'])
        predictions.append(pred)
    arr=np.array(predictions);complete=np.all(np.isfinite(arr),axis=0);avg=np.full(len(rows),np.nan);avg[complete]=arr[:,complete].mean(0)
    return dict(ids=[r['id'] for r in rows],pred=[float(x) if np.isfinite(x) else None for x in avg],metrics=metrics(rows,avg),perSeedMetrics=[metrics(rows,p) for p in arr],failedFolds=failed,complete=bool(complete.all()),solverCertificates=certificates,seeds=list(seeds),folds=8,interpretation='OOF prediction averaged over repeated group partitions; all training-only preprocessing refitted; same development data reused for selection')

def paired(rows,a,b,samples=3000):
    rng=np.random.default_rng(931);out={}
    for name,eligible in [('community',lambda r:r['community'] is not None),('officialOnly',lambda r:r['community'] is None)]:
        items=[(r,x,y) for r,x,y in zip(rows,a['pred'],b['pred']) if eligible(r) and x is not None and y is not None]
        groups=sorted({r['group'] for r,_,_ in items});d=[];n=[]
        for g in groups:
            values=[abs(y-(r['community'] if r['community'] is not None else r['official']))-abs(x-(r['community'] if r['community'] is not None else r['official'])) for r,x,y in items if r['group']==g]
            d.append(sum(values));n.append(len(values))
        if not groups:out[name]=dict(n=0);continue
        d=np.array(d);n=np.array(n);means=[]
        for _ in range(samples):ii=rng.integers(0,len(groups),len(groups));means.append(float(d[ii].sum()/n[ii].sum()))
        ci=np.quantile(means,[.025,.975]).tolist();out[name]=dict(n=len(items),groups=len(groups),meanDiff=float(d.sum()/n.sum()),ci95=ci,significantImprovement=ci[1]<0)
    return out
