"""Post-hoc diagnostics and calibrators trained without the held-out song fold."""
from __future__ import annotations
import collections, statistics
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from sklearn.isotonic import IsotonicRegression
from arcaea.model.total_training import error

def bounds(y):
    y=np.asarray(y,float);coarse=(y>=7)&(y<8)
    return np.where(coarse,7.,y),np.where(coarse,8.,y)

def fit_calibration(kind,p,y):
    p=np.maximum(7.,np.asarray(p,float));lo,hi=bounds(y)
    if kind=='identity':return dict(kind=kind)
    if kind=='affine':
        def objective(v):
            pred=v[0]*p+v[1];r=pred-np.clip(pred,lo,hi)
            return float(np.mean(r*r)+.001*(v[0]-1)**2),np.array([2*np.mean(r*p)+.002*(v[0]-1),2*np.mean(r)])
        fitted=minimize(objective,[1.,0.],jac=True,method='L-BFGS-B',bounds=[(.5,1.5),(-3,3)])
        if not fitted.success:raise RuntimeError('Affine calibration did not converge')
        return dict(kind=kind,slope=float(fitted.x[0]),offset=float(fitted.x[1]))
    if kind=='isotonic':
        target=np.clip(p,lo,hi)
        for _ in range(3):
            model=IsotonicRegression(y_min=7.,out_of_bounds='clip').fit(p,target)
            target=np.clip(model.predict(p),lo,hi)
        return dict(kind=kind,x=model.X_thresholds_.tolist(),y=model.y_thresholds_.tolist())
    raise ValueError('Unknown calibrator')

def calibrate(model,p):
    p=np.maximum(7.,np.asarray(p,float))
    if model['kind']=='affine':p=model['slope']*p+model['offset']
    elif model['kind']=='isotonic':p=np.interp(p,model['x'],model['y'])
    return np.maximum(7.,p)

def old_inner_predictions(db,choice,outer):
    combined={}
    for member in choice['members']:
        candidates=[]
        for cfg,result in db.execute("SELECT config,result FROM trials WHERE status='complete' AND outer_fold=? AND inner_fold>=0 AND epochs=100",(outer,)):
            if json.loads(cfg)==member['config']:candidates.append(json.loads(result))
        if len(candidates)!=9:raise ValueError('Missing old selected inner predictions')
        ids={id for r in candidates for id in r['predictions']}
        for id in ids:
            values=[r['predictions'][id] for r in candidates if id in r['predictions']]
            if len(values)!=3:raise ValueError('Old inner seed coverage mismatch')
            combined[id]=combined.get(id,0.)+member['weight']*statistics.mean(values)
    return {k:max(7.,v) for k,v in combined.items()}

def metrics(rows,values):
    ids=sorted(values);y=np.array([rows[i]['label'] for i in ids]);p=np.maximum(7.,[values[i] for i in ids]);e=error(y,p)
    return dict(n=len(ids),intervalMAE=float(e.mean()),pointMAE=float(np.mean(abs(p-y))),reference8PlusMAE=float(e[y>=8].mean()),over06=int((e>.6).sum()))

def residual_audit(rows,old_result):
    samples=old_result['predictions'];errors=sorted([float(error([r['constant']],[r['estimate']])[0]) for r in samples],reverse=True)
    songs=collections.defaultdict(list);bands=collections.defaultdict(list)
    for r in samples:
        if r['constant']>=8:
            record=dict(r,residual=r['estimate']-r['constant']);songs[r['group']].append(record);bands[int(r['constant'])].append(record['residual'])
    pairs=[sorted(v,key=lambda r:r['id']) for v in songs.values() if len(v)==2]
    a=np.array([v[0]['residual'] for v in pairs]);b=np.array([v[1]['residual'] for v in pairs]);cov=float(np.cov(a,b,ddof=1)[0,1]);variance=float((a.var(ddof=1)+b.var(ddof=1))/2)
    return dict(n=len(errors),median=float(np.median(errors)),over06=sum(e>.6 for e in errors),perfectlyFixWorst16=sum(errors[16:])/len(errors),deleteWorst16=float(np.mean(errors[16:])),deleteWorst100=float(np.mean(errors[100:])),signedBiasByRecordedLevel={str(k):float(np.mean(v)) for k,v in bands.items()},songPairs=dict(n=len(pairs),ordering='lexical chart id',correlation=float(np.corrcoef(a,b)[0,1]),exchangeableRandomInterceptVarianceShare=max(0.,cov)/variance,assumptions='Equal residual variance, independent chart noise, no shared fold/model effects; not identified as a causal share or a share of MAE',newSongIntercept=0.,diagnosticOnly=True),noiseFloor=dict(identified=False,reason='Current chart revisions track AFF hashes, not repeated independent official ratings. Quantization or residuals do not identify label noise.'),architectureGain005=dict(verified=False,reason='No measurement supports the claimed fixed 0.005 architecture gain.'))
