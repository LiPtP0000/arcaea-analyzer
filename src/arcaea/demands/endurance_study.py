"""Controlled endurance experiments on an unchanged global component basis."""
from __future__ import annotations
import copy,math
from collections import Counter
import numpy as np
from arcaea.model.linear import basis,fit,metrics,predict
from arcaea.model.local import fatigue
from arcaea.common.runtime import AXES,guard_resources

NON_ENDURANCE=tuple(a for a in AXES if a!='endurance')


def summarize_trajectory(record,tau,mode='full'):
    """Change the state driver/decay only; preserve the physical target load."""
    values=[]
    for key in ('rows','mirrorRows'):
        if key not in record['local']:continue
        rows=record['local'][key];power=np.asarray([r['power'] for r in rows],dtype=float).reshape(-1,2)
        peak=float(power.max(initial=0));f=fatigue(rows,tau,mode)
        active=np.array([r['active'] for r in rows],dtype=bool)
        weighted=f*power/peak if peak else np.zeros_like(power)
        values.append(float(weighted[active].max(initial=0)))
    return float(np.mean(values)) if values else 0.


def experiment_arms():
    arms=[]
    for omitted in (None,*NON_ENDURANCE):
        for mode in ('none','legacy','counterfactual'):
            arms.append(dict(id=mode+('' if omitted is None else '-omit-'+omitted),mode=mode,omit=[] if omitted is None else [omitted],scale='train-max',density=False))
    for mode in ('no-recovery','contact-only'):
        arms.append(dict(id=mode,mode=mode,omit=[],scale='train-max',density=False))
    arms.append(dict(id='counterfactual-anchor-unit',mode='counterfactual',omit=[],scale='anchor',density=False))
    for mode in ('none','counterfactual'):
        arms.append(dict(id=mode+'-density-control',mode=mode,omit=[],scale='train-max',density=True))
    for mode in ('none','legacy','counterfactual'):
        arms.append(dict(id='intercept-only' if mode=='none' else mode+'-only',mode=mode,omit=list(NON_ENDURANCE),scale='train-max',density=False))
    return arms


class ControlledDesign:
    def __init__(self,records,low,extras,anchor_values):
        self.records=records;self.low=copy.deepcopy(low);self.extras=extras;self.anchor_values=anchor_values
        self.base=basis(records,low)
        positions=[i+1 for i,d in enumerate(low['definition']) if d['axis']==1]
        if len(positions)!=1:raise ValueError('This control requires one linear endurance column')
        self.endurance_column=positions[0];d=low['definition'][positions[0]-1]
        if d['feature']!='endurance' or d['start']!=0 or d['end'] is not None:raise ValueError('Endurance control must retain a linear log coordinate')
        self.legacy={t:np.array([r['components'][f'endurance.tau{t}'] for r in records]) for t in anchor_values}

    def matrix(self,arm,tau,training):
        training=np.asarray(training,dtype=bool)
        if len(training)!=len(self.records) or not training.any():raise ValueError('Empty or mismatched training mask')
        x=self.base.copy();keep=[0];columns=[dict(feature='intercept',axis=None)];references={}
        for i,d in enumerate(self.low['definition'],1):
            axis=AXES[d['axis']]
            if axis in arm['omit'] or axis=='endurance' and arm['mode']=='none':continue
            keep.append(i);columns.append(dict(feature=d['feature'],axis=axis))
        if arm['mode']!='none':
            raw=self.legacy[tau] if arm['mode']=='legacy' else self.extras[arm['mode']][tau]
            reference=self.anchor_values[tau] if arm['scale']=='anchor' else max(1e-9,float(raw[training].max()))
            if not np.isfinite(raw).all() or (raw<0).any() or reference<=0:raise ValueError('Invalid endurance coordinate')
            x[:,self.endurance_column]=np.log1p(raw)/math.log1p(reference);references['endurance']=reference
        x=x[:,keep]
        if arm['density']:
            raw=self.extras['density'];reference=max(1e-9,float(raw[training].max()))
            x=np.column_stack((x,np.log1p(raw)/math.log1p(reference)));columns.append(dict(feature='density-control',axis=None));references['density-control']=reference
        return x,dict(columns=columns,references=references)


def evaluate_arm(design,arm,labels,outer,inner,spec,progress=None):
    labels=np.asarray(labels);predictions=np.full(len(labels),np.nan);folds=[]
    taus=[None] if arm['mode']=='none' else spec['taus']
    order={None:0,30:0,60:1,12:2}
    for fold in range(spec['outerFolds']):
        guard_resources();tr=outer!=fold;te=~tr;trials=[]
        cached={}
        for tau in taus:
            for k in range(spec['innerFolds']):
                a=tr&(inner!=k);b=tr&(inner==k)
                if not a.any() or not b.any():raise ValueError('Empty inner song fold')
                cached[tau,k]=(a,b,*design.matrix(arm,tau,a))
            for ridge in spec['ridges']:
                oof=np.full(len(labels),np.nan);failure=None
                for k in range(spec['innerFolds']):
                    a,b,x,meta=cached[tau,k]
                    try:fitted=fit(x[a],labels[a],ridge)
                    except RuntimeError as e:
                        if not str(e).startswith(('Initial nonnegative fit failed','Constrained fit failed')):raise
                        failure=dict(reason=str(e),innerFold=k);break
                    oof[b]=predict(x[b],fitted['parameters'])
                trial=dict(tau=tau,ridge=ridge)
                if failure:trial.update(failure=failure,innerMAE=None)
                else:trial['innerMAE']=metrics(labels[tr],oof[tr])['intervalMAE']
                trials.append(trial)
        valid=[t for t in trials if 'failure' not in t]
        if not valid:raise RuntimeError('No converged candidate: '+arm['id'])
        best=min(valid,key=lambda t:(t['innerMAE'],-t['ridge'],order[t['tau']]))
        x,meta=design.matrix(arm,best['tau'],tr);fitted=fit(x[tr],labels[tr],best['ridge'])
        predictions[te]=predict(x[te],fitted['parameters'])
        result=dict(fold=fold,selected=best,trials=trials,fit=fitted,design=meta,metrics=metrics(labels[te],predictions[te]))
        folds.append(result)
        if progress:progress(result)
    counts=Counter((f['selected']['tau'],f['selected']['ridge']) for f in folds)
    tau,ridge=min(counts,key=lambda key:(-counts[key],-key[1],order[key[0]]))
    x,meta=design.matrix(arm,tau,np.ones(len(labels),dtype=bool));final=fit(x,labels,ridge)
    return dict(arm=arm,metrics=metrics(labels,predictions),predictions=predictions.tolist(),folds=folds,selected=dict(tau=tau,ridge=ridge),finalFit=final,finalDesign=meta)


def calibration_diagnostics(labels,predictions):
    y=np.asarray(labels);p=np.asarray(predictions);use=y>=8
    slope=float(np.cov(y[use],p[use],ddof=0)[0,1]/np.var(y[use])) if use.sum()>1 and np.var(y[use])>0 else None
    bands=[]
    for lo,hi in ((7,8),(8,9),(9,10),(10,11),(11,float('inf'))):
        mask=(y>=lo)&(y<hi)
        bands.append(dict(lower=lo,upper=None if math.isinf(hi) else hi,n=int(mask.sum()),bias=float((p-y)[mask].mean()) if mask.any() else None))
    return dict(slope8Plus=slope,n8Plus=int(use.sum()),bands=bands)


def paired_difference(charts,first,second,repeats=2000):
    groups={}
    for c,a,b in zip(charts,first,second):groups.setdefault(c['song_id'],[]).append(float(a-b))
    if not groups:return None
    sums=np.array([sum(v) for v in groups.values()]);counts=np.array([len(v) for v in groups.values()]);rng=np.random.default_rng(42017);values=[]
    for _ in range(repeats):
        i=rng.integers(len(sums),size=len(sums));values.append(float(sums[i].sum()/counts[i].sum()))
    return dict(delta=float(sums.sum()/counts.sum()),low=float(np.quantile(values,.025)),high=float(np.quantile(values,.975)),songs=len(sums),method='paired song bootstrap')
