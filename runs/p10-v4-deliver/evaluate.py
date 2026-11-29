"""Serial isolated per-fold workers. The baseline uses the exact P8D fitter."""
from common import *
from arcaea.model import independent as ind
from arcaea.model.joint_combination_study import fit_joint
from arcaea.model.p8d_fit import optimize,objective,certificate

def transform(raw,ids,train=None,state=None):
    if state is None:
        v=np.array([raw[cid]['bonus_event'] for cid in ids])[train];p=v[v>0]
        state=dict(bonusComponentScales=[max(.01,float(np.quantile(p,.9)) if len(p) else 1.)],bonusComponentRawGates=[float(np.quantile(v,.95))])
    gate,scale=state['bonusComponentRawGates'][0],state['bonusComponentScales'][0];ff=[]
    for cid in ids:
        q=dict(raw[cid]);q['burst_same_finger']=float(np.sqrt(q['burst_same_finger']))
        q['bonus_instant']=float(max(0.,np.log1p(q['bonus_event'])-np.log1p(gate))/np.log1p(scale));ff.append(q)
    return ff,state

def forward(ff,m):
    x=ind.matrix(ff,m['features']);z=ind.design(x,m);p=np.array(m['parameters']);k=len(m['features'])
    terms=z[:,1:1+k]*p[1:1+k]+z[:,1+k:]*p[1+k:]
    incidence=np.eye(10)[[GROUPS.index(group_for(key)) for key in m['features']]]
    channels=terms@incidence;pred=z@p
    return pred,channels,terms,z

def baseline(raw,rows,train,loss):
    ids=[r['id'] for r in rows];ff,state=transform(raw,ids,train);rr=[r for r,t in zip(rows,train) if t];xx=[f for f,t in zip(ff,train) if t]
    parent=dict(read(ROOT/'runs/p8e-release/parent-model.json'),anchorReferences={})
    keys=read(ROOT/'runs/baselines/p8d_mbest_dual/model.json')['features']
    m=fit_joint(xx,rr,np.ones(len(rr),bool),keys,parent,kind='floored-spline',knot_quantile=.75,interval_official=True,imputation='aff-linear',upper_slope_floor=.2)
    m['groupMapping']={key:group_for(key) for key in keys}
    z=ind.design(ind.matrix(ff,keys),m);cm=np.array([r['community'] is not None for r in rr]);arc=np.zeros(z.shape[1]);j=keys.index('arc_fixed');arc[j+1]=.2;arc[j+len(keys)+1]=1.
    masks=[np.array([r['community'] is None and r['official']<8 for r in rr]),np.array([r['community'] is None and 8<=r['official']<9 for r in rr]),np.array([r['community'] is not None and r['community']>=11 for r in rr])]
    b=dict(z=z,train=train,rows=rr,cm=cm,arc=arc,start=np.array(m['parameters']),cmat=np.array([z[train][mask].mean(0) for mask in masks]),lower=np.array([v['lowerPredictionBound'] for v in m['endpointConstraints']]),upper=np.array([v['upperPredictionBound'] for v in m['endpointConstraints']]))
    spec=dict(loss=loss,delta=.4);p,cert=optimize(b,spec);m['parameters']=p.tolist()
    fun,con,cj=objective(b,spec)
    # Independent scalar loss, finite differences, and active-set reconstruction.
    zz=z[train];yy=np.array([r['community'] if r['community'] is not None else r['official'] for r in rr]);coarse=(~cm)&(yy>=7)&(yy<8);w=np.where(cm,1.,.05);w=w/w.sum()
    def scalar(beta):
        pred=zz@beta;r=pred-yy;r=np.where(coarse,pred-np.clip(pred,7.,8.),r)
        v=r*r
        if loss=='comm':v=np.where(cm,.32*(np.hypot(1.,r/.4)-1.),v)
        return float(w@v+.1/len(rr)*np.sum(beta[1:]**2)+.02*(arc@beta)**2)
    assert abs(scalar(p)-fun(p)[0])<1e-12
    numeric=[]
    for j in range(len(p)):
        h=1e-6*(1+abs(p[j]));a=p.copy();b2=p.copy();a[j]+=h;b2[j]-=h;numeric.append((scalar(a)-scalar(b2))/(2*h))
    gradient_error=float(abs(np.array(numeric)-fun(p)[1]).max());assert gradient_error<1e-6
    pred,ch,terms,_=forward(ff,m);account=float(abs(pred-ch.sum(1)-p[0]).max());assert account<1e-8
    for band,mask in zip(m['endpointConstraints'],masks):
        band['trainingMeanPrediction']=float(pred[train][mask].mean())
        band['trainingBias']=float((pred[train][mask]-yy[mask]).mean())
    training_raw=ind.matrix(ff,keys)[train]
    scales=np.array([max(.01,float(np.quantile(v[v>0],.9))) if (v>0).any() else 1. for v in training_raw.T])
    knots=np.log1p(np.array([max(.01,float(np.quantile(v,.75))) for v in training_raw.T]))/np.log1p(scales)
    assert np.max(abs(scales-m['scale']))<1e-12 and np.max(abs(knots-m['knots']))<1e-12
    assert state['bonusComponentRawGates'][0]==float(np.quantile([raw[cid]['bonus_event'] for cid,t in zip(ids,train) if t],.95))
    assert not ({r['group'] for r,t in zip(rows,train) if t}&{r['group'] for r,t in zip(rows,train) if not t})
    batch=max(abs(forward([ff[i]],m)[0][0]-pred[i]) for i in list(np.flatnonzero(~train)[:3]) or [0]);assert batch<1e-10
    m.update(inputPreprocess=dict(p2=False,state=state),publicationEligible=False,trainingScope='P10: original 610 development charts only, current training fold or full-610 refit; original 118 test excluded from every parameter and preprocessing fit; not blind confirmation',p9Specification=dict(A='A0',loss=loss,delta=.4),featureVersion='p8d-fixed-p9-refit/1')
    m['trainingInnerSpan']=np.ptp(ch[train],axis=0).tolist()
    audit=dict(**cert,finiteDifferenceMaxError=gradient_error,accountingError=account,zeroLeakage=True,foldTrainingOnly=True,batchError=float(batch),threadEnvironment={key:os.environ[key] for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS')},jsonBackend=json.BACKEND)
    return m,pred,ch,terms,ind.normalized(ind.matrix(ff,keys),m),ff,audit

def directory(variant):return OUT/'evaluation'/variant

def production(raw,rows,train):
    from arcaea.model.p8d_fit import calibrate
    m,_,_,_,_,ff,audit=baseline(raw,rows,train,'l2')
    z=ind.design(ind.matrix(ff,m['features']),m);rr=[r for r,t in zip(rows,train) if t];cm=np.array([r['community'] is not None for r in rr]);keys=m['features'];arc=np.zeros(z.shape[1]);j=keys.index('arc_fixed');arc[j+1]=.2;arc[j+len(keys)+1]=1.
    masks=[np.array([r['community'] is None and r['official']<8 for r in rr]),np.array([r['community'] is None and 8<=r['official']<9 for r in rr]),np.array([r['community'] is not None and r['community']>=11 for r in rr])]
    b=dict(z=z,train=train,rows=rr,cm=cm,arc=arc,start=np.array(m['parameters']),cmat=np.array([z[train][mask].mean(0) for mask in masks]),lower=np.array([v['lowerPredictionBound'] for v in m['endpointConstraints']]),upper=np.array([v['upperPredictionBound'] for v in m['endpointConstraints']]))
    spec=dict(loss='all',delta=.4);cal=calibrate(b,b['start'],.4);p,cert=optimize(b,spec,cal);m['parameters']=p.tolist();m['p8dSpecification']=dict(spec,calibrationGamma=cal['gamma'])
    pred,ch,terms,_=forward(ff,m);m['trainingInnerSpan']=np.ptp(ch[train],axis=0).tolist();audit.update(cert)
    return m,pred,ch,terms,ind.normalized(ind.matrix(ff,keys),m),ff,audit

def worker(variant,seed,fold):
    assert read(OUT/'state.json')['phase1'].startswith('complete'),'Finish the declared input/physics phase before fitting'
    rows=read(OUT/'phase0_baseline/rows.json');splits=read(OUT/'phase0_baseline/splits_610_3x8.json');ids=splits['ids']
    raw=read(OUT/f'raw/{variant}.json.gz')
    train=np.ones(len(rows),bool) if seed<0 else np.array(splits['assignments'][seed])!=fold
    if variant.startswith('Ref-P8D') or variant=='Original-P8D':result=production(raw,rows,train)
    else:
        from model_a import fit
        result=fit(raw,rows,train,variant)
    m,pred,ch,terms,norm,ff,audit=result
    if m['format']=='p9-potential-model/1':
        import model_runtime as runtime
        fixed=runtime.forward(raw,ids,m)
        clean_diff=float(np.max(np.abs(fixed['predictions']-pred)));assert clean_diff<1e-12
        pred,ch,terms,norm,ff=fixed['predictions'],fixed['channels'],fixed['featureContributions'],fixed['normalized'],fixed['inputs']
        audit.update(cleanMaxDiff=clean_diff)
    selected=np.ones(len(rows),bool) if seed<0 else ~train
    benchmarks={cid:dict(physicalRaw=raw[cid],modelInputs=ff[ids.index(cid)],raw=ff[ids.index(cid)],rawFieldNote='Legacy raw alias contains model inputs; physicalRaw is the original physical feature row',z=dict(zip(m['features'],norm[ids.index(cid)].tolist())),featureContributions=dict(zip(m['features'],terms[ids.index(cid)].tolist())),channels=dict(zip(GROUPS,ch[ids.index(cid)].tolist())),prediction=float(pred[ids.index(cid)])) for cid in BENCHMARKS if cid in ids}
    record=dict(seed=seed,fold=fold,model=m,audit=audit,ids=[cid for cid,t in zip(ids,selected) if t],pred=pred[selected].tolist(),channels=ch[selected].tolist(),terms=terms[selected].tolist(),normalized=norm[selected].tolist(),benchmarks=benchmarks,trainingIds=[cid for cid,t in zip(ids,train) if t])
    write(directory(variant)/('full.json.gz' if seed<0 else f'cv/{seed}-{fold}.json.gz'),record)
    print(variant,seed,fold,'PASS',audit,flush=True)
def run(variant):
    dest=directory(variant);dest.mkdir(parents=True,exist_ok=True)
    for seed in range(3):
        for fold in range(8):
            target=dest/f'cv/{seed}-{fold}.json.gz'
            if not target.exists():child([__file__,'worker',variant,'--seed',seed,'--fold',fold],dest/f'logs/{seed}-{fold}.log')
            print(variant,seed,fold,'complete',flush=True)
    if not (dest/'full.json.gz').exists():child([__file__,'worker',variant,'--seed',-1,'--fold',-1],dest/'logs/full.log')
    rows=read(OUT/'phase0_baseline/rows.json');ids=[r['id'] for r in rows];index={cid:i for i,cid in enumerate(ids)}
    splits=read(OUT/'phase0_baseline/splits_610_3x8.json');raw_cache=None
    predictions=np.zeros((3,len(rows)));channels=np.zeros((3,len(rows),10));intercepts=np.zeros((3,len(rows)));seen=np.zeros((3,len(rows)),int);audits=[];zero=np.zeros(8,int);constant=0;valzero=np.zeros(8,int);valconstant=0;support=[]
    for seed in range(3):
        for fold in range(8):
            r=read(dest/f'cv/{seed}-{fold}.json.gz')
            expected=[cid for cid,f in zip(ids,splits['assignments'][seed]) if f==fold]
            expected_train=[cid for cid,f in zip(ids,splits['assignments'][seed]) if f!=fold]
            assert r['seed']==seed and r['fold']==fold and r['ids']==expected and r['trainingIds']==expected_train
            assert len(r['ids'])==len(set(r['ids']))
            ix=[index[cid] for cid in r['ids']];predictions[seed,ix]=r['pred'];channels[seed,ix]=r['channels'];seen[seed,ix]=seen[seed,ix]+1;audits.append(r['audit'])
            intercepts[seed,ix]=r['model'].get('attributionIntercept',r['model']['parameters'][0])
            ch=np.array(r['channels']);span=r['model'].get('trainingInnerSpan')
            assert span is not None,'Each P10 fold must record its training-only channel support'
            for j in range(8):
                zero[j]+=int(span[j+2]<1e-8);valzero[j]+=int(np.ptp(ch[:,j+2])<1e-8)
            constant+=int(span[1]<1e-8);valconstant+=int(np.ptp(ch[:,1])<1e-8)
            support.append(dict(seed=seed,fold=fold,trainingInnerSpan=span,validationOuterSpan=np.ptp(ch,axis=0).tolist()))
    assert (seen==1).all()
    oof_accounting=float(abs(predictions-intercepts-channels.sum(2)).max());assert oof_accounting<1e-8
    pred=predictions.mean(0);full=read(dest/'full.json.gz')
    write(dest/'model.json',full['model'])
    write(dest/'summary.json',dict(ids=ids,pred=pred.tolist(),predictionsBySeed=predictions.tolist(),channels=channels.mean(0).tolist(),interceptByChart=intercepts.mean(0).tolist(),oofAccountingError=oof_accounting,metrics=metrics(rows,pred),perSeedMetrics=[metrics(rows,p) for p in predictions],zeroAxisFolds=dict(zip(GROUPS[2:],zero.tolist())),bonusConstantFolds=constant,validationOuterZeroAxisFolds=dict(zip(GROUPS[2:],valzero.tolist())),validationOuterBonusConstantFolds=valconstant,foldSupport=support,structuralSupportDefinition='ptp of training inner potential contributions <1e-8; never outer g-attributed channels',audits=audits,fullAudit=full['audit'],benchmarkFull=full['benchmarks'],OOFPolicy='Mean of three held-family predictions per chart; same fixed 24 splits for every variant'))
    print('COMPLETE',variant,metrics(rows,pred),flush=True)

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('action',choices=['run','worker']);p.add_argument('variant');p.add_argument('--seed',type=int);p.add_argument('--fold',type=int);a=p.parse_args()
    if a.action=='run':run(a.variant)
    else:worker(a.variant,a.seed,a.fold)
