"""Development-only continuation of a sealed independent A evaluation.

This entrypoint has no final-heldout action. It reuses the original train and
validation groups, copied B/AFF facts, and original labels without alteration.
"""
from collections import Counter,defaultdict
import copy
from arcaea.common import json_codec as json
import os
from pathlib import Path
import sys
import time
import numpy as np
from scipy.optimize import minimize,LinearConstraint,Bounds
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections,fit_model,design,matrix,predict,metric,report_metrics,target_residual,DIRECT,HAND
from arcaea.demands.local_evidence import measure_local,clip

FORMAT='independent-a-development/1'


def checkpoint(directory,stage,**extra):
    atomic_json(directory/'checkpoint.json',dict(format=FORMAT,stage=stage,updatedEpoch=time.time(),
        finalHeldoutUsed=False,freshIndependentEvaluation=False,activeChanged=False,deployed=False,**extra))


def prepare(directory,parent):
    if (directory/'contract.json').exists():raise ValueError('Development contract already exists')
    parent=parent.resolve();contract=read(parent/'contract.json');rows=[]
    for r in contract['rows']:
        if r['split']=='heldout':continue
        if r['split'] not in ('train','validation'):raise ValueError('Unexpected source partition')
        row=copy.deepcopy(r);row['frozenInput']=str((parent/r['input']).resolve());row['input']=row['frozenInput'];row['localArtifact']='local/'+r['id'].replace(':','--')+'.json.gz';rows.append(row)
    directory.mkdir(parents=True,exist_ok=True)
    atomic_json(directory/'protected-before.json',protections())
    atomic_json(directory/'contract.json',dict(format=FORMAT,parentRun=str(parent),featureVersion=contract['featureVersion'],
        formulas=contract['formulas'],rows=rows,excludedHeldoutCount=len(contract['rows'])-len(rows),
        finalPolicy='No reads of heldout chart artifacts, labels in fitting/evaluation, or final evaluation results; no new independent test claim',
        BPolicy='Reused copied selected and alternate B from the sealed parent; no reselection, solve, repair, repricing or shared database writes',
        localPolicy='Source-hit ledger, saved error/ambiguity spans, contact shape and extra-finger admission; 2s context. Risk flags are stratification only. Fatigue needs a clean full prefix.',
        predeclaredExperiments=['matched-parent','uniform-quality-weights','convex-combination','endpoint-constraints','convex-with-endpoint-constraints','local-anchor-scales'],
        endpointPolicy='Training-only mean bias bounds for official <9 strata and community >=11; no category enters inference',
        selection='Report Pareto frontier. Prefer lower community macro/worst-band error within 0.01 community overall MAE of baseline, with no worse official low-end MAE. No final feedback.'))
    atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
    checkpoint(directory,'prepared',charts=len(rows),splits=dict(Counter(r['split'] for r in rows)))
    print(f'Development input: {len(rows)} charts; final heldout excluded')


def localize(directory,limit=0):
    contract=read(directory/'contract.json');done=0
    for row in contract['rows']:
        if row['split'] not in ('train','validation'):raise ValueError('Heldout row is forbidden in development')
        target=directory/row['localArtifact']
        if target.exists():continue
        guard_resources();folder=Path(row['frozenInput']);source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz');base=read(folder/'features.json.gz')['primary']
        result=measure_local(source,plan,base,contract['formulas']);write_gz(target,result);done+=1
        if done%25==0:
            print(f'Local fixed-replay evidence: {done} new charts; {row["id"]}',flush=True)
            checkpoint(directory,'localizing',newlyCompleted=done,lastChart=row['id'])
        if limit and done>=limit:break
    completed=sum((directory/r['localArtifact']).exists() for r in contract['rows'])
    checkpoint(directory,'localized' if completed==len(contract['rows']) else 'localizing',completed=completed,total=len(contract['rows']))
    print(f'Local evidence rows: {completed}/{len(contract["rows"])}')


def local_calibration(directory):
    contract=read(directory/'contract.json');rows={r['id']:r for r in contract['rows']};parent=Path(contract['parentRun']);human=read(parent/'inputs/development-annotations.json');cache={}
    tasks={r['id']:r for r in human['annotation_tasks']};aspects={r['id']:r for r in human['aspect_tasks']};pairs=[];anchors=[];references=defaultdict(list)
    def get(part,axis):
        row=rows.get(part.get('chartId'))
        if row is None:return dict(value=None,reason='outside-development-partitions')
        if axis not in HAND:return dict(value=None,reason='direct-axis-unchanged')
        if row['id'] not in cache:cache[row['id']]=read(directory/row['localArtifact'])
        return clip(cache[row['id']],part,axis,contract['formulas'])
    for answer in human['aspect_answers']:
        task=aspects[answer['task_id']];p=json.loads(task['payload']);a=json.loads(answer['payload']);axis=p.get('axis')
        if task['role']!='anchor' or axis not in HAND or 'rating' not in a:continue
        measured=get(p['left'],axis);row=rows.get(p['left'].get('chartId'));accepted=a['rating']>=4
        entry=dict(task=task['id'],axis=axis,level=p.get('anchorLevel'),accepted=accepted,suitability=a['rating'],measurement=measured,split=row['split'] if row else 'excluded')
        anchors.append(entry)
        if accepted and row and row['split']=='train' and measured['value'] is not None and measured['value']>0 and entry['level'] in ('medium','high'):
            references[axis].append(measured['value']*(2 if entry['level']=='medium' else 1))
    answers=[(a,tasks[a['task_id']]) for a in human['annotations']]
    answers += [(a,aspects[a['task_id']]) for a in human['aspect_answers'] if 'answer' in json.loads(a['payload'])]
    for answer,task in answers:
        p=json.loads(task['payload']);a=json.loads(answer['payload']);axis=p.get('axis');choice=a.get('answer')
        if axis not in HAND or 'right' not in p or choice not in ('left','right','tie','equal'):continue
        left=get(p['left'],axis);right=get(p['right'],axis);agreement=None
        if left['value'] is not None and right['value'] is not None:
            l,r=left['value'],right['value'];tolerance=.05*max(1,abs(l),abs(r));agreement=abs(l-r)<=tolerance if choice in ('tie','equal') else l>r+tolerance if choice=='left' else r>l+tolerance
        pairs.append(dict(task=task['id'],axis=axis,answer=choice,left=left,right=right,agreement=agreement))
    populations={}
    for key in HAND:
        populations[key]=dict(chartsWithAnySupport=0,chartsWithFullSupport=0,officialBands={},supportedSeconds=0.,totalSeconds=0.)
    band_counts={k:Counter() for k in HAND}
    for row in contract['rows']:
        local=read(directory/row['localArtifact'])
        for axis,summary in local['summary'].items():
            p=populations[axis];p['supportedSeconds']+=summary['observedSeconds'];p['totalSeconds']+=summary['totalSeconds'];p['chartsWithFullSupport']+=summary['wholeChartObserved']
            if summary['observedSeconds']>0:p['chartsWithAnySupport']+=1;band_counts[axis][str(int(row['official']))]+=1
    for k in HAND:populations[k]['officialBands']=dict(band_counts[k])
    result=dict(format=FORMAT,scope='Developer calibration only; local fixed-path support is not human-optimal or globally explained execution',anchors=anchors,pairs=pairs,
        references={k:float(np.median(v)) for k,v in references.items() if v},populations=populations,
        byAxis={k:dict(total=sum(p['axis']==k for p in pairs),measured=sum(p['axis']==k and p['agreement'] is not None for p in pairs),agreement=sum(p['axis']==k and p['agreement'] is True for p in pairs)) for k in HAND},
        finalHeldoutUsed=False,independentValidation=False)
    atomic_json(directory/'local-calibration.json',result);print('Local developer calibration: '+str(result['byAxis']));return result


def fit_balanced(features,rows,train,keys,reference,*,kind='spline',quality_weighted=True,endpoint_bound=None,**fit_options):
    # Preprocessing is reused from the tested training-only implementation.
    fit_rows=copy.deepcopy(rows)
    if not quality_weighted:
        for r in fit_rows:r['quality']['executionWeight']=1.
    base=fit_model(features,fit_rows,train,keys,.1,.05,kind=kind,anchor_references=reference,**fit_options)
    base.update(qualityWeighted=quality_weighted,endpointBound=endpoint_bound)
    if endpoint_bound is None:return base
    z=design(matrix(features,keys),base);target=np.asarray([r['community'] if r['community'] is not None else r['official'] for r in rows])
    weight=np.asarray([(1. if r['community'] is not None else .05)*r['quality']['executionWeight'] for r in fit_rows])*train;weight/=weight.sum()
    ridge=np.ones(z.shape[1])*.1/train.sum();ridge[0]=0
    def objective(p):
        error=target_residual(z@p,rows,base.get('officialIntervalLoss',False));return float(np.sum(weight*error**2)+np.sum(ridge*p**2))
    def jac(p):return 2*z.T@(weight*target_residual(z@p,rows,base.get('officialIntervalLoss',False)))+2*ridge*p
    constraints=[];bands=[]
    for label,mask in [('official-7',np.asarray([r['official']<8 and r['community'] is None for r in rows])),
                       ('official-8',np.asarray([8<=r['official']<9 and r['community'] is None for r in rows])),
                       ('community-high',np.asarray([r['community'] is not None and r['community']>=11 for r in rows]))]:
        use=train&mask
        if use.sum()<3:continue
        c=z[use].mean(0);y=float(target[use].mean());constraints.append((c,y));bands.append(dict(label=label,n=int(use.sum()),tolerance=endpoint_bound))
    if not constraints:raise ValueError('No training support for declared endpoint constraints')
    c=np.asarray([v[0] for v in constraints]);y=np.asarray([v[1] for v in constraints])
    lower=y-endpoint_bound;upper=y+endpoint_bound
    for i,band in enumerate(bands):
        if base.get('officialIntervalLoss') and band['label']=='official-7':
            lower[i]=7.-endpoint_bound;upper[i]=8.+endpoint_bound;band['targetInterval']=[7.,8.]
        band.update(lowerPredictionBound=float(lower[i]),upperPredictionBound=float(upper[i]))
    result=minimize(objective,np.asarray(base['parameters']),jac=jac,method='SLSQP',bounds=Bounds(np.r_[-np.inf,np.zeros(z.shape[1]-1)],np.full(z.shape[1],np.inf)),
        constraints=[LinearConstraint(c,lower,upper)],options=dict(maxiter=1000,ftol=1e-12))
    violation=float(max(np.maximum(0,lower-c@result.x).max(),np.maximum(0,c@result.x-upper).max()))
    if not result.success or violation>1e-7:raise ValueError('Constrained endpoint fit failed: '+str(result.message)+', violation='+str(violation))
    for b,bias in zip(bands,c@result.x-y):b['trainingBias']=float(bias)
    base.update(parameters=result.x.tolist(),endpointConstraints=bands,fitOptimality=None,fitIterations=int(result.nit),constraintViolation=violation)
    return base


def dataset(directory):
    contract=read(directory/'contract.json');features=[];alternate=[];meta=[]
    for r in contract['rows']:
        if r['split'] not in ('train','validation'):raise ValueError('A development dataset cannot contain final-heldout rows')
        data=read(Path(r['frozenInput'])/'features.json.gz');f=data['primary'];features.append(f['features']);alternate.append(data['alternate']['features'])
        meta.append(dict(necessaryMulti=f['necessaryMulti'],presentationUnsupported=bool(f['presentation']['unsupportedPresentation']),
            reading=f['features']['reading'],density=f['features']['density'],seconds=f['seconds'],
            sparseMulti=f['necessaryMulti'] and f['multiCertificateCount']/max(1,f['seconds'])<=.05,
            arcMotion=f['features']['trajectory']>.5,longControl=f['features']['occupation']>.75,
            fastHand=f['features']['burst'] is not None and f['features']['burst']>0,
            crossing=f['features']['coordination'] is not None and f['features']['coordination']>.05))
    return contract,features,alternate,meta


def bootstrap(directory,features,rows,train,val,keys,selected,replicates):
    p=predict(features,selected)
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261127);weights=[];contributions=[];rankings=[];failed=[]
    from scipy.stats import spearmanr
    for rep in range(replicates):
        if rep%25==0:guard_resources()
        counts=Counter(rng.choice(groups,len(groups),replace=True));rr=[];ff=[]
        for r,f,u in zip(rows,features,train):
            if u:
                for _ in range(counts[r['group']]):rr.append(r);ff.append(f)
        try:
            b=fit_balanced(ff,rr,np.ones(len(rr),bool),keys,selected['anchorReferences'],kind=selected['method'],quality_weighted=selected['qualityWeighted'],endpoint_bound=selected['endpointBound'])
            q=predict(features,b);weights.append(b['parameters']);contributions.append((design(matrix(features,keys),b)*np.asarray(b['parameters']))[val].mean(0));rankings.append(float(spearmanr(p[val],q[val]).statistic))
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    stability=dict(requested=replicates,completed=len(weights),failed=failed,parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist() if weights else None,
        meanContributionQuantiles=np.quantile(contributions,[.05,.5,.95],axis=0).tolist() if contributions else None,rankingSpearmanQuantiles=np.quantile(rankings,[.05,.5,.95]).tolist() if rankings else None,
        scope='Training-family resampling, refit training preprocessing and constraints; fixed developer anchor units; predictions ranked on validation only')

    if contributions:
        grouped=np.asarray(contributions)[:,1:1+len(keys)].copy()
        base=(design(matrix(features,keys),selected)*np.asarray(selected['parameters']))[val].mean(0)[1:1+len(keys)].copy()
        if selected['method'] in ('spline','convex-spline'):
            grouped+=np.asarray(contributions)[:,1+len(keys):]
            base+=(design(matrix(features,keys),selected)*np.asarray(selected['parameters']))[val].mean(0)[1+len(keys):]
        order=[float(spearmanr(base,v).statistic) if np.ptp(v)>0 else 0. for v in grouped]
        stability['axisContributionOrderSpearmanQuantiles']=np.quantile(order,[.05,.5,.95]).tolist()
        stability['largestAxisFrequency']={k:float(np.mean(np.argmax(grouped,axis=1)==i)) for i,k in enumerate(keys)}
    np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),meanContributions=np.asarray(contributions),rankingSpearman=np.asarray(rankings))
    return stability


def fit_experiments(directory,replicates=200):
    guard_resources();contract,features,alternate,meta=dataset(directory);rows=contract['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train;keys=list(DIRECT+HAND)
    original=read(directory/'parent-model.json')['anchorReferences'];calibration=read(directory/'local-calibration.json');local=dict(original,**calibration['references'])
    settings=[dict(name='matched-parent',kind='spline',quality_weighted=True,endpoint_bound=None,reference='original',parent=None),
        dict(name='uniform-quality',kind='spline',quality_weighted=False,endpoint_bound=None,reference='original',parent='matched-parent'),
        dict(name='convex',kind='convex-spline',quality_weighted=True,endpoint_bound=None,reference='original',parent='matched-parent'),
        dict(name='endpoint-0.1',kind='spline',quality_weighted=True,endpoint_bound=.1,reference='original',parent='matched-parent'),
        dict(name='convex-endpoint-0.1',kind='convex-spline',quality_weighted=True,endpoint_bound=.1,reference='original',parent='convex'),
        dict(name='local-anchors',kind='spline',quality_weighted=True,endpoint_bound=None,reference='local',parent='matched-parent'),
        dict(name='endpoint-0.2',kind='spline',quality_weighted=True,endpoint_bound=.2,reference='original',parent='endpoint-0.1'),
        dict(name='local-anchors-endpoint',kind='spline',quality_weighted=True,endpoint_bound=.1,reference='local',parent='local-anchors'),
        dict(name='uniform-quality-endpoint',kind='spline',quality_weighted=False,endpoint_bound=.1,reference='original',parent='uniform-quality'),
        dict(name='local-anchors-convex-endpoint',kind='convex-spline',quality_weighted=True,endpoint_bound=.1,reference='local',parent='convex-endpoint-0.1')]
    atomic_json(directory/'fit-protocol.json',dict(settings=settings,keys=keys,replicates=replicates,trainingOnlyPreprocessing=True,
        selection=contract['selection'],trainingTarget='Community primary, original official auxiliary where missing; constants never predictors',finalHeldoutUsed=False))
    experiments=[];models={};predictions={}
    for s in settings:
        guard_resources();reference=original if s['reference']=='original' else local
        try:
            bundle=fit_balanced(features,rows,train,keys,reference,kind=s['kind'],quality_weighted=s['quality_weighted'],endpoint_bound=s['endpoint_bound'])
            bundle.update(modelVersion=directory.name+'-'+s['name'],featureVersion=contract['featureVersion'],formulas=contract['formulas'],inputContract='contract.json',
                annotationUse='Existing developer calibration only; no independent validation',trainingTarget='Community primary; official auxiliary',freshIndependentEvaluation=False)
            p=predict(features,bundle);models[s['name']]=bundle;predictions[s['name']]=p
            m=report_metrics(rows,p,val,meta);experiment=dict(**s,status='fitted',training=report_metrics(rows,p,train,meta),validation=m,parameters=bundle['parameters'],constraints=bundle.get('endpointConstraints'))
            atomic_json(directory/'models'/(s['name']+'.json'),bundle)
            print(f'{s["name"]}: community MAE={m["community"]["overall"]["mae"]:.4f}; macro={m["community"]["macroMAE"]:.4f}; official low={m["official"]["low"]["mae"]:.4f}',flush=True)
        except ValueError as error:experiment=dict(**s,status='rejected-fit',reason=str(error));print(s['name']+': '+str(error),flush=True)
        experiments.append(experiment);atomic_json(directory/'experiments.json',experiments)
    successful=[e for e in experiments if e['status']=='fitted'];baseline=next(e for e in successful if e['name']=='matched-parent')['validation']
    def point(e):
        m=e['validation'];return [m['community']['overall']['mae'],m['community']['macroMAE'],m['community']['worstBandMAE'],m['official']['low']['mae']]
    pareto=[e['name'] for e in successful if not any(all(a<=b+1e-10 for a,b in zip(point(o),point(e))) and any(a<b-1e-10 for a,b in zip(point(o),point(e))) for o in successful)]
    eligible=[e for e in successful if e['name']!='matched-parent' and e['validation']['community']['overall']['mae']<=baseline['community']['overall']['mae']+.01 and
        e['validation']['community']['macroMAE']<baseline['community']['macroMAE'] and e['validation']['community']['worstBandMAE']<=baseline['community']['worstBandMAE'] and e['validation']['official']['low']['mae']<=baseline['official']['low']['mae']]
    name=min(eligible,key=lambda e:(e['validation']['community']['macroMAE'],e['validation']['community']['overall']['mae'],e['name']))['name'] if eligible else 'matched-parent'
    selected=models[name];p=predictions[name];atomic_json(directory/'candidate.json',selected)
    result=dict(format=FORMAT,selected=name,developmentCriteriaPassed=bool(eligible),pareto=pareto,experiments=experiments,refittedAblations=[],
        finalHeldoutUsed=False,freshIndependentEvaluation=False,publicationEligible=False)
    for key in keys:
        try:
            b=fit_balanced(features,rows,train,[k for k in keys if k!=key],selected['anchorReferences'],kind=selected['method'],quality_weighted=selected['qualityWeighted'],endpoint_bound=selected['endpointBound'])
            q=predict(features,b);m=report_metrics(rows,q,val,meta)
            result['refittedAblations'].append(dict(omitted=key,status='fitted',validation=m,parameters=b['parameters'],deltaCommunityMAE=m['community']['overall']['mae']-next(e for e in successful if e['name']==name)['validation']['community']['overall']['mae']))
        except ValueError as error:result['refittedAblations'].append(dict(omitted=key,status='infeasible-under-same-constraints',reason=str(error)))
    alt=predict(alternate,selected);delta=alt-p
    result['snapshotSensitivity']=dict(meanAbsolutePredictionChange=float(np.mean(abs(delta))),p95AbsolutePredictionChange=float(np.quantile(abs(delta),.95)),maximumAbsolutePredictionChange=float(max(abs(delta))),
        validation=report_metrics(rows,alt,val,meta),policy='Predeclared frozen alternative B, same A parameters and preprocessing; no selection by A error')
    result['stability']=bootstrap(directory,features,rows,train,val,keys,selected,replicates)
    atomic_json(directory/'predictions.json',[dict(id=r['id'],group=r['group'],split=r['split'],community=r['community'],official=r['official'],estimate=float(p[i]),alternateEstimate=float(alt[i]),features=features[i],
        quality=r['quality'],inputArtifact=r['primaryArtifact']) for i,r in enumerate(rows)])
    after=protections();atomic_json(directory/'protected-after.json',after);result['protectedStateUnchanged']=after==read(directory/'protected-before.json')
    atomic_json(directory/'development.json',result);checkpoint(directory,'fitted-development-only',selected=name,developmentCriteriaPassed=bool(eligible),protectedStateUnchanged=result['protectedStateUnchanged'])
    print(f'Development candidate: {name}; endpoint criteria: {bool(eligible)}; no final-heldout evaluation')


def aim_audit(directory):
    from arcaea.demands.aim_witness import witnesses,clip_value,SPEC
    contract=read(directory/'contract.json');rows={r['id']:r for r in contract['rows']};human=read(Path(contract['parentRun'])/'inputs/development-annotations.json');cache={};tasks={t['id']:t for t in human['annotation_tasks']};aspect={t['id']:t for t in human['aspect_tasks']};modes=('baseline','region-bits','geometry','consumptionTime')
    def get(part,mode):
        row=rows.get(part.get('chartId'))
        if row is None:return dict(value=None,reason='outside-development-partitions')
        if row['id'] not in cache:
            folder=Path(row['frozenInput']);local=read(directory/row['localArtifact']);w=witnesses(read(folder/'source.json.gz'),read(folder/'execution.json.gz'),local)
            write_gz(directory/'aim-witness'/(row['id'].replace(':','--')+'.json.gz'),w);cache[row['id']]=(local,w)
        local,w=cache[row['id']];return clip_value(local,w,part,mode,contract['formulas'])
    pairs=[];anchors=[]
    for answer in human['annotations']:
        task=tasks[answer['task_id']];p=json.loads(task['payload']);a=json.loads(answer['payload'])
        if p.get('axis')!='aim' or a.get('answer') not in ('left','right','tie','equal'):continue
        variants={}
        for mode in modes:
            l=get(p['left'],mode);r=get(p['right'],mode);agreement=None
            if l['value'] is not None and r['value'] is not None:
                x,y=l['value'],r['value'];tol=.05*max(1,abs(x),abs(y));agreement=abs(x-y)<=tol if a['answer'] in ('tie','equal') else x>y+tol if a['answer']=='left' else y>x+tol
            variants[mode]=dict(left=l,right=r,agreement=agreement)
        pairs.append(dict(task=task['id'],answer=a['answer'],variants=variants))
    for answer in human['aspect_answers']:
        task=aspect[answer['task_id']];p=json.loads(task['payload']);a=json.loads(answer['payload'])
        if p.get('axis')!='aim' or task['role']!='anchor' or 'rating' not in a:continue
        row=rows.get(p['left'].get('chartId'));anchors.append(dict(task=task['id'],accepted=a['rating']>=4,level=p.get('anchorLevel'),split=row['split'] if row else 'excluded',variants={m:get(p['left'],m) for m in modes}))
    common=[p for p in pairs if all(p['variants'][m]['agreement'] is not None for m in modes)]
    summary={m:dict(total=len(pairs),measured=sum(p['variants'][m]['agreement'] is not None for p in pairs),agreement=sum(p['variants'][m]['agreement'] is True for p in pairs),commonMeasured=len(common),commonAgreement=sum(p['variants'][m]['agreement'] is True for p in common)) for m in modes}
    result=dict(format=FORMAT,pairs=pairs,anchors=anchors,summary=summary,parameters=SPEC,
        factors=[dict(parent='baseline',candidate='region-bits',change='Actual Source target region, required travel to that region, directional width'),dict(parent='region-bits',candidate='geometry',change='Separate locomotion cost from directional precision'),dict(parent='geometry',candidate='consumptionTime',change='Time to first consumed Source judgment instead of proposed contact down')],
        acceptance='Exploratory developer calibration. No variant enters the total model from this audit. Consumption-time variant also needs a matching Arc-entry/control boundary audit.',
        finalHeldoutUsed=False,independentValidation=False,chartSpecificRules=False)
    atomic_json(directory/'aim-formula-audit.json',result);print('Aim formula developer audit: '+str(summary))


def trace_audit(directory):
    contract=read(directory/'contract.json');ledger=[]
    for row in contract['rows']:
        if row['split'] not in ('train','validation'):raise ValueError('Heldout is excluded from this audit')
        guard_resources();plan=read(Path(row['frozenInput'])/'execution.json.gz');local=read(directory/row['localArtifact']);contacts={c['id']:c for c in plan['contacts']};origin=plan.get('timeOriginMs',0)
        bad=[h['judgment'] for h in plan['report']['judgmentHits'] if h['contact'] not in contacts or not contacts[h['contact']]['startMs']-1e-7<=h['timeMs']<=contacts[h['contact']]['endMs']+1e-7]
        if bad:raise ValueError('Local cache needs regeneration because saved hit/contact times disagree: '+row['id'])
        ends=np.asarray([e['endMs']-origin for e in local['evidence']]);by_frame=defaultdict(list)
        for h in plan['report']['judgmentHits']:by_frame[int(np.clip(np.searchsorted(ends,h['timeMs'],side='right'),0,len(ends)-1))].append(h)
        for i,e in enumerate(local['evidence']):
            a,b=e['startMs']-origin,e['endMs']-origin;e['contactIds']=sorted(set(e['contactIds'])|{c['id'] for c in plan['contacts'] if c['startMs']<b and c['endMs']>a})
            e['sourceIds']=sorted({h['source'] for h in by_frame[i]});e['judgmentIds']=[h['judgment'] for h in by_frame[i]]
        contact_sources=defaultdict(set)
        for h in plan['report']['judgmentHits']:contact_sources[h['contact']].add(h['source'])
        local['contactSources']={k:sorted(v) for k,v in contact_sources.items()};local['traceEnriched']=True
        write_gz(directory/row['localArtifact'],local);ledger.append(dict(id=row['id'],hitContactTimesConsistent=True,segments=len(local['evidence'])))
    atomic_json(directory/'trace-audit.json',dict(charts=ledger,finalHeldoutUsed=False,physicalNumbersChanged=False))
    print('Local source/contact/segment trace audited for '+str(len(ledger))+' development charts')


def coverage(directory):
    contract=read(directory/'contract.json');groups={}
    for row in contract['rows']:
        if row['split'] not in ('train','validation'):raise ValueError('Heldout is excluded from coverage diagnostics')
        guard_resources();base=read(Path(row['frozenInput'])/'features.json.gz')['primary'];local=read(directory/row['localArtifact'])
        if len(base['evidence'])!=len(local['evidence']):raise ValueError('Unaligned local and AFF evidence')
        for a,b in zip(base['evidence'],local['evidence']):
            if a['startMs']!=b['startMs'] or a['endMs']!=b['endMs']:raise ValueError('Unaligned AFF times')
            dt=(a['endMs']-a['startMs'])/1000;v=a['values'];density='density-'+('<4' if v['density']<4 else '4-8' if v['density']<8 else '8-12' if v['density']<12 else '>=12')
            tags=['all','official-'+str(int(row['official'])),density]
            if v['trajectory']>=3:tags.append('arc-trajectory>=3')
            if v['reading']>.25:tags.append('reading>.25')
            if v['multi_required']>0:tags.append('certified-multi')
            for tag in tags:
                g=groups.setdefault(tag,dict(seconds=0.,knownSeconds={k:0. for k in HAND}));g['seconds']+=dt
                for k in HAND:
                    if b['values'][k] is not None:g['knownSeconds'][k]+=dt
    for g in groups.values():g['knownFraction']={k:v/g['seconds'] if g['seconds'] else None for k,v in g['knownSeconds'].items()}
    atomic_json(directory/'local-coverage.json',dict(groups=groups,finalHeldoutUsed=False,
        semantics='Time-weighted support by original label bands and AFF-only local demand strata; strata never change B choice or model features',
        thresholds=dict(density=[4,8,12],trajectory=3,reading=.25)))
    print('Local support coverage by level and AFF demand: '+str(directory/'local-coverage.json'))


def parser(parent):
    p=parent.add_parser('a-refine',help='Continue A development using original training/validation only; no final-heldout evaluation action.')
    p.add_argument('action',choices=('prepare','localize','calibrate','aim-audit','coordination-audit','dependency-audit','dependency-fit','dependency-report','memory-audit','memory-fit','memory-report','arc-reference-audit','role-context-audit','role-context-fit','role-context-report','joint-prepare','joint-fit','joint-report','multi-evidence-audit','multi-evidence-fit','multi-evidence-report','multi-geometry-audit','multi-geometry-fit','multi-geometry-report','residual-geometry-prepare','residual-geometry-fit','residual-geometry-report','burst-audit','burst-fit','burst-report','endurance-audit','endurance-fit','endurance-report','entry-audit','entry-preferred','entry-fit','entry-report','trace-audit','coverage','fit','resample','report','status'))
    p.add_argument('--directory',required=True,type=Path);p.add_argument('--parent',type=Path,help='Frozen parent study for preparation, or preceding development directory for a formula audit.')
    p.add_argument('--limit',type=int,default=0,help='Maximum pending local-evidence charts; zero means all.')
    p.add_argument('--replicates',type=int,default=200,help='Training-family bootstrap replicates, serial CPU only.')
    p.add_argument('--endurance-parent',type=Path,help='Explicit preceding frozen endurance study for the entry/control zero-support control.')


def main(args):
    directory=args.directory.resolve();directory.mkdir(parents=True,exist_ok=True)
    atomic_json(directory/'process.json',dict(pid=os.getpid(),pgid=os.getpgid(0),command=sys.argv,startedEpoch=time.time()))
    if args.action=='prepare':
        if args.parent is None:raise ValueError('Preparation requires --parent')
        prepare(directory,args.parent)
    elif args.action=='localize':localize(directory,args.limit)
    elif args.action=='calibrate':local_calibration(directory)
    elif args.action=='aim-audit':aim_audit(directory)
    elif args.action=='coordination-audit':
        from arcaea.model.coordination_study import audit
        audit(directory,args.parent)
    elif args.action=='dependency-audit':
        from arcaea.model.coordination_dependency_study import audit
        audit(directory,args.parent,args.limit)
    elif args.action=='dependency-fit':
        from arcaea.model.coordination_dependency_study import fit
        fit(directory,args.replicates)
    elif args.action=='dependency-report':
        from arcaea.model.coordination_dependency_study import render
        render(directory)
    elif args.action=='memory-audit':
        from arcaea.model.coordination_memory_study import audit
        audit(directory,args.parent,args.limit)
    elif args.action=='memory-fit':
        from arcaea.model.coordination_memory_study import fit
        fit(directory,args.replicates)
    elif args.action=='memory-report':
        from arcaea.model.coordination_memory_study import render
        render(directory)
    elif args.action=='arc-reference-audit':
        from arcaea.model.arc_reference_study import audit
        audit(directory,args.parent,args.limit)
    elif args.action=='role-context-audit':
        from arcaea.model.arc_role_context_study import audit
        audit(directory,args.parent,args.limit)
    elif args.action=='role-context-fit':
        from arcaea.model.arc_role_context_study import fit
        fit(directory,args.replicates)
    elif args.action=='role-context-report':
        from arcaea.model.arc_role_context_study import render
        render(directory)
    elif args.action=='joint-prepare':
        from arcaea.model.joint_combination_study import prepare
        prepare(directory,args.parent)
    elif args.action=='joint-fit':
        from arcaea.model.joint_combination_study import fit
        fit(directory,args.replicates)
    elif args.action=='joint-report':
        from arcaea.model.joint_combination_study import render
        render(directory)
    elif args.action=='multi-evidence-audit':
        from arcaea.model.multi_evidence_study import audit
        audit(directory,args.parent,args.limit)
    elif args.action=='multi-evidence-fit':
        from arcaea.model.multi_evidence_study import fit
        fit(directory,args.replicates)
    elif args.action=='multi-evidence-report':
        from arcaea.model.multi_evidence_study import render
        render(directory)
    elif args.action=='multi-geometry-audit':
        from arcaea.model.multi_geometry_study import audit
        audit(directory,args.parent,args.limit)
    elif args.action=='multi-geometry-fit':
        from arcaea.model.multi_geometry_study import fit
        fit(directory,args.replicates)
    elif args.action=='multi-geometry-report':
        from arcaea.model.multi_geometry_study import render
        render(directory)
    elif args.action=='residual-geometry-prepare':
        from arcaea.model.residual_geometry_study import prepare
        prepare(directory,args.parent)
    elif args.action=='residual-geometry-fit':
        from arcaea.model.residual_geometry_study import fit
        fit(directory,args.replicates)
    elif args.action=='residual-geometry-report':
        from arcaea.model.residual_geometry_study import render
        render(directory)
    elif args.action=='burst-audit':
        from arcaea.model.burst_study import audit
        audit(directory,args.parent)
    elif args.action=='burst-fit':
        from arcaea.model.burst_study import fit
        fit(directory,args.replicates)
    elif args.action=='burst-report':
        from arcaea.model.burst_study import render
        render(directory)
    elif args.action=='endurance-audit':
        from arcaea.model.endurance_study import audit
        audit(directory,args.parent,args.limit)
    elif args.action=='endurance-fit':
        from arcaea.model.endurance_study import fit
        fit(directory,args.replicates)
    elif args.action=='endurance-report':
        from arcaea.model.endurance_study import render
        render(directory)
    elif args.action=='entry-audit':
        from arcaea.model.entry_control_study import audit
        audit(directory,args.parent,args.limit)
    elif args.action=='entry-preferred':
        from arcaea.model.entry_control_study import augment_preferred
        augment_preferred(directory,args.limit)
    elif args.action=='entry-fit':
        from arcaea.model.entry_control_study import fit
        fit(directory,args.endurance_parent,args.replicates)
    elif args.action=='entry-report':
        from arcaea.model.entry_control_study import render
        render(directory)
    elif args.action=='trace-audit':trace_audit(directory)
    elif args.action=='coverage':coverage(directory)
    elif args.action=='fit':fit_experiments(directory,args.replicates)
    elif args.action=='resample':
        contract,features,alternate,meta=dataset(directory);rows=contract['rows'];train=np.asarray([r['split']=='train' for r in rows]);bundle=read(directory/'candidate.json');result=read(directory/'development.json')
        result['stability']=bootstrap(directory,features,rows,train,~train,bundle['features'],bundle,args.replicates)
        atomic_json(directory/'development.json',result);print('Training-family resampling updated; candidate selection unchanged')
    elif args.action=='report':
        from arcaea.model.independent_refine_report import render
        render(directory)
    elif args.action=='status':print(json.dumps(read(directory/'checkpoint.json'),indent=2))
    else:raise ValueError('This development action is not implemented yet')
    return 0
