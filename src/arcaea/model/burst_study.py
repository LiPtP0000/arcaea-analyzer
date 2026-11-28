"""Controlled burst reconstruction, using frozen development inputs only."""
from pathlib import Path
from collections import Counter
import copy
import json
import time
import numpy as np
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections,DIRECT,HAND,design,matrix,predict,report_metrics
from arcaea.demands.burst_witness import VERSION,PARAMETERS,VARIANTS,measure
from arcaea.demands.local_evidence import clip

PRIMARY=VARIANTS[-1]


def audit(directory,parent):
    if parent is None:raise ValueError('Burst audit requires --parent development directory')
    if (directory/'contract.json').exists():raise ValueError('Burst study already exists; choose a new directory')
    parent=parent.resolve();contract=read(parent/'contract.json');rows=contract['rows']
    if any(r['split'] not in ('train','validation') for r in rows):raise ValueError('Final-heldout rows forbidden')
    atomic_json(directory/'protected-before.json',protections())
    atomic_json(directory/'protocol.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,
        factors=[dict(name=VARIANTS[0],parent='legacy-window-2s',changed='Local supported cadence replaces backward two-second contact count'),
                 dict(name=VARIANTS[1],parent=VARIANTS[0],changed='Opportunity upper tail replaces time upper tail'),
                 dict(name=VARIANTS[2],parent=VARIANTS[1],changed='Only required fresh tap/sky press provenance'),
                 dict(name=VARIANTS[3],parent=VARIANTS[2],changed='Same-hand simultaneous packet counted once; extra-finger load belongs to multi')],
        formulaSelection='Primary fixed by required-press semantics, not total-score errors. Other variants are diagnostics; no formula parameters selected by difficulty labels.',
        modelComparison='Fixed non-burst base across all formula variants; learn a common positive gain, offset and two nonnegative burst spline terms. Original community-primary loss and training endpoint bounds.',
        scoreAcceptance='Primary must improve community validation MAE versus matched legacy-formula stage, with no worse community macro or worst-band MAE and official low-end MAE. Also report comparison with untouched preceding candidate. No final-heldout feedback.',
        finalHeldoutUsed=False,independentValidation=False,BSelectedAgain=False))
    new=copy.deepcopy(contract);new['parentDevelopment']=str(parent);new['burstMethod']=VERSION;new['burstParameters']=PARAMETERS
    for r in new['rows']:
        r['localArtifact']=str((parent/r['localArtifact']).resolve());r['burstArtifact']='burst/'+r['id'].replace(':','--')+'.json.gz'
    atomic_json(directory/'contract.json',new);atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
    human=read(Path(contract['parentRun'])/'inputs/development-annotations.json');tasks={r['id']:r for r in human['annotation_tasks']};aspects={r['id']:r for r in human['aspect_tasks']}
    pairs=[];anchors=[]
    for answer,task in [(a,tasks[a['task_id']]) for a in human['annotations']]+[(a,aspects[a['task_id']]) for a in human['aspect_answers']]:
        payload=json.loads(task['payload']);a=json.loads(answer['payload'])
        if payload.get('axis')!='burst':continue
        if 'right' in payload and a.get('answer') in ('left','right','tie','equal'):pairs.append(dict(task=task['id'],answer=a['answer'],left=payload['left'],right=payload['right']))
        elif task['role']=='anchor' and 'rating' in a:anchors.append(dict(task=task['id'],part=payload['left'],level=payload.get('anchorLevel'),suitability=a['rating']))
    needed={p[side].get('chartId') for p in pairs for side in ('left','right')}|{a['part'].get('chartId') for a in anchors};clips={};summaries=[]
    started=time.time()
    for index,row in enumerate(new['rows']):
        guard_resources();folder=Path(row['frozenInput']);source=read(folder/'source.json.gz');saved=read(folder/'features.json.gz');local=read(Path(row['localArtifact']));plan=read(folder/'execution.json.gz')
        variants={};partial={};details={}
        for variant in VARIANTS:
            m=measure(source,plan,local,variant,PARAMETERS,contract['formulas']);partial[variant]=m['whole'];variants[variant]=m['whole']['value'] if saved['primary']['quality']['usable'] else None
            details[variant]=dict(events=m['events'],aggregate=m['aggregate'])
            if variant==PRIMARY:primary={k:v for k,v in m.items() if k!='aggregate'}
        alternate={v:None for v in VARIANTS}
        if saved['alternate']['quality']['usable']:
            altplan=read(folder/'alternate.json.gz');altlocal=dict(evidence=saved['alternate']['evidence'])
            for variant in VARIANTS:alternate[variant]=measure(source,altplan,altlocal,variant,PARAMETERS,contract['formulas'])['whole']['value']
        write_gz(directory/row['burstArtifact'],dict(version=VERSION,primary=primary,features=variants,alternate=alternate,
            frozenInput=row['frozenInput'],legacy=saved['primary']['features']['burst'],quality=saved['primary']['quality'],
            wholeFeaturePolicy='Only globally usable frozen replay and complete required-press provenance; partial summaries never fill missing chart features'))
        summaries.append(dict(id=row['id'],split=row['split'],officialBand=int(row['official']),quality=row['quality']['tier'],legacy=saved['primary']['features']['burst'],features=variants,
            opportunities=len(primary['events']),missingPressProvenance=len(primary['missingPressProvenance']),knownSeconds=sum((e['endMs']-e['startMs'])/1000 for e,k in zip(local['evidence'],primary['known']) if k)))
        if row['id'] in needed:clips[row['id']]=(local,details,row['split'])
        if (index+1)%100==0:print(f'Burst reconstruction: {index+1}/{len(rows)} charts',flush=True)
    def get(part,variant):
        data=clips.get(part.get('chartId'))
        if data is None:return dict(value=None,reason='outside-development-partitions')
        if variant=='legacy':return clip(data[0],part,'burst',contract['formulas'])
        return data[1][variant]['aggregate'](part.get('focusStartMs',part.get('startMs',0.)),part.get('focusEndMs',part.get('endMs',float('inf'))))
    for p in pairs:
        p['measurements']={}
        for variant in ('legacy',)+VARIANTS:
            l=get(p['left'],variant);r=get(p['right'],variant);agreement=None
            if l['value'] is not None and r['value'] is not None:
                a,b=l['value'],r['value'];tol=.05*max(1,abs(a),abs(b));agreement=abs(a-b)<=tol if p['answer'] in ('tie','equal') else a>b+tol if p['answer']=='left' else b>a+tol
            p['measurements'][variant]=dict(left=l,right=r,agreement=agreement)
    references={}
    for variant in VARIANTS:
        values=[]
        for a in anchors:
            a.setdefault('measurements',{})[variant]=get(a['part'],variant);m=a['measurements'][variant];data=clips.get(a['part'].get('chartId'))
            if data and data[2]=='train' and a['suitability']>=4 and a['level'] in ('medium','high') and m['value'] is not None and m['value']>0:
                values.append(m['value']*(2 if a['level']=='medium' else 1))
        if values:references[variant]=float(np.median(values))
    result=dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,charts=summaries,pairs=pairs,anchors=anchors,anchorReferences=references,
        summary={v:dict(measured=sum(p['measurements'][v]['agreement'] is not None for p in pairs),agreement=sum(p['measurements'][v]['agreement'] is True for p in pairs)) for v in ('legacy',)+VARIANTS},
        seconds=time.time()-started,finalHeldoutUsed=False,independentValidation=False)
    atomic_json(directory/'burst-audit.json',result)
    atomic_json(directory/'checkpoint.json',dict(stage='burst-audited',goalComplete=False,finalHeldoutUsed=False,primary=PRIMARY,nextAction='Fit matched fixed-base models; keep all unsuccessful variants and refitted ablations'))
    print('Burst developer comparisons: '+str(result['summary']))
    return result


def fit_stage(features,rows,train,base,reference=None,enabled=True,axis='burst'):
    """Freeze base-axis ratios; fit common gain, offset and one rebuilt axis."""
    if base['method']!='spline':raise ValueError('Fixed-base reconstructed-axis stage requires the explicit spline basis')
    from scipy.optimize import minimize,LinearConstraint,Bounds
    if axis in base['features']:raise ValueError('The reconstructed axis must be absent from the frozen base')
    raw=matrix(features,[axis]);v=raw[train,0];finite=v[np.isfinite(v)]
    observed=bool(enabled and len(finite)>1 and np.ptp(finite)>1e-12)
    median=float(np.median(finite)) if len(finite) else 1.
    if median==0:median=float(np.mean(finite)) if len(finite) and (finite>0).any() else 1.
    positive=finite[finite>0];scale=reference or (max(.01,float(np.quantile(positive,.9))) if len(positive) else 1.)
    normal=dict(method='spline',median=[median],scale=[scale],observed=[observed])
    bz=design(raw,normal)[:,1:];bp=predict(features,base);z=np.c_[np.ones(len(rows)),bp,bz]
    target=np.asarray([r['community'] if r['community'] is not None else r['official'] for r in rows])
    weights=np.asarray([1. if r['community'] is not None else base['auxiliaryWeight'] for r in rows])*train
    if base['qualityWeighted']:weights*=np.asarray([r['quality']['executionWeight'] for r in rows])
    weights/=weights.sum();ridge=base['ridge']/train.sum();prior=np.asarray([0.,1.,0.,0.]);penalty=np.asarray([0.,ridge,ridge,ridge])
    def objective(p):return float(np.sum(weights*(z@p-target)**2)+np.sum(penalty*(p-prior)**2))
    def gradient(p):return 2*z.T@(weights*(z@p-target))+2*penalty*(p-prior)
    cs=[];ys=[];bands=[];bound=base['endpointBound']
    for label,select in [('official-7',[r['community'] is None and r['official']<8 for r in rows]),
                         ('official-8',[r['community'] is None and 8<=r['official']<9 for r in rows]),
                         ('community-high',[r['community'] is not None and r['community']>=11 for r in rows])]:
        use=train&np.asarray(select)
        if use.sum()<3 or bound is None:continue
        cs.append(z[use].mean(0));ys.append(float(target[use].mean()));bands.append(dict(label=label,n=int(use.sum()),tolerance=bound))
    constraints=[LinearConstraint(np.asarray(cs),np.asarray(ys)-bound,np.asarray(ys)+bound)] if cs else []
    upper=np.asarray([np.inf,np.inf,np.inf if observed else 0.,np.inf if observed else 0.])
    result=minimize(objective,prior,jac=gradient,method='SLSQP',bounds=Bounds([-np.inf,0,0,0],upper),constraints=constraints,options=dict(maxiter=1000,ftol=1e-12))
    violation=float(np.maximum(0,np.abs(np.asarray(cs)@result.x-np.asarray(ys))-bound).max()) if cs else 0.
    if not result.success or violation>1e-7:raise ValueError('Fixed-base calibration failed: '+str(result.message))
    for b,bias in zip(bands,np.asarray(cs)@result.x-np.asarray(ys) if cs else []):b['trainingBias']=float(bias)
    offset,gain,lo,hi=result.x;k=len(base['features']);p=np.asarray(base['parameters'])
    bundle=copy.deepcopy(base);bundle.update(features=base['features']+[axis],median=base['median']+[median],scale=base['scale']+[scale],observed=base['observed']+[observed],
        parameters=np.r_[offset+gain*p[0],gain*p[1:1+k],lo,gain*p[1+k:],hi].tolist(),
        disabledAxes=base['disabledAxes']+([] if observed else [axis]),endpointConstraints=bands,constraintViolation=violation,
        stageParameters=result.x.tolist(),stageAxis=axis,frozenBase=base,stageTraining=f'Other-axis coefficients and scales frozen across formula variants; common positive gain, offset and two nonnegative {axis} spline coefficients fitted on training rows only',
        stageRidgePrior=[0.,1.,0.,0.])
    bundle[axis+'ScaleSource']='Existing accepted training-song developer anchors' if reference else 'Observed positive training p90'
    if reference:bundle['anchorReferences']=dict(base['anchorReferences'],**{axis:reference})
    return bundle


def load_dataset(directory):
    from arcaea.model.independent_refine import dataset
    contract,features,alternate,meta=dataset(directory);all_features={'legacy':features};all_alternate={'legacy':alternate}
    for variant in VARIANTS:
        all_features[variant]=[];all_alternate[variant]=[]
    for r,f,a,m in zip(contract['rows'],features,alternate,meta):
        record=read(directory/r['burstArtifact'])
        for variant in VARIANTS:
            all_features[variant].append(dict(f,burst=record['features'][variant]));all_alternate[variant].append(dict(a,burst=record['alternate'][variant]))
        m['fastHand']=record['features'][PRIMARY] is not None and record['features'][PRIMARY]>0
    # Specialist definitions use training positive scales, never labels.
    train=np.asarray([r['split']=='train' for r in contract['rows']]);raw=matrix(features,list(DIRECT+HAND));scales=[]
    for v in raw[train].T:
        positive=v[np.isfinite(v)&(v>0)];scales.append(max(.01,float(np.quantile(positive,.9))) if len(positive) else 1.)
    normalized=raw/np.asarray(scales)
    for v,m in zip(normalized,meta):
        observed=v[np.isfinite(v)];m['specialist']=bool(len(observed) and max(observed)>1.5 and np.mean(observed)<.8)
    return contract,all_features,all_alternate,meta


def fit(directory,replicates=200):
    if (directory/'development.json').exists():raise ValueError('Completed development cannot be overwritten')
    from arcaea.model.independent_refine import fit_balanced
    from scipy.stats import spearmanr
    contract,values,alternate,meta=load_dataset(directory);rows=contract['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train
    audit=read(directory/'burst-audit.json');parent=read(directory/'parent-model.json');keys=[k for k in DIRECT+HAND if k!='burst'];reference=parent['anchorReferences']
    settings=dict(kind=parent['method'],quality_weighted=parent['qualityWeighted'],endpoint_bound=parent['endpointBound'])
    base=fit_balanced(values['legacy'],rows,train,keys,reference,**settings);atomic_json(directory/'frozen-nonburst-base.json',base)
    models={};experiments=[];predictions={}
    for variant in ('legacy',)+VARIANTS:
        guard_resources();bundle=fit_stage(values[variant],rows,train,base,audit['anchorReferences'].get(variant))
        bundle.update(modelVersion=directory.name+'-'+variant,featureVersion='independent-demand-timeline/7' if variant==PRIMARY else contract['featureVersion'],
            formulas=dict(contract['formulas'],**(dict(burstSupported=dict(method=VERSION,variant=variant,**PARAMETERS)) if variant!= 'legacy' else {})),
            inputContract='contract.json',freshIndependentEvaluation=False,annotationUse='Existing developer calibration, not independent validation')
        p=predict(values[variant],bundle);models[variant]=bundle;predictions[variant]=p
        m=report_metrics(rows,p,val,meta);experiments.append(dict(name=variant,validation=m,training=report_metrics(rows,p,train,meta),stageParameters=bundle['stageParameters']))
        atomic_json(directory/'models'/(variant+'.json'),bundle)
        print(f'{variant}: community MAE={m["community"]["overall"]["mae"]:.4f}, macro={m["community"]["macroMAE"]:.4f}, burst slopes={bundle["stageParameters"][2:]}',flush=True)
    chosen=models[PRIMARY];p=predictions[PRIMARY];baseline=experiments[0]['validation'];current=experiments[-1]['validation']
    accepted=(current['community']['overall']['mae']<baseline['community']['overall']['mae'] and current['community']['macroMAE']<=baseline['community']['macroMAE'] and
        current['community']['worstBandMAE']<=baseline['community']['worstBandMAE'] and current['official']['low']['mae']<=baseline['official']['low']['mae'])
    chosen.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Required-press primary declared before difficulty fits; no selection among semantically different proxies by score errors')
    atomic_json(directory/'candidate.json',chosen)
    result=dict(version=VERSION,experiments=experiments,primary=PRIMARY,developmentCriteriaPassed=accepted,
        precedingCandidate=report_metrics(rows,predict(values['legacy'],parent),val,meta),refittedAblations=[],finalHeldoutUsed=False,freshIndependentEvaluation=False)
    # Each omission retrains BOTH the base and the final calibration stage.
    for omitted in DIRECT+HAND:
        guard_resources()
        try:
            ab=fit_balanced(values['legacy'],rows,train,[k for k in keys if k!=omitted],reference,**settings)
            b=fit_stage(values[PRIMARY],rows,train,ab,audit['anchorReferences'].get(PRIMARY),enabled=omitted!='burst')
            q=predict(values[PRIMARY],b);m=report_metrics(rows,q,val,meta)
            result['refittedAblations'].append(dict(omitted=omitted,status='fitted',validation=m,deltaCommunityMAE=m['community']['overall']['mae']-current['community']['overall']['mae']))
            atomic_json(directory/'ablations'/(omitted+'.json'),b)
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='infeasible',reason=str(error)))
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261128);weights=[];parts=[];ranks=[];failed=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Training-family resampling: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));indices=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])]
        rr=[rows[i] for i in indices];ff=[values['legacy'][i] for i in indices];sf=[values[PRIMARY][i] for i in indices];tt=np.ones(len(rr),bool)
        try:
            rb=fit_balanced(ff,rr,tt,keys,reference,**settings);b=fit_stage(sf,rr,tt,rb,audit['anchorReferences'].get(PRIMARY));q=predict(values[PRIMARY],b)
            weights.append(b['parameters']);parts.append((design(matrix(values[PRIMARY],b['features']),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(p[val],q[val]).statistic))
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    stability=dict(requested=replicates,completed=len(weights),failed=failed,scope='Training-family resampling refits both stages and training preprocessing; developer anchor units fixed')
    if weights:
        k=len(chosen['features']);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:]
        central=(design(matrix(values[PRIMARY],chosen['features']),chosen)*np.asarray(chosen['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:]
        stability.update(parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),
            predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks));result['stability']=stability
    alt=predict(alternate[PRIMARY],chosen);delta=alt-p
    result['snapshotSensitivity']=dict(meanAbsoluteChange=float(np.mean(abs(delta))),p95AbsoluteChange=float(np.quantile(abs(delta),.95)),maximumAbsoluteChange=float(np.max(abs(delta))),validation=report_metrics(rows,alt,val,meta),
        byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(np.mean(abs(delta[[r['quality']['tier']==tier for r in rows]])))) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)},
        scope='Original predeclared alternate copied B snapshot; unchanged model/AFF/labels; no B re-selection')
    atomic_json(directory/'development.json',result)
    # Explicit feature artifacts keep the generic explanation path honest.
    for row,f in zip(rows,values[PRIMARY]):
        record=copy.deepcopy(read(Path(row['frozenInput'])/'features.json.gz')['primary']);burst=read(directory/row['burstArtifact'])['primary'];record['features']=f
        by_frame={}
        for event in burst['events']:by_frame.setdefault(event['frame'],[]).append(event['value'])
        for i,e in enumerate(record['evidence']):
            if f['burst'] is not None:e['values']['burst']=burst['frameValues'][i];e['burstOpportunities']=by_frame.get(i,[])
        row['featureArtifact']='features/'+row['id'].replace(':','--')+'.json.gz';write_gz(directory/row['featureArtifact'],record)
    contract['featureVersion']='independent-demand-timeline/7';atomic_json(directory/'contract.json',contract)
    atomic_json(directory/'checkpoint.json',dict(stage='burst-model-development-complete',goalComplete=False,primary=PRIMARY,developmentCriteriaPassed=accepted,finalHeldoutUsed=False,
        candidate='candidate.json',bestPrecedingScoreCandidate='../a-development-20261126-r2/candidate.json',nextAction='Review formula and score acceptance separately; retain missing hand measurements, source-exposure fatigue limitations and unresolved coordination'))
    print('Burst model development criterion: '+str(accepted))
    return result


def render(directory):
    import csv
    contract,values,alternate,meta=load_dataset(directory);rows=contract['rows'];result=read(directory/'development.json');audit=read(directory/'burst-audit.json');model=read(directory/'candidate.json')
    train=np.asarray([r['split']=='train' for r in rows]);val=~train;p=predict(values[PRIMARY],model);old=predict(values['legacy'],read(directory/'parent-model.json'))
    n=lambda v:'—' if v is None else f'{v:.4f}'
    lines=['# Supported pressing cadence development','',
        'This is a development study on the original 510 training and 100 validation charts. No final-heldout chart artifacts or results are used, and no new independent evaluation is claimed. No B search, judgment, execution cost, active model or deployment is changed.','',
        f'Primary formula: `{PRIMARY}`. Method: `{VERSION}`. Prediction criterion passed: **{result["developmentCriteriaPassed"]}**. Formula semantics and prediction acceptance are separate.','',
        '## Definition and one-factor reconstruction','',
        'Burst is supported rapid repeated fresh pressing by one hand, in excess activations/s. It does not measure total Source task density, sustained control, positioning, rhythm structure, accumulated fatigue or simultaneous extra-finger demand. Tap/sky presses require saved Source and contact press provenance. Hold/Arc contact starts are excluded from the primary. Simultaneous same-hand presses within the declared packet window count as one activation; their cardinality belongs to multi.','',
        'For each contiguous run of at most one second and with no gap above 500 ms, rate is intervals/span with a 150 ms minimum span. Load is max(0, rate−5) times min(1, intervals/3). Every involved action takes its largest supported run load. Single actions and rates at or below threshold have a real zero. Per-chart aggregation takes the upper 20% of actions with at least eight actions of support; zeros from known absent action support only bound the aggregation, and unknown execution is never filled with zero.','',
        'These are explicit modelling choices retained from the prior supported-cadence mechanism. They were not searched against difficulty constants. Synthetic cases cover rest insertion, support length, equal total density with changed hand allocation, control splitting, simultaneous multi packets, mirrors, event order and time shifts. Local supported clips remain conditional on the frozen replay, not proof of human optimality.','',
        '| Formula step | Developer pairs available | Agreement |','|---|---:|---:|']
    for variant,summary in audit['summary'].items():lines.append(f'| {variant} | {summary["measured"]} | {summary["agreement"]} |')
    lines+=['','All original pairs and unavailable cases are retained in burst-audit.json. They are development calibration, not independent validation. Only accepted, measurable training-song anchors can set the burst scale.','',
        '## Matched combination experiment','',
        'All variants share exactly the same non-burst base coefficients and scales. Only a positive common gain, offset and two nonnegative burst spline terms are fitted. This preserves the other demand ratios across formula experiments. The baseline uses the old burst column under this same fitting procedure. Original community-primary weights and training-only endpoint constraints remain fixed. No chart name or official/community label enters inference.','',
        '| Variant | Community MAE | Macro MAE | Worst grade | Official low MAE | offset, common gain, burst lower, upper |','|---|---:|---:|---:|---:|---|']
    for e in result['experiments']:
        m=e['validation'];lines.append(f'| {e["name"]} | {n(m["community"]["overall"]["mae"])} | {n(m["community"]["macroMAE"])} | {n(m["community"]["worstBandMAE"])} | {n(m["official"]["low"]["mae"])} | '+', '.join(n(v) for v in e['stageParameters'])+' |')
    prev=result['precedingCandidate'];lines+=['',f'Untouched preceding score candidate: community MAE {n(prev["community"]["overall"]["mae"])}, macro {n(prev["community"]["macroMAE"])}. The new semantic primary was fixed before fitting; no better-scoring diagnostic variant silently replaces it.','',
        '## Overall and per-grade errors','', '| Partition | Target | n | MAE | Bias | Macro | Worst grade | Low MAE | High MAE |','|---|---|---:|---:|---:|---:|---:|---:|---:|']
    metrics={}
    for split,use in [('train',train),('validation',val)]:
        metrics[split]=report_metrics(rows,p,use,meta)
        for target in ('community','official'):
            m=metrics[split][target];a=m['overall'];lines.append(f'| {split} | {target} | {a["n"]} | {n(a["mae"])} | {n(a["bias"])} | {n(m["macroMAE"])} | {n(m["worstBandMAE"])} | {n(m["low"]["mae"])} | {n(m["high"]["mae"])} |')
    lines+=['','| Partition | Target | Grade | n | MAE | Bias |','|---|---|---:|---:|---:|---:|']
    for split,ms in metrics.items():
        for target in ('community','official'):
            for band,a in ms[target]['bands'].items():lines.append(f'| {split} | {target} | {band} | {a["n"]} | {n(a["mae"])} | {n(a["bias"])} |')
    lines+=['','## Refitted omissions','', 'Both the non-burst base and calibration are retrained for each omission, with identical splits, weights, constraints and available rows. Disabling a field only at inference is not an ablation.','',
        '| Omitted | Status | Community MAE | ΔMAE |','|---|---|---:|---:|']
    for a in result['refittedAblations']:lines.append(f'| {a["omitted"]} | {a["status"]} | {n(a.get("validation",{}).get("community",{}).get("overall",{}).get("mae"))} | {n(a.get("deltaCommunityMAE"))} |')
    lines+=['','## Quality, techniques, specialist, reading and sparse multi','', '| Subset | Community n / MAE / bias | Official n / MAE / bias |','|---|---|---|']
    for label,targets in metrics['validation']['subsets'].items():
        cols=[' / '.join([str(targets[t]['n']),n(targets[t]['mae']),n(targets[t]['bias'])]) for t in ('community','official')];lines.append(f'| {label} | '+ ' | '.join(cols)+' |')
    lines+=['','Community relative to official direction/rank trend: `'+json.dumps(metrics['validation']['communityVsOfficial'])+'`. Full correlations, errors and grade support remain in development.json and errors.csv.','',
        '## Reliability coverage','', '| Official grade | charts | whole observed new burst | partial known seconds |','|---|---:|---:|---:|']
    for band in range(7,13):
        cs=[c for c in audit['charts'] if c['officialBand']==band];lines.append(f'| {band} | {len(cs)} | {sum(c["features"][PRIMARY] is not None for c in cs)} | {sum(c["knownSeconds"] for c in cs):.1f} |')
    lines+=['','Whole-chart missing values remain null. Partial clean intervals do not populate missing whole-chart features. B quality controls availability/stratification and allowed loss weights, never an inference feature. Required-press provenance gaps are explicit unknowns.']
    s=result['stability'];sensitivity=result['snapshotSensitivity']
    lines+=['','## Stability and alternate B sensitivity','',
        f'Training-family refits completed {s["completed"]}/{s["requested"]}; all {len(s["failed"])} numerical failures and replicate IDs remain in development.json. Their messages do not establish mathematical infeasibility. The intervals below describe successful fits only.',
        '', '| Quantity | 5% | Median | 95% |','|---|---:|---:|---:|']
    for label,key in [('Prediction rank','predictionRankSpearmanQuantiles'),('Axis contribution rank','contributionRankSpearmanQuantiles')]:lines.append('| '+label+' | '+' | '.join(n(v) for v in s[key])+' |')
    lines+=['','| Axis | Lower weight 5/50/95% | Upper weight 5/50/95% | Mean contribution 5/50/95% |','|---|---|---|---|']
    count=len(model['features'])
    for i,axis in enumerate(model['features']):
        low=[s['parameterQuantiles'][j][i+1] for j in range(3)];high=[s['parameterQuantiles'][j][count+i+1] for j in range(3)];part=[s['meanAxisContributionQuantiles'][j][i] for j in range(3)]
        lines.append(f'| {axis} | '+ ' / '.join(n(v) for v in low)+' | '+' / '.join(n(v) for v in high)+' | '+' / '.join(n(v) for v in part)+' |')
    lines+=['',f'Alternate frozen B: mean absolute prediction change {n(sensitivity["meanAbsoluteChange"])}, p95 {n(sensitivity["p95AbsoluteChange"])}, maximum {n(sensitivity["maximumAbsoluteChange"])}. It was fixed before these fits and was not reselected using A errors.',
        '', '| Primary B quality | n | Mean absolute snapshot change |','|---|---:|---:|']
    for tier,a in sensitivity['byQuality'].items():lines.append(f'| {tier} | {a["n"]} | {n(a["meanAbsoluteChange"])} |')
    lines+=['', '| Alternate snapshot validation | n | MAE | Bias |','|---|---:|---:|---:|']
    for target in ('community','official'):
        a=sensitivity['validation'][target]['overall'];lines.append(f'| {target} | {a["n"]} | {n(a["mae"])} | {n(a["bias"])} |')
    lines+=['', 'All alternate grade/subset errors, complete weight arrays and failures remain in development.json. Stable prediction ranks do not establish stable identification of individual axes.',
        '', '## Every original developer comparison','', '| Task | Expected | Left primary | Right primary | Agreement |','|---|---|---:|---:|---|']
    for pair in audit['pairs']:
        a=pair['measurements'][PRIMARY];lines.append(f'| {pair["task"]} | {pair["answer"]} | {n(a["left"]["value"])} | {n(a["right"]["value"])} | {a["agreement"]} |')
    lines+=['', 'The remaining measurable disagreements are not repaired with chart-specific bonuses. No additional annotation was requested.', '',
        '## Remaining limits','',
        'The full A objective is not complete. Current object-exposure fatigue driver and authored-centre trajectory proxies remain unresolved, as do coordination dependence, Source-required aim/Arc boundaries and unsupported multi developer clips. Positive prediction results would not establish validity of those formulas. The consumed first holdout cannot be reused as new independent evidence. See the preceding formula issue list and the continuation checkpoint.']
    (directory/'report.md').write_text('\n'.join(lines)+'\n')
    with (directory/'errors.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['chart_id','split','quality','official','community','preceding_prediction','candidate_prediction','official_error','community_error','burst_observed'])
        for row,a,b,v in zip(rows,old,p,values[PRIMARY]):writer.writerow([row['id'],row['split'],row['quality']['tier'],row['official'],row['community'],a,b,b-row['official'],b-row['community'] if row['community'] is not None else '',v['burst'] is not None])
    atomic_json(directory/'metrics.json',metrics)
    print('Burst report and complete development errors written')
