"""Frozen A endurance audit, without opening the consumed final holdout."""
from collections import defaultdict
import copy
import json
from pathlib import Path
import time
import numpy as np
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections
from arcaea.demands.endurance_witness import VERSION,PARAMETERS,VARIANTS,measure,summarize

PRIMARY=VARIANTS[-1]


def annotations(contract):
    human=read(Path(contract['parentRun'])/'inputs/development-annotations.json');tasks={r['id']:r for r in human['annotation_tasks']};aspects={r['id']:r for r in human['aspect_tasks']};pairs=[];anchors=[]
    for answer,task in [(a,tasks[a['task_id']]) for a in human['annotations']]+[(a,aspects[a['task_id']]) for a in human['aspect_answers']]:
        payload=json.loads(task['payload']);a=json.loads(answer['payload'])
        if payload.get('axis')!='endurance':continue
        if 'right' in payload and a.get('answer') in ('left','right','tie','equal'):pairs.append(dict(task=task['id'],answer=a['answer'],definitionVersion=payload.get('definitionVersion'),left=payload['left'],right=payload['right']))
        elif task.get('role')=='anchor' and 'rating' in a:anchors.append(dict(task=task['id'],part=payload['left'],level=payload.get('anchorLevel'),suitability=a['rating']))
    return pairs,anchors


def context_key(part):
    return str(part.get('startMs',0.))+':'+str(part.get('endMs'))+':'+str(part.get('focusStartMs'))+':'+str(part.get('focusEndMs'))


def serialize(record,source,local):
    origin=source.get('timeOriginMs',0.);frames=[];activity=record['activity']
    for i,(a,b) in enumerate(zip(record['startMs'],record['endMs'])):
        known=bool(record['known'][i]);history=record['histories'][PRIMARY]
        bounds={k:dict(lower=float(v['lower'][i]) if np.isfinite(v['lower'][i]) else None,upper=float(v['upper'][i]) if np.isfinite(v['upper'][i]) else None) for k,v in record['variants'].items()}
        frames.append(dict(startMs=float(a),endMs=float(b),observed=known,power=activity['power'][i].tolist() if known else None,
            pressRate=activity['pressRate'][i].tolist() if known else None,occupation=activity['occupation'][i].tolist() if known else None,
            pathTravelRate=activity['travelRate'][i].tolist() if known else None,contactIds=activity['contacts'].get(i,[]),bounds=bounds,
            stateLower=history['stateLower'][i].tolist(),stateUpper=history['stateUpper'][i].tolist(),
            extraLower=history['extraLower'][i].tolist(),extraUpper=history['extraUpper'][i].tolist()))
    return dict(version=VERSION,parameters=PARAMETERS,frames=frames,issues=activity['issues'],contactSources=local['contactSources'],
        issuesTimeOriginMs=origin,scope='Fixed-path activity index and conservative history intervals, not physiological energy or human-optimal execution')


def audit(directory,parent,limit=0):
    if parent is None:raise ValueError('Endurance audit requires --parent development directory')
    parent=parent.resolve();original=read(parent/'contract.json')
    if any(r['split'] not in ('train','validation') for r in original['rows']):raise ValueError('Final-heldout rows forbidden')
    if (directory/'endurance-audit.json').exists():raise ValueError('Completed audit is immutable; choose another directory')
    if not (directory/'contract.json').exists():
        atomic_json(directory/'protected-before.json',protections());contract=copy.deepcopy(original);contract['parentDevelopment']=str(parent)
        contract['enduranceMethod']=VERSION;contract['enduranceParameters']=PARAMETERS
        for r in contract['rows']:r['localArtifact']=str((parent/r['localArtifact']).resolve());r['enduranceArtifact']='endurance/'+r['id'].replace(':','--')+'.json.gz'
        atomic_json(directory/'contract.json',contract);atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
        atomic_json(directory/'protocol.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,
            factors=[dict(name=VARIANTS[0],changed='Retain legacy driver/readout while adding conservative unknown-history bounds'),
                dict(name=VARIANTS[1],parent=VARIANTS[0],changed='Replace Source-object exposure and smoothed all-contact count by required pressing, unique-finger occupation and fixed-path travel'),
                dict(name=VARIANTS[2],parent=VARIANTS[1],changed='Separate historical states per hand'),
                dict(name=VARIANTS[3],parent=VARIANTS[2],changed='Interact each hand history with its own local activity/reference; remove legacy Source-demand readout')],
            focusedHistoryPolicy='For focus-labelled developer clips reset state at part.startMs and re-extract partial-bin pressing there, then score focusStartMs/focusEndMs only. Whole-chart developer tasks retain full context.',
            intervalPolicy='Missing forcing is [0,1] after saturation; known local readout required. No midpoint or endpoint populates missing chart features. Before the fresh window hot and cold are identical.',
            comparisonPolicy='5% of the maximum of anchored training reference and compared interval endpoints; report exact, bounded and ordering-identified counts separately. Developer labels are not independent validation.',
            modelPolicy='Use frozen non-endurance base across variants; common positive gain, offset and two nonnegative reconstructed-axis coefficients. Same original community-primary loss, training endpoint bounds and partitions.',
            scoreAcceptance='Primary must improve community validation MAE versus matched legacy stage, with no worse community macro/worst-band and official low-end MAE. Compare untouched preceding candidate too.',
            finalHeldoutUsed=False,BSelectedAgain=False))
    contract=read(directory/'contract.json');pairs,anchors=annotations(contract);contexts=defaultdict(dict)
    for pair in pairs:
        for side in ('left','right'):
            part=pair[side]
            if 'focusStartMs' in part:contexts[part['chartId']][context_key(part)]=part
    for anchor in anchors:
        part=anchor['part']
        if 'focusStartMs' in part:contexts[part['chartId']][context_key(part)]=part
    done=0;started=time.time()
    for index,row in enumerate(contract['rows']):
        target=directory/row['enduranceArtifact']
        if target.exists():continue
        guard_resources();folder=Path(row['frozenInput']);source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz');saved=read(folder/'features.json.gz');base=saved['primary'];local=read(Path(row['localArtifact']))
        record=measure(source,plan,local,base,PARAMETERS);summaries={v:summarize(record,v) for v in VARIANTS}
        features={v:summaries[v]['value'] if base['quality']['usable'] else None for v in VARIANTS}
        prefix=np.logical_and.accumulate(record['known']);expected=np.asarray([e['values']['endurance'] if e['values']['endurance'] is not None else np.nan for e in local['evidence']]);valid=prefix&np.isfinite(expected)
        parity=float(np.max(abs(expected[valid]-record['variants']['legacy-bounded']['lower'][valid]))) if valid.any() else 0.
        if parity>1e-10:raise ValueError('Legacy endurance parity failed for '+row['id']+': '+str(parity))
        focused={}
        for key,part in contexts.get(row['id'],{}).items():
            r=measure(source,plan,local,base,PARAMETERS,start=part['startMs'],end=part['endMs'])
            focused[key]={v:summarize(r,v,part.get('focusStartMs'),part.get('focusEndMs')) for v in VARIANTS}
        alternate={v:None for v in VARIANTS}
        if saved['alternate']['quality']['usable']:
            alt=saved['alternate'];altlocal=dict(evidence=alt['evidence']);r=measure(source,read(folder/'alternate.json.gz'),altlocal,alt,PARAMETERS)
            alternate={v:summarize(r,v)['value'] for v in VARIANTS}
        write_gz(target,dict(ledger=serialize(record,source,local),features=features,alternate=alternate,summaries=summaries,contexts=focused,
            parity=parity,legacyFeature=base['features']['endurance'],frozenInput=row['frozenInput'],quality=base['quality']))
        done+=1
        if done%25==0:print(f'Endurance new charts: {done}; last {row["id"]}; elapsed {time.time()-started:.1f}s',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['enduranceArtifact']).exists() for r in contract['rows'])
    atomic_json(directory/'checkpoint.json',dict(stage='endurance-measuring' if completed<len(contract['rows']) else 'endurance-measured',completed=completed,total=len(contract['rows']),finalHeldoutUsed=False,goalComplete=False))
    if completed<len(contract['rows']):print(f'Endurance pending: {len(contract["rows"])-completed}');return
    finish_audit(directory,contract,pairs,anchors)


def finish_audit(directory,contract,pairs,anchors):
    rows={r['id']:r for r in contract['rows']};cache={};charts=[]
    def get_record(chart):
        if chart not in rows:return None
        if chart not in cache:
            data=read(directory/rows[chart]['enduranceArtifact']);frames=data['ledger']['frames']
            cache[chart]=dict(features=data['features'],summaries=data['summaries'],contexts=data['contexts'],
                metadata=dict(legacy=data['legacyFeature'],knownSeconds=sum((f['endMs']-f['startMs'])/1000 for f in frames if f['observed']),
                    totalSeconds=sum((f['endMs']-f['startMs'])/1000 for f in frames),issues=len(data['ledger']['issues']),parity=data['parity']))
        return cache[chart]
    def get(part,variant):
        data=get_record(part.get('chartId'))
        if data is None:return dict(lower=None,upper=None,value=None,reason='outside-development-partitions')
        if 'focusStartMs' in part:return data['contexts'][context_key(part)][variant]
        return data['summaries'][variant]
    references={};reference_sources={}
    for variant in VARIANTS:
        values=[]
        for a in anchors:
            m=get(a['part'],variant);a.setdefault('measurements',{})[variant]=m;row=rows.get(a['part'].get('chartId'))
            if row and row['split']=='train' and a['suitability']>=4 and a['level'] in ('medium','high') and m.get('value') is not None and m['value']>0:values.append(m['value']*(2 if a['level']=='medium' else 1))
        if values:references[variant]=float(np.median(values));reference_sources[variant]='Accepted measurable training-song developer anchors'
        else:
            positive=[get_record(r['id'])['features'][variant] for r in contract['rows'] if r['split']=='train'];positive=[v for v in positive if v is not None and v>0]
            references[variant]=max(.01,float(np.quantile(positive,.9))) if positive else 1.;reference_sources[variant]='Positive observed training p90; no usable developer anchor'
    for p in pairs:
        p['measurements']={}
        for variant in VARIANTS:
            l=get(p['left'],variant);r=get(p['right'],variant);agreement=None;tolerance=None
            if l.get('lower') is not None and r.get('lower') is not None:
                tolerance=.05*max(references[variant],abs(l['lower']),abs(l['upper']),abs(r['lower']),abs(r['upper']))
                if p['answer'] in ('left','right'):
                    a,b=(l,r) if p['answer']=='left' else (r,l)
                    if a['lower']>b['upper']+tolerance:agreement=True
                    elif a['upper']<=b['lower']+tolerance:agreement=False
                elif max(abs(l['lower']-r['upper']),abs(l['upper']-r['lower']))<=tolerance:agreement=True
                elif l['lower']>r['upper']+tolerance or r['lower']>l['upper']+tolerance:agreement=False
            p['measurements'][variant]=dict(left=l,right=r,agreement=agreement,tolerance=tolerance)
    for row in contract['rows']:
        data=get_record(row['id']);charts.append(dict(id=row['id'],split=row['split'],officialBand=int(row['official']),quality=row['quality']['tier'],features=data['features'],**data['metadata']))
    summary={v:dict(total=len(pairs),localBoundsAvailable=sum(p['measurements'][v]['left'].get('lower') is not None and p['measurements'][v]['right'].get('lower') is not None for p in pairs),
        orderingIdentified=sum(p['measurements'][v]['agreement'] is not None for p in pairs),agreement=sum(p['measurements'][v]['agreement'] is True for p in pairs)) for v in VARIANTS}
    atomic_json(directory/'endurance-audit.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,charts=charts,pairs=pairs,anchors=anchors,references=references,referenceSources=reference_sources,summary=summary,
        finalHeldoutUsed=False,independentValidation=False,legacyMaximumAbsoluteDifference=max(c['parity'] for c in charts)))
    print('Endurance comparison bounds: '+str(summary))


def dataset(directory):
    from arcaea.model.independent_refine import dataset as original_dataset
    from arcaea.model.independent import matrix,DIRECT,HAND
    contract,features,alternate,meta=original_dataset(directory);values={'legacy':features};alternates={'legacy':alternate}
    for variant in VARIANTS:values[variant]=[];alternates[variant]=[]
    for row,f,a in zip(contract['rows'],features,alternate):
        data=read(directory/row['enduranceArtifact'])
        for variant in VARIANTS:
            values[variant].append(dict(f,endurance=data['features'][variant]));alternates[variant].append(dict(a,endurance=data['alternate'][variant]))
    train=np.asarray([r['split']=='train' for r in contract['rows']]);raw=matrix(features,list(DIRECT+HAND));scale=[]
    for v in raw[train].T:
        p=v[np.isfinite(v)&(v>0)];scale.append(max(.01,float(np.quantile(p,.9))) if len(p) else 1.)
    for v,m in zip(raw/np.asarray(scale),meta):
        finite=v[np.isfinite(v)];m['specialist']=bool(len(finite) and finite.max()>1.5 and finite.mean()<.8)
    return contract,values,alternates,meta


def fit(directory,replicates=200):
    """One-axis controlled refits; neither quality nor bounds become predictors."""
    from collections import Counter
    from scipy.stats import spearmanr
    from arcaea.model.independent import DIRECT,HAND,predict,report_metrics,design,matrix
    from arcaea.model.independent_refine import fit_balanced
    from arcaea.model.burst_study import fit_stage
    if (directory/'development.json').exists():raise ValueError('Completed development cannot be overwritten')
    contract,values,alternates,meta=dataset(directory);rows=contract['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train
    parent=read(directory/'parent-model.json');audit=read(directory/'endurance-audit.json');keys=[k for k in DIRECT+HAND if k!='endurance'];reference=parent['anchorReferences']
    settings=dict(kind=parent['method'],quality_weighted=parent['qualityWeighted'],endpoint_bound=parent['endpointBound'])
    base=fit_balanced(values['legacy'],rows,train,keys,reference,**settings);atomic_json(directory/'frozen-nonendurance-base.json',base)
    experiments=[];models={};predictions={}
    for variant in ('legacy',)+VARIANTS:
        guard_resources();ref=reference.get('endurance') if variant=='legacy' else audit['references'][variant]
        b=fit_stage(values[variant],rows,train,base,ref,axis='endurance')
        b.update(modelVersion=directory.name+'-'+variant,featureVersion='independent-demand-timeline/8' if variant==PRIMARY else contract['featureVersion'],
            formulas=dict(contract['formulas'],**(dict(enduranceBounded=dict(method=VERSION,variant=variant,**PARAMETERS)) if variant!='legacy' else {})),
            inputContract='contract.json',freshIndependentEvaluation=False,annotationUse='Existing developer comparisons and training anchors; not independent validation')
        if variant!='legacy':b['enduranceScaleSource']=audit['referenceSources'][variant]
        p=predict(values[variant],b);models[variant]=b;predictions[variant]=p;m=report_metrics(rows,p,val,meta)
        experiments.append(dict(name=variant,validation=m,training=report_metrics(rows,p,train,meta),stageParameters=b['stageParameters']))
        atomic_json(directory/'models'/(variant+'.json'),b)
        print(f'{variant}: community MAE={m["community"]["overall"]["mae"]:.4f}, macro={m["community"]["macroMAE"]:.4f}, endurance slopes={b["stageParameters"][2:]}',flush=True)
    chosen=models[PRIMARY];p=predictions[PRIMARY];baseline=experiments[0]['validation'];current=experiments[-1]['validation']
    accepted=(current['community']['overall']['mae']<baseline['community']['overall']['mae'] and current['community']['macroMAE']<=baseline['community']['macroMAE'] and
        current['community']['worstBandMAE']<=baseline['community']['worstBandMAE'] and current['official']['low']['mae']<=baseline['official']['low']['mae'])
    chosen.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Primary fixed by per-hand physical-activity semantics before scores; no selection of difficulty-error-optimal proxy')
    atomic_json(directory/'candidate.json',chosen)
    result=dict(version=VERSION,primary=PRIMARY,experiments=experiments,developmentCriteriaPassed=accepted,refittedAblations=[],
        precedingCandidate=report_metrics(rows,predict(values['legacy'],parent),val,meta),finalHeldoutUsed=False,freshIndependentEvaluation=False)
    for omitted in DIRECT+HAND:
        guard_resources()
        try:
            rb=fit_balanced(values['legacy'],rows,train,[k for k in keys if k!=omitted],reference,**settings)
            b=fit_stage(values[PRIMARY],rows,train,rb,audit['references'][PRIMARY],enabled=omitted!='endurance',axis='endurance');q=predict(values[PRIMARY],b);m=report_metrics(rows,q,val,meta)
            result['refittedAblations'].append(dict(omitted=omitted,status='fitted',validation=m,deltaCommunityMAE=m['community']['overall']['mae']-current['community']['overall']['mae']))
            atomic_json(directory/'ablations'/(omitted+'.json'),b)
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='failed-fit',reason=str(error)))
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261129);weights=[];parts=[];ranks=[];failed=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Training-family resampling: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));indices=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])]
        rr=[rows[i] for i in indices];ff=[values['legacy'][i] for i in indices];sf=[values[PRIMARY][i] for i in indices];tt=np.ones(len(rr),bool)
        try:
            rb=fit_balanced(ff,rr,tt,keys,reference,**settings);b=fit_stage(sf,rr,tt,rb,audit['references'][PRIMARY],axis='endurance');q=predict(values[PRIMARY],b)
            weights.append(b['parameters']);parts.append((design(matrix(values[PRIMARY],b['features']),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(p[val],q[val]).statistic))
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    stability=dict(requested=replicates,completed=len(weights),failed=failed,scope='Training-family resampling, refit base/stage/preprocessing; existing developer anchor units fixed')
    if weights:
        k=len(chosen['features']);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:];central=(design(matrix(values[PRIMARY],chosen['features']),chosen)*np.asarray(chosen['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:]
        stability.update(parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),
            predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks));result['stability']=stability
    alt=predict(alternates[PRIMARY],chosen);delta=alt-p
    result['snapshotSensitivity']=dict(meanAbsoluteChange=float(np.mean(abs(delta))),p95AbsoluteChange=float(np.quantile(abs(delta),.95)),maximumAbsoluteChange=float(np.max(abs(delta))),validation=report_metrics(rows,alt,val,meta),
        byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(np.mean(abs(delta[[r['quality']['tier']==tier for r in rows]])))) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)},
        scope='Original copied alternate B; unchanged A model/AFF/labels, no B reselection')
    atomic_json(directory/'development.json',result)
    for row,f in zip(rows,values[PRIMARY]):
        data=read(directory/row['enduranceArtifact']);record=read(Path(row['frozenInput'])/'features.json.gz')['primary'];record['features']=f
        if f['endurance'] is not None:
            for e,frame in zip(record['evidence'],data['ledger']['frames']):e['values']['endurance']=frame['bounds'][PRIMARY]['lower']
        row['featureArtifact']='features/'+row['id'].replace(':','--')+'.json.gz';write_gz(directory/row['featureArtifact'],record)
    contract['featureVersion']='independent-demand-timeline/8';atomic_json(directory/'contract.json',contract)
    atomic_json(directory/'checkpoint.json',dict(stage='endurance-model-development-complete',goalComplete=False,developmentCriteriaPassed=accepted,finalHeldoutUsed=False,
        candidate='candidate.json',report='report.md',nextAction='Assess the remaining physical activity proxy limits, interval coverage and focused developer disagreements; preserve all rejected score variants and the consumed final holdout'))
    print('Endurance primary score criterion: '+str(accepted))
    return result


def render(directory):
    import csv
    from arcaea.model.independent import predict,report_metrics
    contract,values,alternate,meta=dataset(directory);rows=contract['rows'];result=read(directory/'development.json');audit=read(directory/'endurance-audit.json');model=read(directory/'candidate.json')
    train=np.asarray([r['split']=='train' for r in rows]);val=~train;p=predict(values[PRIMARY],model);old=predict(values['legacy'],read(directory/'parent-model.json'))
    fmt=lambda v:'—' if v is None else f'{v:.4f}'
    lines=['# Endurance: physical activity, bounded history and aligned developer clips','',
        'This study uses only the original 510 training and 100 validation charts. There is no new final-heldout evaluation or independent validation claim. B, original AFF inputs, labels, groups and partitions are frozen.','',
        '## Result and separate interpretation','',
        f'Prediction acceptance passed: **{result["developmentCriteriaPassed"]}**. Primary: `{PRIMARY}`. The primary final-stage coefficients are `{model["stageParameters"]}` (offset, shared gain, endurance lower slope, upper slope).',
        '', 'When the two endurance coefficients are zero, an MAE reduction means removal of the old signal, not evidence that the reconstructed formula predicts difficulty. No semantically different diagnostic formula is selected merely because it matches more developer answers.','',
        '## Definition, units, zeros and boundaries','',
        'Each hand has an activity index P = required fresh pressing rate + unique-finger contact occupation + fixed-path travel rate / movement reference. Occupation is integrated over the union of each physical finger contact interval. Compatible duplicated contacts and collinear path subdivisions are not counted twice; conflicting simultaneous paths for one finger are unknown. Required tap/sky presses are traced to saved Source hits. The index is expressed in declared activation-equivalent units/s; it is not physical force or energy.',
        '', 'The bounded driver u=P/(reference+P) feeds separate hand states with asymmetric load/recovery time constants. At every endpoint, the state is compared against a zero-state integration of the identical recent three-second forcing. The primary is max over hands of positive historical extra times that hand current P/reference, then an upper time-tail mean with minimum four-second support. History is not a fixed chart-duration bonus.',
        '', 'Zero cases: no previous history beyond the fresh window, no local activity, or no activity anywhere. Longer forcing can increase the interaction; rest reduces the state and contributes no local interaction while activity is zero. Past activity on the other hand cannot directly fatigue a freshly starting hand.',
        '', 'This activity proxy excludes free-flight motion off the screen and does not independently model all positioning precision. It is not a complete physiological account of fatigue. Each chart starts at its declared measurement onset with zero state; grid averages and terminal-boundary pressing are explicit numerical conventions. The other A demands remain unchanged in this controlled study.',
        '', '## Why the unknown-history intervals are valid','',
        'For constant driver, F(S,u,dt)=u+(S−u)exp(−dt/tau), choosing load tau when u>=S and recovery tau otherwise. In either branch it is increasing in both S and u, and continuous at u=S. Therefore the lowest/upper states are obtained by propagating lowest/upper states and the [0,1] bounds of missing saturated forcing. Subtracting independent hot/cold intervals is conservative about their correlation. During the first fresh window the histories are the same variable, so extra history is exactly zero rather than falsely acquiring interval width.',
        '', 'A known nonnegative local challenge preserves these bounds under multiplication and hand maximum; the upper-tail time mean is also monotone, so it preserves the interval order. Unknown local challenge stays unknown. Interval endpoints or midpoints never populate missing whole-chart features. Whole-chart point demand still requires a globally usable frozen replay and complete measurement support.',
        '', '## Alignment of existing developer clips','',
        'The existing density-separated fatigue focus tasks show a 16-second or 40-second context and ask about its last eight seconds. Their original frozen task definitions/predictions reset at the shown clip start. The preceding A continuation instead read full-chart history for these tasks. That historical mismatch is retained as an A issue; it is not relabelled valid calibration.',
        '', 'This study re-extracts activity at part.startMs, including partial-bin press counts, resets state there, and scores only focusStartMs/focusEndMs. It does not import hidden pre-clip pressing from a sliding count window. Whole-chart developer comparisons keep their full context. All answers remain unchanged and are development evidence.',
        '', '| Formula | Both local bounds available | Ordering identified | Agreement |','|---|---:|---:|---:|']
    for variant,s in audit['summary'].items():lines.append(f'| {variant} | {s["localBoundsAvailable"]} | {s["orderingIdentified"]} | {s["agreement"]} |')
    lines+=['', 'There are 18 original comparisons; unavailable and ambiguous cases remain explicit. Comparison tolerance is 5% of max(training reference, compared interval magnitudes). This is declared per formula scale and differs from the preceding raw-unit tolerance; changes in the above counts are not attributable solely to a new fatigue driver.',
        '', '| Formula | Public reference | Source |','|---|---:|---|']
    for variant,ref in audit['references'].items():lines.append(f'| {variant} | {fmt(ref)} | {audit["referenceSources"][variant]} |')
    lines+=['', 'No measurable accepted training-song endurance prototype was available if its source says training p90. Other axes retain their original training-anchor scales. A suitability score is never used as demand severity.',
        '', '## Controlled combination','',
        'All variants share one frozen non-endurance base. The second stage fits a positive common gain, offset and two nonnegative endurance terms with the original community-primary loss and training-only endpoint constraints. Other-axis ratios cannot be redistributed among the formula variants. The original legacy feature and its bounded-history implementation serve separate parity controls.',
        '', '| Variant | Community MAE | Macro | Worst grade | Official low MAE |','|---|---:|---:|---:|---:|']
    for e in result['experiments']:
        m=e['validation'];lines.append(f'| {e["name"]} | {fmt(m["community"]["overall"]["mae"])} | {fmt(m["community"]["macroMAE"])} | {fmt(m["community"]["worstBandMAE"])} | {fmt(m["official"]["low"]["mae"])} |')
    prior=result['precedingCandidate'];lines+=['',f'Untouched preceding candidate: community MAE {fmt(prior["community"]["overall"]["mae"])}, macro {fmt(prior["community"]["macroMAE"])}. All rejection and zero-weight results are retained.',
        '', '## Overall and per-grade errors','', '| Split | Target | n | MAE | Bias | Macro | Worst | Low MAE | High MAE |','|---|---|---:|---:|---:|---:|---:|---:|---:|']
    metrics={}
    for split,use in [('train',train),('validation',val)]:
        metrics[split]=report_metrics(rows,p,use,meta)
        for target in ('community','official'):
            m=metrics[split][target];a=m['overall'];lines.append(f'| {split} | {target} | {a["n"]} | {fmt(a["mae"])} | {fmt(a["bias"])} | {fmt(m["macroMAE"])} | {fmt(m["worstBandMAE"])} | {fmt(m["low"]["mae"])} | {fmt(m["high"]["mae"])} |')
    lines+=['','| Split | Target | Grade | n | MAE | Bias |','|---|---|---:|---:|---:|---:|']
    for split,ms in metrics.items():
        for target in ('community','official'):
            for band,a in ms[target]['bands'].items():lines.append(f'| {split} | {target} | {band} | {a["n"]} | {fmt(a["mae"])} | {fmt(a["bias"])} |')
    lines+=['','## Refitted omissions','', 'Each omission retrains the non-endurance base and calibration stage, including training-only preprocessing and constraints. No input is merely set to zero at inference.',
        '', '| Omitted | Status | Community MAE | ΔMAE |','|---|---|---:|---:|']
    for a in result['refittedAblations']:lines.append(f'| {a["omitted"]} | {a["status"]} | {fmt(a.get("validation",{}).get("community",{}).get("overall",{}).get("mae"))} | {fmt(a.get("deltaCommunityMAE"))} |')
    lines+=['','## Quality, techniques and specialist subsets','', '| Subset | Community n / MAE / bias | Official n / MAE / bias |','|---|---|---|']
    for label,targets in metrics['validation']['subsets'].items():
        columns=[' / '.join([str(targets[t]['n']),fmt(targets[t]['mae']),fmt(targets[t]['bias'])]) for t in ('community','official')];lines.append(f'| {label} | '+' | '.join(columns)+' |')
    lines+=['', 'Community relative to official direction/rank: `'+json.dumps(metrics['validation']['communityVsOfficial'])+'`.',
        '', '## Input coverage and baseline parity','', '| Official grade | n | Whole point E observed | Locally known seconds / total |','|---|---:|---:|---|']
    for band in range(7,13):
        cs=[c for c in audit['charts'] if c['officialBand']==band];lines.append(f'| {band} | {len(cs)} | {sum(c["features"][PRIMARY] is not None for c in cs)} | {sum(c["knownSeconds"] for c in cs):.1f} / {sum(c["totalSeconds"] for c in cs):.1f} |')
    lines+=['',f'Legacy maximum difference on observable matching complete-prefix samples: {audit["legacyMaximumAbsoluteDifference"]:.12g}. The grade coverage cannot establish reliability of unsupported high-level or multi charts. Missing measurements remain null; quality flags and history width are not difficulty predictors.',
        '', '## Weight, contribution and ranking stability','']
    s=result['stability'];lines+=[f'Both training stages and preprocessing were refitted by training family: {s["completed"]}/{s["requested"]} successful. All failures are retained in development.json. Numerical solver messages are not proof of infeasible mathematical constraints; quantiles below are conditional on successful refits.',
        '', '| Quantity | 5% | Median | 95% |','|---|---:|---:|---:|']
    for label,key in [('Prediction rank','predictionRankSpearmanQuantiles'),('Axis contribution rank','contributionRankSpearmanQuantiles')]:lines.append('| '+label+' | '+' | '.join(fmt(v) for v in s[key])+' |')
    lines+=['', '| Axis | Lower weight 5/50/95% | Upper weight 5/50/95% | Contribution 5/50/95% |','|---|---|---|---|'];count=len(model['features'])
    for i,axis in enumerate(model['features']):
        low=[s['parameterQuantiles'][j][i+1] for j in range(3)];high=[s['parameterQuantiles'][j][count+i+1] for j in range(3)];part=[s['meanAxisContributionQuantiles'][j][i] for j in range(3)]
        lines.append(f'| {axis} | '+' / '.join(fmt(v) for v in low)+' | '+' / '.join(fmt(v) for v in high)+' | '+' / '.join(fmt(v) for v in part)+' |')
    sens=result['snapshotSensitivity'];lines+=['', '## Predeclared alternate B snapshot','',f'Mean absolute prediction change {fmt(sens["meanAbsoluteChange"])}, p95 {fmt(sens["p95AbsoluteChange"])}, maximum {fmt(sens["maximumAbsoluteChange"])}. Same A model/AFF/labels; no B re-selection.',
        '', '| Primary quality | n | Mean absolute change |','|---|---:|---:|']
    for tier,a in sens['byQuality'].items():lines.append(f'| {tier} | {a["n"]} | {fmt(a["meanAbsoluteChange"])} |')
    lines+=['','| Alternate validation | n | MAE | Bias |','|---|---:|---:|---:|']
    for target in ('community','official'):
        a=sens['validation'][target]['overall'];lines.append(f'| {target} | {a["n"]} | {fmt(a["mae"])} | {fmt(a["bias"])} |')
    lines+=['', 'Full alternate grade/subset metrics are preserved in development.json.', '', '## Every developer comparison','', '| Task | Expected | Left bounds | Right bounds | Agreement |','|---|---|---|---|']
    for q in audit['pairs']:
        m=q['measurements'][PRIMARY];ranges=[' / '.join(fmt(m[side].get(k)) for k in ('lower','upper')) for side in ('left','right')]
        lines.append(f'| {q["task"]} | {q["answer"]} | {ranges[0]} | {ranges[1]} | {m["agreement"]} |')
    lines+=['', 'All original tasks, answers, context boundaries, empty cases and scales remain in endurance-audit.json. The unmatched tie is not repaired with a chart-specific rule.',
        '', '## Remaining A work','', 'Coordination dependence, Source-required aim/Arc boundaries, multi intensity calibration and the physical limitations above remain unresolved. The original Source object-exposure and centre-trajectory columns also retain their declared proxy meanings. No current candidate is automatically deployed or selected; the consumed first holdout cannot be reused for tuning.']
    (directory/'report.md').write_text('\n'.join(lines)+'\n');atomic_json(directory/'metrics.json',metrics)
    with (directory/'errors.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['chart_id','split','quality','official','community','preceding_prediction','candidate_prediction','official_error','community_error','endurance_observed'])
        for r,a,b,v in zip(rows,old,p,values[PRIMARY]):w.writerow([r['id'],r['split'],r['quality']['tier'],r['official'],r['community'],a,b,b-r['official'],b-r['community'] if r['community'] is not None else '',v['endurance'] is not None])
    print('Endurance report and complete development errors written')
