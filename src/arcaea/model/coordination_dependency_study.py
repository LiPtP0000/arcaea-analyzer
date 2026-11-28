"""Source-backed inter-hand coordination reconstruction; frozen development only."""
from pathlib import Path
from collections import defaultdict
import copy
import json
import time
import numpy as np
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections
from arcaea.demands.coordination_dependency import VERSION,PARAMETERS,VARIANTS,PRIMARY,measure


def annotations(contract):
    h=read(Path(contract['parentRun'])/'inputs/development-annotations.json');tasks={t['id']:t for t in h['annotation_tasks']};aspects={t['id']:t for t in h['aspect_tasks']};pairs=[];anchors=[]
    for answer,task in [(a,tasks[a['task_id']]) for a in h['annotations']]+[(a,aspects[a['task_id']]) for a in h['aspect_answers']]:
        p=json.loads(task['payload']);a=json.loads(answer['payload'])
        if p.get('axis')!='coordination':continue
        if 'right' in p and a.get('answer') in ('left','right','tie','equal'):pairs.append(dict(task=task['id'],left=p['left'],right=p['right'],answer=a['answer']))
        elif task.get('role')=='anchor' and 'rating' in a:anchors.append(dict(task=task['id'],part=p['left'],suitability=a['rating'],level=p.get('anchorLevel')))
    return pairs,anchors


def part_key(p):return json.dumps({k:p[k] for k in ('startMs','endMs','focusStartMs','focusEndMs','contextStartMs') if k in p},sort_keys=True)


def audit(directory,parent,limit=0):
    if parent is None:raise ValueError('Dependency audit requires an explicit --parent frozen development study')
    if (directory/'dependency-audit.json').exists():raise ValueError('Completed dependency audit is immutable')
    if not (directory/'contract.json').exists():
        parent=parent.resolve();c=copy.deepcopy(read(parent/'contract.json'))
        if any(r['split'] not in ('train','validation') for r in c['rows']):raise ValueError('Final-heldout rows are forbidden')
        atomic_json(directory/'protected-before.json',protections());c['parentDevelopment']=str(parent);c['coordinationDependencyMethod']=VERSION;c['coordinationDependencyParameters']=PARAMETERS
        for r in c['rows']:
            for key in ('localArtifact','featureArtifact','entryControlArtifact'):
                if r.get(key):r[key]=str((parent/r[key]).resolve())
            r['dependencyArtifact']='dependency/'+r['id'].replace(':','--')+'.json.gz'
        atomic_json(directory/'contract.json',c);atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
        atomic_json(directory/'protocol.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,
            factors=[dict(name='legacy',change='Frozen contact-start geometry, relative-velocity proxy and remembered crossing state'),
                dict(name='current-time',parent='legacy',change='Previously audited current-time path geometry only'),
                dict(name='rest-reset',parent='current-time',change='Reset crossing memory across full contact-union rest exceeding the existing recency gate'),
                dict(name='spatial-only',parent='rest-reset',change='Remove continuous relative-velocity term; keep measured hand-order inversion and transition'),
                dict(name='batch-spatial',parent='spatial-only',change='Observe simultaneous new contact poses together; maintain latest pose per physical finger'),
                dict(name='spatial-phase',parent='batch-spatial',change='Add bounded interleaving phase index from required Source pressing, averaged per opposite-hand cycle')],
            phaseDefinition='For each required press packet bracketed by consecutive opposite-hand packets, phi=(t-a)/(b-a), I=4*phi*(1-phi). Near synchronous packets have phi=0. Mean within each cycle; mean simultaneous cycles pointwise, integrated exactly into the timeline. No press-count/rate multiplier.',
            limitations='Temporal phase is an assumed structural interleaving index, not physiological cost or complete task independence. Synchronous precision, role transfer and differing continuous control remain incomplete. Spatial pose is conditional on the saved B plan.',
            selection='Primary fixed by semantic decomposition and construct tests before developer calibration or score fitting; no B reselection',
            contextPolicy='Manual clips omit phase cycles not fully contained in their shown context; local unknown support stays unknown. Required-press provenance failures mask two seconds. Whole-chart hand points require original globally usable replay.',
            modelPolicy='Common fixed non-coordination base and nonnegative two-piece coordination stage; same training loss/constraints/preprocessing; retain prior zero endurance and the exact parent other demands',
            scoreAcceptance='Improve community validation MAE against matched legacy without worse community macro/worst grade or official low-end MAE; this does not establish formula validity',
            finalHeldoutUsed=False,independentValidation=False,BModified=False))
    c=read(directory/'contract.json');pairs,anchors=annotations(c);parts=defaultdict(dict)
    for q in pairs:
        for side in ('left','right'):p=q[side];parts[p['chartId']][part_key(p)]=p
    for a in anchors:p=a['part'];parts[p['chartId']][part_key(p)]=p
    done=0;started=time.time()
    for row in c['rows']:
        target=directory/row['dependencyArtifact']
        if target.exists():continue
        guard_resources();folder=Path(row['frozenInput']);source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz');local=read(Path(row['localArtifact']));m=measure(source,plan,local,PARAMETERS)
        known=np.asarray(m['known']['legacy']);old=np.asarray([e['values']['coordination'] if k else 0. for e,k in zip(local['evidence'],known)]);parity=float(np.max(abs(old[known]-np.asarray(m['curves']['legacy'])[known]))) if known.any() else 0.
        if parity>1e-10:raise ValueError('Frozen coordination parity failed: '+row['id'])
        features={v:m['aggregate']({},v)['value'] if row['quality']['usable'] else None for v in VARIANTS};alternate={v:None for v in VARIANTS};saved=read(folder/'features.json.gz')
        if saved['alternate']['quality']['usable']:
            from arcaea.demands.local_evidence import measure_local
            ap=read(folder/'alternate.json.gz');al=measure_local(source,ap,saved['alternate'],c['formulas']);am=measure(source,ap,al,PARAMETERS);alternate={v:am['aggregate']({},v)['value'] for v in VARIANTS}
        serial={k:v for k,v in m.items() if not callable(v)};serial['contactSources']=local['contactSources']
        write_gz(target,dict(version=VERSION,features=features,alternate=alternate,ledger=serial,legacyParity=parity,
            clips={key:{v:m['aggregate'](p,v) for v in VARIANTS} for key,p in parts.get(row['id'],{}).items()}))
        done+=1
        if done%50==0:print(f'Coordination dependency: {done} new charts; {time.time()-started:.1f}s',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['dependencyArtifact']).exists() for r in c['rows']);atomic_json(directory/'checkpoint.json',dict(stage='coordination-dependency-measuring',completed=completed,total=len(c['rows']),goalComplete=False,finalHeldoutUsed=False))
    if completed<len(c['rows']):print(f'Pending dependency charts: {len(c["rows"])-completed}');return
    cache={};charts=[];row_index={r['id']:r for r in c['rows']}
    for r in c['rows']:
        d=read(directory/r['dependencyArtifact']);cache[r['id']]=d['clips'];l=d['ledger'];charts.append(dict(id=r['id'],split=r['split'],officialBand=int(r['official']),quality=r['quality']['tier'],features=d['features'],legacyParity=d['legacyParity'],
            packets=len(l['packets']),cycles=len(l['cycles']),missingPressProvenance=len(l['missingPressProvenance']),stateResets=sum(e['stateReset'] for e in l['events']['reset'])))
    def clip(p,v):return cache.get(p.get('chartId'),{}).get(part_key(p),{}).get(v,dict(value=None,reason='outside-development-partitions'))
    refs={v:None for v in VARIANTS}
    for v in VARIANTS:
        accepted=[]
        for a in anchors:
            q=clip(a['part'],v);a.setdefault('measurements',{})[v]=q;r=row_index.get(a['part'].get('chartId'))
            if r and r['split']=='train' and a['suitability']>=4 and a['level'] in ('medium','high') and q['value'] is not None and q['value']>0:accepted.append(q['value']*(2 if a['level']=='medium' else 1))
        if accepted:refs[v]=float(np.median(accepted))
    for q in pairs:
        q['measurements']={}
        for v in VARIANTS:
            l,r=clip(q['left'],v),clip(q['right'],v);agreement=None
            if l['value'] is not None and r['value'] is not None:
                a,b=l['value'],r['value'];tol=.05*max(1.,abs(a),abs(b));agreement=abs(a-b)<=tol if q['answer'] in ('tie','equal') else a>b+tol if q['answer']=='left' else b>a+tol
            q['measurements'][v]=dict(left=l,right=r,agreement=agreement)
    summary={v:dict(total=len(pairs),measured=sum(q['measurements'][v]['agreement'] is not None for q in pairs),agreement=sum(q['measurements'][v]['agreement'] is True for q in pairs)) for v in VARIANTS}
    atomic_json(directory/'dependency-audit.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,charts=charts,pairs=pairs,anchors=anchors,anchorReferences=refs,summary=summary,
        finalHeldoutUsed=False,independentValidation=False,modelFitting=False))
    atomic_json(directory/'checkpoint.json',dict(stage='coordination-dependency-audited',charts=len(charts),goalComplete=False,finalHeldoutUsed=False,nextAction='Inspect all construct and developer evidence, then run matched controlled fitting without changing frozen inputs'))
    print('Coordination developer comparisons: '+str(summary))


def dataset(directory):
    from arcaea.model.entry_control_study import dataset as parent_dataset
    c=read(directory/'contract.json');parent=read(directory/'parent-model.json')
    if parent.get('featureVersion')!='independent-demand-timeline/9':raise ValueError('Explicit preceding entry/control feature contract required')
    c,old,alt,meta,emodel=parent_dataset(directory,Path(c['frozenEnduranceStudy']));entry=parent['formulas']['entryControl']['variant'];values={v:[] for v in VARIANTS};alternates={v:[] for v in VARIANTS}
    for r,f,a in zip(c['rows'],old[entry],alt[entry]):
        d=read(directory/r['dependencyArtifact'])
        for v in VARIANTS:values[v].append(dict(f,coordination=d['features'][v]));alternates[v].append(dict(a,coordination=d['alternate'][v]))
    return c,values,alternates,meta


def fit(directory,replicates=200):
    from collections import Counter
    from scipy.stats import spearmanr
    from arcaea.model.independent import DIRECT,HAND,predict,report_metrics,design,matrix
    from arcaea.model.independent_refine import fit_balanced
    from arcaea.model.constrained_axis import fit as joint
    if (directory/'development.json').exists():raise ValueError('Completed dependency fits are immutable')
    c,values,alt,meta=dataset(directory);rows=c['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train;parent=read(directory/'parent-model.json');audit=read(directory/'dependency-audit.json');keys=[k for k in parent['features'] if k!='coordination'];refs=parent['anchorReferences']
    settings=dict(kind=parent['method'],quality_weighted=parent['qualityWeighted'],endpoint_bound=parent['endpointBound']);base=fit_balanced(values['legacy'],rows,train,keys,refs,**settings);atomic_json(directory/'frozen-other-axis-base.json',base)
    def ref(v):
        value=refs.get('coordination') if v=='legacy' else audit['anchorReferences'][v]
        return {'coordination':value} if value else {}
    models={};experiments=[]
    for v in VARIANTS:
        guard_resources();b=joint(values[v],rows,train,base,['coordination'],ref(v));b.update(modelVersion=directory.name+'-'+v,featureVersion='independent-demand-timeline/10',
            formulas=dict(parent['formulas'],**(dict(coordinationDependency=dict(method=VERSION,variant=v,**PARAMETERS)) if v!='legacy' else {})),
            nonPredictiveAxes=parent['nonPredictiveAxes'],inputContract='contract.json',freshIndependentEvaluation=False,annotationUse='Existing developer calibration and training anchors, not independent validation')
        p=predict(values[v],b);m=report_metrics(rows,p,val,meta);models[v]=b;experiments.append(dict(name=v,validation=m,training=report_metrics(rows,p,train,meta),stageParameters=b['stageParameters'],solver=b['stageSolver']));atomic_json(directory/'models'/(v+'.json'),b)
        print(f'{v}: community MAE={m["community"]["overall"]["mae"]:.6f}, macro={m["community"]["macroMAE"]:.6f}, stage={b["stageParameters"]}',flush=True)
    selected=models[PRIMARY];p=predict(values[PRIMARY],selected);baseline=experiments[0]['validation'];current=experiments[-1]['validation'];accepted=(current['community']['overall']['mae']<baseline['community']['overall']['mae'] and current['community']['macroMAE']<=baseline['community']['macroMAE'] and current['community']['worstBandMAE']<=baseline['community']['worstBandMAE'] and current['official']['low']['mae']<=baseline['official']['low']['mae'])
    selected.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Semantic Source inter-hand phase primary fixed before total fits; matched spatial controls retained');atomic_json(directory/'candidate.json',selected)
    result=dict(version=VERSION,primary=PRIMARY,experiments=experiments,developmentCriteriaPassed=accepted,refittedAblations=[],precedingCandidate=report_metrics(rows,predict(values['legacy'],parent),val,meta),finalHeldoutUsed=False,freshIndependentEvaluation=False)
    usable=np.asarray([r['quality']['usable'] for r in rows]);conditional=[]
    try:
        cb=fit_balanced(values['legacy'],rows,train&usable,keys,refs,**settings)
        for v in VARIANTS:
            b=joint(values[v],rows,train&usable,cb,['coordination'],ref(v));q=predict(values[v],b);conditional.append(dict(name=v,validation=report_metrics(rows,q,val&usable,meta),stageParameters=b['stageParameters'],solver=b['stageSolver']));atomic_json(directory/'conditional'/(v+'.json'),b)
        b=joint(values[PRIMARY],rows,train&usable,cb,[],{});q=predict(values[PRIMARY],b);conditional.append(dict(name='coordination-omitted-refit',validation=report_metrics(rows,q,val&usable,meta),stageParameters=b['stageParameters'],solver=b['stageSolver']));atomic_json(directory/'conditional/coordination-omitted-refit.json',b)
        result['conditionalHandStudy']=dict(status='fitted',trainingCharts=int((train&usable).sum()),validationCharts=int((val&usable).sum()),experiments=conditional,scope='Both stages and preprocessing refitted on globally replay-usable training rows only; shared conditional base, original grouped split; replay support is not optimal-human-hand proof')
    except ValueError as error:result['conditionalHandStudy']=dict(status='failed-fit',reason=str(error),experiments=conditional)
    for omitted in DIRECT+HAND:
        guard_resources()
        try:
            ab=fit_balanced(values['legacy'],rows,train,[k for k in keys if k!=omitted],refs,**settings);axes=[] if omitted=='coordination' else ['coordination'];b=joint(values[PRIMARY],rows,train,ab,axes,ref(PRIMARY) if axes else {});q=predict(values[PRIMARY],b);m=report_metrics(rows,q,val,meta)
            result['refittedAblations'].append(dict(omitted=omitted,status='refitted-fixed-zero-control' if omitted=='endurance' else 'refitted',validation=m,deltaCommunityMAE=m['community']['overall']['mae']-current['community']['overall']['mae']));atomic_json(directory/'ablations'/(omitted+'.json'),b)
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='failed-fit',reason=str(error)))
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261202);weights=[];parts=[];ranks=[];failures=[];certificates=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Coordination family refits: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));ii=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])];rr=[rows[i] for i in ii];tt=np.ones(len(ii),bool)
        try:
            ab=fit_balanced([values['legacy'][i] for i in ii],rr,tt,keys,refs,**settings);b=joint([values[PRIMARY][i] for i in ii],rr,tt,ab,['coordination'],ref(PRIMARY));q=predict(values[PRIMARY],b)
            weights.append(b['parameters']);parts.append((design(matrix(values[PRIMARY],b['features']),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(p[val],q[val]).statistic));certificates.append(b['stageSolver'])
        except ValueError as error:failures.append(dict(replicate=rep,reason=str(error)))
    stability=dict(requested=replicates,completed=len(weights),failed=failures,solverCertificates=certificates,scope='Training-family refits of both stages and preprocessing; developer anchor units fixed')
    if weights:
        k=len(selected['features']);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:];central=(design(matrix(values[PRIMARY],selected['features']),selected)*np.asarray(selected['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:]
        stability.update(parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks));result['stability']=stability
    q=predict(alt[PRIMARY],selected);delta=abs(q-p);result['snapshotSensitivity']=dict(meanAbsoluteChange=float(delta.mean()),p95AbsoluteChange=float(np.quantile(delta,.95)),maximumAbsoluteChange=float(delta.max()),validation=report_metrics(rows,q,val,meta),byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(delta[[r['quality']['tier']==tier for r in rows]].mean())) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)})
    atomic_json(directory/'development.json',result)
    for r,f in zip(rows,values[PRIMARY]):
        record=read(Path(r['featureArtifact']));d=read(directory/r['dependencyArtifact']);record['features']=f
        if f['coordination'] is not None:
            for e,v in zip(record['evidence'],d['ledger']['curves'][PRIMARY]):e['values']['coordination']=v
        r['featureArtifact']='features/'+r['id'].replace(':','--')+'.json.gz';write_gz(directory/r['featureArtifact'],record)
    c['featureVersion']='independent-demand-timeline/10';atomic_json(directory/'contract.json',c);atomic_json(directory/'checkpoint.json',dict(stage='coordination-dependency-model-developed',goalComplete=False,finalHeldoutUsed=False,developmentCriteriaPassed=accepted,nextAction='Complete independent measurement reconciliation, software tests, complete metrics/ablation report and separate acceptance audit'))
    print('Coordination matched prediction criterion: '+str(accepted))


def render(directory):
    import csv
    from arcaea.model.independent import predict,report_metrics,populations
    c,values,alternate,meta=dataset(directory);rows=c['rows'];a=read(directory/'dependency-audit.json');d=read(directory/'development.json');model=read(directory/'candidate.json');train=np.asarray([r['split']=='train' for r in rows]);p=predict(values[PRIMARY],model);old=predict(values['legacy'],read(directory/'parent-model.json'));alt=predict(alternate[PRIMARY],model)
    metrics={name:report_metrics(rows,q,use,meta) for name,q,use in [('train',p,train),('validation',p,~train),('alternateValidation',alt,~train)]}
    for name,q,use in [('train',p,train),('validation',p,~train),('alternateValidation',alt,~train)]:
        common=use&np.asarray([r['community'] is not None and r['community']!=r['official'] for r in rows]);truth=np.asarray([r['community']-r['official'] for r,u in zip(rows,common) if u]);pred=q[common]-np.asarray([r['official'] for r,u in zip(rows,common) if u]);metrics[name]['communityVsOfficial'].update(nonzeroCount=int(common.sum()),nonzeroOnlyDirectionAgreement=float(np.mean(np.sign(truth)==np.sign(pred))) if common.any() else None)
    baseline=predict(values['legacy'],read(directory/'models/legacy.json'));groups=sorted({r['group'] for r,u in zip(rows,~train) if u});counts=np.zeros(len(groups));sums=counts.copy();index={g:i for i,g in enumerate(groups)}
    for r,x,y,u in zip(rows,p,baseline,~train):
        if u and r['community'] is not None:i=index[r['group']];counts[i]+=1;sums[i]+=abs(x-r['community'])-abs(y-r['community'])
    draw=np.random.default_rng(20261203).multinomial(len(groups),np.full(len(groups),1/len(groups)),size=5000);den=draw@counts;deltas=(draw@sums)[den>0]/den[den>0];uncertainty=dict(meanAbsoluteErrorDelta=float(sums.sum()/counts.sum()),pairedValidationFamily95Interval=np.quantile(deltas,[.025,.975]).tolist(),replicates=len(deltas),scope='Fixed fitted models on reused validation families, not independent evaluation or model selection')
    metrics['comparisonUncertainty']=uncertainty
    conditional_uncertainty=None
    if d['conditionalHandStudy']['status']=='fitted':
        cp=predict(values[PRIMARY],read(directory/'conditional'/(PRIMARY+'.json')));cb=predict(values['legacy'],read(directory/'conditional/legacy.json'));cn=counts*0;cs=counts*0
        for r,x,y,u in zip(rows,cp,cb,~train):
            if u and r['quality']['usable'] and r['community'] is not None:i=index[r['group']];cn[i]+=1;cs[i]+=abs(x-r['community'])-abs(y-r['community'])
        den=draw@cn;delta=(draw@cs)[den>0]/den[den>0];conditional_uncertainty=dict(n=int(cn.sum()),meanAbsoluteErrorDelta=float(cs.sum()/cn.sum()),pairedValidationFamily95Interval=np.quantile(delta,[.025,.975]).tolist(),scope='Fixed conditional models on reused validation; tiny conditional sample, not independent validation or coefficient stability evidence')
        metrics['conditionalComparisonUncertainty']=conditional_uncertainty
    atomic_json(directory/'metrics.json',metrics);atomic_json(directory/'populations.json',populations(rows,meta));f=lambda x:'—' if x is None else f'{x:.4f}'
    lines=['# Source-backed inter-hand coordination reconstruction','',
        'The original 510 training / 100 validation charts, frozen AFF/B plans, labels and family splits are unchanged. The consumed r1 final holdout is not reopened. All annotation results are developer calibration, not independent validation.','',
        '## Outcome','',f'Primary `{PRIMARY}`; matched prediction criterion **{d["developmentCriteriaPassed"]}**. No deployment or active selector change. Formula validity and software correctness are separate in acceptance.json.',
        '', '## Definition, units, zero and neighboring demands','',
        'Spatial coordination measures current left/right hand-order inversion X=max(0,xL−xR), plus changes of this inversion at observed input events. Units are normalized screen-coordinate differences. It is a conditional pose relationship, not two independent movement loads. The contact-union work episode ends after a full rest exceeding eventRecencyMs. Crossing memory resets there. Simultaneous new contacts are updated together before observing either hand, using the most recent contact of each physical finger and a per-hand mean. Raw B contacts and paths are unchanged.',
        '', 'The temporal hypothesis measures departure from synchronous pressing. Same-hand required tap/sky presses are grouped within packetMs. Each own-hand packet bracketed by consecutive opposite-hand packets has phase phi=(t−a)/(b−a), index I=4phi(1−phi), with near-synchronous packets assigned zero. Cycle means avoid multiplying the index by the number of own-hand presses. Concurrent cycles are averaged pointwise and integrated exactly into each timeline bin. Units are dimensionless, in [0,1]; no rate, speed or displacement multiplies this index.',
        '', 'The primary local curve is spatial constraint plus temporalWeight times this interleaving index. Its whole-chart summary uses the upper tailFraction of time with at least minimumSupportSeconds support. The candidate supplies all parameters. Density measures busyness; burst measures single-hand activation cadence; Aim and Arc measure each hand motion; rhythm measures AFF temporal organization without hand assignment. This index instead requires the saved division of those actions between hands.',
        '', 'True-zero cases include one-hand-only work, uncrossed synchronous pressing and noninterfering independent continuous movement without discrete interleaving. Uniform timing scaling within the declared period/packet gates preserves the phase index. Mirroring with hand swap, duplicate same-hand simultaneous presses and exact overlap integration are construct checks. Empty event sets do not manufacture an intercept.',
        '', 'This is not a complete coordination formula: synchronous precision, hand role transfer, different continuous control tasks and a physiological timing model remain missing. A larger index is a declared interleaving-structure hypothesis, not a proven motor cost. Spatial event memory can persist through prolonged one-hand work inside one contact-union episode; only full-rest reset is repaired in this round. The full-chart spatial context is retained for developer clips; phase brackets outside the shown clip context are omitted. These limitations prevent blanket validity claims.',
        '', 'Unknown hand support or required-press provenance stays unknown. Whole-chart points still require the frozen global replay usability decision. B quality supplies strata, not a difficulty feature or a replacement difficulty label.',
        '', '## Attributable factor sequence','', '| Variant | Change from its parent |','|---|---|']
    for factor in read(directory/'protocol.json')['factors']:lines.append(f'| {factor["name"]} | {factor["change"]} |')
    lines+=['', 'The batched-pose factor arose from a construct counterexample: translating both simultaneous targets together creates a false crossing when one new hand is compared with the other old hand. It was corrected before annotation calibration and total fitting. All earlier factors remain, including failures.',
        '', '## Existing developer calibration','', '| Variant | Measured / total | Agreement |','|---|---:|---:|']
    for v,s in a['summary'].items():lines.append(f'| {v} | {s["measured"]} / {s["total"]} | {s["agreement"]} |')
    lines+=['', 'Comparison tolerance is 5% of max(1, the two raw magnitudes), matching the preceding coordination audit. Unavailable cases, unchanged answers, anchors and reasons are retained in dependency-audit.json. Training-only accepted anchors set optional common units; otherwise training positive p90 is used.',
        '', '| Task | Expected | Left | Right | Agreement |','|---|---|---:|---:|---|']
    for q in a['pairs']:
        z=q['measurements'][PRIMARY];lines.append(f'| {q["task"]} | {q["answer"]} | {f(z["left"]["value"])} | {f(z["right"]["value"])} | {z["agreement"]} |')
    lines+=['', '## Controlled score fits','',
        'Every variant has the same frozen non-coordination base. Only common gain/offset and two nonnegative coordination slopes change. Original training-only preprocessing, community-primary loss, official auxiliary loss and endpoint constraints are preserved. Endurance remains non-predictive following the preceding zero-support decision, so its old coordination-containing driver cannot leak into the base. Other demands use exactly the preceding r6 effective measurements; their unresolved validity is not repaired by this experiment.',
        '', 'Primary stage parameters (offset, gain, lower coordination slope, upper slope): `'+json.dumps(model['stageParameters'])+'`. Verified convex-QP certificates establish the numerical optimum only.',
        '', '| Variant | Community MAE | Macro | Worst grade | Official low MAE |','|---|---:|---:|---:|---:|']
    for e in d['experiments']:
        z=e['validation'];lines.append(f'| {e["name"]} | {f(z["community"]["overall"]["mae"])} | {f(z["community"]["macroMAE"])} | {f(z["community"]["worstBandMAE"])} | {f(z["official"]["low"]["mae"])} |')
    prior=d['precedingCandidate'];lines+=['',f'Untouched preceding candidate community MAE: {f(prior["community"]["overall"]["mae"])}; macro: {f(prior["community"]["macroMAE"])}.',
        '', 'Fixed-model paired validation-family uncertainty: `'+json.dumps(uncertainty)+'`.',
        '', '## Refits on trustworthy whole-chart hands only','',
        'Both stages and preprocessing are independently refitted on the original replay-usable training subset. Variants share a fixed conditional base, and coordination omission is retrained. This supplements whole-corpus metrics, without claiming representative high-end or necessary-multi coverage.',
        '', '| Conditional variant | Community n | MAE | Macro | Official n | MAE |','|---|---:|---:|---:|---:|---:|']
    conditional=d['conditionalHandStudy']
    for e in conditional.get('experiments',[]):
        z=e['validation'];lines.append(f'| {e["name"]} | {z["community"]["overall"]["n"]} | {f(z["community"]["overall"]["mae"])} | {f(z["community"]["macroMAE"])} | {z["official"]["overall"]["n"]} | {f(z["official"]["overall"]["mae"])} |')
    lines+=['', 'Conditional status and chart counts: `'+json.dumps({k:v for k,v in conditional.items() if k!='experiments'})+'`. Full per-grade, endpoint, bias and subset results are in development.json. A failed fit remains explicit rather than dropping its result.',
        '', 'Paired conditional validation-family diagnostic: `'+json.dumps(conditional_uncertainty)+'`. Conditional coefficients have not received a separate stability bootstrap; the 200 refits below concern the whole-corpus candidate.',
        '', '## Overall, grade and endpoint errors','', '| Split | Target | n | MAE | Bias | Macro | Worst | Low MAE / bias | High MAE / bias |','|---|---|---:|---:|---:|---:|---:|---|---|']
    for split in ('train','validation'):
        for target in ('community','official'):
            z=metrics[split][target];o=z['overall'];lines.append(f'| {split} | {target} | {o["n"]} | {f(o["mae"])} | {f(o["bias"])} | {f(z["macroMAE"])} | {f(z["worstBandMAE"])} | {f(z["low"]["mae"])} / {f(z["low"]["bias"])} | {f(z["high"]["mae"])} / {f(z["high"]["bias"])} |')
    lines+=['', '| Split | Target | Grade | n | MAE | Bias |','|---|---|---:|---:|---:|---:|']
    for split in ('train','validation'):
        for target in ('community','official'):
            for grade,z in metrics[split][target]['bands'].items():lines.append(f'| {split} | {target} | {grade} | {z["n"]} | {f(z["mae"])} | {f(z["bias"])} |')
    lines+=['', 'Low is below 9 and high is at least 11. Empty community low-end and small extreme-grade samples cannot validate endpoint behavior. Signed biases expose shrinkage toward the middle.',
        '', 'Community-minus-official direction and rank: `'+json.dumps(metrics['validation']['communityVsOfficial'])+'`. The inherited direction field includes zero deltas; nonzeroOnlyDirectionAgreement excludes them. The negative delta-rank correlation means this candidate still fails to reproduce the requested community-versus-official ordering trend.',
        '', '## Quality, techniques and specialist subsets','', '| Validation subset | Community n / MAE / bias | Official n / MAE / bias |','|---|---|---|']
    for label,targets in metrics['validation']['subsets'].items():lines.append('| '+label+' | '+' | '.join(' / '.join([str(targets[t]['n']),f(targets[t]['mae']),f(targets[t]['bias'])]) for t in ('community','official'))+' |')
    lines+=['', 'Subsets and specialist membership retain the original physical definitions and training-frozen scales. Full populations.json reports quality-tier grade, difficulty, technique and split distributions. Necessary-multi charts remain unsupported for whole-chart hand features; no simple-only subset is described as representative of the full library.',
        '', '| Official grade | Charts | Coordination observed | Missing press provenance records |','|---|---:|---:|---:|']
    for grade in sorted({x['officialBand'] for x in a['charts']}):
        cs=[x for x in a['charts'] if x['officialBand']==grade];lines.append(f'| {grade} | {len(cs)} | {sum(x["features"][PRIMARY] is not None for x in cs)} | {sum(x["missingPressProvenance"] for x in cs)} |')
    lines+=['', '## Retrained omissions','', 'Each omission retrains the base, preprocessing and remaining stage under identical partitions and loss. Endurance is an explicit retrained zero-weight control, never an inference-zero shortcut.',
        '', '| Omitted | Status | Community MAE | ΔMAE |','|---|---|---:|---:|']
    for z in d['refittedAblations']:lines.append(f'| {z["omitted"]} | {z["status"]} | {f(z.get("validation",{}).get("community",{}).get("overall",{}).get("mae"))} | {f(z.get("deltaCommunityMAE"))} |')
    s=d['stability'];lines+=['', '## Weight, contribution and rank stability','',f'Both stages and preprocessing refitted by training family: {s["completed"]}/{s["requested"]} successful. Failures and numerical certificates are retained in development.json. Quantiles are conditional on successful fits and fixed developer anchor units.',
        '', '| Quantity | 5% | Median | 95% |','|---|---:|---:|---:|']
    for title,key in [('Prediction rank','predictionRankSpearmanQuantiles'),('Axis contribution rank','contributionRankSpearmanQuantiles')]:
        if key in s:lines.append('| '+title+' | '+' | '.join(f(z) for z in s[key])+' |')
    lines+=['', '| Axis | Lower weight 5/50/95% | Upper weight 5/50/95% | Mean contribution 5/50/95% |','|---|---|---|---|'];n=len(model['features'])
    if 'parameterQuantiles' in s:
        for i,axis in enumerate(model['features']):
            cols=[[s['parameterQuantiles'][j][i+1] for j in range(3)],[s['parameterQuantiles'][j][n+i+1] for j in range(3)],[s['meanAxisContributionQuantiles'][j][i] for j in range(3)]];lines.append('| '+axis+' | '+' | '.join(' / '.join(f(z) for z in col) for col in cols)+' |')
    sens=d['snapshotSensitivity'];lines+=['', '## Frozen alternate B','',f'Mean absolute prediction change {f(sens["meanAbsoluteChange"])}, p95 {f(sens["p95AbsoluteChange"])}, maximum {f(sens["maximumAbsoluteChange"])}. Same A parameters/AFF/labels and original alternate snapshot, without reselection.',
        '', '| Original B quality | n | Mean absolute prediction change |','|---|---:|---:|']
    for tier,z in sens['byQuality'].items():lines.append(f'| {tier} | {z["n"]} | {f(z["meanAbsoluteChange"])} |')
    lines+=['', '| Alternate validation target | n | MAE | Bias |','|---|---:|---:|---:|']
    for target in ('community','official'):
        z=metrics['alternateValidation'][target]['overall'];lines.append(f'| {target} | {z["n"]} | {f(z["mae"])} | {f(z["bias"])} |')
    lines+=['', 'Every alternate grade, subset, endpoint and community-direction metric is retained in metrics.json.',
        '', '## Artifacts and limits','',
        'contract.json resolves the original frozen inputs, reused annotation sources and effective features. dependency/*.json.gz records required Source packets, phase brackets and events, contact IDs, work episodes, component curves and masks. The English a-study explain CLI reconciles all segment and imputed contributions and links the dependency artifact. candidate.json, models/, bootstrap.npz, errors.csv and acceptance.json preserve the experimental result. The full 728-chart baseline remains in r1.',
        '', 'No active-model selection, deployment, annotation write, B search, game-rule change, execution repricing or final-holdout re-evaluation is performed. Coordination remains incomplete, and the inherited Aim/Arc, multi intensity and fatigue limitations remain explicit.']
    (directory/'report.md').write_text('\n'.join(lines)+'\n')
    with (directory/'errors.csv').open('w',newline='') as out:
        w=csv.writer(out);w.writerow(['chart_id','split','B_quality','official','community','preceding_prediction','candidate_prediction','alternate_prediction','official_error','community_error','coordination_observed'])
        for r,x,y,z,v in zip(rows,old,p,alt,values[PRIMARY]):w.writerow([r['id'],r['split'],r['quality']['tier'],r['official'],r['community'],x,y,z,y-r['official'],y-r['community'] if r['community'] is not None else '',v['coordination'] is not None])
    print('Coordination report and complete development diagnostics written')
