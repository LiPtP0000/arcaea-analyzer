"""Frozen local-multi evidence, independent from whole-library B acceptance."""
from pathlib import Path
from collections import defaultdict,Counter
import copy,json,time
import numpy as np
from arcaea.model.independent import read,write_gz,protections
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.demands.multi_evidence import VERSION,PARAMETERS,VARIANTS,PRIMARY,measure


def annotations(c):
    h=read(Path(c['parentRun'])/'inputs/development-annotations.json');tasks={t['id']:t for t in h['annotation_tasks']};aspects={t['id']:t for t in h['aspect_tasks']};pairs=[];anchors=[]
    for answer,task in [(a,tasks[a['task_id']]) for a in h['annotations']]+[(a,aspects[a['task_id']]) for a in h['aspect_answers']]:
        p=json.loads(task['payload']);a=json.loads(answer['payload'])
        if p.get('axis')!='multi':continue
        if 'right' in p and a.get('answer') in ('left','right','tie','equal'):pairs.append(dict(task=task['id'],left=p['left'],right=p['right'],answer=a['answer']))
        elif task.get('role')=='anchor' and 'rating' in a:anchors.append(dict(task=task['id'],part=p['left'],suitability=a['rating'],level=p.get('anchorLevel')))
    return pairs,anchors


def part_key(p):return json.dumps({k:p[k] for k in ('startMs','endMs','focusStartMs','focusEndMs') if k in p},sort_keys=True)


def audit(directory,parent,limit=0):
    if parent is None:raise ValueError('Multi evidence audit requires an explicit --parent')
    if (directory/'multi-evidence-audit.json').exists():raise ValueError('Completed audit is immutable')
    if not (directory/'contract.json').exists():
        parent=parent.resolve();c=copy.deepcopy(read(parent/'contract.json'))
        if any(r['split'] not in ('train','validation') for r in c['rows']):raise ValueError('Final-heldout rows forbidden')
        if not (directory/'protected-before.json').exists():atomic_json(directory/'protected-before.json',protections())
        c['parentDevelopment']=str(parent);c['multiEvidenceMethod']=VERSION;c['multiEvidenceParameters']=PARAMETERS
        for r in c['rows']:
            for k in ('localArtifact','featureArtifact','entryControlArtifact','dependencyArtifact'):
                if r.get(k):r[k]=str((parent/r[k]).resolve())
            r['multiEvidenceArtifact']='multi-evidence/'+r['id'].replace(':','--')+'.json.gz'
        atomic_json(directory/'contract.json',c);atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
        atomic_json(directory/'protocol.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,
            factors=[dict(name='legacy-frozen',change='Exact original conditional multi feature; old risk/time localization and all-contact intensity scope'),
                dict(name='localized-risk-gate',parent='legacy-frozen',change='Correct start/end, time, contact and Source interval localization; retain risk exclusion'),
                dict(name='localized-hard-gate',parent='localized-risk-gate',change='Keep risks as strata only; retain hard failures, ambiguous and unknown local evidence'),
                dict(name='verified-source-gate',parent='localized-hard-gate',change='Require packet or continuous-control Source premises, actual unique hits, distinct fingers, lifetime, acceptance geometry, admitted extras and complete support context'),
                dict(name='required-interval',parent='verified-source-gate',change='For control-only certificates use the proved shared required span rather than the exported midpoint; down-plus-control certificates remain packet-sized'),
                dict(name='packet-only',parent='required-interval',change='Restrict every intensity term to contacts consuming the certified task, including verified continuously held controls; unrelated motion and ordinary neighboring presses cannot inflate it')],
            selection='Registered no-roll Source evidence and execution quality only, never label, chart name or A error; primary fixed before developer comparison and score fits',
            scope='Conditional intensity of the existing registered certified family. Whole-family scalar requires every known certificate; partial observations stay local. Missing other hand demands remain null.',
            limitations='The frozen development portfolio contains discrete no-roll and control-plus-down certificates, but no three-control-only sustained certificate. Source necessity/protection premises remain the frozen registered-family inputs. Geometric-width, relative-motion, transition-count and 250ms packet footprint proxies remain experimental.',
            scoreAcceptance='Improve community validation MAE versus matched legacy without worse community macro/worst grade or official low-end MAE; formula validity remains separate',
            finalHeldoutUsed=False,independentValidation=False,BModified=False))
    c=read(directory/'contract.json');pairs,anchors=annotations(c);parts=defaultdict(dict)
    for q in pairs:
        for side in ('left','right'):p=q[side];parts[p['chartId']][part_key(p)]=p
    for a in anchors:p=a['part'];parts[p['chartId']][part_key(p)]=p
    started=time.time();done=0
    for r in c['rows']:
        target=directory/r['multiEvidenceArtifact']
        if target.exists():continue
        guard_resources();record=read(Path(r['featureArtifact']));local=read(Path(r['localArtifact']));folder=Path(r['frozenInput']);saved=read(folder/'features.json.gz')
        source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz');text=(folder/'chart.aff').read_text();measured=measure(source,plan,text,record,local,c['formulas'],PARAMETERS)
        af=saved['alternate'];ap=read(folder/'alternate.json.gz')
        from arcaea.demands.local_evidence import measure_local
        # Reuse fixed local masks; this evaluates the supplied alternate and
        # neither repairs it nor reselects the B snapshot.
        al=measure_local(source,ap,af,c['formulas']) if af['necessaryMulti'] else dict(local,evidence=[dict(e,values=dict(multi=0. if af['quality']['usable'] else None)) for e in local['evidence']],dirtyIntervals=[],unlocalized=[])
        am=measure(source,ap,text,af,al,c['formulas'],PARAMETERS)
        serial={k:v for k,v in measured.items() if not callable(v)}
        write_gz(target,dict(version=VERSION,features=measured['features'],alternate=am['features'],ledger=serial,
            alternateAvailability=am['availability'],clips={key:{v:measured['aggregate'](p,v) for v in VARIANTS} for key,p in parts.get(r['id'],{}).items()}))
        done+=1
        if done%50==0:print(f'Local multi evidence: {done} new charts; {time.time()-started:.1f}s',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['multiEvidenceArtifact']).exists() for r in c['rows']);atomic_json(directory/'checkpoint.json',dict(stage='multi-evidence-measuring',completed=completed,total=len(c['rows']),goalComplete=False,finalHeldoutUsed=False))
    if completed<len(c['rows']):print(f'Pending multi evidence charts: {len(c["rows"])-completed}');return
    clips={};charts=[];rows={r['id']:r for r in c['rows']}
    for r in c['rows']:
        d=read(directory/r['multiEvidenceArtifact']);l=d['ledger'];clips[r['id']]=d['clips'];charts.append(dict(id=r['id'],split=r['split'],officialBand=int(r['official']),quality=r['quality']['tier'],features=d['features'],availability=l['availability'],
            certificates=len(l['packets']),riskPackets=sum(bool(p['riskFlags']) for p in l['packets']),verificationFailures=dict(Counter(reason for p in l['packets'] for reason in p['verification']['reasons']))))
    def clip(p,v):return clips.get(p.get('chartId'),{}).get(part_key(p),{}).get(v,dict(value=None,reason='outside-development-partitions'))
    references={v:None for v in VARIANTS}
    for v in VARIANTS:
        accepted=[]
        for a in anchors:
            q=clip(a['part'],v);a.setdefault('measurements',{})[v]=q;r=rows.get(a['part'].get('chartId'))
            if r and r['split']=='train' and a['suitability']>=4 and a['level'] in ('medium','high') and q['value'] is not None and q['value']>0:accepted.append(q['value']*(2 if a['level']=='medium' else 1))
        if accepted:references[v]=float(np.median(accepted))
    for q in pairs:
        q['measurements']={}
        for v in VARIANTS:
            l,r=clip(q['left'],v),clip(q['right'],v);agreement=None
            if l['value'] is not None and r['value'] is not None:
                a,b=l['value'],r['value'];tol=.05*max(1.,abs(a),abs(b));agreement=abs(a-b)<=tol if q['answer'] in ('tie','equal') else a>b+tol if q['answer']=='left' else b>a+tol
            q['measurements'][v]=dict(left=l,right=r,agreement=agreement)
    summary={v:dict(total=len(pairs),measured=sum(q['measurements'][v]['agreement'] is not None for q in pairs),agreement=sum(q['measurements'][v]['agreement'] is True for q in pairs)) for v in VARIANTS}
    atomic_json(directory/'multi-evidence-audit.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,charts=charts,pairs=pairs,anchors=anchors,anchorReferences=references,summary=summary,finalHeldoutUsed=False,independentValidation=False))
    atomic_json(directory/'checkpoint.json',dict(stage='multi-evidence-audited',charts=len(charts),goalComplete=False,finalHeldoutUsed=False,nextAction='Review per-demand availability, Source-packet failures and all developer comparisons; fit matched candidates and retrained omissions without changing other demands'))
    print('Multi developer comparisons: '+str(summary))


def dataset(directory):
    from arcaea.model.coordination_dependency_study import dataset as previous_dataset
    c=read(directory/'contract.json');parent=read(directory/'parent-model.json');pc,pv,pa,meta=previous_dataset(Path(c['parentDevelopment']));variant=parent['formulas']['coordinationDependency']['variant'];values={v:[] for v in VARIANTS};alternate={v:[] for v in VARIANTS}
    for r,pr,f,a in zip(c['rows'],pc['rows'],pv[variant],pa[variant]):
        if any(r[k]!=pr[k] for k in ('id','split','group','official','community','frozenInput','quality')):raise ValueError('Parent multi input contract differs')
        d=read(directory/r['multiEvidenceArtifact'])
        for v in VARIANTS:values[v].append(dict(f,multi=d['features'][v]));alternate[v].append(dict(a,multi=d['alternate'][v]))
    return c,values,alternate,meta


def fit(directory,replicates=200):
    from scipy.stats import spearmanr
    from arcaea.model.independent import DIRECT,HAND,predict,report_metrics,design,matrix
    from arcaea.model.independent_refine import fit_balanced
    from arcaea.model.constrained_axis import fit as joint
    if (directory/'development.json').exists():raise ValueError('Completed multi fits are immutable')
    c,values,alternate,meta=dataset(directory);rows=c['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train;parent=read(directory/'parent-model.json');audit=read(directory/'multi-evidence-audit.json');keys=[k for k in parent['features'] if k!='multi'];refs=parent['anchorReferences'];settings=dict(kind=parent['method'],quality_weighted=parent['qualityWeighted'],endpoint_bound=parent['endpointBound'])
    base=fit_balanced(values['legacy-frozen'],rows,train,keys,refs,**settings);atomic_json(directory/'frozen-other-axis-base.json',base)
    def reference(v):
        x=refs.get('multi') if v=='legacy-frozen' else audit['anchorReferences'][v]
        return {'multi':x} if x else {}
    parameters=dict(PARAMETERS,**{k:c['formulas'][k] for k in ('targetWidth','tailFraction','minimumSupportSeconds')})
    def decorate(b,v):
        b.update(modelVersion=directory.name+'-'+v,featureVersion='independent-demand-timeline/11',formulas=dict(parent['formulas'],**(dict(multiEvidence=dict(method=VERSION,variant=v,**parameters)) if v!='legacy-frozen' else {})),nonPredictiveAxes=parent['nonPredictiveAxes'],inputContract='contract.json',freshIndependentEvaluation=False,annotationUse='Existing developer comparisons and training anchors; no independent validation',multiScope='Conditional registered Source-family episode intensity, not complete human multi-finger demand')
        return b
    experiments=[];models={}
    for v in VARIANTS:
        guard_resources();b=decorate(joint(values[v],rows,train,base,['multi'],reference(v)),v);p=predict(values[v],b);m=report_metrics(rows,p,val,meta);models[v]=b;experiments.append(dict(name=v,validation=m,training=report_metrics(rows,p,train,meta),stageParameters=b['stageParameters'],solver=b['stageSolver']));atomic_json(directory/'models'/(v+'.json'),b)
        print(f'{v}: community MAE={m["community"]["overall"]["mae"]:.6f}, macro={m["community"]["macroMAE"]:.6f}, stage={b["stageParameters"]}',flush=True)
    chosen=models[PRIMARY];p=predict(values[PRIMARY],chosen);old=experiments[0]['validation'];current=experiments[-1]['validation'];accepted=(current['community']['overall']['mae']<old['community']['overall']['mae'] and current['community']['macroMAE']<=old['community']['macroMAE'] and current['community']['worstBandMAE']<=old['community']['worstBandMAE'] and current['official']['low']['mae']<=old['official']['low']['mae'])
    chosen.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Source quality localization and task-scoped intensity primary declared before score fitting');atomic_json(directory/'candidate.json',chosen)
    result=dict(version=VERSION,primary=PRIMARY,experiments=experiments,developmentCriteriaPassed=accepted,refittedAblations=[],precedingCandidate=report_metrics(rows,predict(values['legacy-frozen'],parent),val,meta),finalHeldoutUsed=False,freshIndependentEvaluation=False)
    observed=np.asarray([f['multi'] is not None for f in values[PRIMARY]]);positive=np.asarray([f['multi'] is not None and f['multi']>0 for f in values[PRIMARY]]);conditional=[]
    try:
        cb=fit_balanced(values['legacy-frozen'],rows,train&observed,keys,refs,**settings)
        for v in VARIANTS:
            b=joint(values[v],rows,train&observed,cb,['multi'],reference(v));q=predict(values[v],b);conditional.append(dict(name=v,validation=report_metrics(rows,q,val&observed,meta),stageParameters=b['stageParameters']));atomic_json(directory/'conditional'/(v+'.json'),decorate(b,v))
        b=joint(values[PRIMARY],rows,train&observed,cb,[],{});q=predict(values[PRIMARY],b);conditional.append(dict(name='multi-omitted-refit',validation=report_metrics(rows,q,val&observed,meta),stageParameters=b['stageParameters']));atomic_json(directory/'conditional/multi-omitted-refit.json',decorate(b,PRIMARY))
        result['conditionalHandStudy']=dict(status='fitted',trainingCharts=int((train&observed).sum()),validationCharts=int((val&observed).sum()),trainingPositiveMultiCharts=int((train&positive).sum()),validationPositiveMultiCharts=int((val&positive).sum()),formulaValidationSupported=bool((val&positive).any()),experiments=conditional,scope='Demand-specific complete certified-family observations; other hand demands can remain missing. Fixed cohort, both stages and preprocessing retrained. No positive validation chart means no multi-intensity generalization test.')
    except ValueError as error:result['conditionalHandStudy']=dict(status='failed-fit',reason=str(error),experiments=conditional)
    for omitted in DIRECT+HAND:
        guard_resources()
        try:
            ab=fit_balanced(values['legacy-frozen'],rows,train,[k for k in keys if k!=omitted],refs,**settings);axes=[] if omitted=='multi' else ['multi'];b=joint(values[PRIMARY],rows,train,ab,axes,reference(PRIMARY) if axes else {});q=predict(values[PRIMARY],b);m=report_metrics(rows,q,val,meta)
            result['refittedAblations'].append(dict(omitted=omitted,status='refitted-fixed-zero-control' if omitted=='endurance' else 'refitted',validation=m,deltaCommunityMAE=m['community']['overall']['mae']-current['community']['overall']['mae']));atomic_json(directory/'ablations'/(omitted+'.json'),decorate(b,PRIMARY))
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='failed-fit',reason=str(error)))
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261204);weights=[];parts=[];ranks=[];failed=[];certificates=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Multi training-family refits: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));ii=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])];rr=[rows[i] for i in ii];tt=np.ones(len(ii),bool)
        try:
            ab=fit_balanced([values['legacy-frozen'][i] for i in ii],rr,tt,keys,refs,**settings);b=joint([values[PRIMARY][i] for i in ii],rr,tt,ab,['multi'],reference(PRIMARY));q=predict(values[PRIMARY],b)
            weights.append(b['parameters']);parts.append((design(matrix(values[PRIMARY],b['features']),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(p[val],q[val]).statistic));certificates.append(b['stageSolver'])
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    s=dict(requested=replicates,completed=len(weights),failed=failed,solverCertificates=certificates,scope='Both stages and preprocessing refit by training family; optional developer anchor units fixed')
    if weights:
        k=len(chosen['features']);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:];central=(design(matrix(values[PRIMARY],chosen['features']),chosen)*np.asarray(chosen['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:]
        s.update(parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    result['stability']=s;np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks))
    q=predict(alternate[PRIMARY],chosen);delta=abs(q-p);result['snapshotSensitivity']=dict(meanAbsoluteChange=float(delta.mean()),p95AbsoluteChange=float(np.quantile(delta,.95)),maximumAbsoluteChange=float(delta.max()),validation=report_metrics(rows,q,val,meta),byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(delta[[r['quality']['tier']==tier for r in rows]].mean())) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)})
    atomic_json(directory/'development.json',result)
    for r,f in zip(rows,values[PRIMARY]):
        record=read(Path(r['featureArtifact']));data=read(directory/r['multiEvidenceArtifact']);record['features']=f
        if f['multi'] is not None:
            for e,v in zip(record['evidence'],data['ledger']['curves'][PRIMARY]):e['values']['multi']=v
        r['featureArtifact']='features/'+r['id'].replace(':','--')+'.json.gz';write_gz(directory/r['featureArtifact'],record)
    c['featureVersion']='independent-demand-timeline/11';atomic_json(directory/'contract.json',c);atomic_json(directory/'checkpoint.json',dict(stage='multi-evidence-model-developed',goalComplete=False,finalHeldoutUsed=False,developmentCriteriaPassed=accepted,nextAction='Complete measurement reconciliation, full error/ablation reporting and separate software/construct/prediction acceptance. Do not interpret unknown human multi comparisons or unsupported positive validation as success.'))
    print('Multi matched prediction criterion: '+str(accepted))


def render(directory):
    from arcaea.model.controlled_report import render as report
    c=read(directory/'contract.json')
    if c.get('featureVersion')!='independent-demand-timeline/11':raise ValueError('Develop the explicit multi model before reporting effective features')
    for r in c['rows']:
        path=(directory/r['featureArtifact']).resolve()
        if not path.is_relative_to(directory.resolve()):raise ValueError('Effective feature annotation must stay inside this independent run')
        record=read(path);d=read(directory/r['multiEvidenceArtifact']);value=record['features']['multi'];status='unknown' if value is None else 'observed-two-finger-zero' if not d['ledger']['packets'] else 'observed-registered-family-episodes'
        record.setdefault('featureAvailability',{})['multi']=dict(status=status,method=VERSION,globalExecutionUsable=r['quality']['usable'],**d['ledger']['availability'][PRIMARY],scope=d['ledger']['scope'])
        write_gz(path,record)
    description=(directory/'formula-notes.md').read_text()
    report(directory,dataset,PRIMARY,'multi','multi-evidence-audit.json','Local Source-certified multi evidence and task-scoped intensity',description)
