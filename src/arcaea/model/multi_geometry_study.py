"""Frozen AFF multi geometry; actual hand observations stay separate."""
from pathlib import Path
from collections import Counter
import copy,time
import numpy as np
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections
from arcaea.demands.multi_geometry import VERSION,PARAMETERS,VARIANTS,PRIMARY,measure,serializable
from arcaea.model.multi_evidence_study import annotations,part_key


def audit(directory,parent,limit=0):
    if parent is None:raise ValueError('Geometry audit requires an explicit --parent multi-evidence study')
    if (directory/'geometry-audit.json').exists():raise ValueError('Completed geometry audit is immutable')
    if not (directory/'contract.json').exists():
        parent=parent.resolve();c=copy.deepcopy(read(parent/'contract.json'))
        if any(r['split'] not in ('train','validation') for r in c['rows']):raise ValueError('Final-heldout rows forbidden')
        atomic_json(directory/'protected-before.json',protections());c['parentDevelopment']=str(parent);c['multiGeometryMethod']=VERSION;c['multiGeometryParameters']=PARAMETERS
        for r in c['rows']:
            for key in ('localArtifact','featureArtifact','entryControlArtifact','dependencyArtifact','multiEvidenceArtifact'):
                if r.get(key):r[key]=str((parent/r[key]).resolve())
            r['multiGeometryArtifact']='multi-geometry/'+r['id'].replace(':','--')+'.json.gz'
        atomic_json(directory/'contract.json',c);atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
        atomic_json(directory/'protocol.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,
            factors=[dict(name='count-only',change='Exact preceding required-count backbone; no geometry term'),
                dict(name='acceptance-span',parent='count-only',change='Add the minimum two-hand within-task extent relaxation over Source acceptance envelopes'),
                dict(name='extra-precision',parent='count-only',change='Add excess target-precision lower bound beyond the most precise baseline task of each hand'),
                dict(name='joint-bound',parent='acceptance-span',change='Add precision inside the same minimization and preserve one shared abstract partition'),
                dict(name='preferred-reference',parent='acceptance-span',change='Reference-pose extent sensitivity rather than a necessary acceptance-region lower bound'),
                dict(name='margin-sensitivity',parent='joint-bound',change='Declared 10% finite-width margin sensitivity; not an unconditional necessary bound')],
            scope='AFF/registered-premise lower bound on target extent over task context and extra precision; not executed hands or simultaneous anatomical span. Frozen reference profile only.',
            actualMulti='Original actual-hand multi feature and its nulls remain unchanged. A zero new bound does not declare observed absence of human multi demand.',
            selection='Primary fixed by shared-partition semantics and construct proof, before labels or A residuals; no B output selection',
            aggregation='Use the same frozen 250ms opportunity/time-tail support convention to isolate geometry. No physical occupation duration is inferred from a discrete packet footprint.',
            modelPolicy='Freeze the existing required-count/other-demand ratios; only common gain/offset and nonnegative geometry splines. Omissions retrain the original two-stage backbone before geometry.',
            scoreAcceptance='Improve community validation MAE versus matched count-only without worse community macro/worst grade or official low-end MAE',
            finalHeldoutUsed=False,independentValidation=False,BModified=False))
    c=read(directory/'contract.json');done=0;start=time.time()
    for r in c['rows']:
        target=directory/r['multiGeometryArtifact']
        if target.exists():continue
        guard_resources();record=read(Path(r['featureArtifact']));old=read(Path(r['multiEvidenceArtifact']));certificates=[w['certificate'] for w in old['ledger']['packets']]
        if certificates:
            folder=Path(r['frozenInput']);source=read(folder/'source.json.gz');text=(folder/'chart.aff').read_text()
        else:source=dict(objects=[],timeOriginMs=0.);text='AudioOffset:0\n-\ntiming(0,120,4);\n'
        m=measure(source,text,certificates,record['evidence'],PARAMETERS);write_gz(target,serializable(m));done+=1
        if done%100==0:print(f'AFF multi geometry: {done} new charts; {time.time()-start:.1f}s',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['multiGeometryArtifact']).exists() for r in c['rows']);atomic_json(directory/'checkpoint.json',dict(stage='multi-geometry-measuring',completed=completed,total=len(c['rows']),goalComplete=False,finalHeldoutUsed=False))
    if completed<len(c['rows']):return
    charts=[]
    for r in c['rows']:
        m=read(directory/r['multiGeometryArtifact']);charts.append(dict(id=r['id'],split=r['split'],officialBand=int(r['official']),quality=r['quality']['tier'],certificates=len(m['witnesses']),features=m['features'],unsupported=[w.get('reason') for w in m['witnesses'] if not w['observed']]))
    # Full human multi ratings do not identify this one-sided bound, especially
    # when zero merely means no proof in the registered family. Keep the
    # original tasks but do not invent agreement on zero/zero comparisons.
    pairs,anchors=annotations(c);row_map={r['id']:r for r in c['rows']}
    for q in pairs:
        q['measurements']={}
        for v in VARIANTS:
            sides=[]
            for side in ('left','right'):
                part=q[side];r=row_map.get(part.get('chartId'))
                if r is None:sides.append(dict(value=None,reason='outside-development-partitions'));continue
                record=read(Path(r['featureArtifact']));old=read(Path(r['multiEvidenceArtifact']));folder=Path(r['frozenInput']);certs=[w['certificate'] for w in old['ledger']['packets']]
                source=read(folder/'source.json.gz') if certs else dict(objects=[],timeOriginMs=0.);text=(folder/'chart.aff').read_text() if certs else 'AudioOffset:0\n-\ntiming(0,120,4);\n';m=measure(source,text,certs,record['evidence'],PARAMETERS);sides.append(m['aggregate'](part,v))
            q['measurements'][v]=dict(left=sides[0],right=sides[1],agreement=None,reason='Full-multi human ordering is not an independent ordering constraint on this one-sided registered-family bound')
    summary={v:dict(total=len(pairs),measured=0,agreement=0,numericBothKnown=sum(q['measurements'][v]['left']['value'] is not None and q['measurements'][v]['right']['value'] is not None for q in pairs)) for v in VARIANTS}
    atomic_json(directory/'geometry-audit.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,charts=charts,pairs=pairs,anchors=anchors,anchorReferences={v:None for v in VARIANTS},summary=summary,finalHeldoutUsed=False,independentValidation=False))
    atomic_json(directory/'checkpoint.json',dict(stage='multi-geometry-audited',charts=len(charts),goalComplete=False,finalHeldoutUsed=False,nextAction='Inspect geometric bounds and positive grade/technique coverage; fit against the unchanged required-count backbone, with genuine retrained omissions'))
    print('Positive AFF geometry charts: '+str({v:sum(r['features'][v] is not None and r['features'][v]>0 for r in charts) for v in VARIANTS}))


def dataset(directory):
    from arcaea.model.multi_evidence_study import dataset as previous_dataset,PRIMARY as PREVIOUS
    c=read(directory/'contract.json');pc,pv,pa,meta=previous_dataset(Path(c['parentDevelopment']));values={v:[] for v in VARIANTS};alternate={v:[] for v in VARIANTS}
    for r,pr,f,a in zip(c['rows'],pc['rows'],pv[PREVIOUS],pa[PREVIOUS]):
        if any(r[k]!=pr[k] for k in ('id','split','group','official','community','frozenInput','quality')):raise ValueError('Geometry input contract differs from parent')
        m=read(directory/r['multiGeometryArtifact'])
        for v in VARIANTS:values[v].append(dict(f,multi_geometry=m['features'][v]));alternate[v].append(dict(a,multi_geometry=m['features'][v]))
    return c,values,alternate,meta


def fit(directory,replicates=200):
    from arcaea.model.independent import DIRECT,HAND,predict,report_metrics,matrix,design
    from arcaea.model.independent_refine import fit_balanced
    from arcaea.model.constrained_axis import fit as joint
    from scipy.stats import spearmanr
    if (directory/'development.json').exists():raise ValueError('Completed geometry fits are immutable')
    c,values,alternate,meta=dataset(directory);rows=c['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train;parent=read(directory/'parent-model.json');keys=list(parent['features']);refs=parent['anchorReferences'];settings=dict(kind=parent['method'],quality_weighted=parent['qualityWeighted'],endpoint_bound=parent['endpointBound'])
    def backbone(features,rr,tt,omitted=None):
        kk=[k for k in keys if k not in ('multi',omitted)];b=fit_balanced(features,rr,tt,kk,refs,**settings);axes=[] if omitted=='multi' else ['multi'];return joint(features,rr,tt,b,axes,{'multi':refs['multi']} if axes and refs.get('multi') else {})
    base=backbone(values[PRIMARY],rows,train);reproduction=float(np.max(abs(predict(values[PRIMARY],base)-predict(values[PRIMARY],parent))))
    if reproduction>1e-8:raise ValueError('Required-count backbone does not reproduce the explicit parent; inspect before comparing geometry')
    atomic_json(directory/'frozen-count-backbone.json',base)
    def decorate(b,v):
        b.update(modelVersion=directory.name+'-'+v,featureVersion='independent-demand-timeline/12',formulas=dict(parent['formulas'],multiGeometry=dict(method=VERSION,variant=v,**PARAMETERS)),nonPredictiveAxes=parent['nonPredictiveAxes'],multiScope=parent['multiScope'],inputScopes=dict(parent.get('inputScopes',{}),multi_geometry='AFF/registered-family target-extent and extra-precision relaxation; not actual hands or observed absence of multi'),inputContract='contract.json',freshIndependentEvaluation=False,annotationUse='Existing full-multi comparisons cannot directly anchor a one-sided geometric component')
        return b
    experiments=[];models={}
    for v in VARIANTS:
        guard_resources();axes=[] if v=='count-only' else ['multi_geometry'];b=decorate(joint(values[v],rows,train,base,axes,{}),v);p=predict(values[v],b);m=report_metrics(rows,p,val,meta);models[v]=b;experiments.append(dict(name=v,validation=m,training=report_metrics(rows,p,train,meta),stageParameters=b['stageParameters'],solver=b['stageSolver']));atomic_json(directory/'models'/(v+'.json'),b)
        print(f'{v}: community MAE={m["community"]["overall"]["mae"]:.6f}, macro={m["community"]["macroMAE"]:.6f}, stage={b["stageParameters"]}',flush=True)
    chosen=models[PRIMARY];p=predict(values[PRIMARY],chosen);baseline=experiments[0]['validation'];current=experiments[3]['validation'];accepted=(current['community']['overall']['mae']<baseline['community']['overall']['mae']-1e-9 and current['community']['macroMAE']<=baseline['community']['macroMAE']+1e-9 and current['community']['worstBandMAE']<=baseline['community']['worstBandMAE']+1e-9 and current['official']['low']['mae']<=baseline['official']['low']['mae']+1e-9)
    chosen.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Joint acceptance-region partition fixed before fitting; preferred/margin sensitivities do not choose the primary');atomic_json(directory/'candidate.json',chosen)
    result=dict(version=VERSION,primary=PRIMARY,experiments=experiments,developmentCriteriaPassed=accepted,backboneMaximumReproductionDifference=reproduction,precedingCandidate=report_metrics(rows,predict(values[PRIMARY],parent),val,meta),refittedAblations=[],finalHeldoutUsed=False,freshIndependentEvaluation=False)
    need=np.asarray([m['necessaryMulti'] for m in meta]);usable=np.asarray([r['quality']['usable'] for r in rows]);result['conditionalHandStudy']=dict(status='held-model-strata',methodNote='The new descriptor is AFF-derived. These are fixed-model stratum evaluations, not refits on 18 necessary-multi charts or claimed complete human-hand validation. Original hand-dependent conditional refits remain in preceding studies.',trainingCharts=int((train&need).sum()),validationCharts=int((val&need).sum()),validationPositiveGeometry=int(sum(u and f['multi_geometry'] is not None and f['multi_geometry']>0 for u,f in zip(val,values[PRIMARY]))),experiments=[dict(name='replay-usable-primary',validation=report_metrics(rows,p,val&usable,meta)),dict(name='registered-multi-count-control',validation=report_metrics(rows,predict(values['count-only'],models['count-only']),val&need,meta)),dict(name='registered-multi-primary',validation=report_metrics(rows,p,val&need,meta))])
    for omitted in (*DIRECT,*HAND,'multi_geometry'):
        guard_resources()
        try:
            ab=backbone(values[PRIMARY],rows,train,omitted);axes=[] if omitted=='multi_geometry' else ['multi_geometry'];b=decorate(joint(values[PRIMARY],rows,train,ab,axes,{}),PRIMARY);q=predict(values[PRIMARY],b);m=report_metrics(rows,q,val,meta)
            result['refittedAblations'].append(dict(omitted=omitted,status='refitted-fixed-zero-control' if omitted=='endurance' else 'refitted',validation=m,deltaCommunityMAE=m['community']['overall']['mae']-current['community']['overall']['mae']));atomic_json(directory/'ablations'/(omitted+'.json'),b)
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='failed-fit',reason=str(error)))
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261206);weights=[];parts=[];ranks=[];failed=[];certificates=[];scales=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Geometry training-family refits: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));ii=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])];rr=[rows[i] for i in ii];ff=[values[PRIMARY][i] for i in ii];tt=np.ones(len(ii),bool)
        try:
            ab=backbone(ff,rr,tt);b=joint(ff,rr,tt,ab,['multi_geometry'],{});q=predict(values[PRIMARY],b);weights.append(b['parameters']);scales.append(b['scale']);parts.append((design(matrix(values[PRIMARY],b['features']),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(p[val],q[val]).statistic));certificates.append(b['stageSolver'])
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    s=dict(requested=replicates,completed=len(weights),failed=failed,solverCertificates=certificates,scope='Retrain the original two-stage backbone, geometry stage and preprocessing by training family')
    if weights:
        k=len(chosen['features']);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:];central=(design(matrix(values[PRIMARY],chosen['features']),chosen)*np.asarray(chosen['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:]
        s.update(parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),scaleQuantiles=np.quantile(scales,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    result['stability']=s;np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),scales=np.asarray(scales),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks))
    q=predict(alternate[PRIMARY],chosen);delta=abs(q-p);result['snapshotSensitivity']=dict(meanAbsoluteChange=float(delta.mean()),p95AbsoluteChange=float(np.quantile(delta,.95)),maximumAbsoluteChange=float(delta.max()),validation=report_metrics(rows,q,val,meta),geometryInputChanges=0,byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(delta[[r['quality']['tier']==tier for r in rows]].mean())) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)})
    atomic_json(directory/'development.json',result)
    for r,f in zip(rows,values[PRIMARY]):
        record=read(Path(r['featureArtifact']));m=read(directory/r['multiGeometryArtifact']);record['features']=f
        for e,v in zip(record['evidence'],m['curves'][PRIMARY]):e['values']['multi_geometry']=v
        record.setdefault('featureAvailability',{})['multi_geometry']=dict(kind='AFF-registered-family-lower-bound',observed=f['multi_geometry'] is not None,scope=chosen['inputScopes']['multi_geometry'])
        r['featureArtifact']='features/'+r['id'].replace(':','--')+'.json.gz';write_gz(directory/r['featureArtifact'],record)
    c['featureVersion']='independent-demand-timeline/12';atomic_json(directory/'contract.json',c);atomic_json(directory/'checkpoint.json',dict(stage='multi-geometry-model-developed',goalComplete=False,finalHeldoutUsed=False,developmentCriteriaPassed=accepted,nextAction='Reconcile lower-bound witnesses, unchanged actual multi nulls, all predictions and full report; perform separate software/formula/prediction acceptance'))
    print('Geometry matched prediction criterion: '+str(accepted))


def render(directory):
    from arcaea.model.controlled_report import render as report
    report(directory,dataset,PRIMARY,'multi_geometry','geometry-audit.json','AFF registered-multi geometry: bounds, reference sensitivity and controlled fits',(directory/'formula-notes.md').read_text())
