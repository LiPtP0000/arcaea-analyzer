"""Frozen-input crossing-memory experiment, separate from execution B."""
from pathlib import Path
from collections import defaultdict,Counter
import copy,time
import numpy as np
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections
from arcaea.model.coordination_dependency_study import annotations,part_key
from arcaea.demands.coordination_memory import VERSION,PARAMETERS,VARIANTS,PRIMARY,measure


def audit(directory,parent,limit=0):
    if parent is None:raise ValueError('An explicit preceding --parent development study is required')
    if (directory/'memory-audit.json').exists():raise ValueError('Completed memory audit is immutable')
    if not (directory/'contract.json').exists():
        parent=parent.resolve();c=copy.deepcopy(read(parent/'contract.json'))
        if any(r['split'] not in ('train','validation') for r in c['rows']):raise ValueError('Final rows forbidden')
        for r in c['rows']:
            for key in ('featureArtifact','localArtifact','entryControlArtifact','dependencyArtifact','multiEvidenceArtifact','multiGeometryArtifact'):
                if r.get(key):r[key]=str((parent/r[key]).resolve())
            r['memoryArtifact']='memory/'+r['id'].replace(':','--')+'.json.gz'
        c['parentDevelopment']=str(parent);c['coordinationMemoryMethod']=VERSION;atomic_json(directory/'contract.json',c);atomic_json(directory/'protected-before.json',protections());atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
        atomic_json(directory/'protocol.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,
            factors=[dict(name='episode-memory',change='Exact preceding coordination spatial/phase values and developer clip context'),dict(name='joint-memory',parent='episode-memory',change='Transition memory requires continuous joint availability; first/new joint context has no invented transition from zero'),dict(name='visible-context',parent='joint-memory',change='Clear transition history before the displayed clip context; whole-chart scalar is identical'),dict(name='cross-only',parent='visible-context',change='Remove crossing-change term entirely as an independent-motion overlap sensitivity')],
            selection='Primary chosen for joint/visible context correctness before developer answers and total-score fitting; sensitivity cannot select it',
            scope='Conditional actual-plan spatial constraints plus unchanged required-press phase. No independent relative velocity is added. Recent crossing change remains a proxy; simultaneous precision, role transfer and differing continuous tasks remain incomplete.',
            modelPolicy='Every variant shares one fixed non-coordination backbone; fit common offset/gain and nonnegative coordination splines. Count/multi/geometry stages and preprocessing are rebuilt for omissions and family bootstrap.',
            scoreAcceptance='Improve community validation MAE versus matched episode-memory without worse macro/worst-grade or official low-end MAE',finalHeldoutUsed=False,freshIndependentEvaluation=False,BModified=False))
    c=read(directory/'contract.json');pairs,anchors=annotations(c);parts=defaultdict(dict)
    for q in pairs:
        for side in ('left','right'):p=q[side];parts[p['chartId']][part_key(p)]=p
    for a in anchors:p=a['part'];parts[p['chartId']][part_key(p)]=p
    done=0;started=time.time()
    for r in c['rows']:
        target=directory/r['memoryArtifact']
        if target.exists():continue
        guard_resources();atomic_json(directory/'current-chart.json',dict(id=r['id'],stage='read-and-measure',startedEpoch=time.time()));folder=Path(r['frozenInput']);source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz');local=read(Path(r['localArtifact']));prior=read(Path(r['dependencyArtifact']))['ledger'];m=measure(source,plan,local,prior,PARAMETERS);features={v:m['aggregate']({},v)['value'] if r['quality']['usable'] else None for v in VARIANTS};old=read(Path(r['featureArtifact']))['features']['coordination']
        if features['episode-memory']!=old:raise ValueError('Old coordination scalar parity failed: '+r['id'])
        alternate={v:None for v in VARIANTS};saved=read(folder/'features.json.gz')
        if saved['alternate']['quality']['usable']:
            from arcaea.demands.local_evidence import measure_local
            from arcaea.demands.coordination_dependency import measure as old_measure
            ap=read(folder/'alternate.json.gz');al=measure_local(source,ap,saved['alternate'],c['formulas']);am=measure(source,ap,al,old_measure(source,ap,al,PARAMETERS),PARAMETERS);alternate={v:am['aggregate']({},v)['value'] for v in VARIANTS}
        atomic_json(directory/'current-chart.json',dict(id=r['id'],stage='serialize',startedEpoch=time.time()));write_gz(target,dict(version=VERSION,features=features,alternate=alternate,ledger={k:v for k,v in m.items() if not callable(v)},clips={key:{v:m['aggregate'](p,v) for v in VARIANTS} for key,p in parts.get(r['id'],{}).items()}));done+=1
        if done%50==0:print(f'Joint memory: {done} new charts; {time.time()-started:.1f}s',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['memoryArtifact']).exists() for r in c['rows']);atomic_json(directory/'checkpoint.json',dict(stage='coordination-memory-measuring',completed=completed,total=len(c['rows']),goalComplete=False,finalHeldoutUsed=False))
    if completed<len(c['rows']):return
    cache={};charts=[];rowmap={r['id']:r for r in c['rows']}
    for r in c['rows']:
        m=read(directory/r['memoryArtifact']);cache[r['id']]=m['clips'];charts.append(dict(id=r['id'],split=r['split'],officialBand=int(r['official']),quality=r['quality']['tier'],features=m['features'],jointExpirations=len(m['ledger']['resets'])))
    def clip(p,v):return cache.get(p.get('chartId'),{}).get(part_key(p),{}).get(v,dict(value=None,reason='outside-development-partitions'))
    refs={v:None for v in VARIANTS}
    for v in VARIANTS:
        accepted=[]
        for a in anchors:
            q=clip(a['part'],v);a.setdefault('measurements',{})[v]=q;r=rowmap.get(a['part'].get('chartId'))
            if r and r['split']=='train' and a['suitability']>=4 and a['level'] in ('medium','high') and q['value'] is not None and q['value']>0:accepted.append(q['value']*(2 if a['level']=='medium' else 1))
        if accepted:refs[v]=float(np.median(accepted))
    for q in pairs:
        q['measurements']={}
        for v in VARIANTS:
            left,right=clip(q['left'],v),clip(q['right'],v);agreement=None
            if left['value'] is not None and right['value'] is not None:
                a,b=left['value'],right['value'];tol=.05*max(1.,abs(a),abs(b));agreement=abs(a-b)<=tol if q['answer'] in ('tie','equal') else a>b+tol if q['answer']=='left' else b>a+tol
            q['measurements'][v]=dict(left=left,right=right,agreement=agreement)
    summary={v:dict(total=len(pairs),measured=sum(q['measurements'][v]['agreement'] is not None for q in pairs),agreement=sum(q['measurements'][v]['agreement'] is True for q in pairs)) for v in VARIANTS}
    atomic_json(directory/'memory-audit.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,charts=charts,pairs=pairs,anchors=anchors,anchorReferences=refs,summary=summary,finalHeldoutUsed=False,independentValidation=False));atomic_json(directory/'checkpoint.json',dict(stage='coordination-memory-audited',charts=len(charts),goalComplete=False,finalHeldoutUsed=False,nextAction='Inspect developer evidence and state expirations, then fit matched models on unchanged data'))
    print('Coordination memory developer comparisons: '+str(summary))


def dataset(directory):
    from arcaea.model.residual_geometry_study import dataset as previous,PRIMARY as OLD
    c=read(directory/'contract.json');pc,pv,pa,meta=previous(Path(c['parentDevelopment']));values={v:[] for v in VARIANTS};alternate={v:[] for v in VARIANTS}
    for r,pr,f,a in zip(c['rows'],pc['rows'],pv[OLD],pa[OLD]):
        if any(r[k]!=pr[k] for k in ('id','split','group','official','community','frozenInput','quality')):raise ValueError('Coordination memory frozen inputs differ')
        m=read(directory/r['memoryArtifact'])
        for v in VARIANTS:values[v].append(dict(f,coordination=m['features'][v]));alternate[v].append(dict(a,coordination=m['alternate'][v]))
    return c,values,alternate,meta


def fit(directory,replicates=200):
    from arcaea.model.independent import DIRECT,HAND,predict,report_metrics,matrix,design
    from arcaea.model.independent_refine import fit_balanced
    from arcaea.model.constrained_axis import fit as joint
    from arcaea.model.residual_axis import fit as residual
    from scipy.stats import spearmanr
    if (directory/'development.json').exists():raise ValueError('Completed memory fits are immutable')
    c,values,alternate,meta=dataset(directory);rows=c['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train;parent=read(directory/'parent-model.json');keys=list(parent['features']);refs=parent['anchorReferences'];audit_data=read(directory/'memory-audit.json');settings=dict(kind=parent['method'],quality_weighted=parent['qualityWeighted'],endpoint_bound=parent['endpointBound'])
    def backbone(ff,rr,tt,omitted=None):
        kk=[k for k in keys if k not in ('coordination','multi','multi_geometry',omitted)];b=fit_balanced(ff,rr,tt,kk,refs,**settings);axes=[] if omitted=='multi' else ['multi'];b=joint(ff,rr,tt,b,axes,{'multi':refs['multi']} if axes and refs.get('multi') else {});return residual(ff,rr,tt,b,[] if omitted=='multi_geometry' else ['multi_geometry'],{},linear=True)
    def add_axis(ff,rr,tt,base,v,omitted=None):
        reference=audit_data['anchorReferences'][v];b=joint(ff,rr,tt,base,[] if omitted=='coordination' else ['coordination'],{'coordination':reference} if reference and omitted!='coordination' else {});b.pop('residualStage',None)
        b.update(modelVersion=directory.name+'-'+v,featureVersion='independent-demand-timeline/13',formulas=dict(parent['formulas'],coordinationMemory=dict(method=VERSION,variant=v,**PARAMETERS)),nonPredictiveAxes=parent['nonPredictiveAxes'],multiScope=parent['multiScope'],inputScopes=dict(parent['inputScopes'],coordination='Actual-plan spatial joint constraints and required-press phase; current joint/visible-context memory only'),inputContract='contract.json',freshIndependentEvaluation=False,annotationUse='Existing coordination developer comparisons and training anchors; not independent validation')
        return b
    base=backbone(values[PRIMARY],rows,train);atomic_json(directory/'frozen-other-axis-base.json',base);models={};experiments=[]
    for v in VARIANTS:
        guard_resources();b=add_axis(values[v],rows,train,base,v);q=predict(values[v],b);m=report_metrics(rows,q,val,meta);models[v]=b;experiments.append(dict(name=v,validation=m,training=report_metrics(rows,q,train,meta),stageParameters=b['stageParameters'],solver=b['stageSolver']));atomic_json(directory/'models'/(v+'.json'),b);print(f'{v}: community MAE={m["community"]["overall"]["mae"]:.6f}, macro={m["community"]["macroMAE"]:.6f}, stage={b["stageParameters"]}',flush=True)
    chosen=models[PRIMARY];p=predict(values[PRIMARY],chosen);control=experiments[0]['validation'];current=experiments[2]['validation'];accepted=(current['community']['overall']['mae']<control['community']['overall']['mae']-1e-9 and current['community']['macroMAE']<=control['community']['macroMAE']+1e-9 and current['community']['worstBandMAE']<=control['community']['worstBandMAE']+1e-9 and current['official']['low']['mae']<=control['official']['low']['mae']+1e-9)
    chosen.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Joint and visible state support fixed before total fitting; cross-only sensitivity does not choose the primary');atomic_json(directory/'candidate.json',chosen);result=dict(version=VERSION,primary=PRIMARY,experiments=experiments,developmentCriteriaPassed=accepted,precedingCandidate=report_metrics(rows,predict(values['episode-memory'],parent),val,meta),refittedAblations=[],finalHeldoutUsed=False,freshIndependentEvaluation=False)
    for omitted in (*DIRECT,*HAND,'multi_geometry'):
        guard_resources()
        try:
            ab=backbone(values[PRIMARY],rows,train,omitted);b=add_axis(values[PRIMARY],rows,train,ab,PRIMARY,omitted);q=predict(values[PRIMARY],b);m=report_metrics(rows,q,val,meta);result['refittedAblations'].append(dict(omitted=omitted,status='refitted-fixed-zero-control' if omitted=='endurance' else 'refitted',validation=m,deltaCommunityMAE=m['community']['overall']['mae']-current['community']['overall']['mae']));atomic_json(directory/'ablations'/(omitted+'.json'),b)
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='failed-fit',reason=str(error)))
    usable=np.asarray([r['quality']['usable'] for r in rows]);ct=train&usable;cv=val&usable;conditional=dict(status='conditional-only',methodNote='Refit all backbone stages, coordination and preprocessing on the same replay-usable cohort for each variant. This selected cohort has few community labels and incomplete high-end/multi coverage.',trainingCharts=int(ct.sum()),validationCharts=int(cv.sum()),experiments=[])
    cb=backbone(values[PRIMARY],rows,ct)
    for v in VARIANTS:
        b=add_axis(values[v],rows,ct,cb,v);conditional['experiments'].append(dict(name=v,validation=report_metrics(rows,predict(values[v],b),cv,meta)));atomic_json(directory/'conditional'/(v+'.json'),b)
    b=add_axis(values[PRIMARY],rows,ct,backbone(values[PRIMARY],rows,ct,'coordination'),PRIMARY,'coordination');conditional['experiments'].append(dict(name='coordination-omitted-refit',validation=report_metrics(rows,predict(values[PRIMARY],b),cv,meta)));atomic_json(directory/'conditional/coordination-omitted.json',b);result['conditionalHandStudy']=conditional
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261208);weights=[];parts=[];ranks=[];failed=[];scales=[];certificates=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Joint-memory family refits: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));ii=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])];rr=[rows[i] for i in ii];ff=[values[PRIMARY][i] for i in ii];tt=np.ones(len(ii),bool)
        try:
            ab=backbone(ff,rr,tt);b=add_axis(ff,rr,tt,ab,PRIMARY);q=predict(values[PRIMARY],b);weights.append(b['parameters']);scales.append(b['scale']);parts.append((design(matrix(values[PRIMARY],b['features']),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(p[val],q[val]).statistic));certificates.append(b['stageSolver'])
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    s=dict(requested=replicates,completed=len(weights),failed=failed,solverCertificates=certificates,scope='All count, multi, geometry, coordination stages and training-only preprocessing refitted by family')
    if weights:
        k=len(chosen['features']);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:];central=(design(matrix(values[PRIMARY],chosen['features']),chosen)*np.asarray(chosen['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:]
        s.update(parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),scaleQuantiles=np.quantile(scales,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    result['stability']=s;np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),scales=np.asarray(scales),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks));q=predict(alternate[PRIMARY],chosen);delta=abs(q-p);result['snapshotSensitivity']=dict(meanAbsoluteChange=float(delta.mean()),p95AbsoluteChange=float(np.quantile(delta,.95)),maximumAbsoluteChange=float(delta.max()),validation=report_metrics(rows,q,val,meta),byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(delta[[r['quality']['tier']==tier for r in rows]].mean())) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)})
    atomic_json(directory/'development.json',result)
    for r,f in zip(rows,values[PRIMARY]):
        record=read(Path(r['featureArtifact']));m=read(directory/r['memoryArtifact']);record['features']=f
        for e,value,known in zip(record['evidence'],m['ledger']['curves'][PRIMARY],m['ledger']['known']):e['values']['coordination']=value if known else None
        record.setdefault('featureAvailability',{})['coordination']=dict(observed=f['coordination'] is not None,kind='actual-joint-context-and-required-phase',scope=chosen['inputScopes']['coordination']);r['featureArtifact']='features/'+r['id'].replace(':','--')+'.json.gz';write_gz(directory/r['featureArtifact'],record)
    c['featureVersion']='independent-demand-timeline/13';atomic_json(directory/'contract.json',c);atomic_json(directory/'checkpoint.json',dict(stage='coordination-memory-developed',goalComplete=False,finalHeldoutUsed=False,developmentCriteriaPassed=accepted,nextAction='Reconcile state support, clips, all input/feature preservation, predictions and complete metrics; separate software/construct/prediction decisions'));print('Joint-memory matched prediction criterion: '+str(accepted))


def render(directory):
    from arcaea.model.controlled_report import render as report
    report(directory,dataset,PRIMARY,'coordination','memory-audit.json','Coordination memory: joint support, visible context and controlled fits',(directory/'formula-notes.md').read_text())
