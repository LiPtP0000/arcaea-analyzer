"""One new reference factor: the entire visible role context."""
from pathlib import Path
import copy,time
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections
from arcaea.demands.arc_reference import serializable,PRIMARY as LOCAL_PRIMARY
from arcaea.demands.arc_role_context import VERSION,PARAMETERS,VARIANTS,PRIMARY,measure


def audit(directory,parent,limit=0):
    if parent is None:raise ValueError('An explicit completed local-reference --parent is required')
    if (directory/'role-context-audit.json').exists():raise ValueError('Completed role-context audit is immutable')
    if not (directory/'contract.json').exists():
        parent=parent.resolve();c=copy.deepcopy(read(parent/'contract.json'))
        if len(c['rows'])!=610 or any(r['split'] not in ('train','validation') for r in c['rows']):raise ValueError('Final-heldout rows forbidden')
        for r in c['rows']:
            for key in ('featureArtifact','localArtifact','entryControlArtifact','dependencyArtifact','memoryArtifact','multiEvidenceArtifact','multiGeometryArtifact','referenceArtifact'):
                if r.get(key):r[key]=str((parent/r[key]).resolve())
            r['roleContextArtifact']='role-context/'+r['id'].replace(':','--')+'.json.gz'
        c['parentDevelopment']=str(parent);c['arcRoleContextMethod']=VERSION;c['arcRoleContextParameters']=dict(c['arcReferenceParameters']);model=read(parent/'parent-model.json');c['arcRoleContextParameters']['centerControlReference']=model['formulas']['targetWidth'];atomic_json(directory/'contract.json',c);atomic_json(directory/'protected-before.json',protections());atomic_json(directory/'parent-model.json',model)
        atomic_json(directory/'protocol.json',dict(version=VERSION,parameters=c['arcRoleContextParameters'],primary=PRIMARY,
            factors=[dict(name='center-control',change='Exact frozen authored-centre trajectory for the matched historical reference'),dict(name='local-only',change='Exact rejected local accepted-region descriptor from r12'),dict(name='role-mean-only',change='Whole visible-role sampled travel lower bound divided by role duration, allocated over role support'),dict(name='local-role-max',parent='local-only',change='Add the whole-role contextual requirement by maximum; keep local geometry, sampling, pooling and all other inputs unchanged')],
            selection='Whole-role coverage chosen from the independent slow-Arc construct before score fitting; no official/community label or A residual selects the definition',
            distinction='Role-average lower bound is a contextual descriptor allocated over support, not proof of necessary instantaneous local speed. Fixed authored-time/reference-role/sampled-envelope limitations remain.',
            clips='Rebuild both local and whole-role reference inside the displayed context; no outside future/history enters a clip',
            actualArc='Keep every actual hand Arc value/null unchanged. Reference zeros are not observations of absent human control demand.',
            modelPolicy='Rebuild the same prior stages excluding trajectory, freeze the matched non-trajectory base across variants, fit common gain/offset and nonnegative trajectory splines. Omissions/bootstrap rebuild all stages and training-only preprocessing.',
            scoreAcceptance='Improve community validation MAE versus matched center-control without worse macro/worst-grade or official low-end MAE; no final reuse',
            finalHeldoutUsed=False,freshIndependentEvaluation=False,BModified=False))
    c=read(directory/'contract.json');p=c['arcRoleContextParameters'];done=0;started=time.time()
    for r in c['rows']:
        target=directory/r['roleContextArtifact']
        if target.exists():continue
        guard_resources();atomic_json(directory/'current-chart.json',dict(id=r['id'],stage='whole-role-context',startedEpoch=time.time()));folder=Path(r['frozenInput']);source=read(folder/'source.json.gz');text=(folder/'chart.aff').read_text();record=read(Path(r['featureArtifact']));local=read(Path(r['referenceArtifact']));m=measure(source,text,record['evidence'],local,p)
        assert m['features']['center-control']==local['features']['center-sum-frozen'];assert m['features']['local-only']==local['features'][LOCAL_PRIMARY]
        for q in m['ledger']:
            if q['observed'] and q['distanceLowerBound']>q['centerTravel']+1e-9:raise ValueError('Whole-role lower bound exceeds its sampled centre control')
        write_gz(target,serializable(m));done+=1
        if done%10==0:print(f'Whole-role reference: {done} new charts; {time.time()-started:.1f}s',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['roleContextArtifact']).exists() for r in c['rows']);atomic_json(directory/'checkpoint.json',dict(stage='whole-role-context-measuring',completed=completed,total=len(c['rows']),goalComplete=False,finalHeldoutUsed=False,nextAction='Finish bounded reference extraction, check true zeros/context allocation and declare matched score fits'))
    if completed<len(c['rows']):print(f'Whole-role reference progress: {completed}/{len(c["rows"])}');return
    charts=[]
    for r in c['rows']:
        m=read(directory/r['roleContextArtifact']);charts.append(dict(id=r['id'],split=r['split'],officialBand=int(r['official']),quality=r['quality']['tier'],features=m['features'],roles=len(m['ledger']),unsupportedRoles=sum(not q['observed'] for q in m['ledger'])))
    atomic_json(directory/'role-context-audit.json',dict(version=VERSION,parameters=p,primary=PRIMARY,charts=charts,pairs=[],anchors=[],anchorReferences={v:None for v in VARIANTS},summary={v:dict(total=0,measured=0,agreement=0) for v in VARIANTS},manualScope='Existing full-Arc development comparisons remain in the entry/control study; no complete-severity ordering is asserted from a one-sided reference component',modelFitting=False,finalHeldoutUsed=False,independentValidation=False));atomic_json(directory/'checkpoint.json',dict(stage='whole-role-context-audited',completed=610,total=610,goalComplete=False,finalHeldoutUsed=False,nextAction='Reconcile full/local bounds and unchanged hand nulls, then fit predeclared matched combination/omissions/bootstrap without B changes'))
    print('Whole-role context extraction completed; no labels used to choose its definition')


def dataset(directory):
    from arcaea.model.arc_reference_study import dataset as previous,PRIMARY as OLD
    c=read(directory/'contract.json');pc,pv,pa,meta=previous(Path(c['parentDevelopment']));values={v:[] for v in VARIANTS};alternate={v:[] for v in VARIANTS}
    for r,pr,f,a in zip(c['rows'],pc['rows'],pv[OLD],pa[OLD]):
        if any(r[k]!=pr[k] for k in ('id','split','group','official','community','frozenInput','quality')):raise ValueError('Whole-role frozen input differs from local reference parent')
        m=read(directory/r['roleContextArtifact'])
        for v in VARIANTS:values[v].append(dict(f,trajectory=m['features'][v]));alternate[v].append(dict(a,trajectory=m['features'][v]))
    return c,values,alternate,meta


def fit(directory,replicates=200):
    import numpy as np
    from collections import Counter
    from scipy.stats import spearmanr
    from arcaea.model.independent import DIRECT,HAND,predict,report_metrics,matrix,design
    from arcaea.model.independent_refine import fit_balanced
    from arcaea.model.constrained_axis import fit as joint
    from arcaea.model.residual_axis import fit as residual
    if (directory/'development.json').exists():raise ValueError('Completed whole-role fits are immutable')
    c,values,alternate,meta=dataset(directory);rows=c['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train;parent=read(directory/'parent-model.json');keys=list(parent['features']);refs=parent['anchorReferences'];p=c['arcRoleContextParameters'];settings=dict(kind=parent['method'],quality_weighted=parent['qualityWeighted'],endpoint_bound=parent['endpointBound'])
    def backbone(ff,rr,tt,omitted=None):
        kk=[k for k in keys if k not in ('trajectory','coordination','multi','multi_geometry',omitted)];b=fit_balanced(ff,rr,tt,kk,refs,**settings);axes=[] if omitted=='multi' else ['multi'];b=joint(ff,rr,tt,b,axes,{'multi':refs['multi']} if axes and refs.get('multi') else {});b=residual(ff,rr,tt,b,[] if omitted=='multi_geometry' else ['multi_geometry'],{},linear=True);b=joint(ff,rr,tt,b,[] if omitted=='coordination' else ['coordination'],{});b.pop('residualStage',None);return b
    def add_axis(ff,rr,tt,base,v,omitted=None):
        b=joint(ff,rr,tt,base,[] if omitted=='trajectory' else ['trajectory'],{});b.pop('residualStage',None);b.update(modelVersion=directory.name+'-'+v,featureVersion='independent-demand-timeline/14',formulas=dict(parent['formulas'],arcRoleContext=dict(method=VERSION,variant=v,**p)),nonPredictiveAxes=parent['nonPredictiveAxes'],multiScope=parent['multiScope'],inputScopes=dict(parent['inputScopes'],trajectory='AFF sampled local and whole-visible-role reference; contextual mean is not necessary instantaneous speed or actual hand Arc control'),inputContract='contract.json',freshIndependentEvaluation=False,annotationUse='Inherited developer calibration; no full-Arc human ordering is asserted for this one-sided reference component');return b
    base=backbone(values[PRIMARY],rows,train);atomic_json(directory/'frozen-other-axis-base.json',base);models={};experiments=[]
    for v in VARIANTS:
        guard_resources();b=add_axis(values[v],rows,train,base,v);q=predict(values[v],b);m=report_metrics(rows,q,val,meta);models[v]=b;experiments.append(dict(name=v,validation=m,training=report_metrics(rows,q,train,meta),stageParameters=b['stageParameters'],solver=b['stageSolver']));atomic_json(directory/'models'/(v+'.json'),b);print(f'{v}: community MAE={m["community"]["overall"]["mae"]:.6f}, macro={m["community"]["macroMAE"]:.6f}, stage={b["stageParameters"]}',flush=True)
    chosen=models[PRIMARY];q=predict(values[PRIMARY],chosen);control=experiments[0]['validation'];current=experiments[-1]['validation'];accepted=(current['community']['overall']['mae']<control['community']['overall']['mae']-1e-9 and current['community']['macroMAE']<=control['community']['macroMAE']+1e-9 and current['community']['worstBandMAE']<=control['community']['worstBandMAE']+1e-9 and current['official']['low']['mae']<=control['official']['low']['mae']+1e-9);chosen.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Whole-role coverage and local/role maximum fixed before score fitting, not best validation variant');atomic_json(directory/'candidate.json',chosen);result=dict(version=VERSION,primary=PRIMARY,experiments=experiments,developmentCriteriaPassed=accepted,precedingCandidate=report_metrics(rows,predict(values['center-control'],parent),val,meta),refittedAblations=[],finalHeldoutUsed=False,freshIndependentEvaluation=False)
    for omitted in (*DIRECT,*HAND,'multi_geometry'):
        guard_resources()
        try:
            ab=backbone(values[PRIMARY],rows,train,omitted);b=add_axis(values[PRIMARY],rows,train,ab,PRIMARY,omitted);a=predict(values[PRIMARY],b);m=report_metrics(rows,a,val,meta);result['refittedAblations'].append(dict(omitted=omitted,status='refitted-fixed-zero-control' if omitted=='endurance' else 'refitted',validation=m,deltaCommunityMAE=m['community']['overall']['mae']-current['community']['overall']['mae']));atomic_json(directory/'ablations'/(omitted+'.json'),b)
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='failed-fit',reason=str(error)))
    usable=np.asarray([r['quality']['usable'] for r in rows]);ct=train&usable;cv=val&usable;conditional=dict(status='conditional-only',methodNote='All stages and training preprocessing are refitted on the same replay-usable cohort. The new reference is AFF-derived; conditional numerical utility is not complete human Arc validation.',trainingCharts=int(ct.sum()),validationCharts=int(cv.sum()),experiments=[]);cb=backbone(values[PRIMARY],rows,ct)
    for v in VARIANTS:
        b=add_axis(values[v],rows,ct,cb,v);conditional['experiments'].append(dict(name=v,validation=report_metrics(rows,predict(values[v],b),cv,meta)));atomic_json(directory/'conditional'/(v+'.json'),b)
    b=add_axis(values[PRIMARY],rows,ct,backbone(values[PRIMARY],rows,ct,'trajectory'),PRIMARY,'trajectory');conditional['experiments'].append(dict(name='trajectory-omitted-refit',validation=report_metrics(rows,predict(values[PRIMARY],b),cv,meta)));atomic_json(directory/'conditional/trajectory-omitted.json',b);result['conditionalHandStudy']=conditional
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261209);weights=[];parts=[];ranks=[];failed=[];scales=[];certificates=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Whole-role family refits: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));ii=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])];rr=[rows[i] for i in ii];ff=[values[PRIMARY][i] for i in ii];tt=np.ones(len(ii),bool)
        try:
            ab=backbone(ff,rr,tt);b=add_axis(ff,rr,tt,ab,PRIMARY);a=predict(values[PRIMARY],b);weights.append(b['parameters']);scales.append(b['scale']);parts.append((design(matrix(values[PRIMARY],b['features']),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(q[val],a[val]).statistic));certificates.append(b['stageSolver'])
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    stability=dict(requested=replicates,completed=len(weights),failed=failed,solverCertificates=certificates,scope='All count, multi, geometry, coordination and reference stages and preprocessing refitted by training family')
    if weights:
        k=len(chosen['features']);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:];central=(design(matrix(values[PRIMARY],chosen['features']),chosen)*np.asarray(chosen['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:];stability.update(parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),scaleQuantiles=np.quantile(scales,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    result['stability']=stability;np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),scales=np.asarray(scales),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks));a=predict(alternate[PRIMARY],chosen);delta=abs(a-q);result['snapshotSensitivity']=dict(meanAbsoluteChange=float(delta.mean()),p95AbsoluteChange=float(np.quantile(delta,.95)),maximumAbsoluteChange=float(delta.max()),validation=report_metrics(rows,a,val,meta),referenceInputChanges=0,byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(delta[[r['quality']['tier']==tier for r in rows]].mean())) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)});atomic_json(directory/'development.json',result)
    for r,f in zip(rows,values[PRIMARY]):
        record=read(Path(r['featureArtifact']));m=read(directory/r['roleContextArtifact']);record['features']=f
        for e,value,known in zip(record['evidence'],m['curves'][PRIMARY],m['known']):e['values']['trajectory']=value if known else None
        record.setdefault('featureAvailability',{})['trajectory']=dict(observed=f['trajectory'] is not None,kind='AFF-local-and-whole-role-reference-bound',scope=chosen['inputScopes']['trajectory']);r['featureArtifact']='features/'+r['id'].replace(':','--')+'.json.gz';write_gz(directory/r['featureArtifact'],record)
    c['featureVersion']='independent-demand-timeline/14';atomic_json(directory/'contract.json',c);atomic_json(directory/'checkpoint.json',dict(stage='whole-role-context-developed',goalComplete=False,finalHeldoutUsed=False,developmentCriteriaPassed=accepted,nextAction='Reconcile context allocation, raw hand nulls, full predictions and reports; separate software, construct and prediction acceptance'));print('Whole-role matched prediction criterion: '+str(accepted))


def render(directory):
    from arcaea.model.controlled_report import render as report
    report(directory,dataset,PRIMARY,'trajectory','role-context-audit.json','Arc reference context: local and whole-role geometry, matched fits',(directory/'formula-notes.md').read_text())
