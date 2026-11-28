"""Combination-only comparison: joint monotone refit versus staged ratios."""
from pathlib import Path
from collections import Counter
import copy,time
import numpy as np
from scipy.optimize import nnls
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections,predict,matrix,design,report_metrics,target_residual,DIRECT,HAND
from arcaea.model.independent_refine import fit_balanced

VERSION='joint-monotone-combination-comparison/1'
VARIANTS=('staged-center','joint-center','staged-reference','joint-reference')
PRIMARY='joint-reference'


def prepare(directory,parent):
    if parent is None:raise ValueError('An explicit completed role-context --parent is required')
    if (directory/'contract.json').exists():raise ValueError('Joint combination contract is immutable')
    parent=parent.resolve();c=copy.deepcopy(read(parent/'contract.json'))
    if len(c['rows'])!=610 or any(r['split'] not in ('train','validation') for r in c['rows']):raise ValueError('Final-heldout rows forbidden')
    for r in c['rows']:
        for key in ('featureArtifact','localArtifact','entryControlArtifact','dependencyArtifact','memoryArtifact','multiEvidenceArtifact','multiGeometryArtifact','referenceArtifact','roleContextArtifact'):
            if r.get(key):r[key]=str((parent/r[key]).resolve())
    c['parentDevelopment']=str(parent);c['combinationStudy']=VERSION;atomic_json(directory/'contract.json',c);atomic_json(directory/'protected-before.json',protections());atomic_json(directory/'parent-model.json',read(parent/'candidate.json'));atomic_json(directory/'staged-center.json',read(parent/'models/center-control.json'));atomic_json(directory/'staged-reference.json',read(parent/'candidate.json'))
    atomic_json(directory/'protocol.json',dict(version=VERSION,primary=PRIMARY,variants=VARIANTS,
        factor='Only combination architecture changes within each fixed feature set: refit all nonnegative spline coefficients jointly, versus previous fixed-ratio stages.',
        featureSets='Exact old centre control and corrected local/whole-role reference from the frozen parent; no formula/extraction or B change',
        primaryPolicy='Corrected-reference joint combination is fixed before scores; staged/centre controls remain separate, not validation-selected replacements.',
        settings='Same spline basis, training-only normalization/anchors, squared loss, official auxiliary weight, L2 ridge and endpoint bounds as the explicit parent; no loss/regularizer tuning',
        interpretation='Joint coefficients may not identify causal skill importance under collinearity. Report all grouped weight/contribution/ranking stability; do not use refitting to declare an unvalidated demand physically valid.',
        scoreAcceptance='Improve community validation MAE versus staged-reference without worse macro/worst-grade or official low-end; compare the earlier r11 candidate separately',
        heldEndurance='The prior nonpredictive endurance axis remains excluded, while raw physical values/nulls stay intact. Its refitted omission is a zero-effect control.',
        omissions='Each omission and training-family bootstrap refits normalization and the entire joint constrained combiner; no inference masking.',
        finalHeldoutUsed=False,freshIndependentEvaluation=False,BModified=False))
    atomic_json(directory/'checkpoint.json',dict(stage='joint-combination-prepared',goalComplete=False,finalHeldoutUsed=False,nextAction='Freeze exact effective feature vectors, then compare joint and staged architectures without changing formulas or loss'))
    a=read(parent/'role-context-audit.json');a['summary']={v:dict(total=0,measured=0,agreement=0) for v in VARIANTS};a['pairs']=[];a['primary']=PRIMARY;a['combinationStudy']=VERSION;atomic_json(directory/'combination-audit.json',a)
    protocol=read(directory/'protocol.json');protocol['factors']=[dict(name='staged-center',change='Exact preceding staged fit on frozen centre features'),dict(name='joint-center',parent='staged-center',change='Jointly refit monotone coefficients; same centre input and loss'),dict(name='staged-reference',change='Exact preceding staged fit on corrected reference features'),dict(name='joint-reference',parent='staged-reference',change='Jointly refit monotone coefficients; same corrected reference input and loss')];protocol['comparisonPolicy']='Within each fixed feature set only combination architecture changes. Staged controls retain saved ratios; joint fits learn all monotone coefficients under the identical loss and endpoint constraints. Cross-feature comparisons do not identify an architecture-only effect.';atomic_json(directory/'protocol.json',protocol)
    print('Joint combination protocol frozen; formulas, labels and B remain unchanged')


def dataset(directory):
    c=read(directory/'contract.json');cache=directory/'frozen-effective-inputs.json.gz'
    if cache.exists():
        d=read(cache);return c,d['values'],d['alternate'],d['meta']
    from arcaea.model.arc_role_context_study import dataset as previous,PRIMARY as OLD
    pc,pv,pa,meta=previous(Path(c['parentDevelopment']))
    for r,pr in zip(c['rows'],pc['rows']):
        if any(r[k]!=pr[k] for k in ('id','split','group','official','community','frozenInput','quality')):raise ValueError('Joint combination frozen rows differ')
    values={v:pv['center-control'] if v.endswith('center') else pv[OLD] for v in VARIANTS};alternate={v:pa['center-control'] if v.endswith('center') else pa[OLD] for v in VARIANTS};write_gz(cache,dict(values=values,alternate=alternate,meta=meta,scope='Exact preceding effective point vectors and alternate; raw source artifacts remain linked, not recomputed'))
    return c,values,alternate,meta


def fit_joint(features,rows,train,keys,parent,**fit_options):
    b=fit_balanced(features,rows,train,keys,parent['anchorReferences'],kind=fit_options.pop('kind',parent['method']),quality_weighted=parent['qualityWeighted'],endpoint_bound=parent['endpointBound'],**fit_options);z=design(matrix(features,keys),b);target=np.asarray([r['community'] if r['community'] is not None else r['official'] for r in rows]);w=np.asarray([1. if r['community'] is not None else b['auxiliaryWeight'] for r in rows])*train
    if b['qualityWeighted']:w*=np.asarray([r['quality']['executionWeight'] for r in rows])
    w/=w.sum();beta=np.asarray(b['parameters']);penalty=np.full(len(beta),b['ridge']/train.sum());penalty[0]=0.;gradient=2*z.T@(w*target_residual(z@beta,rows,b.get('officialIntervalLoss',False)))+2*penalty*beta;a=list(-np.eye(len(beta))[1:]);limits=[0.]*(len(beta)-1)
    for mask in ([r['community'] is None and r['official']<8 for r in rows],[r['community'] is None and 8<=r['official']<9 for r in rows],[r['community'] is not None and r['community']>=11 for r in rows]):
        selected=train&np.asarray(mask)
        if selected.sum()<3 or b['endpointBound'] is None:continue
        col=z[selected].mean(0);y=float(target[selected].mean());a.extend([col,-col]);lo,hi=(7.,8.) if b.get('officialIntervalLoss') and all(rows[i]['community'] is None and 7<=rows[i]['official']<8 for i in np.flatnonzero(selected)) else (y,y);limits.extend([hi+b['endpointBound'],-lo+b['endpointBound']])
    a=np.asarray(a);limits=np.asarray(limits);slack=limits-a@beta;active=slack<=1e-6
    multipliers,residual=nnls(a[active].T,-gradient,maxiter=10000) if active.any() else (np.empty(0),float(np.linalg.norm(gradient)))
    stationarity=float(np.max(abs(gradient+(a[active].T@multipliers if active.any() else 0.)))/(1+np.max(abs(gradient))));primal=float(max(0.,np.max(-slack)));complement=float(np.max(abs(multipliers*slack[active]))) if active.any() else 0.
    if stationarity>2e-5 or primal>1e-7 or complement>1e-6:raise ValueError('Joint monotone fit failed independent numerical optimality verification')
    b['jointSolver']=dict(method='convex-spline-SLSQP-with-active-NNLS-KKT/1',relativeStationarity=stationarity,maximumPrimalViolation=primal,maximumComplementarity=complement,activeConstraints=np.flatnonzero(active).tolist(),dualMultipliers=multipliers.tolist());return b


def fit(directory,replicates=200):
    from scipy.stats import spearmanr
    if (directory/'development.json').exists():raise ValueError('Completed joint combination fits are immutable')
    c,values,alternate,meta=dataset(directory);rows=c['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train;parent=read(directory/'parent-model.json');keys=list(parent['features']);models={};experiments=[]
    def decorate(b,v):
        b.update(modelVersion=directory.name+'-'+v,featureVersion=parent['featureVersion'],formulas=copy.deepcopy(parent['formulas']),nonPredictiveAxes=parent['nonPredictiveAxes'],multiScope=parent['multiScope'],inputScopes=parent['inputScopes'],inputContract='contract.json',freshIndependentEvaluation=False,annotationUse=parent['annotationUse'])
        b['formulas']['arcRoleContext']['variant']='center-control' if v.endswith('center') else 'local-role-max'
        if v.startswith('joint'):b['stageTraining']='All monotone spline coefficients jointly refitted on training rows; same loss, ridge, auxiliary target and endpoint constraints. Formula meaning is fixed independently; coefficients are predictive, not causal skill weights.'
        return b
    for v in VARIANTS:
        guard_resources();b=fit_joint(values[v],rows,train,keys,parent) if v.startswith('joint') else read(directory/(v+'.json'));b=decorate(b,v);q=predict(values[v],b);m=report_metrics(rows,q,val,meta);models[v]=b;experiments.append(dict(name=v,validation=m,training=report_metrics(rows,q,train,meta),parameters=b['parameters'],solver=b.get('jointSolver',b.get('stageSolver'))));atomic_json(directory/'models'/(v+'.json'),b);print(f'{v}: community MAE={m["community"]["overall"]["mae"]:.6f}, macro={m["community"]["macroMAE"]:.6f}',flush=True)
    chosen=models[PRIMARY];q=predict(values[PRIMARY],chosen);control=experiments[2]['validation'];current=experiments[-1]['validation'];accepted=(current['community']['overall']['mae']<control['community']['overall']['mae']-1e-9 and current['community']['macroMAE']<=control['community']['macroMAE']+1e-9 and current['community']['worstBandMAE']<=control['community']['worstBandMAE']+1e-9 and current['official']['low']['mae']<=control['official']['low']['mae']+1e-9);chosen.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Predeclared joint corrected-reference combination, not best validation variant');atomic_json(directory/'candidate.json',chosen);result=dict(version=VERSION,primary=PRIMARY,experiments=experiments,developmentCriteriaPassed=accepted,precedingCandidate=control,refittedAblations=[],finalHeldoutUsed=False,freshIndependentEvaluation=False)
    for omitted in (*DIRECT,*HAND,'multi_geometry'):
        guard_resources()
        try:
            b=decorate(fit_joint(values[PRIMARY],rows,train,[k for k in keys if k!=omitted],parent),PRIMARY);m=report_metrics(rows,predict(values[PRIMARY],b),val,meta);result['refittedAblations'].append(dict(omitted=omitted,status='refitted-fixed-zero-control' if omitted=='endurance' else 'refitted',validation=m,deltaCommunityMAE=m['community']['overall']['mae']-current['community']['overall']['mae']));atomic_json(directory/'ablations'/(omitted+'.json'),b)
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='failed-fit',reason=str(error)))
    usable=np.asarray([r['quality']['usable'] for r in rows]);ct=train&usable;cv=val&usable;conditional=dict(status='conditional-only',methodNote='Both global candidates refit all coefficients and preprocessing on the same replay-usable cohort; staged controls remain in the preceding conditional study. Small community support is not independent human validation.',trainingCharts=int(ct.sum()),validationCharts=int(cv.sum()),experiments=[])
    for v in ('joint-center',PRIMARY):
        b=decorate(fit_joint(values[v],rows,ct,keys,parent),v);conditional['experiments'].append(dict(name=v,validation=report_metrics(rows,predict(values[v],b),cv,meta)));atomic_json(directory/'conditional'/(v+'.json'),b)
    result['conditionalHandStudy']=conditional;groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261210);weights=[];scales=[];parts=[];ranks=[];failed=[];certificates=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Joint combination family refits: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));ii=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])];rr=[rows[i] for i in ii];ff=[values[PRIMARY][i] for i in ii];tt=np.ones(len(ii),bool)
        try:
            b=fit_joint(ff,rr,tt,keys,parent);a=predict(values[PRIMARY],b);weights.append(b['parameters']);scales.append(b['scale']);parts.append((design(matrix(values[PRIMARY],keys),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(q[val],a[val]).statistic));certificates.append(b['jointSolver'])
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    s=dict(requested=replicates,completed=len(weights),failed=failed,solverCertificates=certificates,scope='Entire joint constrained model and preprocessing refitted by training family')
    if weights:
        k=len(keys);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:];central=(design(matrix(values[PRIMARY],keys),chosen)*np.asarray(chosen['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:];s.update(parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),scaleQuantiles=np.quantile(scales,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    result['stability']=s;np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),scales=np.asarray(scales),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks));a=predict(alternate[PRIMARY],chosen);delta=abs(a-q);result['snapshotSensitivity']=dict(meanAbsoluteChange=float(delta.mean()),p95AbsoluteChange=float(np.quantile(delta,.95)),maximumAbsoluteChange=float(delta.max()),validation=report_metrics(rows,a,val,meta),referenceInputChanges=0,byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(delta[[r['quality']['tier']==tier for r in rows]].mean())) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)});atomic_json(directory/'development.json',result);atomic_json(directory/'checkpoint.json',dict(stage='joint-combination-developed',goalComplete=False,finalHeldoutUsed=False,developmentCriteriaPassed=accepted,nextAction='Reconcile effective input cache, all coefficients/predictions and full diagnostics; do not infer formula validity from weights'));print('Joint-combination matched criterion: '+str(accepted))


def render(directory):
    from arcaea.model.controlled_report import render as report
    report(directory,dataset,PRIMARY,'trajectory','combination-audit.json','Joint versus staged monotone combination on fixed inputs',(directory/'formula-notes.md').read_text(),matched_control='staged-reference')
