"""Controlled combination study: zero-preserving registered AFF geometry."""
from pathlib import Path
from collections import Counter
import copy
import numpy as np
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,protections,predict,report_metrics,matrix,design,DIRECT,HAND
from arcaea.model.residual_axis import fit as residual

VERSION='fixed-base-multi-geometry-combination/1'
VARIANTS=('count-only','free-spline','fixed-spline','fixed-linear')
PRIMARY='fixed-linear'


def prepare(directory,parent):
    if parent is None:raise ValueError('An explicit frozen multi-geometry --parent is required')
    if (directory/'contract.json').exists():raise ValueError('Existing residual geometry contract is immutable')
    parent=parent.resolve();c=copy.deepcopy(read(parent/'contract.json'))
    if len(c['rows'])!=610 or any(r['split'] not in ('train','validation') for r in c['rows']):raise ValueError('Only original development partitions are allowed')
    for r in c['rows']:
        for key in ('featureArtifact','localArtifact','entryControlArtifact','dependencyArtifact','multiEvidenceArtifact','multiGeometryArtifact'):
            if r.get(key):r[key]=str((parent/r[key]).resolve())
    c['parentDevelopment']=str(parent);c['combinationStudy']=VERSION;atomic_json(directory/'contract.json',c);atomic_json(directory/'protected-before.json',protections());atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
    protocol=dict(version=VERSION,primary=PRIMARY,variants=VARIANTS,observation='The preceding free geometry stage changes the common offset/gain despite only 16 positive training and one positive validation chart; validation geometry is below the training p90 knot and its central lower slope is zero.',
        hypothesis='Freeze common offset/gain so zero new geometry preserves every existing prediction; tie the two geometry slopes to reduce new parameters from two to one. Geometry and all other inputs stay identical.',
        factors=[dict(name='count-only',change='Exact preceding frozen count backbone'),dict(name='free-spline',change='Exact preceding free common offset/gain and separate geometry slopes'),dict(name='fixed-spline',parent='free-spline',change='Fix offset=0 and gain=1, retain two nonnegative geometry slopes'),dict(name='fixed-linear',parent='fixed-spline',change='Tie both slopes to one nonnegative log-linear coefficient')],
        predeclaredPrimary='Fixed-linear is selected for zero preservation and one new coefficient before its score fit, not by choosing the best validation variant.',
        presenceHypothesis='Training-only mean residual by registered extra count is not consistently positive (extra1=-0.13787, extra2=-0.00558; extra3 has one auxiliary-only chart). No arbitrary positive presence bonus is introduced.',
        scoreAcceptance='Community validation MAE improves versus count-only, without worse macro/worst-band or official low-end MAE. Also compare to the preceding rejected free-spline stage.',
        inputPolicy='Exact r9 joint-bound descriptor; no extraction, B selection, labels, groups, actual-hand missing values or Source premises changed.',
        refits='Every omission and training-family resample rebuilds the preceding two-stage count backbone and preprocessing, then the fixed residual stage.',
        finalHeldoutUsed=False,freshIndependentEvaluation=False,BModified=False)
    atomic_json(directory/'protocol.json',protocol)
    audit=read(parent/'geometry-audit.json');audit['summary']={v:copy.deepcopy(audit['summary']['joint-bound']) for v in VARIANTS}
    for q in audit['pairs']:q['measurements']={v:copy.deepcopy(q['measurements']['joint-bound']) for v in VARIANTS}
    audit['primary']=PRIMARY;audit['combinationStudy']=VERSION;atomic_json(directory/'geometry-audit.json',audit)
    atomic_json(directory/'checkpoint.json',dict(stage='residual-geometry-prepared',goalComplete=False,finalHeldoutUsed=False,nextAction='Fit the predeclared common-calibration and slope-tying factors on identical frozen data'))
    print('Residual geometry study prepared; no new feature extraction or B execution')


def dataset(directory):
    from arcaea.model.multi_geometry_study import dataset as previous,PRIMARY as OLD
    c=read(directory/'contract.json');pc,pv,pa,meta=previous(Path(c['parentDevelopment']))
    for r,pr in zip(c['rows'],pc['rows']):
        if any(r[k]!=pr[k] for k in ('id','split','group','official','community','frozenInput','quality')):raise ValueError('Frozen residual geometry input differs from its parent')
    return c,{v:pv[OLD] for v in VARIANTS},{v:pa[OLD] for v in VARIANTS},meta


def fit(directory,replicates=200):
    from arcaea.model.independent_refine import fit_balanced
    from arcaea.model.constrained_axis import fit as joint
    from scipy.stats import spearmanr
    if (directory/'development.json').exists():raise ValueError('Completed residual geometry fits are immutable')
    c,values,alternate,meta=dataset(directory);rows=c['rows'];features=values[PRIMARY];train=np.asarray([r['split']=='train' for r in rows]);val=~train;parent=read(directory/'parent-model.json');original=read(Path(c['parentDevelopment'])/'frozen-count-backbone.json');keys=list(original['features']);refs=original['anchorReferences'];settings=dict(kind=original['method'],quality_weighted=original['qualityWeighted'],endpoint_bound=original['endpointBound'])
    def backbone(ff,rr,tt,omitted=None):
        kk=[k for k in keys if k not in ('multi',omitted)];b=fit_balanced(ff,rr,tt,kk,refs,**settings);axes=[] if omitted=='multi' else ['multi'];return joint(ff,rr,tt,b,axes,{'multi':refs['multi']} if axes and refs.get('multi') else {})
    base=backbone(features,rows,train);difference=float(np.max(abs(predict(features,base)-predict(features,original))))
    if difference>1e-8:raise ValueError('Count backbone was not reproduced')
    atomic_json(directory/'frozen-count-backbone.json',base)
    def decorate(b,v):
        b.update(modelVersion=directory.name+'-'+v,featureVersion=parent['featureVersion'],formulas=copy.deepcopy(parent['formulas']),nonPredictiveAxes=parent['nonPredictiveAxes'],multiScope=parent['multiScope'],inputScopes=parent['inputScopes'],inputContract='contract.json',freshIndependentEvaluation=False,annotationUse=parent['annotationUse'])
        if v=='count-only':b['formulas']['multiGeometry']['variant']='count-only'
        return b
    models={};experiments=[]
    for v in VARIANTS:
        guard_resources()
        b=joint(features,rows,train,base,['multi_geometry'],{}) if v=='free-spline' else residual(features,rows,train,base,[] if v=='count-only' else ['multi_geometry'],{},linear=v=='fixed-linear')
        b=decorate(b,v);q=predict(features,b);metrics=report_metrics(rows,q,val,meta);models[v]=b;experiments.append(dict(name=v,validation=metrics,training=report_metrics(rows,q,train,meta),stageParameters=b['stageParameters'],solver=b['stageSolver']));atomic_json(directory/'models'/(v+'.json'),b)
        print(f'{v}: community MAE={metrics["community"]["overall"]["mae"]:.6f}, macro={metrics["community"]["macroMAE"]:.6f}, stage={b["stageParameters"]}',flush=True)
    reproduction=float(np.max(abs(predict(features,models['free-spline'])-predict(features,parent))))
    if reproduction>1e-8:raise ValueError('Free-spline control differs from the preceding geometry candidate')
    chosen=models[PRIMARY];p=predict(features,chosen);control=experiments[0]['validation'];current=experiments[-1]['validation'];accepted=(current['community']['overall']['mae']<control['community']['overall']['mae']-1e-9 and current['community']['macroMAE']<=control['community']['macroMAE']+1e-9 and current['community']['worstBandMAE']<=control['community']['worstBandMAE']+1e-9 and current['official']['low']['mae']<=control['official']['low']['mae']+1e-9)
    chosen.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Predeclared fixed common calibration and one nonnegative geometry coefficient, not best validation variant');atomic_json(directory/'candidate.json',chosen)
    result=dict(version=VERSION,primary=PRIMARY,experiments=experiments,developmentCriteriaPassed=accepted,backboneMaximumReproductionDifference=difference,freeStageReproductionDifference=reproduction,precedingCandidate=report_metrics(rows,predict(features,parent),val,meta),refittedAblations=[],finalHeldoutUsed=False,freshIndependentEvaluation=False)
    need=np.asarray([m['necessaryMulti'] for m in meta]);usable=np.asarray([r['quality']['usable'] for r in rows]);result['conditionalHandStudy']=dict(status='held-model-strata',methodNote='Same frozen AFF geometry and actual-hand inputs. These are fixed-model strata, not a new fit on the small registered-multi cohort.',trainingCharts=int((train&need).sum()),validationCharts=int((val&need).sum()),validationPositiveGeometry=int(sum(u and f['multi_geometry']>0 for u,f in zip(val,features))),experiments=[dict(name='replay-usable-primary',validation=report_metrics(rows,p,val&usable,meta)),dict(name='registered-multi-count-control',validation=report_metrics(rows,predict(features,models['count-only']),val&need,meta)),dict(name='registered-multi-primary',validation=report_metrics(rows,p,val&need,meta))])
    for omitted in (*DIRECT,*HAND,'multi_geometry'):
        guard_resources()
        try:
            ab=backbone(features,rows,train,omitted);b=decorate(residual(features,rows,train,ab,[] if omitted=='multi_geometry' else ['multi_geometry'],{},linear=True),PRIMARY);q=predict(features,b);metrics=report_metrics(rows,q,val,meta);result['refittedAblations'].append(dict(omitted=omitted,status='refitted-fixed-zero-control' if omitted=='endurance' else 'refitted',validation=metrics,deltaCommunityMAE=metrics['community']['overall']['mae']-current['community']['overall']['mae']));atomic_json(directory/'ablations'/(omitted+'.json'),b)
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='failed-fit',reason=str(error)))
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261207);weights=[];scales=[];parts=[];ranks=[];failed=[];certificates=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Residual geometry family refits: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));ii=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])];rr=[rows[i] for i in ii];ff=[features[i] for i in ii];tt=np.ones(len(ii),bool)
        try:
            ab=backbone(ff,rr,tt);b=residual(ff,rr,tt,ab,['multi_geometry'],{},linear=True);q=predict(features,b);weights.append(b['parameters']);scales.append(b['scale']);parts.append((design(matrix(features,b['features']),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(p[val],q[val]).statistic));certificates.append(b['stageSolver'])
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    s=dict(requested=replicates,completed=len(weights),failed=failed,solverCertificates=certificates,scope='Refit both count-backbone stages, fixed residual stage and training preprocessing by family')
    if weights:
        k=len(chosen['features']);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:];central=(design(matrix(features,chosen['features']),chosen)*np.asarray(chosen['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:]
        s.update(parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),scaleQuantiles=np.quantile(scales,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    result['stability']=s;np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(weights),scales=np.asarray(scales),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks));q=predict(alternate[PRIMARY],chosen);delta=abs(q-p);result['snapshotSensitivity']=dict(meanAbsoluteChange=float(delta.mean()),p95AbsoluteChange=float(np.quantile(delta,.95)),maximumAbsoluteChange=float(delta.max()),validation=report_metrics(rows,q,val,meta),geometryInputChanges=0,byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(delta[[r['quality']['tier']==tier for r in rows]].mean())) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)})
    atomic_json(directory/'development.json',result);atomic_json(directory/'checkpoint.json',dict(stage='residual-geometry-developed',goalComplete=False,finalHeldoutUsed=False,developmentCriteriaPassed=accepted,nextAction='Verify unchanged inputs, zero-preserving combination, report all metrics and separately accept or reject'))
    print('Residual geometry matched criterion: '+str(accepted))


def render(directory):
    from arcaea.model.controlled_report import render as report
    report(directory,dataset,PRIMARY,'multi_geometry','geometry-audit.json','Zero-preserving geometry combination: constrained residual fits',(directory/'formula-notes.md').read_text())
