"""Frozen Source geometry and shared aim/control boundary study."""
from pathlib import Path
from collections import defaultdict
import copy
import json
import math
import time
import numpy as np
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections
from arcaea.demands.independent import tail
from arcaea.demands.local_evidence import clip
from arcaea.demands.aim_witness import witnesses as prior_witnesses,clip_value as prior_clip
from arcaea.demands.entry_control import VERSION,PARAMETERS,measure,SourceGeometry,preferred_load

VARIANTS=('legacy','prior-source-consumption','contact-source-entry','obligation-partition','contact-preferred-source','preferred-obligation-partition')
PRIMARY=VARIANTS[-1]


def annotations(contract):
    human=read(Path(contract['parentRun'])/'inputs/development-annotations.json');tasks={t['id']:t for t in human['annotation_tasks']};aspects={t['id']:t for t in human['aspect_tasks']};pairs=[];anchors=[]
    for answer,task in [(a,tasks[a['task_id']]) for a in human['annotations']]+[(a,aspects[a['task_id']]) for a in human['aspect_answers']]:
        p=json.loads(task['payload']);a=json.loads(answer['payload']);axis=p.get('axis')
        if axis not in ('aim','arc'):continue
        if 'right' in p and a.get('answer') in ('left','right','tie','equal'):pairs.append(dict(task=task['id'],axis=axis,left=p['left'],right=p['right'],answer=a['answer']))
        elif task.get('role')=='anchor' and 'rating' in a:anchors.append(dict(task=task['id'],axis=axis,part=p['left'],suitability=a['rating'],level=p.get('anchorLevel')))
    return pairs,anchors


def part_key(part):return str(part.get('startMs',0.))+':'+str(part.get('endMs'))+':'+str(part.get('focusStartMs'))+':'+str(part.get('focusEndMs'))


def audit(directory,parent,limit=0):
    if parent is None:raise ValueError('Entry/control audit requires --parent development directory')
    if (directory/'entry-control-audit.json').exists():raise ValueError('Completed audit is immutable')
    parent=parent.resolve();old=read(parent/'contract.json')
    if any(r['split'] not in ('train','validation') for r in old['rows']):raise ValueError('Final-heldout rows forbidden')
    if not (directory/'contract.json').exists():
        atomic_json(directory/'protected-before.json',protections());contract=copy.deepcopy(old);contract['parentDevelopment']=str(parent)
        contract['entryControlMethod']=VERSION;contract['entryControlParameters']=PARAMETERS
        for r in contract['rows']:r['localArtifact']=str((parent/r['localArtifact']).resolve());r['entryControlArtifact']='entry-control/'+r['id'].replace(':','--')+'.json.gz'
        atomic_json(directory/'contract.json',contract);atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
        atomic_json(directory/'protocol.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,
            factors=[dict(name='legacy',change='Frozen contact-centre aim and authored-time Arc-control baseline'),
                dict(name='prior-source-consumption',parent='legacy',change='Reproduce the prior required-geometry first-consumption trial, retaining its limitations'),
                dict(name='contact-source-entry',parent='prior-source-consumption',change='Frozen Source timing-primitive target and exact rectangle ray-chord width, actual release point'),
                dict(name='obligation-partition',parent='contact-source-entry',change='Shared Source-obligation boundary: target transitions including in-contact entries are aim, uninterrupted same-chain Arc obligations are control'),
                dict(name='contact-preferred-source',parent='contact-source-entry',change='Canonical Source-reference displacement and full target chord; retain contact-release time budget'),
                dict(name='preferred-obligation-partition',parent='contact-preferred-source',change='Shared obligation partition, including in-contact target entries and disjoint Arc control')],
            selection='Primary fixed by semantic boundary before formula calibration and score fitting; no variant selected by chart names, labels or A errors',
            sourceProvenance='Unchanged Source::primitive/present/target/accepts and geometry::position from the initial A implementation archive; copied Source/AFF only',
            knownPolicy='Source envelope mismatches and unresolved movement context are unknown; whole-chart hand points require globally usable frozen replay. B risks stratify separately.',
            modelPolicy='Non-aim/non-arc base coefficients/scales frozen across variants. Fit common gain/offset and nonnegative two-segment aim/arc terms. Original grouped splits/loss/training endpoint constraints.',
            scoreAcceptance='Improve community validation MAE versus matched legacy, no worse macro/worst-band or official low-end error; also report preceding candidate',
            finalHeldoutUsed=False,independentValidation=False,BModified=False))
    contract=read(directory/'contract.json');pairs,anchors=annotations(contract);parts=defaultdict(dict)
    for pair in pairs:
        for side in ('left','right'):part=pair[side];parts[part['chartId']][part_key(part)]=part
    for anchor in anchors:part=anchor['part'];parts[part['chartId']][part_key(part)]=part
    done=0;started=time.time()
    for row in contract['rows']:
        target=directory/row['entryControlArtifact']
        if target.exists():continue
        guard_resources();folder=Path(row['frozenInput']);source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz');saved=read(folder/'features.json.gz');local=read(Path(row['localArtifact']));text=(folder/'chart.aff').read_text()
        current=measure(source,plan,text,local,PARAMETERS);prior=prior_witnesses(source,plan,local)
        def measured(part):
            a=part.get('focusStartMs',part.get('startMs',-math.inf));b=part.get('focusEndMs',part.get('endMs',math.inf))
            old_aim=clip(local,part,'aim',contract['formulas']);old_arc=clip(local,part,'arc',contract['formulas'])
            return {'legacy':dict(aim=old_aim,arc=old_arc),
                'prior-source-consumption':dict(aim=prior_clip(local,prior,part,'consumptionTime',contract['formulas']),arc=old_arc),
                'contact-source-entry':dict(aim=current['contactAim'](a,b),arc=old_arc),
                'obligation-partition':dict(aim=current['partitionAim'](a,b),arc=current['arc'](a,b)),
                'contact-preferred-source':dict(aim=current['contactPreferredAim'](a,b),arc=old_arc),
                'preferred-obligation-partition':dict(aim=current['partitionPreferredAim'](a,b),arc=current['arc'](a,b))}
        whole=measured(dict(startMs=-math.inf,endMs=math.inf));features={v:{k:whole[v][k]['value'] if saved['primary']['quality']['usable'] else None for k in ('aim','arc')} for v in VARIANTS}
        # The legacy numerical feature values come from the exact original
        # measurement, whose aim opportunity support differs from clip helpers.
        features['legacy']={k:saved['primary']['features'][k] for k in ('aim','arc')}
        alternate={v:dict(aim=None,arc=None) for v in VARIANTS};alternate['legacy']={k:saved['alternate']['features'][k] for k in ('aim','arc')}
        if saved['alternate']['quality']['usable']:
            altplan=read(folder/'alternate.json.gz');alt=saved['alternate'];alocal=dict(evidence=[dict(e,aimMoves=[]) for e in alt['evidence']],dirtyIntervals=[],unlocalized=[],invalidContacts=[])
            # Derive old aim movement witnesses using the shared deterministic
            # extractor, without solving or repairing the saved alternate.
            from arcaea.demands.local_evidence import measure_local
            alocal=measure_local(source,altplan,alt,contract['formulas']);aw=prior_witnesses(source,altplan,alocal);am=measure(source,altplan,text,alocal,PARAMETERS)
            alternate['prior-source-consumption']=dict(aim=prior_clip(alocal,aw,dict(startMs=-math.inf,endMs=math.inf),'consumptionTime',contract['formulas'])['value'],arc=alt['features']['arc'])
            alternate['contact-source-entry']=dict(aim=am['contactAim'](-math.inf,math.inf)['value'],arc=alt['features']['arc'])
            alternate['obligation-partition']=dict(aim=am['partitionAim'](-math.inf,math.inf)['value'],arc=am['arc'](-math.inf,math.inf)['value'])
            alternate['contact-preferred-source']=dict(aim=am['contactPreferredAim'](-math.inf,math.inf)['value'],arc=alt['features']['arc'])
            alternate['preferred-obligation-partition']=dict(aim=am['partitionPreferredAim'](-math.inf,math.inf)['value'],arc=am['arc'](-math.inf,math.inf)['value'])
        serial={k:v for k,v in current.items() if not callable(v)};serial['contactSources']=local['contactSources']
        write_gz(target,dict(version=VERSION,features=features,alternate=alternate,ledger=serial,
            clips={key:measured(part) for key,part in parts.get(row['id'],{}).items()},
            frozenInput=row['frozenInput'],quality=row['quality']))
        done+=1
        if done%25==0:print(f'Entry/control new charts: {done}; {row["id"]}; {time.time()-started:.1f}s',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['entryControlArtifact']).exists() for r in contract['rows']);atomic_json(directory/'checkpoint.json',dict(stage='entry-control-measuring',completed=completed,total=len(contract['rows']),goalComplete=False,finalHeldoutUsed=False))
    if completed<len(contract['rows']):print(f'Entry/control pending: {len(contract["rows"])-completed}');return
    finish_audit(directory,contract,pairs,anchors)


def finish_audit(directory,contract,pairs,anchors):
    cache={};rows={r['id']:r for r in contract['rows']};charts=[]
    for row in contract['rows']:
        d=read(directory/row['entryControlArtifact']);ledger=d['ledger'];cache[row['id']]=dict(features=d['features'],clips=d['clips'])
        charts.append(dict(id=row['id'],split=row['split'],officialBand=int(row['official']),quality=row['quality']['tier'],features=d['features'],
            geometryFailures=len(ledger['geometryFailures']),contactEntries=len(ledger['contactEntries']),partitionEntries=len(ledger['partitionEntries']),controlSpans=len(ledger['controlSpans'])))
    def get(part,variant,axis):
        d=cache.get(part.get('chartId'))
        if d is None:return dict(value=None,reason='outside-development-partitions')
        return d['clips'][part_key(part)][variant][axis]
    references={v:{} for v in VARIANTS}
    for variant in VARIANTS:
        for axis in ('aim','arc'):
            values=[]
            for a in anchors:
                if a['axis']!=axis:continue
                m=get(a['part'],variant,axis);a.setdefault('measurements',{})[variant]=m;row=rows.get(a['part'].get('chartId'))
                if row and row['split']=='train' and a['suitability']>=4 and a['level'] in ('medium','high') and m['value'] is not None and m['value']>0:values.append(m['value']*(2 if a['level']=='medium' else 1))
            if values:references[variant][axis]=float(np.median(values))
    for pair in pairs:
        pair['measurements']={}
        for variant in VARIANTS:
            l=get(pair['left'],variant,pair['axis']);r=get(pair['right'],variant,pair['axis']);agreement=None
            if l['value'] is not None and r['value'] is not None:
                a,b=l['value'],r['value'];t=.05*max(1.,abs(a),abs(b));agreement=abs(a-b)<=t if pair['answer'] in ('tie','equal') else a>b+t if pair['answer']=='left' else b>a+t
            pair['measurements'][variant]=dict(left=l,right=r,agreement=agreement)
    summary={axis:{v:dict(total=sum(p['axis']==axis for p in pairs),measured=sum(p['axis']==axis and p['measurements'][v]['agreement'] is not None for p in pairs),agreement=sum(p['axis']==axis and p['measurements'][v]['agreement'] is True for p in pairs)) for v in VARIANTS} for axis in ('aim','arc')}
    atomic_json(directory/'entry-control-audit.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,charts=charts,pairs=pairs,anchors=anchors,anchorReferences=references,summary=summary,
        finalHeldoutUsed=False,independentValidation=False,chartSpecificRules=False))
    print('Entry/control developer comparisons: '+str(summary))


def augment_preferred(directory,limit=0):
    """Retain the measured minimum-distance study and add one pose hypothesis.

    Only derived A measurements change. Required-distance values, Arc-control
    values and B/AFF inputs are preserved; no content hashes are used.
    """
    contract=read(directory/'contract.json');prior_dir=directory/'required-geometry'
    if not prior_dir.exists():raise ValueError('Archive the completed required-geometry study before this development revision')
    if (directory/'entry-control-audit.json').exists():raise ValueError('Preferred-pose revision already completed')
    pairs,anchors=annotations(contract);parts=defaultdict(dict)
    for pair in pairs:
        for side in ('left','right'):part=pair[side];parts[part['chartId']][part_key(part)]=part
    for anchor in anchors:part=anchor['part'];parts[part['chartId']][part_key(part)]=part
    done=0;started=time.time()
    for row in contract['rows']:
        target=directory/row['entryControlArtifact']
        if target.exists():continue
        guard_resources();data=read(prior_dir/row['entryControlArtifact']);folder=Path(row['frozenInput']);source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz');local=read(Path(row['localArtifact']));text=(folder/'chart.aff').read_text();geometry=SourceGeometry(source,text,PARAMETERS);origin=source.get('timeOriginMs',0.)
        hits=defaultdict(list)
        for h in plan['report']['judgmentHits']:hits[h['contact']].append(h)
        entries_by_mode={'contact-preferred-source':data['ledger']['contactEntries'],'preferred-obligation-partition':data['ledger']['partitionEntries']}
        starts=np.asarray([e['startMs'] for e in local['evidence']]);ends=np.asarray([e['endMs'] for e in local['evidence']]);known=np.asarray([e['values']['aim'] is not None for e in local['evidence']])
        for failure in data['ledger']['geometryFailures']:
            t=failure['timeMs'];known&=~((starts<t+2000)&(ends>t-2000))
        for entries in entries_by_mode.values():
            for e in entries:
                previous_sources=e['previousSources'];previous_time=e['startMs']-origin
                if not previous_sources:
                    old_hits=[h for cid in e['previousContactIds'] for h in hits[cid] if h['timeMs']<=previous_time+1e-7]
                    if old_hits:
                        previous_time=max(h['timeMs'] for h in old_hits);previous_sources=sorted({h['source'] for h in old_hits if abs(h['timeMs']-previous_time)<1e-7})
                old=geometry.reference(previous_sources,previous_time) if previous_sources else None;t=e['endMs']-origin;bounds=geometry.intersection(e['sourceIds'],t);preferred=geometry.reference(e['sourceIds'],t)
                e['previousSourceTimeMs']=previous_time+origin;e['previousSources']=previous_sources;e['previousPreferredPoint']=old.tolist() if old is not None else None
                e['preferredLoad']=preferred_load(old,bounds,preferred,(e['endMs']-e['startMs'])/1000,PARAMETERS) if old is not None and bounds is not None else None
        def value(mode,part):
            a=part.get('focusStartMs',part.get('startMs',-math.inf));b=part.get('focusEndMs',part.get('endMs',math.inf));selected=(ends>a)&(starts<b)
            if not selected.any() or not known[selected].all():return dict(value=None,reason='unresolved-local-context')
            es=[e for e in entries_by_mode[mode] if a<=e['endMs']<b]
            if any(not e['observed'] or e['preferredLoad'] is None for e in es):return dict(value=None,reason='unresolved-preferred-source-entry')
            vs=[e['preferredLoad']['value'] for e in es];return dict(value=tail(vs,np.ones(len(vs)),PARAMETERS['tailFraction'],PARAMETERS['minimumSupportActions']),reason=None,entries=len(es))
        for mode,arc_mode in [('contact-preferred-source','contact-source-entry'),('preferred-obligation-partition','obligation-partition')]:
            data['features'][mode]=dict(aim=value(mode,{})['value'] if row['quality']['usable'] else None,arc=data['features'][arc_mode]['arc'])
            for key,part in parts.get(row['id'],{}).items():data['clips'][key][mode]=dict(aim=value(mode,part),arc=data['clips'][key][arc_mode]['arc'])
            data['alternate'][mode]=dict(aim=None,arc=data['alternate'][arc_mode]['arc'])
        saved=read(folder/'features.json.gz')
        if saved['alternate']['quality']['usable']:
            from arcaea.demands.local_evidence import measure_local
            alt=saved['alternate'];ap=read(folder/'alternate.json.gz');al=measure_local(source,ap,alt,contract['formulas']);am=measure(source,ap,text,al,PARAMETERS)
            data['alternate']['contact-preferred-source']['aim']=am['contactPreferredAim'](-math.inf,math.inf)['value'];data['alternate']['preferred-obligation-partition']['aim']=am['partitionPreferredAim'](-math.inf,math.inf)['value']
        data['version']=VERSION;data['ledger']['version']=VERSION;write_gz(target,data);done+=1
        if done%50==0:print(f'Preferred Source-pose revision: {done}; {time.time()-started:.1f}s',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['entryControlArtifact']).exists() for r in contract['rows'])
    atomic_json(directory/'checkpoint.json',dict(stage='preferred-entry-measuring',completed=completed,total=len(contract['rows']),finalHeldoutUsed=False,goalComplete=False))
    if completed==len(contract['rows']):finish_audit(directory,contract,pairs,anchors)


def dataset(directory,endurance_parent):
    from arcaea.model.independent_refine import dataset as original_dataset
    from arcaea.model.independent import matrix,DIRECT,HAND
    contract,original,alternative,meta=original_dataset(directory);endurance_parent=endurance_parent.resolve();ec=read(endurance_parent/'contract.json');erows={r['id']:r for r in ec['rows']};emodel=read(endurance_parent/'candidate.json')
    if emodel.get('stageAxis')!='endurance' or any(abs(v)>1e-12 for v in emodel['stageParameters'][2:]):raise ValueError('The explicit preceding endurance study must declare zero learned endurance support for this controlled baseline')
    values={v:[] for v in VARIANTS};alternates={v:[] for v in VARIANTS}
    for row,f,a in zip(contract['rows'],original,alternative):
        e=erows[row['id']]
        if any(row[k]!=e[k] for k in ('split','group','official','community','frozenInput','quality')):raise ValueError('Endurance input contract differs from entry/control study')
        data=read(directory/row['entryControlArtifact']);ed=read(endurance_parent/e['enduranceArtifact']);ev=ed['features'][emodel['formulas']['enduranceBounded']['variant']];av=ed['alternate'][emodel['formulas']['enduranceBounded']['variant']]
        for v in VARIANTS:values[v].append(dict(f,**data['features'][v],endurance=ev));alternates[v].append(dict(a,**data['alternate'][v],endurance=av))
        row['enduranceArtifact']=str((endurance_parent/e['enduranceArtifact']).resolve())
    contract['frozenEnduranceStudy']=str(endurance_parent);contract['nonPredictiveAxes']=dict(endurance='Held at zero across all comparisons, following prior training zero support; excludes the old hidden aim/Arc-dependent endurance signal')
    # Unchanged specialist cohort definition, fitted using original training
    # measurements only, independent of which formula wins any comparison.
    train=np.asarray([r['split']=='train' for r in contract['rows']]);raw=matrix(original,list(DIRECT+HAND));scales=[]
    for column in raw[train].T:
        positive=column[np.isfinite(column)&(column>0)];scales.append(max(.01,float(np.quantile(positive,.9))) if len(positive) else 1.)
    for r,m in zip(raw/np.asarray(scales),meta):
        finite=r[np.isfinite(r)];m['specialist']=bool(len(finite) and finite.max()>1.5 and finite.mean()<.8)
    return contract,values,alternates,meta,emodel


def fit(directory,endurance_parent,replicates=200):
    from collections import Counter
    from scipy.stats import spearmanr
    from arcaea.model.independent import DIRECT,HAND,predict,report_metrics,design,matrix
    from arcaea.model.independent_refine import fit_balanced
    from arcaea.model.constrained_axis import fit as fit_joint
    if endurance_parent is None:raise ValueError('Entry/control fitting requires an explicit --endurance-parent')
    if (directory/'development.json').exists():raise ValueError('Completed development cannot be overwritten')
    contract,values,alternates,meta,emodel=dataset(directory,endurance_parent);rows=contract['rows'];train=np.asarray([r['split']=='train' for r in rows]);val=~train
    parent=read(directory/'parent-model.json');audit=read(directory/'entry-control-audit.json');axes=['aim','arc'];keys=[k for k in DIRECT+HAND if k not in (*axes,'endurance')];reference=parent['anchorReferences']
    settings=dict(kind=parent['method'],quality_weighted=parent['qualityWeighted'],endpoint_bound=parent['endpointBound']);base=fit_balanced(values['legacy'],rows,train,keys,reference,**settings)
    atomic_json(directory/'frozen-other-axis-base.json',base);protocol=read(directory/'protocol.json');protocol['modelPreparation']='Across every matched variant hold endurance at zero, following the preceding training result, to prevent its old aim/Arc-dependent readout from leaking the changed axes into the fixed base. Report the untouched preceding model separately.';protocol['stageSolver']='Small positive-definite convex QP; enumerated active sets with primal/dual/stationarity checks'
    atomic_json(directory/'protocol.json',protocol);atomic_json(directory/'contract.json',contract)
    experiments=[];models={};predictions={}
    for variant in VARIANTS:
        guard_resources();refs={k:v for k,v in (reference if variant=='legacy' else audit['anchorReferences'][variant]).items() if k in axes}
        b=fit_joint(values[variant],rows,train,base,axes,refs)
        b.update(modelVersion=directory.name+'-'+variant,featureVersion='independent-demand-timeline/9',
            formulas=dict(contract['formulas'],enduranceBounded=emodel['formulas']['enduranceBounded'],**(dict(entryControl=dict(method=VERSION,variant=variant,**PARAMETERS)) if variant!='legacy' else {})),
            nonPredictiveAxes=contract['nonPredictiveAxes'],inputContract='contract.json',freshIndependentEvaluation=False,annotationUse='Existing developer comparisons and training anchors, not independent validation')
        p=predict(values[variant],b);models[variant]=b;predictions[variant]=p;m=report_metrics(rows,p,val,meta)
        experiments.append(dict(name=variant,validation=m,training=report_metrics(rows,p,train,meta),stageParameters=b['stageParameters'],solver=b['stageSolver']))
        atomic_json(directory/'models'/(variant+'.json'),b)
        print(f'{variant}: community MAE={m["community"]["overall"]["mae"]:.4f}, macro={m["community"]["macroMAE"]:.4f}, coefficients={b["stageParameters"]}',flush=True)
    chosen=models[PRIMARY];p=predictions[PRIMARY];baseline=experiments[0]['validation'];current=experiments[-1]['validation']
    accepted=(current['community']['overall']['mae']<baseline['community']['overall']['mae'] and current['community']['macroMAE']<=baseline['community']['macroMAE'] and
        current['community']['worstBandMAE']<=baseline['community']['worstBandMAE'] and current['official']['low']['mae']<=baseline['official']['low']['mae'])
    chosen.update(developmentCriteriaPassed=accepted,publicationEligible=False,selectedBy='Primary Source-obligation partition fixed before score fits; preceding endurance zero-support treatment common to every matched control')
    atomic_json(directory/'candidate.json',chosen)
    original_features=[read(Path(r['frozenInput'])/'features.json.gz')['primary']['features'] for r in rows]
    result=dict(version=VERSION,primary=PRIMARY,experiments=experiments,developmentCriteriaPassed=accepted,refittedAblations=[],
        precedingCandidate=report_metrics(rows,predict(original_features,parent),val,meta),finalHeldoutUsed=False,freshIndependentEvaluation=False)
    for omitted in DIRECT+HAND:
        guard_resources()
        try:
            ab=fit_balanced(values['legacy'],rows,train,[k for k in keys if k!=omitted],reference,**settings);active=[k for k in axes if k!=omitted]
            b=fit_joint(values[PRIMARY],rows,train,ab,active,{k:v for k,v in audit['anchorReferences'][PRIMARY].items() if k in active});q=predict(values[PRIMARY],b);m=report_metrics(rows,q,val,meta)
            result['refittedAblations'].append(dict(omitted=omitted,status='refitted-fixed-zero-control' if omitted=='endurance' else 'refitted',validation=m,deltaCommunityMAE=m['community']['overall']['mae']-current['community']['overall']['mae']))
            atomic_json(directory/'ablations'/(omitted+'.json'),b)
        except ValueError as error:result['refittedAblations'].append(dict(omitted=omitted,status='failed-fit',reason=str(error)))
    groups=sorted({r['group'] for r,u in zip(rows,train) if u});rng=np.random.default_rng(20261130);parameters=[];parts=[];ranks=[];failed=[];certificates=[]
    for rep in range(replicates):
        if rep%25==0:guard_resources();print(f'Training-family joint refits: {rep}/{replicates}',flush=True)
        counts=Counter(rng.choice(groups,len(groups),replace=True));indices=[i for i,(r,u) in enumerate(zip(rows,train)) if u for _ in range(counts[r['group']])]
        rr=[rows[i] for i in indices];ff=[values['legacy'][i] for i in indices];sf=[values[PRIMARY][i] for i in indices];tt=np.ones(len(rr),bool)
        try:
            ab=fit_balanced(ff,rr,tt,keys,reference,**settings);b=fit_joint(sf,rr,tt,ab,axes,audit['anchorReferences'][PRIMARY]);q=predict(values[PRIMARY],b)
            parameters.append(b['parameters']);parts.append((design(matrix(values[PRIMARY],b['features']),b)*np.asarray(b['parameters']))[val].mean(0));ranks.append(float(spearmanr(p[val],q[val]).statistic));certificates.append(b['stageSolver'])
        except ValueError as error:failed.append(dict(replicate=rep,reason=str(error)))
    stability=dict(requested=replicates,completed=len(parameters),failed=failed,solverCertificates=certificates,scope='Training-family resampling refits base, joint stage and preprocessing; training developer anchor units fixed')
    if parameters:
        k=len(chosen['features']);grouped=np.asarray(parts)[:,1:1+k]+np.asarray(parts)[:,1+k:];central=(design(matrix(values[PRIMARY],chosen['features']),chosen)*np.asarray(chosen['parameters']))[val].mean(0);central=central[1:1+k]+central[1+k:]
        stability.update(parameterQuantiles=np.quantile(parameters,[.05,.5,.95],axis=0).tolist(),meanAxisContributionQuantiles=np.quantile(grouped,[.05,.5,.95],axis=0).tolist(),
            predictionRankSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionRankSpearmanQuantiles=np.quantile([spearmanr(central,v).statistic for v in grouped],[.05,.5,.95]).tolist())
    np.savez_compressed(directory/'bootstrap.npz',parameters=np.asarray(parameters),meanContributions=np.asarray(parts),rankingSpearman=np.asarray(ranks));result['stability']=stability
    alt=predict(alternates[PRIMARY],chosen);delta=alt-p;result['snapshotSensitivity']=dict(meanAbsoluteChange=float(np.mean(abs(delta))),p95AbsoluteChange=float(np.quantile(abs(delta),.95)),maximumAbsoluteChange=float(np.max(abs(delta))),validation=report_metrics(rows,alt,val,meta),
        byQuality={tier:dict(n=sum(r['quality']['tier']==tier for r in rows),meanAbsoluteChange=float(np.mean(abs(delta[[r['quality']['tier']==tier for r in rows]])))) for tier in ('explained','replay-only','unreliable') if any(r['quality']['tier']==tier for r in rows)})
    atomic_json(directory/'development.json',result)
    for row,f in zip(rows,values[PRIMARY]):
        record=read(Path(row['frozenInput'])/'features.json.gz')['primary'];data=read(directory/row['entryControlArtifact']);record['features']=f;ledger=data['ledger'];by_frame=defaultdict(list)
        ends=np.asarray([e['endMs'] for e in record['evidence']])
        for entry in ledger['partitionEntries']:
            i=int(np.clip(np.searchsorted(ends,entry['endMs'],side='right'),0,len(ends)-1))
            if entry['preferredLoad'] is not None:by_frame[i].append(entry['preferredLoad']['value'])
        for i,e in enumerate(record['evidence']):
            if f['aim'] is not None:e['aimOpportunities']=by_frame[i];e['values']['aim']=float(np.mean(by_frame[i])) if by_frame[i] else 0.
            if f['arc'] is not None:e['values']['arc']=ledger['arcValues'][i]
        if f['endurance'] is not None:
            ed=read(Path(row['enduranceArtifact']));ev=emodel['formulas']['enduranceBounded']['variant']
            for e,frame in zip(record['evidence'],ed['ledger']['frames']):e['values']['endurance']=frame['bounds'][ev]['lower']
        row['featureArtifact']='features/'+row['id'].replace(':','--')+'.json.gz';write_gz(directory/row['featureArtifact'],record)
    contract['featureVersion']='independent-demand-timeline/9';atomic_json(directory/'contract.json',contract)
    atomic_json(directory/'checkpoint.json',dict(stage='entry-control-model-developed',goalComplete=False,developmentCriteriaPassed=accepted,finalHeldoutUsed=False,candidate='candidate.json',report='report.md',
        nextAction='Review exact Source-envelope compatibility, disjoint control intervals, calibrated comparisons and complete error/ablation evidence before accepting; retain unexplained coordination and multi limits'))
    print('Entry/control primary criterion: '+str(accepted))
    return result


def render(directory):
    """Write complete development diagnostics without opening the final holdout."""
    import csv
    from scipy.stats import spearmanr
    from arcaea.model.independent import predict,report_metrics,populations
    c=read(directory/'contract.json')
    c,values,alternate,meta,emodel=dataset(directory,Path(c['frozenEnduranceStudy']))
    rows=c['rows'];model=read(directory/'candidate.json');result=read(directory/'development.json');audit=read(directory/'entry-control-audit.json')
    train=np.asarray([r['split']=='train' for r in rows]);p=predict(values[PRIMARY],model)
    originals=[read(Path(r['frozenInput'])/'features.json.gz')['primary']['features'] for r in rows]
    old=predict(originals,read(directory/'parent-model.json'));ap=predict(alternate[PRIMARY],model)
    def metrics(pred,use):
        m=report_metrics(rows,pred,use,meta);common=use&np.asarray([r['community'] is not None for r in rows])
        actual=np.asarray([r['community']-r['official'] for r,u in zip(rows,common) if u]);estimated=pred[common]-np.asarray([r['official'] for r,u in zip(rows,common) if u])
        nz=actual!=0
        m['communityVsOfficial'].update(deltaRankSpearman=float(spearmanr(actual,estimated).statistic) if len(actual)>1 and np.std(actual)>0 and np.std(estimated)>0 else None,
            nonzeroCount=int(nz.sum()),nonzeroOnlyDirectionAgreement=float(np.mean(np.sign(actual[nz])==np.sign(estimated[nz]))) if nz.any() else None)
        return m
    ms={name:metrics(p,use) for name,use in [('train',train),('validation',~train)]};ms['alternateValidation']=metrics(ap,~train)
    # Uncertainty diagnostic for reused validation, not a new selection rule
    # or an independent evaluation. Parameters remain the already fitted ones.
    baseline=predict(values['legacy'],read(directory/'models/legacy.json'));groups=sorted({r['group'] for r,u in zip(rows,~train) if u});index={g:i for i,g in enumerate(groups)}
    group_n=np.zeros(len(groups));group_d=np.zeros(len(groups))
    for r,a,b,use in zip(rows,p,baseline,~train):
        if use and r['community'] is not None:
            i=index[r['group']];group_n[i]+=1;group_d[i]+=abs(a-r['community'])-abs(b-r['community'])
    rng=np.random.default_rng(20261201);draw=rng.multinomial(len(groups),np.full(len(groups),1/len(groups)),size=5000);den=draw@group_n;d=(draw@group_d)[den>0]/den[den>0]
    uncertainty=dict(replicates=len(d),communityCharts=int(group_n.sum()),labeledValidationFamilies=int((group_n>0).sum()),
        meanAbsoluteErrorDelta=float(group_d.sum()/group_n.sum()),pairedFamilyBootstrap95Interval=np.quantile(d,[.025,.975]).tolist(),
        scope='Fixed candidate versus matched legacy; reused validation-family diagnostic, not independent validation or a candidate selection criterion')
    ms['comparisonUncertainty']=uncertainty
    atomic_json(directory/'metrics.json',ms);atomic_json(directory/'populations.json',populations(rows,meta))
    f=lambda x:'—' if x is None else f'{x:.4f}'
    lines=['# Frozen Source target acquisition and Arc-control boundary','',
        'Only the original 510 training and 100 validation charts are used. The original final holdout was consumed in r1; it is neither reopened nor used to select this reconstruction. All comparisons with manual answers are developer calibration, not independent validation.','',
        '## Result','',f'Primary: `{PRIMARY}`. Predeclared prediction criterion: **{result["developmentCriteriaPassed"]}**. Publication eligible: **false**. Software correctness, construct validity and prediction acceptance are recorded separately in acceptance.json.',
        '', 'Minimum-required geometry reduced Aim developer agreement from 4/8 to 3/8; Arc remained 2/5. The preferred-reference hypothesis also remains 3/8 and 2/5. All four original geometry variants are retained under required-geometry/, and all six final variants are retained here. No variant is relabelled successful because of a total-score error.',
        '', '## Definition, units, zero and boundaries','',
        'The frozen Source implementation defines rectangular accepted regions. Ground has finite horizontal width and an upper vertical boundary; sky targets have finite rectangles except for the Source skyline clamp. Integrated timing primitives determine Source presence. A post-authored-tail obligation can map back to an earlier target position during scroll reversal; clamping to the authored tail is incorrect.',
        '', 'Required-geometry Aim uses distance from the saved preceding release pose to the accepted target intersection. Width is the forward ray chord through that rectangle, not an ellipsoid projection. Its numerator is displacement / movementReference + log2(1 + displacement / width), divided by effective movement time with a 35 ms floor. Units are declared movement-and-information units per second, not measured human movement duration. Already inside the region gives a true logical-feasibility zero. Vertical ground movement can remain positive while precision is zero because its accepted region is unbounded vertically.',
        '', 'Preferred-reference Aim is a separate hypothesis: transition between canonical Source references, with the target full line chord defining width. Finite dimensions use the feasible intersection midpoint; unbounded dimensions use the projected authored reference. Previous canonical targets, rather than arbitrary B parking positions, prevent repeated identical targets from manufacturing recentring work. This hypothesis expresses a preferred margin, not a necessary-movement lower bound or physiological measurement. No known previous target pose means no fabricated entry observation.',
        '', 'The partition assigns discrete target transitions, including transitions within one saved contact, to Aim. Consecutive obligations in a continuously contacted connected Arc domain belong to control; repeated same-object hold ticks do not create target entries. Compatible zero-gap non-fresh contact splits are joined only in the A phase ledger for representation invariance, preserving every raw B contact ID. Raw B plans are unchanged.',
        '', 'Arc control retains the existing speed and normal-acceleration log terms with the declared tolerance reference and 0.15 turning weight. Derivative stencils are clipped to each control span. It measures the saved legal path conditionally, not the minimum possible path; unnecessary B motion remains a limitation. Entry and control phases of one physical finger do not overlap. Cross-hand coupling belongs to coordination, not to another copy of these two individual loads.',
        '', 'Aim aggregates an upper 20% action tail with a minimum of eight opportunities. Arc aggregates an upper 20% time tail with minimum four seconds. The minimum support prevents a single arbitrarily short spike from determining the whole chart. More low-demand opportunities can still dilute the action tail; this is an unresolved aggregation limitation, not silently repaired here. Empty supported entry sets score zero. Missing context or incompatible saved hit geometry remains unknown, never an observed zero.',
        '', 'Whole-chart hand features require the original replay-quality usability decision. Local evidence is preserved for developer clips. B risk flags supply strata only; no quality flag, source name, chart identity, official label or community label enters a difficulty feature.',
        '', '## Attributable sequence','', '| Variant | Parent factor |','|---|---|']
    for factor in read(directory/'protocol.json')['factors']:lines.append(f'| {factor["name"]} | {factor.get("change",factor.get("changed",""))} |')
    lines+=['', 'The preferred-reference addition followed the failed minimum-geometry developer check and preceded every total-score fit. It is therefore development calibration. The contact and partition preferred factors each change only the declared geometry/boundary factor relative to their control.',
        '', '## Controlled ML comparison','',
        'Every matched variant uses the same frozen non-Aim/non-Arc base, nonnegative two-piece terms for Aim and Arc, and a common gain and offset. Other demand ratios cannot move among variants. Training-only preprocessing and original community-primary loss, official auxiliary loss and endpoint constraints are preserved. Endurance has zero weight in every matched control following its preceding training result; otherwise its old Aim/Arc-based driver would leak the changed axes back into the fixed base. The untouched preceding candidate is reported separately, so this removal is not credited to the phase reconstruction.',
        '', 'The small second-stage convex QP enumerates active sets and checks primal feasibility, dual feasibility and stationarity. These certificates validate optimization, not the demand meanings. Base fitting retains its original optimizer; failures are retained.',
        '', 'Primary joint parameters (offset, common gain, Aim lower, Arc lower, Aim upper, Arc upper): `'+json.dumps(model['stageParameters'])+'`. Zero Arc slopes mean the central fit gives no predictive support to the reconstructed control term; an improved combined error does not validate it.',
        '', '| Variant | Community n | MAE | Macro | Worst grade | Official low MAE |','|---|---:|---:|---:|---:|---:|']
    for e in result['experiments']:
        a=e['validation'];lines.append(f'| {e["name"]} | {a["community"]["overall"]["n"]} | {f(a["community"]["overall"]["mae"])} | {f(a["community"]["macroMAE"])} | {f(a["community"]["worstBandMAE"])} | {f(a["official"]["low"]["mae"])} |')
    prior=result['precedingCandidate'];lines+=['',f'Untouched r2 candidate: community MAE {f(prior["community"]["overall"]["mae"])}, macro {f(prior["community"]["macroMAE"])}, official low MAE {f(prior["official"]["low"]["mae"])}.',
        '', 'Paired validation-family uncertainty diagnostic: `'+json.dumps(uncertainty)+'`. This uses fixed fitted models on reused validation, not an independent evaluation or an additional selection rule.',
        '', '## Overall and per-grade errors','', '| Split | Target | n | MAE | Bias | Macro | Worst | Low MAE / bias | High MAE / bias |','|---|---|---:|---:|---:|---:|---:|---|---|']
    for split in ('train','validation'):
        for target in ('community','official'):
            a=ms[split][target];o=a['overall'];lines.append(f'| {split} | {target} | {o["n"]} | {f(o["mae"])} | {f(o["bias"])} | {f(a["macroMAE"])} | {f(a["worstBandMAE"])} | {f(a["low"]["mae"])} / {f(a["low"]["bias"])} | {f(a["high"]["mae"])} / {f(a["high"]["bias"])} |')
    lines+=['', '| Split | Target | Grade | n | MAE | Bias |','|---|---|---:|---:|---:|---:|']
    for split in ('train','validation'):
        for target in ('community','official'):
            for grade,a in ms[split][target]['bands'].items():lines.append(f'| {split} | {target} | {grade} | {a["n"]} | {f(a["mae"])} | {f(a["bias"])} |')
    lines+=['', 'Low is below 9; high is at least 11. Positive low-end bias and negative high-end bias indicate shrinkage toward the middle. Small endpoint counts are explicit and cannot support strong population conclusions.',
        '', '## Community relative to official','', '`'+json.dumps(ms['validation']['communityVsOfficial'])+'`.',
        '', 'deltaRankSpearman compares predicted-minus-official against community-minus-official. The inherited nonzeroDirectionAgreement field includes exact-zero deltas; nonzeroOnlyDirectionAgreement explicitly excludes those zeros. The primary correlation is negative, so this candidate does not reproduce the community-versus-official ordering trend despite its overall MAE. No labels were changed.',
        '', '## Techniques, specialists and B quality','', '| Validation subset | Community n / MAE / bias | Official n / MAE / bias |','|---|---|---|']
    for label,targets in ms['validation']['subsets'].items():
        columns=[' / '.join([str(targets[t]['n']),f(targets[t]['mae']),f(targets[t]['bias'])]) for t in ('community','official')];lines.append(f'| {label} | '+' | '.join(columns)+' |')
    lines+=['', 'Specialist membership uses original physical-feature scales estimated on training only; it is unchanged among formula variants. Sparse multi and reading subsets are declared proxies with small and sometimes empty samples.',
        '', '## Coverage of trustworthy whole-chart hand evidence','', '| Official grade | All n | Aim observed | Arc observed | Geometry failures |','|---|---:|---:|---:|---:|']
    for grade in sorted({q['officialBand'] for q in audit['charts']}):
        charts=[q for q in audit['charts'] if q['officialBand']==grade];lines.append(f'| {grade} | {len(charts)} | {sum(q["features"][PRIMARY]["aim"] is not None for q in charts)} | {sum(q["features"][PRIMARY]["arc"] is not None for q in charts)} | {sum(q["geometryFailures"] for q in charts)} |')
    pop=populations(rows,meta);lines+=['', 'Full grade, difficulty, technique and train/validation distributions for all, explained, replay-only and unreliable cohorts are in populations.json. High grades with no supported hands remain unsupported. The full 728-chart frozen baseline remains in the original r1 study; no charts were removed to improve this result.',
        '', '## Existing developer comparisons','', '| Axis | Variant | Measured / all | Agreement |','|---|---|---:|---:|']
    for axis,variants in audit['summary'].items():
        for variant,a in variants.items():lines.append(f'| {axis} | {variant} | {a["measured"]} / {a["total"]} | {a["agreement"]} |')
    lines+=['', '| Task | Axis | Expected | Primary left | Primary right | Agreement |','|---|---|---|---:|---:|---|']
    for q in audit['pairs']:
        a=q['measurements'][PRIMARY];lines.append(f'| {q["task"]} | {q["axis"]} | {q["answer"]} | {f(a["left"].get("value"))} | {f(a["right"].get("value"))} | {a["agreement"]} |')
    lines+=['', 'All empty measurements, reasons, task boundaries, unchanged answers, anchor suitability and training-only scale references are preserved in entry-control-audit.json. Suitability is not severity.',
        '', '## Retrained omissions','', 'Each omission retrains the common base, preprocessing and active joint axes under the same partitions and constraints. Endurance omission is an explicit retrained zero-weight control. No inference-only feature-zero ablation is used.',
        '', '| Omitted | Status | Community MAE | ΔMAE |','|---|---|---:|---:|']
    for a in result['refittedAblations']:lines.append(f'| {a["omitted"]} | {a["status"]} | {f(a.get("validation",{}).get("community",{}).get("overall",{}).get("mae"))} | {f(a.get("deltaCommunityMAE"))} |')
    s=result['stability'];lines+=['', '## Weights, contributions and rank stability','',f'Training-family resamples: {s["completed"]}/{s["requested"]} successful. Both stages and preprocessing are refitted. Fixed developer-anchor units are conditional calibration. All failures and QP certificates remain in development.json. Quantiles condition on successful fits.',
        '', '| Quantity | 5% | Median | 95% |','|---|---:|---:|---:|']
    for label,key in [('Prediction rank','predictionRankSpearmanQuantiles'),('Contribution rank','contributionRankSpearmanQuantiles')]:
        if key in s:lines.append('| '+label+' | '+' | '.join(f(v) for v in s[key])+' |')
    lines+=['', '| Axis | Weight lower 5/50/95% | Weight upper 5/50/95% | Mean contribution 5/50/95% |','|---|---|---|---|'];n=len(model['features'])
    if 'parameterQuantiles' in s:
        for i,axis in enumerate(model['features']):
            cols=[[s['parameterQuantiles'][j][i+1] for j in range(3)],[s['parameterQuantiles'][j][n+i+1] for j in range(3)],[s['meanAxisContributionQuantiles'][j][i] for j in range(3)]]
            lines.append('| '+axis+' | '+' | '.join(' / '.join(f(v) for v in vs) for vs in cols)+' |')
    sens=result['snapshotSensitivity'];lines+=['', '## Fixed alternate B sensitivity','', f'Mean absolute prediction change {f(sens["meanAbsoluteChange"])}, p95 {f(sens["p95AbsoluteChange"])}, maximum {f(sens["maximumAbsoluteChange"])}. A parameters, AFF and labels are fixed. No B output was selected using difficulty or A error.',
        '', '| Primary B quality | n | Mean absolute change |','|---|---:|---:|']
    for tier,a in sens['byQuality'].items():lines.append(f'| {tier} | {a["n"]} | {f(a["meanAbsoluteChange"])} |')
    lines+=['', '| Alternate validation target | n | MAE | Bias |','|---|---:|---:|---:|']
    for target in ('community','official'):
        a=ms['alternateValidation'][target]['overall'];lines.append(f'| {target} | {a["n"]} | {f(a["mae"])} | {f(a["bias"])} |')
    lines+=['', 'metrics.json preserves every alternate grade, subset, endpoint and direction/ranking diagnostic. Missing hand values use declared train-only population expectations, not observed zero.','',
        '## Traceability and remaining work','',
        'candidate.json and models/ contain isolated explicit model snapshots. contract.json points to frozen AFF, Source and B plans, original label provenance, original family splits, local evidence and per-chart entry/control ledgers. features/ stores the exact effective point and segment measurements. The English CLI `./analyzer a-study explain --directory <run> --chart-id <id>` reconciles intercept, imputed terms and all segment contributions and links the underlying plans and entry/control artifact.',
        '', 'Aim/Arc developer validity remains insufficient. Coordination dependence, multi intensity calibration and recovery/activity physical limitations remain unresolved. No deployed model selection, service, annotation database, B search, game judgments or B execution cost is changed.']
    (directory/'report.md').write_text('\n'.join(lines)+'\n')
    with (directory/'errors.csv').open('w',newline='') as out:
        w=csv.writer(out);w.writerow(['chart_id','split','B_quality','official','community','preceding_prediction','candidate_prediction','alternate_prediction','official_error','community_error','aim_observed','arc_observed'])
        for r,a,b,d,v in zip(rows,old,p,ap,values[PRIMARY]):w.writerow([r['id'],r['split'],r['quality']['tier'],r['official'],r['community'],a,b,d,b-r['official'],b-r['community'] if r['community'] is not None else '',v['aim'] is not None,v['arc'] is not None])
    print('Entry/control report, complete development errors and subset populations written')
