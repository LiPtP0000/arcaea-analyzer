"""Meaning-first AFF reference-region audit; no total fitting in extraction."""
from pathlib import Path
import copy,time
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections
from arcaea.demands.arc_reference import VERSION,PARAMETERS,VARIANTS,PRIMARY,measure,serializable


def audit(directory,parent,limit=0):
    if parent is None:raise ValueError('An explicit preceding frozen development --parent is required')
    if (directory/'reference-audit.json').exists():raise ValueError('Completed reference audit is immutable')
    if not (directory/'contract.json').exists():
        parent=parent.resolve();c=copy.deepcopy(read(parent/'contract.json'))
        if len(c['rows'])!=610 or any(r['split'] not in ('train','validation') for r in c['rows']):raise ValueError('Only the original frozen development rows are allowed')
        for r in c['rows']:
            for key in ('featureArtifact','localArtifact','entryControlArtifact','dependencyArtifact','memoryArtifact','multiEvidenceArtifact','multiGeometryArtifact'):
                if r.get(key):r[key]=str((parent/r[key]).resolve())
            r['referenceArtifact']='reference/'+r['id'].replace(':','--')+'.json.gz'
        c['parentDevelopment']=str(parent);c['arcReferenceMethod']=VERSION;c['arcReferenceParameters']=PARAMETERS;atomic_json(directory/'contract.json',c);atomic_json(directory/'protected-before.json',protections());atomic_json(directory/'parent-model.json',read(parent/'candidate.json'))
        atomic_json(directory/'protocol.json',dict(version=VERSION,parameters=PARAMETERS,primary=PRIMARY,
            factors=[dict(name='center-sum-frozen',change='Exact preceding authored-centre direct trajectory curve'),dict(name='center-role-sum',parent='center-sum-frozen',change='Merge connected continuous authored roles, using a mean-centre reference inside overlapping branches'),dict(name='center-window-sum',parent='center-role-sum',change='Replace midpoint derivative with sampled window travel on its authored active support and integrate the frame duty fraction'),dict(name='center-window-max',parent='center-window-sum',change='Pool reference roles with maximum instead of summing simultaneous compatible tasks'),dict(name='accepted-window-max',parent='center-window-max',change='Replace prescribed centre travel with the accepted-region path-length lower bound; all timing and pooling unchanged')],
            proof='Exact 1-D interval total variation is independently checked by LP. The norm of its two axis minima is a lower bound on any sampled planar reference path by Minkowski; it is not the exact planar minimum.',
            scope='Authored-time sampled reference-role region geometry. Not minimum legal execution, actual B control, force or complete human Arc difficulty. Bounding branch unions relaxes rather than proves attainable choices.',
            actualArc='Actual hand Arc feature and its missing values remain unchanged. Known zero reference bound never becomes an observed actual-hand zero.',
            selection='Definitions, primary, 1s context and 125ms sampling chosen before difficulty-label fitting; no B input selection or A residual enters extraction',
            sensitivity='A finer nested sampling diagnostic must keep endpoint/context times fixed; inserted region constraints cannot lower the geometric travel bound. Final scores cannot choose the sampling grid.',
            manualPolicy='Existing full-Arc answers remain development data; a one-sided reference component alone cannot be claimed to validate their full severity ordering.',
            modelPolicy='Only trajectory may change. Hold all other non-trajectory base ratios fixed across matched candidates; refit all stages/scales for omissions and family resampling before any acceptance.',
            finalHeldoutUsed=False,freshIndependentEvaluation=False,BModified=False))
    c=read(directory/'contract.json');parameters=c['arcReferenceParameters'];done=0;started=time.time()
    for r in c['rows']:
        target=directory/r['referenceArtifact']
        if target.exists():continue
        guard_resources();atomic_json(directory/'current-chart.json',dict(id=r['id'],stage='reference-region-measure',startedEpoch=time.time()));folder=Path(r['frozenInput']);source=read(folder/'source.json.gz');text=(folder/'chart.aff').read_text();record=read(Path(r['featureArtifact']));m=measure(source,text,record['evidence'],parameters)
        if abs(m['features']['center-sum-frozen']-record['features']['trajectory'])>1e-10:raise ValueError('Frozen trajectory aggregation parity failed: '+r['id'])
        for q in m['ledger']:
            if q['observed'] and q['distanceLowerBound']>q['centerTravel']+1e-9:raise ValueError('Reference lower bound exceeds its feasible sampled centre path')
        write_gz(target,serializable(m));done+=1
        if done%10==0:print(f'Arc reference regions: {done} new charts; {time.time()-started:.1f}s',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['referenceArtifact']).exists() for r in c['rows']);atomic_json(directory/'checkpoint.json',dict(stage='arc-reference-measuring',completed=completed,total=len(c['rows']),goalComplete=False,finalHeldoutUsed=False,nextAction='Finish bounded extraction and reference construct/sampling audits before any score fit'))
    if completed<len(c['rows']):print(f'Arc reference progress: {completed}/{len(c["rows"])}');return
    charts=[]
    for r in c['rows']:
        m=read(directory/r['referenceArtifact']);charts.append(dict(id=r['id'],split=r['split'],officialBand=int(r['official']),quality=r['quality']['tier'],features=m['features'],windows=len(m['ledger']),unsupportedWindows=sum(not q['observed'] for q in m['ledger'])))
    atomic_json(directory/'reference-audit.json',dict(version=VERSION,parameters=parameters,primary=PRIMARY,charts=charts,finalHeldoutUsed=False,independentValidation=False,modelFitting=False))
    atomic_json(directory/'checkpoint.json',dict(stage='arc-reference-audited',completed=completed,total=len(c['rows']),goalComplete=False,finalHeldoutUsed=False,nextAction='Reconcile bounds and unchanged actual Arc nulls; perform nested sampling and fixed-fragment meaning audits before declaring the score-fit protocol'))
    print('Reference geometry audit completed; no score fit or final-heldout evaluation')


def dataset(directory):
    from arcaea.model.coordination_memory_study import dataset as previous,PRIMARY as OLD
    c=read(directory/'contract.json');pc,pv,pa,meta=previous(Path(c['parentDevelopment']));values={v:[] for v in VARIANTS};alternate={v:[] for v in VARIANTS}
    for r,pr,f,a in zip(c['rows'],pc['rows'],pv[OLD],pa[OLD]):
        if any(r[k]!=pr[k] for k in ('id','split','group','official','community','frozenInput','quality')):raise ValueError('Reference geometry frozen inputs differ')
        m=read(directory/r['referenceArtifact'])
        for v in VARIANTS:values[v].append(dict(f,trajectory=m['features'][v]));alternate[v].append(dict(a,trajectory=m['features'][v]))
    return c,values,alternate,meta
