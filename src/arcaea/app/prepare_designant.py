"""Measure ordinary/anomaly input policies with fixed selected A weights.

No labels, fitting, or production-model writes. Native workers are serial and
owned by pipeline.native; full replay is required before a preview is accepted.
"""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[key]='1'
import argparse,gzip,sys,collections
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
from arcaea.app.independent_frontend import read,selected_snapshot
from arcaea.app.pipeline import native,configuration
from arcaea.app.chart_variants import GREEN_ARC_CHART, materialize_mode_aff, variant_header
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.demands.independent import quality
from arcaea.common.chart_scope import included

def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    if path.suffix=='.gz':
        from arcaea.common import json_codec as json
        with gzip.open(path,'wt') as f:json.dump(value,f,ensure_ascii=False,allow_nan=False)
    else:atomic_json(path,value)

def project_execution(old, old_source, source, aff, work):
    """Retain legal paths, discard optional-only contacts, replay input bindings."""
    def key(o):
        return (o['kind'],round(o['timeMs'],6),round(o['endMs'],6),
                tuple(round(v,8) for v in o['point']),o['group'])
    pool=collections.defaultdict(list)
    for o in source['objects']:pool[key(o)].append(o['id'])
    mapping={}
    for o in old_source['objects']:
        if pool[key(o)]:mapping[o['id']]=pool[key(o)].pop(0)
    if any(pool.values()):raise ValueError('Warm execution cannot cover new required objects')
    removed={o['id'] for o in old_source['objects']}-mapping.keys()
    def remap(x):
        if isinstance(x,dict):return {k:remap(v) for k,v in x.items()}
        if isinstance(x,list):return [remap(v) for v in x if not isinstance(v,str) or v not in removed]
        return mapping.get(x,x) if isinstance(x,str) else x
    hits=collections.defaultdict(set)
    for h in old['report']['judgmentHits']:hits[h['contact']].add(h['source'])
    contacts=[]
    for original in old['contacts']:
        if not (set(original.get('sources',[]))|hits[original['id']])&mapping.keys():continue
        c=remap(original)
        if c.get('pressSource') in removed:c['pressSource']=None
        c.pop('judgmentHits',None);contacts.append(c)
    plan=dict(format=old['format'],contacts=contacts,timeOriginMs=old.get('timeOriginMs',0))
    checked=native('check',aff,plan=plan,work=work)
    actual={e['contact']:e['source'] for e in checked['report']['timelineAudit']['physicalInputConsumptions']}
    for c in contacts:c['pressSource']=actual.get(c['id'])
    checked=native('check',aff,plan=plan,work=work)
    surplus={e['contact'] for e in checked['fingerPolicy'].get('extraEpisodes',[]) if e['status']!='necessary-chord-certified'}
    reduced=[]
    for c in contacts:
        if c['id'] not in surplus:continue
        for finger in (c['finger'][0]+'.index',('R' if c['finger'][0]=='L' else 'L')+'.index'):
            if not any(q['finger']==finger and q['startMs']<c['endMs']-1e-7 and q['endMs']>c['startMs']+1e-7 for q in contacts):
                c['finger']=finger;reduced.append(c['id']);break
    checked=native('check',aff,plan=plan,work=work)
    checked['inputPolicyProjection']=dict(retainedObjects=len(mapping),excludedObjects=len(removed),
        removedContacts=len(old['contacts'])-len(contacts),surplusExtraContactsMovedToIdleIndex=reduced,
        method='Retained physical paths; exact source geometry/time matching; actual input replay; idle-index admission; final independent replay')
    return checked

def prepare(output, chart_ids=None, signoff_run=None):
    guard_resources();output=output.resolve()
    config=configuration()
    corpus=Path(config['corpus']);catalog=read(Path(config['catalog']))
    selected_ids=set(read(ROOT/'config/frontend-a.json').get('optionalInputCharts',[]))
    selected_ids.add(GREEN_ARC_CHART)
    if chart_ids:
        unknown=set(chart_ids)-selected_ids
        if unknown:raise ValueError('Unknown optional-input charts: '+', '.join(sorted(unknown)))
        selected_ids.intersection_update(chart_ids)
    entries=sorted((r for r in catalog if r['song_id']+':'+r['difficulty'] in selected_ids and included(r['song_id']+':'+r['difficulty'])),key=lambda r:(r['song_id'],['past','present','future','beyond'].index(r['difficulty'])))
    snapshot=selected_snapshot(index_aff=False)
    old_contract=dict(snapshot.contract)
    for cid,modes in snapshot.preview_inputs.items():old_contract[cid]=dict(modes['anomaly'])
    sys.path.insert(0,str(ROOT/'runs/p8e-release'))
    from physical_extract import extract,motor
    from arcaea.demands.physical_updates import apply_updates
    charts=[]
    for entry in entries:
        difficulty=entry['difficulty'];song=entry['song_id'];cid=song+':'+difficulty;number=['past','present','future','beyond'].index(difficulty)
        source=corpus/f'songs/{song}/{song}_{number}.aff';original=source.read_text();previews={}
        header=variant_header(cid,original)
        if header is None:raise ValueError('No optional-input policy for '+cid)
        for mode in ('normal','anomaly'):
            guard_resources();folder=output/'inputs'/cid.replace(':','--')/mode;folder.mkdir(parents=True,exist_ok=True)
            aff=Path(materialize_mode_aff(source,folder/'chart.aff',header,mode))
            src=native('judgment',aff,work=output/'workers')
            write(folder/'source.json.gz',src)
            preview_only=cid==GREEN_ARC_CHART and mode=='anomaly'
            require_signoff=signoff_run or cid==GREEN_ARC_CHART
            if signoff_run:
                signoff_id=cid+('__anomaly' if mode=='anomaly' else '')
                signoff_input=next(row for row in read(signoff_run/'protocol.json')['inputs'] if row['id']==signoff_id)
                if Path(signoff_input['path']).read_bytes()!=aff.read_bytes():
                    raise ValueError('Signoff used different AFF input: '+signoff_id)
                plan=read(signoff_run/'plans'/(signoff_id.replace(':','--')+'.json.gz'))
            elif (folder/'execution.json.gz').exists():
                plan=read(folder/'execution.json.gz')
            elif cid in snapshot.preview_inputs and mode in snapshot.preview_inputs[cid]:
                old=read(Path(snapshot.preview_inputs[cid][mode]['input'])/'execution.json.gz')
                plan=native('check',aff,plan=old,work=output/'workers')
            elif mode=='anomaly' and cid in old_contract:
                old=read(Path(old_contract[cid]['input'])/'execution.json.gz')
                plan=native('check',aff,plan=old,work=output/'workers')
            else:
                plan=native('solve',aff,settings={'preservePassingRoutes':True},work=output/'workers')
            if not signoff_run and not quality({},plan)['usable'] and not (folder/'initial-plan.json.gz').exists():
                write(folder/'initial-plan.json.gz',plan)
                plan=native('repair',aff,plan=plan,timeout=180,work=output/'workers')
            if not signoff_run and not quality({},plan)['usable'] and cid in old_contract:
                oldfolder=Path(old_contract[cid]['input'])
                plan=project_execution(read(oldfolder/'execution.json.gz'),read(oldfolder/'source.json.gz'),src,aff,output/'workers')
            # Independent replay; supplied claims do not authorize a preview.
            if require_signoff:
                fresh=plan.get('generation',{}).get('method')=='aff-only-native-search/1'
                physical={key:plan[key] for key in ('format','contacts','techniqueInvocations','supplement') if key in plan}
                plan=native('signoff',aff,plan=physical,work=output/'workers')
            else:
                plan=native('check',aff,plan=plan,work=output/'workers')
            q=quality({},plan);q.update(missingPlan=False,physicalClean=q['usable'],legalityStatus=plan['report']['status'])
            write(folder/'execution.json.gz',plan)
            if not q['usable'] and not preview_only:raise RuntimeError('Unusable preview: '+cid+' '+mode)
            if preview_only:
                previews[mode]=dict(input=str(folder),quality=q,scoreCount=src['scoreCount'],
                                    sourceJudgments=len(src['judgments']),previewOnly=True)
                if require_signoff:
                    previews[mode]['executionProvenance']=signoff_provenance(plan,fresh)
                continue
            facts=native('aff-reading',aff,work=output/'workers');write(folder/'aff-reading.json.gz',facts)
            measured=extract(plan,src,facts)
            raw=apply_updates(measured['p8d'],motor.canonical(plan,{o['id']:o['kind'] for o in src['objects']}),motor,snapshot.model.get('physicalSpecification',{}))
            origin=plan.get('timeOriginMs',0);end=max(c['endMs'] for c in plan['contacts'])
            evidence=[]
            for a in range(0,int(end)+1,2000):
                b=min(a+2000,end)
                if b<=a:continue
                sources=[o['id'] for o in src['objects'] if o['timeMs']<b and o['endMs']>=a]
                evidence.append(dict(startMs=a+origin,endMs=b+origin,sources=sources,contributions={},totalContribution=None,contributionStatus='unallocated'))
            write(folder/'evidence.json.gz',dict(evidence=evidence))
            result=dict(input=str(folder),raw=raw,quality=q,sourceJudgments=len(src['judgments']),scoreCount=src['scoreCount'],audit=measured['audit'])
            if require_signoff:
                result['executionProvenance']=signoff_provenance(plan,fresh)
            write(folder/'measured.json',result);previews[mode]=result
            print(cid,mode,'valid',len(src['judgments']),'judgments',flush=True)
        meta=dict(id=cid,key=cid,title=entry['song_name'],artist='',difficulty=difficulty,level=str(entry['constant']),official=entry['constant'])
        chart=dict(id=cid,catalog=meta,originalAff=str(source),previews=previews)
        if cid==GREEN_ARC_CHART:
            chart['affIndependentDemandIndex']=None
        charts.append(chart)
        write(output/'preview-inputs.json',dict(format='mode-specific-physical-previews/1',charts=charts))
    assert len(charts)==len(entries)
    for chart in charts:
        normal,anomaly=(chart['previews'][mode]['scoreCount'] for mode in ('normal','anomaly'))
        assert normal<anomaly if chart['id']==GREEN_ARC_CHART else normal==anomaly
    print(f'Prepared {len(charts)} optional-input charts, fixed weights, no constant alignment.',flush=True)

def signoff_provenance(plan,fresh):
    return dict(executionSource='fresh-native-dual-view' if fresh else 'native-dual-view-replayed-contacts',
                softwareAccepted=plan['softwareAccepted'],
                yellowLineClear=all(view['motion']['yellowLineClear'] for view in plan['signoff']['scenarios']))

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,default=ROOT/'runs/designant-preview')
    parser.add_argument('--chart-id',action='append',default=[])
    parser.add_argument('--signoff-run',type=Path)
    args=parser.parse_args();prepare(args.output,args.chart_id,args.signoff_run)
