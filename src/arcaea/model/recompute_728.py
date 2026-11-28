"""Compact A extraction from an existing B run; no B solve or deployment.

Example: python -m arcaea.model.recompute_728 --manifest data/corpus.json
 --b-run B_RUN --contract DEV_CONTRACT --base-model STRUCTURAL_MODEL --out OUT
 --workers 1 [--limit 5]. Resume by repeating the same command.
Heldout labels stay null; a 610-row development contract identifies the other
118 corpus IDs as sealed, without opening their labels or artifacts.
"""
from __future__ import annotations
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
import io
import os
from pathlib import Path
import sqlite3
import sys
import time
import numpy as np
from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,point_details
from arcaea.model.joint_combination_study import fit_joint
from arcaea.demands import independent as demand


def provenance(manifest,contract):
    rows=contract['rows']
    if len(rows)!=610 or Counter(r['split'] for r in rows)!=dict(train=510,validation=100):raise ValueError('Use the label-safe frozen 510/100 development contract, not a contract containing sealed labels')
    ids=[r['id'] for r in manifest]
    if len(ids)!=len(set(ids)) or len({r['id'] for r in rows})!=610:raise ValueError('Duplicate chart IDs')
    if not {r['id'] for r in rows}<=set(ids):raise ValueError('Corpus omits frozen development charts')
    groups=[{r['group'] for r in rows if r['split']==s} for s in ('train','validation')]
    if groups[0]&groups[1]:raise ValueError('Training and validation song families overlap')
    return {r['id']:r for r in rows}


def load_checkpoint(path,expected):
    if not path.exists():return {}
    result={};valid=0
    with path.open('rb') as stream:
        while line:=stream.readline():
            try:value=json.loads(line)
            except (ValueError,TypeError):
                if stream.read():raise ValueError('Corrupt checkpoint before final line')
                break
            if value['chartId'] not in expected:raise ValueError('Checkpoint chart outside input manifest')
            result[value['chartId']]=value;valid=stream.tell()
    # Only an interrupted trailing append may be discarded.
    with path.open('r+b') as stream:
        stream.truncate(valid)
        if valid:
            stream.seek(valid-1)
            if stream.read(1)!=b'\n':stream.seek(valid);stream.write(b'\n')
    return result


def artifact(run,row,stage):
    key=row.get('artifacts',{}).get(stage)
    if key is None:return None
    directory=Path(run['dataDirectory']);file=directory/'cache'/stage/(key+'.json.gz')
    if not file.exists():
        with sqlite3.connect((directory/'index.sqlite3').resolve().as_uri()+'?mode=ro',uri=True) as db:
            entry=db.execute('SELECT path FROM artifacts WHERE key=? AND stage=?',(key,stage)).fetchone()
        if entry is None:raise ValueError('B artifact is not indexed: '+stage)
        file=Path(entry[0])
    return read(file)


def compact_quality(quality):
    q=dict(quality)
    for key in ('issues','dyeAmbiguities'):
        values=q[key]
        q[key]=dict(count=len(values),byRule=dict(Counter(v.get('rule',v.get('kind','unspecified')) for v in values)),
                    examples=[{k:str(v[k])[:160] for k in ('rule','kind','reason') if k in v} for v in values[:3]],fullEvidence='B execution artifact')
    policy=q['fingerPolicy']
    q['fingerPolicy']={k:len(v) if isinstance(v,list) else v for k,v in policy.items() if isinstance(v,(str,bool,int,float,list))}
    return q


def extract_features(source,plan,text,spec,aff_reading,aff_rhythm,quality_row=None):
    """Rebuild the selected physical definitions in memory; persist point values only."""
    from arcaea.demands.local_evidence import measure_local
    from arcaea.demands.entry_control import measure as entry
    from arcaea.demands.burst_witness import measure as burst,PARAMETERS as BURST
    from arcaea.demands.coordination_dependency import measure as dependency
    from arcaea.demands.coordination_memory import measure as memory
    from arcaea.demands.multi_evidence import measure as multi
    from arcaea.demands.multi_geometry import measure as geometry
    from arcaea.demands.arc_reference import measure as reference
    from arcaea.demands.arc_role_context import measure as role
    from arcaea.demands.endurance_witness import measure as endurance,summarize as endurance_clip
    missing=plan is None
    if missing:plan=dict(contacts=[],report=dict(counts=dict(error=1),coverage=0.,judgmentHits=[]),fingerPolicy=dict(accepted=False,certificates=[]))
    quality=demand.quality(quality_row or {},plan);record=demand.measure(source,plan,text,quality,spec)
    demand.apply_aff_reading(record,aff_reading,spec);demand.apply_aff_rhythm(record,aff_rhythm,spec)
    local=measure_local(source,plan,record,spec);f=dict(record['features'])
    if not missing:
        e=entry(source,plan,text,local,spec['entryControl'])
        f['aim']=e['partitionPreferredAim'](-np.inf,np.inf)['value'] if quality['usable'] else None
        f['arc']=e['arc'](-np.inf,np.inf)['value'] if quality['usable'] else None
        if 'burstSupported' in spec:f['burst']=burst(source,plan,local,spec['burstSupported']['variant'],spec['burstSupported'],spec)['whole']['value'] if quality['usable'] else None
        if spec.get('coordinationIrregular'):
            from arcaea.demands.coordination_irregular import measure as irregular
            measured=irregular(source,plan,local,spec['coordinationIrregular'])
            f['coordination']=measured['aggregate']()['value'] if quality['usable'] else None
            for frame,value in zip(record['evidence'],measured['curve']):frame['values']['coordination']=value
        else:
            prior=dependency(source,plan,local,spec['coordinationDependency'])
            f['coordination']=memory(source,plan,local,prior,spec['coordinationMemory'])['aggregate']({},spec['coordinationMemory']['variant'])['value'] if quality['usable'] else None
        multi_record=multi(source,plan,text,record,local,spec,spec['multiEvidence'])
        f['multi']=multi_record['features'][spec['multiEvidence']['variant']]
        for frame,value in zip(record['evidence'],multi_record['curves'][spec['multiEvidence']['variant']]):frame['values']['multi']=float(value) if np.isfinite(value) else None
        en=endurance(source,plan,local,record,spec['enduranceBounded'])
        f['endurance']=endurance_clip(en,spec['enduranceBounded']['variant'])['value']
        bounds=en['variants'][spec['enduranceBounded']['variant']]
        for frame,lo,hi in zip(record['evidence'],bounds['lower'],bounds['upper']):
            frame['values']['endurance']=float(lo) if np.isfinite(lo) and abs(hi-lo)<1e-10 else None
    else:
        for k in demand.HAND:f[k]=None
        f['multi_required']=None
    certificates=plan.get('fingerPolicy',{}).get('certificates',[])
    # Geometry is a Source-family relaxation; missing B does not certify no multi.
    if missing:f['multi_geometry']=None
    else:
        mg=geometry(source,text,certificates,record['evidence'],spec['multiGeometry'],plan=plan)
        f['multi_geometry']=mg['features'][spec['multiGeometry']['variant']]
        for frame,value in zip(record['evidence'],mg['curves'][spec['multiGeometry']['variant']]):frame['values']['multi_geometry']=value
    ref=reference(source,text,record['evidence'],spec['arcRoleContext'])
    context=role(source,text,record['evidence'],ref,spec['arcRoleContext']);f['trajectory']=context['features'][spec['arcRoleContext']['variant']]
    for frame,value in zip(record['evidence'],context['curves'][spec['arcRoleContext']['variant']]):frame['values']['trajectory']=value
    report=plan['report'];counts=Counter(c['finger'].split('.')[-1] for c in plan['contacts'])
    q=dict(quality,tier=quality['tier'],physicalClean=report.get('physicalClean'),legalityStatus=report.get('legalityStatus',report.get('status','missing' if missing else 'unknown')),
        issues=report.get('issues',[])+report.get('sourceIssues',[]),dyeAmbiguities=report.get('timelineAudit',{}).get('ambiguities',[]),fingerPolicy={k:v for k,v in plan.get('fingerPolicy',{}).items() if k not in ('certificates','extraEpisodes')},
        thumb=counts['thumb'],middle=counts['middle'],ring=counts['ring'],missingPlan=missing,fingerCountUnit='contact episodes',distinctFingers=len({c['finger'] for c in plan['contacts']}))
    return f,compact_quality(q),record['evidence']


def extract_one(item,brow,run,model,out):
    from arcaea.app.pipeline import native
    guard_resources();start=time.perf_counter();source=artifact(run,brow,'judgment')
    if source is None:raise ValueError('Missing Source artifact for '+item['id'])
    plan=artifact(run,brow,'execution');text=Path(item['path']).read_text()
    work=out/'workers'/item['id'].replace(':','--').replace('/','_')
    reading=native('aff-reading',item['path'],work=work,timeout=180)
    rhythm=native('aff-rhythm',item['path'],work=work,timeout=180)
    f,q,evidence=extract_features(source,plan,text,model['formulas'],reading,rhythm,brow)
    q['physicalClean']=brow.get('physicalClean',q['physicalClean'])
    q['legalityStatus']=brow.get('legalityStatus',q['legalityStatus'])
    from arcaea.model.temporal_cooccurrence import simultaneous
    co=simultaneous(evidence,dict(zip(model['features'],model['scale'])),model['formulas'])
    return dict(chartId=item['id'],features=f,cooccurrence=co,quality=q,extractionSeconds=time.perf_counter()-start,bArtifacts=brow.get('artifacts',{}))


def fit_training(extracted,metadata,base):
    # Pass only training rows to every preprocessing and optimizer entrypoint.
    selected=[r for r in metadata.values() if r['split']=='train']
    if len(selected)!=510 or any(r['id'] not in extracted for r in selected):raise ValueError('All 510 training extractions are required before fitting')
    features=[extracted[r['id']]['features'] for r in selected]
    rows=[dict(r,quality=extracted[r['id']]['quality']) for r in selected]
    model=fit_joint(features,rows,np.ones(len(rows),bool),base['features'],base,kind='floored-spline',knot_quantile=.75,interval_official=True,imputation='aff-linear',upper_slope_floor=.2)
    for key in ('featureVersion','formulas','inputScopes','multiScope'):model[key]=base[key]
    model.update(modelVersion='structural-recomputed',trainingChartIds=[r['id'] for r in selected],trainingOnly=True,finalHeldoutLabelsUsed=False)
    return model


def export_rows(items,extracted,metadata,model):
    result=[]
    for item in items:
        key=item['id'];entry=extracted[key];m=metadata.get(key,{});f={k:entry['features'].get(k) for k in model['features']};p=point_details(f,model)
        for name in ('activeSlopes','lowSlopes','upperSlopes','sensitivityConvention','affIndependentAxes','imputedPopulationAxes','imputedPopulationContributions'):p.pop(name,None)
        result.append(dict(chartId=key,title=m.get('title',item.get('title',item.get('song_id',key))),difficulty=m.get('difficulty',key.rsplit(':',1)[-1]),split=m.get('split','heldout'),
            official=m.get('official'),community=m.get('community'),labelStatus='sealed-not-read' if not m else 'frozen-development',predictedConstant=p.pop('estimate'),affIndependentDemandIndex_S=p.pop('affIndependentDemandIndex'),raw=f,bQuality=entry['quality'],**p))
    return result


def run(args):
    if args.limit<0:raise ValueError('--limit must be nonnegative')
    if not 1<=args.workers<=4:raise ValueError('--workers must be between 1 and 4')
    budget=guard_resources()
    if args.workers>=2 and budget['availableBytes']<budget['reserveBytes']+args.workers*768*1024**2:raise ValueError('Insufficient headroom for requested workers')
    items=read(args.manifest);contract=read(args.contract);metadata=provenance(items,contract)
    # Song titles are public metadata; never load the chart-constant catalog.
    parents=Path(items[0]['path']).parents
    title_file=parents[2]/'songlist'/'songlist' if len(parents)>2 else Path('/nonexistent-song-metadata')
    if title_file.is_file():
        songs=read(title_file).get('songs',[])
        titles={r['id']:r.get('title_localized',{}).get('en',r['id']) for r in songs}
        items=[dict(r,title=r.get('title',titles.get(r.get('song_id'),r.get('song_id',r['id'])))) for r in items]
    if len(items)!=728:raise ValueError('Expected the complete 728-chart corpus')
    out=args.out.resolve();out.mkdir(parents=True,exist_ok=True);base=read(args.base_model);brun=read(args.b_run/'manifest.json');brows={r['id']:r for r in brun['rows']}
    identity=dict(manifest=str(args.manifest.resolve()),contract=str(args.contract.resolve()),baseModel=base,bRun=str(args.b_run.resolve()),bRunId=brun['id'],formulas=base['formulas'],corpus=items,developmentRows=[{k:r.get(k) for k in ('id','split','group','official','community')} for r in contract['rows']])
    if (out/'inputs.json').exists() and read(out/'inputs.json')!=identity:raise ValueError('Resume input configuration changed; use a new output directory')
    atomic_json(out/'inputs.json',identity);atomic_json(out/'process.json',dict(pid=os.getpid(),pgid=os.getpgid(0),command=sys.argv,startedEpoch=time.time()))
    cache=load_checkpoint(out/'features.jsonl',{r['id'] for r in items});pending=[r for r in items if r['id'] not in cache]
    if any(k not in brows or v['bArtifacts']!=brows[k].get('artifacts',{}) for k,v in cache.items()):raise ValueError('Cached B input changed; use a new output directory')
    if args.limit:pending=pending[:args.limit]
    for item in pending:
        if item['id'] not in brows:raise ValueError('B run has not completed chart '+item['id'])
    def task(item):return extract_one(item,brows[item['id']],brun,base,out)
    with ThreadPoolExecutor(max_workers=args.workers) as pool, (out/'features.jsonl').open('a') as stream:
        # executor.map retains at most this bounded batch, never all chart plans.
        for offset in range(0,len(pending),args.workers):
            for value in pool.map(task,pending[offset:offset+args.workers]):
                stream.write(json.dumps(value,allow_nan=False)+'\n');stream.flush();os.fsync(stream.fileno());cache[value['chartId']]=value
                print(value['chartId'],round(value['extractionSeconds'],3),flush=True)
    timings=[v['extractionSeconds'] for v in cache.values()];summary=dict(completed=len(cache),total=728,complete=len(cache)==728,workers=args.workers,extractionSeconds=timings,projectedSerial728Seconds=float(np.mean(timings)*728) if timings else None,heldoutLabelsRead=False,fitStatus='deferred-until-all-510-training-features')
    if len(cache)==728:
        start=time.perf_counter();model=fit_training(cache,metadata,base);summary['fitSeconds']=time.perf_counter()-start;atomic_json(out/'model.json',model)
        start=time.perf_counter();rows=export_rows(items,cache,metadata,model);summary['inferenceSeconds']=time.perf_counter()-start
        json_text=json.dumps(rows,ensure_ascii=False,allow_nan=False)
        csv_buffer=io.StringIO();writer=csv.DictWriter(csv_buffer,fieldnames=list(rows[0]));writer.writeheader()
        for row in rows:writer.writerow({k:json.dumps(v,ensure_ascii=False,allow_nan=False) if isinstance(v,(dict,list)) else v for k,v in row.items()})
        csv_text=csv_buffer.getvalue()
        existing=sum(p.stat().st_size for p in out.rglob('*') if p.is_file() and p.name not in ('all-728-ratings.json','all-728-ratings.csv'))
        if existing+len(json_text.encode())+len(csv_text.encode())>=10*1024**2-65536:raise ValueError('Export would exceed compact output budget; no ratings files written')
        (out/'all-728-ratings.json').write_text(json_text)
        (out/'all-728-ratings.csv').write_text(csv_text)
        summary['fitStatus']='training-only-fitted';summary['partitions']=dict(Counter(r['split'] for r in rows))
    summary['bytes']=sum(p.stat().st_size for p in out.rglob('*') if p.is_file())
    if summary['bytes']>=10*1024**2-65536:raise ValueError('Compact output budget exceeded')
    atomic_json(out/'summary.json',summary)
    (out/'REPORT.md').write_text('# A recomputation\n\n'+json.dumps(summary,ensure_ascii=False,indent=2)+'\n\nHeldout official/community labels remain null and are never opened. Projections from a small smoke sample are estimates, not a full-corpus timing guarantee. No B search or active model changes.\n')
    return summary


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for flag in ('manifest','b-run','contract','base-model','out'):p.add_argument('--'+flag,type=Path,required=True)
    p.add_argument('--workers',type=int,default=1);p.add_argument('--limit',type=int,default=0);args=p.parse_args();print(json.dumps(run(args)))
if __name__=='__main__':main()
