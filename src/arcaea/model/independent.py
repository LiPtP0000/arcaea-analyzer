"""Reproducible offline A experiments, independent of whole-library B acceptance.

English CLI: analyzer a-study {freeze,extract,develop,finalize,explain,status}.
No deployment, active-model write, execution search, or database write occurs.
"""
from __future__ import annotations
import argparse
from collections import Counter,defaultdict
from bisect import bisect_left
import heapq
import gzip
import hashlib
from arcaea.common import json_codec as json
import math
import os
from pathlib import Path
import re
import shutil
import sqlite3
import sys
import tarfile
import time
import unicodedata
import numpy as np
from scipy.optimize import lsq_linear
from scipy.stats import spearmanr,rankdata
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.demands.independent import DIRECT,HAND,DEFAULTS,VERSION,measure,quality,tail,multi_control,history_increment,apply_aff_reading,apply_aff_rhythm,local_multi
from arcaea.aff.transforms import parse_text,leaves

AFF_DIRECT = DIRECT + ('multi_geometry',)
FORMAT='independent-a-study/1'
DATABASE=ROOT/'runtime/candidate-preview/state/analyzer.sqlite3'


def read(path):
    path=Path(path)
    with (gzip.open(path,'rt') if path.suffix=='.gz' else path.open()) as f:return json.load(f)


def write_gz(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix('.partial')
    with gzip.open(tmp,'wt') as f:json.dump(value,f,ensure_ascii=False,allow_nan=False,separators=(',',':'))
    tmp.replace(path)


def db_read(path):return sqlite3.connect(Path(path).resolve().as_uri()+'?mode=ro',uri=True)


def protections():
    files=[ROOT/'models/active.json']
    active=read(files[0]);files.append(ROOT/'models'/active['modelVersion']/'model.json')
    deployed=ROOT/'runtime/candidate-preview/source/models/active.json'
    if deployed.exists():
        files.append(deployed);files.append(deployed.parent/read(deployed)['modelVersion']/'model.json')
    db=db_read(DATABASE)
    try:counts={t:db.execute('SELECT count(*) FROM '+t).fetchone()[0] for t in
               ('annotation_tasks','annotations','drafts','review_answers','review_drafts','aspect_answers')}
    finally:db.close()
    processes=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:
            args=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode()
            if '--port 8796' in args and ('serve --root' in args or 'analyzer-server' in args):
                processes.append(dict(pid=int(p.name),startTicks=(p/'stat').read_text().split()[21],command=args))
        except (FileNotFoundError,PermissionError,ProcessLookupError):pass
    return dict(files={str(p):p.read_text() for p in files if p.exists()},databaseCounts=counts,serviceProcesses=processes)


def _artifact(db,key):
    row=db.execute('SELECT path FROM artifacts WHERE key=?',(key,)).fetchone()
    if row is None:raise ValueError('Frozen run refers to an unindexed artifact: '+key)
    return Path(row[0])


def _canonical_aff(text):
    """Deduplication IDs only, never integrity checks or publication gates."""
    program=parse_text(text);notes=list(leaves(program['nodes']))
    times=[float(n['args'][0]) for n in notes if n['kind'] in ('tap','hold','arc')]
    origin=min(times,default=0.)
    # Keep group structure and attributes; normalise translation and mirror.
    def canonical(nodes,mirror=False):
        result=[]
        for n in nodes:
            if n['kind']=='timinggroup':result.append(('group',n['args'],canonical(n['nodes'],mirror)));continue
            a=n['args'][:];kind=n['kind']
            if kind in ('tap','hold','arc','timing','camera','scenecontrol'):
                a[0]=format(float(a[0])-origin,'.9g')
                if kind in ('hold','arc'):a[1]=format(float(a[1])-origin,'.9g')
            if mirror:
                if kind in ('tap','hold'):
                    j=1 if kind=='tap' else 2;a[j]=format(5-float(a[j]),'.9g')
                elif kind=='arc':
                    a[2]=format(1-float(a[2]),'.9g');a[3]=format(1-float(a[3]),'.9g')
                    if float(a[7]) in (0.,1.):a[7]=str(int(1-float(a[7])))
            child=n.get('child')
            if child:child=re.sub(r'arctap\(\s*([^)]*)\)',lambda m:'arctap('+format(float(m[1])-origin,'.9g')+')',child)
            result.append((kind,tuple(a),child))
        return tuple(sorted(result,key=repr))
    return min(repr(canonical(program['nodes'])),repr(canonical(program['nodes'],True)))


def freeze(directory):
    if (directory/'contract.json').exists():raise ValueError('Input contract already frozen; use extract or a new directory')
    guard_resources();directory.mkdir(parents=True,exist_ok=True);(directory/'inputs').mkdir(exist_ok=True)
    before=protections();atomic_json(directory/'protected-before.json',before)
    candidates=[ROOT/'runs/react-20261126/baseline-current/manifest.json',ROOT/'runs/react-20261126/b094-polish-corpus/manifest.json']
    runs=[read(p) for p in candidates];indices=[{r['id']:r for r in m['rows']} for m in runs]
    connections=[db_read(Path(m['dataDirectory'])/'index.sqlite3') for m in runs]
    corpus=read(ROOT/'data/corpus.json');rows=[];families={};parent={r['id']:r['id'] for r in corpus}
    def find(a):
        while parent[a]!=a:parent[a]=parent[parent[a]];a=parent[a]
        return a
    def union(a,b):parent[max(find(a),find(b))]=min(find(a),find(b))
    try:
        # Selection completes BEFORE reading any difficulty labels.
        for item in corpus:
            choices=[]
            for i,index in enumerate(indices):
                r=index.get(item['id']);key=(r or {}).get('artifacts',{}).get('execution')
                if not key:continue
                path=_artifact(connections[i],key);p=read(path);q=quality(r,p)
                rank=({'explained':0,'replay-only':1,'unreliable':2}[q['tier']],q['errors']+q['ambiguities'],-q['coverage'],p['measurements']['cost']['total'],i)
                choices.append((rank,i,r,path,q))
            if not choices:raise ValueError('No captured B output for '+item['id'])
            _,i,r,path,q=min(choices,key=lambda v:v[0]);stem=item['id'].replace(':','--')
            folder=directory/'inputs'/stem;folder.mkdir()
            shutil.copy2(item['path'],folder/'chart.aff');shutil.copy2(path,folder/'execution.json.gz')
            source=_artifact(connections[i],r['artifacts']['judgment']);shutil.copy2(source,folder/'source.json.gz')
            alternative=choices[0];shutil.copy2(alternative[3],folder/'alternate.json.gz')
            atomic_json(folder/'quality.json',dict(primary=q,alternate=alternative[4],primaryRow=r,alternateRow=alternative[2]))
            text=(folder/'chart.aff').read_text();canonical=_canonical_aff(text)
            # Hash is solely a dedup/family ID, as allowed by AGENTS.md.
            duplicate=hashlib.sha256(canonical.encode()).hexdigest()
            for family in ('song:'+item['song_id'],'content:'+duplicate):
                if family in families:union(item['id'],families[family])
                else:families[family]=item['id']
            rows.append(dict(id=item['id'],song=item['song_id'],input=folder.relative_to(directory).as_posix(),
                             primaryRun=str(candidates[i].relative_to(ROOT)),primaryArtifact=r['artifacts']['execution'],
                             alternateArtifact=alternative[2]['artifacts']['execution'],quality=q,alternateQuality=alternative[4]))
            if len(rows)%100==0:print(f'Frozen B inputs: {len(rows)}/{len(corpus)}',flush=True)
    finally:
        for db in connections:db.close()
    # Labels and provenance are captured only after the label-blind B decision.
    app=read(ROOT/'config/app.json');catalog=read(app['catalog']);official={v['song_id']+':'+v['difficulty']:v for v in catalog}
    import csv
    with (ROOT/'docs/benchmarks/community-subjective.csv').open() as f:community={v['chart_id']:v for v in csv.DictReader(f)}
    name_families={}
    for r in rows:
        label=official[r['id']];base=re.sub(r'\([^)]*(?:remix|version|ver\.|edit|arrang| mix)[^)]*\)','',label['song_name'],flags=re.I)
        name=''.join(c for c in unicodedata.normalize('NFKC',base).casefold() if c.isalnum())
        if name in name_families:union(r['id'],name_families[name])
        else:name_families[name]=r['id']
    for r in rows:
        r['group']=find(r['id']);bucket=int(hashlib.sha256(('a-independent-v1:'+r['group']).encode()).hexdigest()[:8],16)%100
        r['split']='train' if bucket<70 else 'validation' if bucket<85 else 'heldout'
        r['official']=float(official[r['id']]['constant']);r['community']=float(community[r['id']]['subjective_constant']) if r['id'] in community else None
        r['communityProvenance']=community.get(r['id'])
    for p in [ROOT/'docs/benchmarks/community-subjective.csv',ROOT/'docs/benchmarks/community-transcription-corrections.csv',Path(app['catalog'])]:shutil.copy2(p,directory/'inputs'/p.name)
    old=read(ROOT/'runtime/risk-repair/paired/combined-inputs.json')
    atomic_json(directory/'inputs/legacy-measurements.json',dict(rows={k:v['intensity'] for k,v in zip(old['ids'],old['summaries'])},
        caveat='Historical all-song formula calibration; refit comparison is not pristine formula-held-out evidence'))
    db=db_read(DATABASE)
    try:
        human={}
        for table in ('annotations','annotation_tasks','aspect_answers','aspect_tasks'):
            names=[c[1] for c in db.execute('PRAGMA table_info('+table+')')]
            human[table]=[dict(zip(names,r)) for r in db.execute('SELECT * FROM '+table)]
        atomic_json(directory/'inputs/development-annotations.json',human)
    finally:db.close()
    with tarfile.open(directory/'implementation.tar.gz','w:gz') as archive:
        for p in (ROOT/'src',ROOT/'config',ROOT/'rules',ROOT/'formula-catalog.mjs',ROOT/'AGENTS.md',ROOT/'models'/read(ROOT/'models/active.json')['modelVersion']):archive.add(p,arcname=p.relative_to(ROOT))
    contract=dict(format=FORMAT,featureVersion=VERSION,formulas=DEFAULTS,rows=rows,
                  selection='Lexicographic explained/replay-only/unreliable tier, hard errors plus ambiguities, coverage, existing B cost, fixed source order; no difficulty labels or A residuals',
                  grouping='Song ID, equal normalised catalog titles, and translated/mirrored statement-equivalent AFF; connected components',
                  split='Deterministic connected-family 70/15/15; frozen before experiments',
                  target='Community primary; official auxiliary only for charts without community label',
                  annotationPolicy='Development formula calibration and anchors only; never independent validation',
                  missing='Raw hand features null when replay is unreliable; model marginalises using training-only observed medians; no missing/quality indicators as predictors',
                  heldoutPolicy='Opened once after model and ablation settings are locked; no subsequent tuning in this directory',
                  pristineHistoricalHoldout=False,historyCaveat='Prior formulas and human annotation work saw this corpus; this is a prospective split for this run, not a previously unseen external corpus',
                  noBChanges=True,publicationEligible=False,createdLocal='2026-11-26 Asia/Shanghai')
    atomic_json(directory/'contract.json',contract)
    checkpoint(directory,'frozen',dict(charts=len(rows),splits=dict(Counter(r['split'] for r in rows))))
    print(f'Input contract: {directory}/contract.json; {len(rows)} charts; no shared database writes')


def checkpoint(directory,stage,extra=None):
    atomic_json(directory/'checkpoint.json',dict(format=FORMAT,stage=stage,goal='Independent A optimisation',
        oldBRunResumed=False,activeChanged=False,deployed=False,updatedEpoch=time.time(),**(extra or {})))


def extract(directory,limit=None):
    contract=read(directory/'contract.json');done=0
    for r in contract['rows']:
        guard_resources();folder=directory/r['input'];target=folder/'features.json.gz'
        if target.exists():continue
        src=read(folder/'source.json.gz');primary=read(folder/'execution.json.gz');alternative=read(folder/'alternate.json.gz');text=(folder/'chart.aff').read_text()
        primary_features=measure(src,primary,text,r['quality'],contract['formulas'])
        alternate_features=primary_features if r['primaryArtifact']==r['alternateArtifact'] else measure(src,alternative,text,r['alternateQuality'],contract['formulas'])
        facts=aff_reading(directory,folder)
        apply_aff_reading(primary_features,facts,contract['formulas'])
        if alternate_features is not primary_features:apply_aff_reading(alternate_features,facts,contract['formulas'])
        musical=aff_rhythm(directory,folder);apply_aff_rhythm(primary_features,musical,contract['formulas'])
        if alternate_features is not primary_features:apply_aff_rhythm(alternate_features,musical,contract['formulas'])
        if primary_features['necessaryMulti']:primary_features['localMultiAudit']=local_multi(primary_features,src,primary,contract['formulas'],apply=True)
        if alternate_features is not primary_features and alternate_features['necessaryMulti']:alternate_features['localMultiAudit']=local_multi(alternate_features,src,alternative,contract['formulas'],apply=True)
        primary_features['version']=VERSION;alternate_features['version']=VERSION
        write_gz(target,dict(primary=primary_features,alternate=alternate_features));done+=1
        checkpoint(directory,'extracting',dict(lastChart=r['id'],newlyCompleted=done))
        if done%25==0:print(f'Extracted new charts: {done}; latest: {r["id"]}',flush=True)
        if limit and done>=limit:break
    completed=sum((directory/r['input']/'features.json.gz').exists() for r in contract['rows'])
    checkpoint(directory,'extracted' if completed==len(contract['rows']) else 'extracting',dict(completed=completed,total=len(contract['rows'])))
    print(f'Frozen feature rows: {completed}/{len(contract["rows"])}')


def aff_reading(directory,folder):
    target=folder/'aff-reading.json.gz'
    if target.exists():return read(target)
    from arcaea.app.pipeline import configuration,native
    profile=directory/'aff-reading-profile.json'
    if not profile.exists():
        config=configuration();engine=directory/'inputs/aff-reading-engine';shutil.copy2(ROOT/config['engine'],engine)
        rules=directory/'inputs/aff-reading-rules';shutil.copytree(ROOT/config['rules'],rules,dirs_exist_ok=True)
        config.update(engine=str(engine),rules=str(rules));atomic_json(profile,config)
    prior=os.environ.get('ANALYZER_CONFIG');os.environ['ANALYZER_CONFIG']=str(profile)
    try:facts=native('aff-reading',folder/'chart.aff',timeout=60,work=directory/'native-workers')
    finally:
        if prior is None:os.environ.pop('ANALYZER_CONFIG',None)
        else:os.environ['ANALYZER_CONFIG']=prior
    write_gz(target,facts);return facts


def aff_rhythm(directory,folder):
    target=folder/'aff-rhythm.json.gz'
    if target.exists():return read(target)
    from arcaea.app.pipeline import configuration,native
    profile=directory/'aff-rhythm-profile.json'
    if not profile.exists():
        config=configuration();engine=directory/'inputs/aff-rhythm-engine';shutil.copy2(ROOT/config['engine'],engine)
        rules=directory/'inputs/aff-rhythm-rules';shutil.copytree(ROOT/config['rules'],rules,dirs_exist_ok=True)
        config.update(engine=str(engine),rules=str(rules));atomic_json(profile,config)
    prior=os.environ.get('ANALYZER_CONFIG');os.environ['ANALYZER_CONFIG']=str(profile)
    try:facts=native('aff-rhythm',folder/'chart.aff',timeout=60,work=directory/'native-workers')
    finally:
        if prior is None:os.environ.pop('ANALYZER_CONFIG',None)
        else:os.environ['ANALYZER_CONFIG']=prior
    write_gz(target,facts);return facts


def refine_rhythm(directory):
    if (directory/'heldout-opened.json').exists():raise ValueError('Do not refine formulas after opening final heldout')
    contract=read(directory/'contract.json');archive=directory/'round-02-before-musical-rhythm';archive.mkdir(exist_ok=True)
    if contract['featureVersion']!='independent-demand-timeline/4':raise ValueError('This rhythm migration expects v4 inputs; fresh extraction already includes musical reference')
    for name in ('candidate.json','development.json','development-experiments.json','locked-models.json','calibration-audit.json'):
        p=directory/name
        if p.exists():
            if (archive/name).exists():raise ValueError('Prior rhythm-round archive already exists; inspect before resuming')
            p.rename(archive/name)
    checkpoint(directory,'refining-rhythm',dict(featureVersion=VERSION))
    for i,r in enumerate(contract['rows']):
        guard_resources();folder=directory/r['input'];path=folder/'features.json.gz';record=read(path)
        if record['primary']['version']=='independent-demand-timeline/5':continue
        if record['primary']['version']!='independent-demand-timeline/4':raise ValueError('Rhythm refinement expects the accepted AFF-reading branch')
        backup=folder/'features-v4.json.gz'
        if not backup.exists():shutil.copy2(path,backup)
        facts=aff_rhythm(directory,folder)
        for branch in ('primary','alternate'):apply_aff_rhythm(record[branch],facts,contract['formulas'])
        write_gz(path,record)
        if (i+1)%50==0:
            print(f'Musical rhythm refinement: {i+1}/{len(contract["rows"])}',flush=True)
            checkpoint(directory,'refining-rhythm',dict(completed=i+1,total=len(contract['rows'])))
    contract['featureVersion']='independent-demand-timeline/5';contract.setdefault('preFitAmendments',[]).append(dict(reason='Separate musical tempo from visual SV; supported contexts up to order 8, preserve non-dyadic timing, reset phrases at rests',newVersion='independent-demand-timeline/5',changed=['rhythm'],BInputsChanged=False,splitsChanged=False,finalHeldoutOpened=False))
    atomic_json(directory/'contract.json',contract);checkpoint(directory,'extracted',dict(featureVersion=VERSION,completed=len(contract['rows'])))
    print('Musical-reference rhythm refinement complete')


def refine_local_multi(directory):
    if (directory/'heldout-opened.json').exists():raise ValueError('Do not refine input availability after opening final heldout')
    contract=read(directory/'contract.json')
    if contract['featureVersion']!='independent-demand-timeline/5':raise ValueError('Local multi refinement expects v5 inputs')
    archive=directory/'round-03-before-local-multi';archive.mkdir(exist_ok=True)
    for name in ('candidate.json','development.json','development-experiments.json','locked-models.json','calibration-audit.json'):
        p=directory/name
        if p.exists():
            if (archive/name).exists():raise ValueError('Prior local-multi archive already exists; inspect before resuming')
            p.rename(archive/name)
    audit=[];changed=[]
    for i,r in enumerate(contract['rows']):
        guard_resources();folder=directory/r['input'];path=folder/'features.json.gz';record=read(path)
        if record['primary']['version']=='independent-demand-timeline/6':continue
        if record['primary']['version']!='independent-demand-timeline/5':raise ValueError('Mixed input versions during local multi refinement')
        backup=folder/'features-v5.json.gz'
        if not backup.exists():shutil.copy2(path,backup)
        if record['primary']['necessaryMulti'] or record['alternate']['necessaryMulti']:
            source=read(folder/'source.json.gz')
            for branch,filename in (('primary','execution.json.gz'),('alternate','alternate.json.gz')):
                before=record[branch]['features']['multi'];plan=read(folder/filename)
                measured=local_multi(record[branch],source,plan,contract['formulas'],apply=True)
                record[branch]['localMultiAudit']=measured
                if branch=='primary':audit.append(dict(id=r['id'],official=r['official'],quality=r['quality'],**measured))
                if before is None and record[branch]['features']['multi'] is not None:changed.append(dict(id=r['id'],branch=branch,multi=record[branch]['features']['multi']))
        for branch in ('primary','alternate'):record[branch]['version']='independent-demand-timeline/6'
        write_gz(path,record)
        if (i+1)%100==0:print(f'Local multi evidence: {i+1}/{len(contract["rows"])}',flush=True)
    atomic_json(directory/'local-multi-audit.json',dict(format=FORMAT,charts=audit,newObserved=changed,
        policy='Known Source-certified episodes all replay, no saved error/ambiguity within 2s, every certified down-source hit present. Partial episodes remain diagnostic, unknown hand demands remain null.',
        BSearchChanged=False,gameJudgmentChanged=False,executionCostsChanged=False,independentHumanValidation=False))
    contract['featureVersion']='independent-demand-timeline/6';contract.setdefault('preFitAmendments',[]).append(dict(reason='Use local fixed-replay evidence only when every known Source-certified multi episode is covered; no assumption about other missing hand demands',newVersion='independent-demand-timeline/6',changed=['multi-availability'],BInputsChanged=False,splitsChanged=False,finalHeldoutOpened=False))
    atomic_json(directory/'contract.json',contract);checkpoint(directory,'extracted',dict(featureVersion=contract['featureVersion'],newObservedMultiBranches=len(changed)))
    print(f'Locally complete certified multi branches: {len(changed)}')


def refine_reading(directory):
    if (directory/'heldout-opened.json').exists():raise ValueError('Do not refine formulas after opening final heldout')
    contract=read(directory/'contract.json');archive=directory/'round-01-before-aff-reading';archive.mkdir(exist_ok=True)
    if contract['featureVersion']!='independent-demand-timeline/3':raise ValueError('This reading migration expects v3 inputs; fresh extraction already includes AFF reading')
    for name in ('candidate.json','development.json','development-experiments.json','locked-models.json','calibration-audit.json'):
        p=directory/name
        if p.exists():
            if (archive/name).exists():raise ValueError('Prior development archive already exists; inspect before resuming')
            p.rename(archive/name)
    changed=0;checkpoint(directory,'refining-reading',dict(featureVersion=VERSION,completed=0,total=len(contract['rows'])))
    for i,r in enumerate(contract['rows']):
        guard_resources();folder=directory/r['input'];path=folder/'features.json.gz';record=read(path)
        if record['primary']['version']=='independent-demand-timeline/4':continue
        backup=folder/'features-v3.json.gz'
        if not backup.exists():shutil.copy2(path,backup)
        facts=aff_reading(directory,folder)
        for branch in ('primary','alternate'):apply_aff_reading(record[branch],facts,contract['formulas'])
        write_gz(path,record);changed+=1
        if (i+1)%50==0:
            print(f'AFF reading refinement: {i+1}/{len(contract["rows"])}',flush=True)
            checkpoint(directory,'refining-reading',dict(completed=i+1,total=len(contract['rows'])))
    contract['featureVersion']='independent-demand-timeline/4';contract.setdefault('preFitAmendments',[]).append(dict(reason='Reject overlap/count proxy after development construct audit; reuse AFF-only clear-lead and bounded scroll-prediction facts',newVersion='independent-demand-timeline/4',changed=['reading'],BInputsChanged=False,splitsChanged=False,finalHeldoutOpened=False))
    atomic_json(directory/'contract.json',contract);checkpoint(directory,'extracted',dict(featureVersion=VERSION,changedReadingCharts=changed))
    print(f'AFF-only reading refinement complete: {changed} charts')


def dataset(directory):
    contract=read(directory/'contract.json');features=[];alternate=[];means=[];meta=[]
    for r in contract['rows']:
        x=read(directory/r['input']/'features.json.gz');f=x['primary'];features.append(f['features']);alternate.append(x['alternate']['features'])
        if f['version']!=contract['featureVersion'] or x['alternate']['version']!=contract['featureVersion']:raise ValueError('Mixed feature revisions; finish the declared controlled refinement before model fitting')
        means.append({k:float(np.mean([e['values'][k] for e in f['evidence']])) if f['features'][k] is not None else None for k in f['features']})
        meta.append(dict(necessaryMulti=f['necessaryMulti'],presentationUnsupported=bool(f['presentation']['unsupportedPresentation']),
                         reading=f['features']['reading'],density=f['features']['density'],seconds=f['seconds'],
                         sparseMulti=f['necessaryMulti'] and f['multiCertificateCount']/max(1,f['seconds'])<=.05,
                         arcMotion=f['features']['trajectory']>.5,longControl=f['features']['occupation']>.75,
                         fastHand=f['features']['burst'] is not None and f['features']['burst']>0,
                         crossing=f['features']['coordination'] is not None and f['features']['coordination']>.05,
                         alternateMean={k:float(np.mean([e['values'][k] for e in x['alternate']['evidence']])) if x['alternate']['features'][k] is not None else None for k in x['alternate']['features']}))
    return contract,features,alternate,means,meta


def refine_multi(directory):
    """One pre-fit construct fix, reusing unchanged input/evidence timelines.

    v2 sampled each certificate once. v3 measures its full duration; the local
    fatigue interaction is recomputed because its physical challenge uses multi.
    No label, total model, partition or B output is changed by this migration.
    """
    if (directory/'development.json').exists():raise ValueError('Refinement must precede difficulty-model experiments')
    contract=read(directory/'contract.json');spec=contract['formulas'];changes=[]
    if contract['featureVersion']!='independent-demand-timeline/2':raise ValueError('This historical migration applies only to v2 inputs; new extraction already measures full multi intervals')
    for i,r in enumerate(contract['rows']):
        guard_resources();folder=directory/r['input'];path=folder/'features.json.gz';old=read(path)
        if old['primary']['version']=='independent-demand-timeline/3':continue
        if old['primary']['version']!='independent-demand-timeline/2':raise ValueError('Unexpected input extractor version for controlled multi refinement')
        backup=folder/'features-v2.json.gz'
        if not backup.exists():shutil.copy2(path,backup)
        source=read(folder/'source.json.gz');origin=source.get('timeOriginMs',0.)
        for branch,filename in (('primary','execution.json.gz'),('alternate','alternate.json.gz')):
            record=old[branch];record['version']='independent-demand-timeline/3'
            if not record['quality']['usable']:continue
            plan=read(folder/filename);evidence=record['evidence'];starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence]);dt=(ends-starts)/1000
            arrays={k:np.asarray([e['values'][k] for e in evidence]) for k in record['features']};before=record['features']['multi']
            arrays['multi']=multi_control(source,plan,starts,ends,arrays['multi_required'],spec)
            rates=[]
            for h in ('L.','R.'):
                times=np.sort([c['startMs'] for c in plan['contacts'] if c['finger'].startswith(h)])
                rates.append((np.searchsorted(times,ends)-np.searchsorted(times,ends-spec['windowSeconds']*1000))/spec['windowSeconds'])
            physical=arrays['density']/spec['fatigueRateReference']+arrays['occupation']*.15+np.log2(1+arrays['aim'])+np.log2(1+arrays['arc'])+arrays['coordination']+arrays['multi']
            arrays['endurance']=history_increment(np.maximum(*rates)+arrays['occupation'],physical,dt,spec)
            for key in ('multi','endurance'):
                record['features'][key]=tail(arrays[key],dt,spec['tailFraction'],spec['minimumSupportSeconds'])
                for j,e in enumerate(evidence):e['values'][key]=float(arrays[key][j])
            if before!=record['features']['multi']:changes.append(dict(id=r['id'],branch=branch,before=before,after=record['features']['multi']))
        write_gz(path,old)
        if (i+1)%100==0:print(f'Multi refinement: {i+1}/{len(contract["rows"])}',flush=True)
    contract['featureVersion']='independent-demand-timeline/3';contract.setdefault('preFitAmendments',[]).append(dict(reason='Controlled sustained-multi construct check: replace one sample per certificate by full certified-interval coverage; propagate physical challenge into endurance',newVersion='independent-demand-timeline/3',labelsUsedForFormulaChange=False,splitsChanged=False,BInputsChanged=False))
    atomic_json(directory/'contract.json',contract);atomic_json(directory/'multi-refinement.json',dict(format=FORMAT,changes=changes,labelsUsed=False,onlyChanged=['multi','endurance-derived-interaction'],priorFeatures='features-v2.json.gz'))
    checkpoint(directory,'extracted',dict(completed=len(contract['rows']),total=len(contract['rows']),featureVersion=VERSION))
    print(f'Sustained multi refinement complete; changed feature branches: {len(changes)}')


def matrix(features,keys):return np.asarray([[np.nan if r.get(k) is None else r[k] for k in keys] for r in features],float)


def relation_audit(directory):
    """Conservatively join explicit version/remix title families, no scores."""
    contract=read(directory/'contract.json');catalog=read(directory/'inputs/chart-constants.json');names={v['song_id']+':'+v['difficulty']:v['song_name'] for v in catalog};families=defaultdict(list)
    for r in contract['rows']:
        title=re.sub(r'\([^)]*(?:remix|version|ver\.|edit|arrang| mix)[^)]*\)','',names[r['id']],flags=re.I)
        name=''.join(c for c in unicodedata.normalize('NFKC',title).casefold() if c.isalnum());families[name].append(r)
    unions=[]
    for name,rs in families.items():
        groups=sorted({r['group'] for r in rs})
        if len(groups)<2:continue
        if len({r['split'] for r in rs})!=1:raise ValueError('Related remix/version titles cross frozen partitions; this contract needs a new prospective split before fitting')
        representative=groups[0];old=set(groups)
        for r in contract['rows']:
            if r['group'] in old:r['group']=representative
        unions.append(dict(titleFamily=name,priorGroups=groups,group=representative,split=rs[0]['split']))
    if unions:
        contract.setdefault('preFitAmendments',[]).append(dict(reason='Join explicit remix/version title families for resampling; all affected rows already share their frozen training partition',relations=unions,splitsChanged=False,labelValuesUsed=False))
        atomic_json(directory/'contract.json',contract)
    atomic_json(directory/'relation-audit.json',dict(unions=unions,splitChanges=False,method='Same song ID, literal/normalised title, explicit remix/version qualifiers, translated/mirrored duplicate AFF'))


def fit_model(features,rows,train,keys,ridge=.1,auxiliary=.2,kind='additive',aggregation='tail',anchor_references=None,*,knot_quantile=None,upper_slope_floor=.2,interval_official=False,imputation='median'):
    raw=matrix(features,keys);training=raw[train]
    median=np.asarray([np.median(v[np.isfinite(v)]) if np.isfinite(v).any() else 1. for v in training.T])
    scale=np.asarray([max(.01,np.quantile(v[np.isfinite(v)&(v>0)],.9)) if (np.isfinite(v)&(v>0)).any() else 1. for v in training.T])
    for i,k in enumerate(keys):
        if anchor_references and k in anchor_references:scale[i]=anchor_references[k]
    observed=np.asarray([np.isfinite(v).sum()>1 and np.ptp(v[np.isfinite(v)])>1e-12 for v in training.T])
    for i,k in enumerate(keys):
        if k in HAND and median[i]==0:
            v=training[:,i];v=v[np.isfinite(v)]
            # Do not turn missing hands into a measured zero, even when most
            # observed values are zero. With no positive evidence disable the
            # axis explicitly; otherwise use its observed empirical expectation.
            median[i]=float(np.mean(v)) if len(v) and (v>0).any() else 1.
    bundle=dict(format='independent-a-model/1',featureVersion=VERSION,method=kind,features=list(keys),
                median=median.tolist(),scale=scale.tolist(),observed=observed.tolist(),ridge=ridge,auxiliaryWeight=auxiliary,aggregation=aggregation,
                anchorReferences=anchor_references or {})
    if kind=='floored-spline' and not 0<upper_slope_floor<=1:raise ValueError('Upper slope floor must be in (0,1]')
    bundle['upperSlopeFloor']=upper_slope_floor if kind=='floored-spline' else 1. if kind=='convex-spline' else 0.
    if knot_quantile is not None:
        if not 0<knot_quantile<1:raise ValueError('Knot quantile must be inside (0,1)')
        raw_knots=np.asarray([max(.01,float(np.quantile(v[np.isfinite(v)],knot_quantile))) if np.isfinite(v).any() else 1. for v in training.T])
        bundle.update(knots=(np.log1p(raw_knots)/np.log1p(scale)).tolist(),knotQuantile=knot_quantile,knotPolicy='Training raw quantile independent of human normalization anchors')
    if imputation not in ('median','aff-linear'):raise ValueError('Unknown imputation option')
    if imputation=='aff-linear':bundle['affExpectation']=fit_aff_expectation(features,train,keys,bundle)
    bundle['officialIntervalLoss']=bool(interval_official)
    bundle['disabledAxes']=[k for k,o in zip(keys,observed) if not o]
    bundle['imputationStatistic']='Observed training median; for a zero-median hand axis use the observed empirical mean; axes without observed variation are disabled, never imputed as observed zero'
    z=design(raw,bundle);target=np.asarray([r['community'] if r['community'] is not None else r['official'] for r in rows])
    w=np.asarray([1. if r['community'] is not None else auxiliary for r in rows])
    # Quality affects training reliability only, never the design matrix.
    # A single predeclared row-weight policy across every baseline and ablation;
    # dropping the last hand feature must not silently change the objective.
    w*=np.asarray([r['quality']['executionWeight'] for r in rows])
    w=w*train;w/=max(w.sum(),1e-12)
    a=z*np.sqrt(w[:,None]);b=target*np.sqrt(w)
    reg=np.eye(z.shape[1])*math.sqrt(ridge/max(1,int(train.sum())));reg[0,0]=0
    lower=np.r_[-np.inf,np.zeros(z.shape[1]-1)];upper=np.full(z.shape[1],np.inf)
    result=lsq_linear(np.r_[a,reg],np.r_[b,np.zeros(z.shape[1])],bounds=(lower,upper),tol=1e-10,max_iter=300)
    if interval_official:
        from scipy.optimize import minimize
        penalty=np.diag(reg)**2
        def objective(beta):
            error=target_residual(z@beta,rows,True)
            return float(np.sum(w*error**2)+np.sum(penalty*beta**2))
        def jac(beta):return 2*z.T@(w*target_residual(z@beta,rows,True))+2*penalty*beta
        result=minimize(objective,result.x,jac=jac,method='L-BFGS-B',bounds=list(zip(lower,upper)),options=dict(maxiter=2000,ftol=1e-14,gtol=1e-9))
    if not result.success:raise ValueError('Constrained fit did not converge: '+result.message)
    for i,o in enumerate(observed):
        if not o:
            result.x[i+1]=0.
            if kind in ('spline','convex-spline','floored-spline'):result.x[len(keys)+i+1]=0.
    bundle.update(parameters=result.x.tolist(),trainingRows=int(train.sum()),fitOptimality=float(getattr(result,'optimality',np.max(np.abs(result.jac)) if hasattr(result,'jac') else 0.)),
                  publicationEligible=False,missingPolicy='Training-only AFF-conditioned expectation' if imputation=='aff-linear' else 'Training-only median marginalisation; raw missing values remain null')
    return bundle


def target_residual(prediction,rows,interval_official=False):
    target=np.asarray([r['community'] if r['community'] is not None else r['official'] for r in rows])
    error=prediction-target
    if interval_official:
        coarse=np.asarray([r['community'] is None and 7<=r['official']<8 for r in rows])
        error=np.where(coarse,prediction-np.clip(prediction,7.,8.),error)
    return error


def fit_aff_expectation(features,train,keys,bundle):
    # Fit physical feature expectations only. Labels and execution quality are
    # deliberately absent; no missingness indicator is constructed.
    inputs=[k for k in AFF_DIRECT if k in keys and all(f.get(k) is not None for f,u in zip(features,train) if u)]
    raw=matrix(features,inputs);scales=[]
    for col in raw[train].T:scales.append(max(.01,float(np.quantile(col,.9))))
    z=np.log1p(raw)/np.log1p(scales);complete=np.isfinite(z).all(1)
    a=np.c_[np.ones(len(z)),z];models={}
    for i,key in enumerate(keys):
        if key in AFF_DIRECT:continue
        y=matrix(features,[key])[:,0];use=train&complete&np.isfinite(y)
        if use.sum()<3 or not bundle['observed'][i]:continue
        reg=np.eye(a.shape[1])*.1;reg[0,0]=0
        fit=lsq_linear(np.r_[a[use],reg],np.r_[y[use],np.zeros(a.shape[1])],bounds=(0,np.inf),tol=1e-10)
        if not fit.success:raise ValueError('AFF expectation fit failed')
        models[key]=dict(coefficients=fit.x.tolist(),trainingObserved=int(use.sum()))
    return dict(method='nonnegative-aff-direct-linear/1',inputs=inputs,scale=scales,axes=models,
        missingnessIndicators=False,labelsUsed=False,scope='Training observed raw physical features only; incomplete AFF uses unconditional training fallback')


def normalized(raw,bundle):
    median=np.asarray(bundle['median']);scale=np.asarray(bundle['scale']);observed=np.asarray(bundle['observed'])
    x=np.where(np.isfinite(raw),raw,median)
    expectation=bundle.get('affExpectation')
    if expectation:
        keys=bundle['features'];indices=[keys.index(k) if k in keys else None for k in expectation['inputs']]
        # The model must include its AFF conditioning inputs at prediction time.
        if all(i is not None for i in indices):
            aff=raw[:,indices];good=np.isfinite(aff).all(1)
            a=np.c_[np.ones(len(raw)),np.log1p(np.nan_to_num(aff))/np.log1p(expectation['scale'])]
            for key,spec in expectation['axes'].items():
                i=keys.index(key);missing=~np.isfinite(raw[:,i])&good
                x[missing,i]=(a@np.asarray(spec['coefficients']))[missing]
    z=np.log1p(x/scale)/np.log(2.) if bundle.get('normalization')=='log1-ratio' else np.log1p(x)/np.log1p(scale)
    z[:,~observed]=0
    return z


def design(raw,bundle):
    z=normalized(raw,bundle);knot=np.asarray(bundle.get('knots',np.ones(z.shape[1])))
    hinge=np.maximum(0,z-knot)
    if bundle['method']=='spline':z=np.c_[np.minimum(z,knot),hinge]
    elif bundle['method']=='convex-spline':z=np.c_[z,hinge]
    elif bundle['method']=='floored-spline':z=np.c_[np.minimum(z,knot)+bundle['upperSlopeFloor']*hinge,hinge]
    elif bundle['method']=='specialist':z=np.c_[z,np.max(z,axis=1)]
    return np.c_[np.ones(len(raw)),z]


def point_details(features,bundle):
    keys=bundle['features']
    for key in keys:
        if key not in features:raise ValueError('Required feature absent; use explicit null: '+key)
        value=features[key]
        if value is not None and (not isinstance(value,(int,float)) or not math.isfinite(value) or value<0):raise ValueError('Feature must be nonnegative finite or null: '+key)
    count=len(keys);raw=matrix([features],keys);z=normalized(raw,bundle)[0]
    beta=np.asarray(bundle['parameters']);terms=design(raw,bundle)[0]*beta;axis=terms[1:1+count].copy()
    slope=beta[1:1+count].copy();knot=np.asarray(bundle.get('knots',np.ones(count)))
    low=slope.copy();high=slope.copy()
    if bundle['method'] in ('spline','convex-spline','floored-spline'):
        axis+=terms[1+count:]
        high=beta[1+count:]+(0. if bundle['method']=='spline' else 1. if bundle['method']=='convex-spline' else bundle['upperSlopeFloor'])*low
        slope=np.where(z>=knot,high,low)
    elif bundle['method']=='specialist':
        selected=z==z.max();axis[selected]+=terms[-1]/selected.sum()
        slope[selected]+=beta[-1]/selected.sum()
    slope[~np.asarray(bundle['observed'],bool)]=0.
    intercept=float(beta[0]);estimate=float(terms.sum())
    if bundle.get('outerCalibration'):
        energy=float(axis.sum())
        estimate,intercept,derivative,multiplier=calibrated_energy(energy,bundle)
        axis*=multiplier
        slope*=derivative;low*=derivative;high*=derivative
    # z coordinates of population expectations are independent coordinates here.
    # No chain rule through the AFF expectation is included in partial d(c)/d(z).
    total=float(slope.sum());share=slope/total if total>0 else [None]*count
    direct=[i for i,k in enumerate(keys) if k in AFF_DIRECT]
    s=float(np.mean(z[direct])) if direct and all(features.get(keys[i]) is not None for i in direct) else None
    observed=sum(float(axis[i]) for i,k in enumerate(keys) if features.get(k) is not None)
    imputed=sum(float(axis[i]) for i,k in enumerate(keys) if features.get(k) is None)
    return dict(estimate=estimate,intercept=intercept,axisContributions=dict(zip(keys,axis.tolist())),
        normalizedDemands=dict(zip(keys,z.tolist())),activeSlopes=dict(zip(keys,slope.tolist())),
        lowSlopes=dict(zip(keys,low.tolist())),upperSlopes=dict(zip(keys,high.tolist())),
        localSensitivity=dict(zip(keys,slope.tolist())),marginalShares=dict(zip(keys,list(share))),
        marginalShareDefined=total>0,affIndependentDemandIndex=s,affIndependentAxes=[keys[i] for i in direct],
        sensitivityConvention='Right derivative at spline knots; equal maximum subgradient for specialist ties; partial derivatives hold other normalized coordinates fixed',
        observedDemandContributionSum=observed,imputedPopulationContributionSum=imputed,
        imputedPopulationContributions={k:float(axis[i]) for i,k in enumerate(keys) if features.get(k) is None},
        imputedPopulationAxes=[k for k in keys if features.get(k) is None])


def grouped_s_trends(points,bins=5):
    eligible=[p for p in points if p['affIndependentDemandIndex'] is not None]
    keys=list(points[0]['localSensitivity']) if points else []
    groups=[]
    if eligible:
        edges=np.unique(np.quantile([p['affIndependentDemandIndex'] for p in eligible],np.linspace(0,1,bins+1)))
        if len(edges)==1:edges=np.r_[edges,edges]
        assignments=np.searchsorted(edges[1:-1],[p['affIndependentDemandIndex'] for p in eligible],side='right')
        for i in range(len(edges)-1):
            selected=[p for p,b in zip(eligible,assignments) if b==i]
            if not selected:continue
            defined=[p for p in selected if p['marginalShareDefined']]
            groups.append(dict(lower=float(edges[i]),upper=float(edges[i+1]),count=len(selected),
                meanS=float(np.mean([p['affIndependentDemandIndex'] for p in selected])),
                localSensitivity={k:float(np.mean([p['localSensitivity'][k] for p in selected])) for k in keys},
                marginalShares={k:float(np.mean([p['marginalShares'][k] for p in defined])) if defined else None for k in keys},
                definedShareCount=len(defined),undefinedShareCount=len(selected)-len(defined)))
    return dict(axis='AFF-independent normalized demand S',binPolicy='Snapshot quantiles of AFF-only S; no labels or final prediction',
        sensitivityScope='Analytical partial derivative, not a causal or total derivative through missing-feature expectations',
        groups=groups,points=[dict(chartId=p.get('chartId'),S=p['affIndependentDemandIndex'],localSensitivity=p['localSensitivity'],marginalShares=p['marginalShares']) for p in eligible])


def join_trace(local,plan,quality_tier):
    """Output-sensitive interval sweep; preserve source order and half-open hits."""
    origin=plan.get('timeOriginMs',0);contacts=plan['contacts'];hits=plan['report'].get('judgmentHits',[])
    starts=sorted(enumerate(contacts),key=lambda pair:pair[1]['startMs'])
    ordered=sorted(enumerate(hits),key=lambda pair:pair[1]['timeMs']);times=[h['timeMs'] for _,h in ordered]
    active={};expiry=[];cursor=0;exported_paths=set()
    for e in sorted(local,key=lambda e:(e['startMs'],e['endMs'])):
        a,b=e['startMs']-origin,e['endMs']-origin
        # Sort by start so expired contacts never become relevant again; the
        # explicit boundary filter also supports windows with decreasing ends.
        while cursor<len(starts) and starts[cursor][1]['startMs']<b:
            i,c=starts[cursor];active[i]=c;heapq.heappush(expiry,(c['endMs'],i));cursor+=1
        while expiry and expiry[0][0]<=a:
            _,i=heapq.heappop(expiry);active.pop(i,None)
        e['contacts']=[]
        for i,c in sorted(active.items()):
            if not (c['startMs']<b and c['endMs']>a):continue
            contact=dict(id=c['id'],finger=c['finger'],startMs=c['startMs']+origin,endMs=c['endMs']+origin)
            # A full path is needed once per contact, not once per overlapping slice.
            if c['id'] not in exported_paths:
                contact['path']=[dict(timeMs=k['timeMs']+origin,point=k['point']) for k in c.get('path',[])]
                exported_paths.add(c['id'])
            e['contacts'].append(contact)
        relevant=ordered[bisect_left(times,a):bisect_left(times,b)]
        e['judgments']=[h['judgment'] for _,h in sorted(relevant)]
        e['traceReliability']=quality_tier
    return local


def calibrated_energy(energy,bundle):
    """Frozen centered softplus calibration; radial allocation reconciles F(U)-F(0)."""
    c=bundle['outerCalibration'];u1,u2,ref=c['anchors'];tau=c['tau']
    lo,hi=c['gammaLo'],c['gammaHi']
    def soft(x):return float(tau*np.logaddexp(0.,x/tau))
    def sigmoid(x):return math.exp(-float(np.logaddexp(0.,-x)))
    def curve(x):return bundle['parameters'][0]+x+lo*(soft(u1-x)-soft(u1-ref))+hi*(soft(x-u2)-soft(ref-u2))
    intercept=curve(0.);estimate=curve(energy)
    derivative=1-lo*sigmoid((u1-energy)/tau)+hi*sigmoid((energy-u2)/tau)
    multiplier=(estimate-intercept)/energy if energy>1e-8 else 1-lo*sigmoid(u1/tau)+hi*sigmoid(-u2/tau)
    return estimate,intercept,derivative,multiplier


def predict(features,bundle):
    result=design(matrix(features,bundle['features']),bundle)@np.asarray(bundle['parameters'])
    if bundle.get('outerCalibration'):
        result=np.asarray([calibrated_energy(float(x-bundle['parameters'][0]),bundle)[0] for x in result])
    return result


def metric(actual,predicted):
    a=np.asarray(actual,float);p=np.asarray(predicted,float);ok=np.isfinite(a)&np.isfinite(p);a=a[ok];p=p[ok]
    if not len(a):return dict(n=0,mae=None,bias=None,spearman=None)
    return dict(n=len(a),mae=float(np.mean(np.abs(p-a))),bias=float(np.mean(p-a)),
                rmse=float(np.sqrt(np.mean((p-a)**2))),spearman=float(spearmanr(a,p).statistic) if len(a)>2 and np.ptp(a)>0 and np.ptp(p)>0 else None)


def report_metrics(rows,predicted,mask,meta):
    mask=np.asarray(mask,bool);p=np.asarray(predicted);out={}
    for target in ('community','official'):
        actual=np.asarray([r[target] if r[target] is not None else np.nan for r in rows]);valid=mask&np.isfinite(actual)
        bands={str(k):metric(actual[valid&(actual>=k)&(actual<k+1)],p[valid&(actual>=k)&(actual<k+1)]) for k in range(7,13)}
        nonempty=[v['mae'] for v in bands.values() if v['n']]
        out[target]=dict(overall=metric(actual[valid],p[valid]),bands=bands,
            macroMAE=float(np.mean(nonempty)) if nonempty else None,worstBandMAE=max(nonempty,default=None),
            low=metric(actual[valid&(actual<9)],p[valid&(actual<9)]),high=metric(actual[valid&(actual>=11)],p[valid&(actual>=11)]))
    subsets={**{t:np.asarray([r['quality']['tier']==t for r in rows]) for t in ('explained','replay-only','unreliable')},
             **{t:np.asarray([r['id'].endswith(':'+t) for r in rows]) for t in ('future','beyond','eternal','inscribed')},
             'necessary-multi':np.asarray([m['necessaryMulti'] for m in meta]),
             'sparse-multi':np.asarray([m['sparseMulti'] for m in meta]),
             'arc-motion':np.asarray([m['arcMotion'] for m in meta]),
             'long-control':np.asarray([m['longControl'] for m in meta]),
             'fast-hand':np.asarray([m['fastHand'] for m in meta]),
             'crossing-dependency':np.asarray([m['crossing'] for m in meta]),
             'reading':np.asarray([m['reading']>.25 for m in meta]),
             'unsupported-presentation':np.asarray([m['presentationUnsupported'] for m in meta])}
    # Specialist membership uses frozen physical measurements, not labels/errors.
    subsets['specialist']=np.asarray([m.get('specialist',False) for m in meta])
    out['subsets']={}
    for name,s in subsets.items():
        use=mask&s
        out['subsets'][name]={target:metric([r[target] if r[target] is not None else np.nan for r,u in zip(rows,use) if u],p[use]) for target in ('community','official')}
    common=mask&np.asarray([r['community'] is not None for r in rows]);d=np.asarray([(r['community']-r['official']) if r['community'] is not None else np.nan for r in rows]);pd=p-np.asarray([r['official'] for r in rows])
    out['communityVsOfficial']=dict(delta=metric(d[common],pd[common]),
        nonzeroDirectionAgreement=float(np.mean(np.sign(d[common])==np.sign(pd[common]))) if common.any() else None,
        actualMeanDelta=float(np.mean(d[common])) if common.any() else None,predictedMeanDelta=float(np.mean(pd[common])) if common.any() else None)
    return out


def populations(rows,meta):
    result={}
    for tier in ('all','explained','replay-only','unreliable'):
        use=[i for i,r in enumerate(rows) if tier=='all' or r['quality']['tier']==tier]
        result[tier]=dict(n=len(use),officialBands=dict(Counter(str(int(rows[i]['official'])) for i in use)),
            communityBands=dict(Counter(str(int(rows[i]['community'])) for i in use if rows[i]['community'] is not None)),
            difficulties=dict(Counter(rows[i]['id'].split(':')[1] for i in use)),necessaryMulti=sum(meta[i]['necessaryMulti'] for i in use),
            reading=sum(meta[i]['reading']>.25 for i in use),splits=dict(Counter(rows[i]['split'] for i in use)),
            techniques={k:sum(meta[i][k] for i in use) for k in ('sparseMulti','arcMotion','longControl','fastHand','crossing')})
    return result


def calibration_audit(directory):
    """Existing annotations are development evidence, including disagreements.

    Suitability is only an acceptance filter. It is never read as severity.
    Accepted medium/high prototype labels supply optional common scale units.
    """
    contract=read(directory/'contract.json');index={r['id']:r for r in contract['rows']};human=read(directory/'inputs/development-annotations.json');cache={}
    def clip(part,axis):
        row=index.get(part.get('chartId'))
        if row is None:return None,'chart-not-in-corpus'
        if row['id'] not in cache:cache[row['id']]=read(directory/row['input']/'features.json.gz')['primary']
        record=cache[row['id']]
        if record['features'].get(axis) is None:return None,'unreliable-hand-sequence'
        a=part.get('focusStartMs',part.get('startMs',0));b=part.get('focusEndMs',part.get('endMs',1e10));values=[];seconds=[];opportunities=[]
        for e in record['evidence']:
            dt=max(0,min(b,e['endMs'])-max(a,e['startMs']))/1000
            if dt:
                values.append(e['values'][axis]);seconds.append(dt);opportunities.extend(e.get('aimOpportunities') or [])
        if not values:return None,'empty-fixed-clip'
        return (tail(opportunities,np.ones(len(opportunities)),.2,8.) if axis=='aim' else tail(values,seconds)),None
    anchors=[];references=defaultdict(list);pairs=[];tasks={t['id']:t for t in human['annotation_tasks']};aspect={t['id']:t for t in human['aspect_tasks']}
    for answer in human['aspect_answers']:
        task=aspect[answer['task_id']];payload=json.loads(task['payload']);a=json.loads(answer['payload']);axis=payload.get('axis')
        if task['role']!='anchor' or axis not in DIRECT+HAND or 'rating' not in a:continue
        value,missing=clip(payload['left'],axis);row=index.get(payload['left'].get('chartId'));accepted=a['rating']>=4
        entry=dict(task=task['id'],axis=axis,level=payload.get('anchorLevel'),suitability=a['rating'],accepted=accepted,value=value,missing=missing,
                   split=row['split'] if row else None,annotationUse='development calibration')
        anchors.append(entry)
        if accepted and value is not None and value>0 and row['split']=='train' and entry['level'] in ('medium','high'):
            references[axis].append(value*(2 if entry['level']=='medium' else 1))
    answers=[(a,tasks[a['task_id']]) for a in human['annotations']]
    answers += [(a,aspect[a['task_id']]) for a in human['aspect_answers'] if 'answer' in json.loads(a['payload'])]
    seen=set()
    for answer,task in answers:
        payload=json.loads(task['payload']);a=json.loads(answer['payload']);axis=payload.get('axis');choice=a.get('answer')
        if axis not in DIRECT+HAND or 'right' not in payload or choice not in ('left','right','tie','equal'):continue
        identity=(axis,json.dumps(payload['left'],sort_keys=True),json.dumps(payload['right'],sort_keys=True),choice)
        if identity in seen:continue
        seen.add(identity);left,missing_left=clip(payload['left'],axis);right,missing_right=clip(payload['right'],axis)
        agreement=None
        if left is not None and right is not None:
            tolerance=.05*max(1,abs(left),abs(right))
            agreement=abs(left-right)<=tolerance if choice in ('tie','equal') else left>right+tolerance if choice=='left' else right>left+tolerance
        pairs.append(dict(task=task['id'],axis=axis,answer=choice,left=left,right=right,agreement=agreement,
                          missing=[missing_left,missing_right],annotationUse='development calibration; never independent validation'))
    by_axis={}
    for axis in DIRECT+HAND:
        p=[r for r in pairs if r['axis']==axis];available=[r for r in p if r['agreement'] is not None]
        by_axis[axis]=dict(total=len(p),measured=len(available),agreement=sum(r['agreement'] for r in available),missing=len(p)-len(available),
                           anchorScale=float(np.median(references[axis])) if references[axis] else None)
    result=dict(format=FORMAT,status='development-only',anchors=anchors,pairs=pairs,byAxis=by_axis,
        anchorReferences={a:float(np.median(v)) for a,v in references.items() if v},
        scaleConvention='Accepted training-song high prototype = 1, medium = 0.5 in raw scale; suitability rating only filters acceptance. Missing axes use training p90.',
        independentValidation=False,formulaValidityEstablished=False)
    atomic_json(directory/'calibration-audit.json',result);return result


def development(directory):
    if (directory/'heldout-opened.json').exists() or (directory/'final.json').exists():raise ValueError('Heldout is already open; start a new prospective run for further development')
    guard_resources();relation_audit(directory);contract,features,alternate,means,meta=dataset(directory);rows=contract['rows'];train=np.asarray([r['split']=='train' for r in rows]);validation=np.asarray([r['split']=='validation' for r in rows])
    if not train.any() or not validation.any():raise ValueError('Empty training or validation partition')
    anchors=calibration_audit(directory)['anchorReferences']
    legacy=read(directory/'inputs/legacy-measurements.json')['rows'];old=[legacy[r['id']] for r in rows]
    experiments=[];models={};predictions={}
    def run(name,keys,values=features,kind='additive',ridge=.1,aux=.2,aggregation='tail'):
        b=fit_model(values,rows,train,keys,ridge,aux,kind,aggregation,anchors if values is not old else None);p=predict(values,b)
        community=report_metrics(rows,p,validation,meta)
        item=dict(name=name,features=list(keys),kind=kind,ridge=ridge,auxiliaryWeight=aux,aggregation=aggregation,validation=community,
                  train=report_metrics(rows,p,train,meta),parameters=b['parameters'])
        experiments.append(item);models[name]=b;predictions[name]=p;print(f'{name}: validation community MAE={community["community"]["overall"]["mae"]}',flush=True)
        atomic_json(directory/'development-experiments.json',experiments)
        return b
    run('density-baseline',['density','occupation'])
    run('historical-eight-refit',list(HAND[:0])+['burst','endurance','aim','arc','rhythm','coordination','multi','reading'],old)
    # Rebuild each mechanism before combining, same fit conditions and split.
    for key in tuple(k for k in DIRECT+HAND if k not in ('density','occupation')):run('single-'+key,['density','occupation',key])
    run('aff-additive',list(DIRECT))
    run('all-additive',list(DIRECT+HAND))
    run('all-spline',list(DIRECT+HAND),kind='spline')
    run('all-specialist',list(DIRECT+HAND),kind='specialist')
    run('all-mean-time',list(DIRECT+HAND),values=means,aggregation='mean')
    # Explicit small regularisation/auxiliary search; no formula parameter fitting
    # against community labels. Each setting changes just one model condition.
    for ridge in (.01,1.):run('all-ridge-'+str(ridge),list(DIRECT+HAND),ridge=ridge)
    for aux in (.05,.5):run('all-aux-'+str(aux),list(DIRECT+HAND),aux=aux)
    run('historical-eight-aux-0.05',['burst','endurance','aim','arc','rhythm','coordination','multi','reading'],old,aux=.05)
    run('historical-eight-spline-aux-0.05',['burst','endurance','aim','arc','rhythm','coordination','multi','reading'],old,kind='spline',aux=.05)
    run('aff-aux-0.05',list(DIRECT),aux=.05)
    run('all-spline-aux-0.05',list(DIRECT+HAND),kind='spline',aux=.05)
    previous_paths=[directory/r['input']/'features-v4.json.gz' for r in rows]
    if all(p.exists() for p in previous_paths):
        previous=[read(p)['primary']['features'] for p in previous_paths]
        run('previous-rhythm-matched',list(DIRECT+HAND),previous,kind='spline',aux=.05)
    previous_paths=[directory/r['input']/'features-v5.json.gz' for r in rows]
    if all(p.exists() for p in previous_paths):
        previous=[read(p)['primary']['features'] for p in previous_paths]
        run('previous-multi-matched',list(DIRECT+HAND),previous,kind='spline',aux=.05)
    eligible=[e for e in experiments if not e['name'].startswith(('historical-','single-','previous-'))]
    # Community is the primary objective; official error is a reported guardrail.
    chosen=min(eligible,key=lambda e:(e['validation']['community']['overall']['mae'],len(e['features']),e['name']))
    name=chosen['name'];bundle=models[name];selected_values=means if bundle['aggregation']=='mean' else features
    bundle.update(modelVersion=directory.name+'-candidate',featureVersion=contract['featureVersion'],formulas=contract['formulas'],inputContract='contract.json',selectedBy='Validation community MAE; no final-heldout feedback',
                  trainingTarget='Community primary, official auxiliary where community missing',selectedExperiment=name,annotationUse='Development calibration audit; not independent validation')
    atomic_json(directory/'candidate.json',bundle)
    # Paired omissions are REFITTED from scratch, with the chosen fit settings.
    ablations=[]
    for key in bundle['features']:
        b=fit_model(selected_values,rows,train,[k for k in bundle['features'] if k!=key],bundle['ridge'],bundle['auxiliaryWeight'],bundle['method'],bundle['aggregation'],anchors)
        p=predict(selected_values,b);m=report_metrics(rows,p,validation,meta)
        ablations.append(dict(omitted=key,validation=m,deltaCommunityMAE=m['community']['overall']['mae']-chosen['validation']['community']['overall']['mae'],parameters=b['parameters']))
    replay=np.asarray([r['quality']['usable'] for r in rows]);strict=np.asarray([r['quality']['tier']=='explained' for r in rows])
    subset={}
    for subset_name,subset_mask in (('replay-conditional',replay),('explained-strict',strict)):
        eligible_train=train&subset_mask
        if eligible_train.sum()<10:
            subset[subset_name]=dict(status='insufficient-training-support',nTrain=int(eligible_train.sum()),nValidation=int((validation&subset_mask).sum()))
            continue
        b=fit_model(features,rows,eligible_train,list(DIRECT+HAND),.1,.2,'additive','tail',anchors);sp=predict(features,b)
        subset[subset_name]=dict(status='conditional-only',model=b,train=report_metrics(rows,sp,eligible_train,meta),
                                validation=report_metrics(rows,sp,validation&subset_mask,meta),refittedAblations=[])
        for key in HAND:
            ab=fit_model(features,rows,eligible_train,[k for k in DIRECT+HAND if k!=key],.1,.2,'additive','tail',anchors)
            subset[subset_name]['refittedAblations'].append(dict(omitted=key,validation=report_metrics(rows,predict(features,ab),validation&subset_mask,meta)))
    # Lock conditions now. finalize alone may inspect heldout metrics.
    atomic_json(directory/'development.json',dict(format=FORMAT,selected=name,experiments=experiments,refittedAblations=ablations,conditionalHandModels=subset,populations=populations(rows,meta),
        finalHeldoutOpened=False,formulaParametersAdjustedUsingDifficulty=False,legacyCaveat=read(directory/'inputs/legacy-measurements.json')['caveat']))
    atomic_json(directory/'locked-models.json',models)
    checkpoint(directory,'development-locked',dict(selected=name,experiments=len(experiments),ablations=len(ablations),finalHeldoutOpened=False))
    print(f'Locked candidate: {name}; final heldout remains closed')


def finalize(directory,replicates=200,resume=False):
    if (directory/'final.json').exists():raise ValueError('Final heldout has already been opened; report is immutable for this run')
    guard_resources();contract,features,alternate,means,meta=dataset(directory);rows=contract['rows'];bundle=read(directory/'candidate.json');development=read(directory/'development.json')
    marker=directory/'heldout-opened.json';lock=dict(candidate=bundle,replicates=replicates)
    if marker.exists():
        if not resume or read(marker)!=lock:raise ValueError('Final evaluation started earlier. Resume requires --resume-final and exactly the same locked candidate/replicate count')
    else:atomic_json(marker,lock)
    train=np.asarray([r['split']=='train' for r in rows]);values=means if bundle['aggregation']=='mean' else features;p=predict(values,bundle)
    z=design(matrix(values,bundle['features']),bundle);parts=z*np.asarray(bundle['parameters']);keys=bundle['features']
    # Fixed training-scale specialist diagnostic, irrespective of selected family.
    raw=matrix(features,list(DIRECT+HAND));scale=np.asarray([max(.01,np.nanquantile(v,.9)) if np.isfinite(v).any() else 1 for v in raw[train].T]);norm=raw/scale
    for i,m in enumerate(meta):
        finite=norm[i][np.isfinite(norm[i])];m['specialist']=bool(len(finite) and max(finite)>1.5 and np.mean(finite)<.8)
    metrics={split:report_metrics(rows,p,np.asarray([r['split']==split for r in rows]),meta) for split in ('train','validation','heldout')}
    # Historical baseline and density are opened only alongside the locked model.
    models=read(directory/'locked-models.json');legacy=read(directory/'inputs/legacy-measurements.json')['rows']
    baselines={}
    baseline_predictions={}
    for name in ('density-baseline','historical-eight-refit','historical-eight-aux-0.05','historical-eight-spline-aux-0.05','aff-additive','all-additive','aff-aux-0.05'):
        b=models[name];f=[legacy[r['id']] for r in rows] if name.startswith('historical-') else features;bp=predict(f,b);baseline_predictions[name]=bp
        baselines[name]={s:report_metrics(rows,bp,np.asarray([r['split']==s for r in rows]),meta) for s in ('validation','heldout')}
    # No replacement snapshot selection: use the predeclared original B output.
    alt=predict(alternate if bundle['aggregation']=='tail' else [m['alternateMean'] for m in meta],bundle)
    sensitivity=dict(alternate='Captured baseline-current output; identical AFF/labels/split and model, no refitting',available=alt is not None)
    if alt is not None:
        delta=alt-p;sensitivity.update(meanAbsolutePredictionChange=float(np.mean(np.abs(delta))),p95AbsolutePredictionChange=float(np.quantile(np.abs(delta),.95)),
            maximumAbsolutePredictionChange=float(np.max(np.abs(delta))),metrics={s:report_metrics(rows,alt,np.asarray([r['split']==s for r in rows]),meta) for s in ('validation','heldout')},
            byQuality={t:metric(p[[r['quality']['tier']==t for r in rows]],alt[[r['quality']['tier']==t for r in rows]]) for t in ('explained','replay-only','unreliable')})
    # Group bootstrap, TRAINING FAMILIES ONLY. Validation ranking/contributions
    # describe model instability without tuning from final heldout.
    rng=np.random.default_rng(20261126);groups=sorted({r['group'] for r,u in zip(rows,train) if u});weights=[];contributions=[];ranks=[];v=np.asarray([r['split']=='validation' for r in rows]);vp=p[v]
    for rep in range(replicates):
        if rep%25==0:guard_resources()
        drawn=Counter(rng.choice(groups,len(groups),replace=True));resampled=[];resampled_features=[]
        for r,f in zip(rows,values):
            for _ in range(drawn.get(r['group'],0)):
                if r['split']=='train':resampled.append(r);resampled_features.append(f)
        b=fit_model(resampled_features,resampled,np.ones(len(resampled),bool),keys,bundle['ridge'],bundle['auxiliaryWeight'],bundle['method'],bundle['aggregation'],bundle.get('anchorReferences'))
        pred=predict(values,b);weights.append(b['parameters']);ranks.append(float(spearmanr(vp,pred[v]).statistic) if np.ptp(vp)>0 and np.ptp(pred[v])>0 else 0.)
        contributions.append((design(matrix(values,b['features']),b)*np.asarray(b['parameters']))[v].mean(0).tolist())
    contribution_order=np.argsort(-parts[v,1:].mean(0));observed_contributions=np.asarray(contributions)[:,1:]
    rank_agreement=[float(spearmanr(parts[v,1:].mean(0),c).statistic) if np.ptp(c)>0 else 0. for c in observed_contributions]
    stability=dict(replicates=replicates,sampling='Training connected families with replacement; medians and population scales refit inside each resample, development human units fixed; ranking on validation only',
        parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist(),meanContributionQuantiles=np.quantile(contributions,[.05,.5,.95],axis=0).tolist(),
        rankingSpearmanQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),contributionOrderSpearmanQuantiles=np.quantile(rank_agreement,[.05,.5,.95]).tolist(),
        largestContributionFrequency=[float(np.mean(np.argmax(observed_contributions,axis=1)==j)) for j in range(observed_contributions.shape[1])],
        parameterNames=['intercept']+list(keys)+(['hinge:'+k for k in keys] if bundle['method']=='spline' else ['dominant-demand'] if bundle['method']=='specialist' else []))
    predictions=[dict(id=r['id'],group=r['group'],split=r['split'],community=r['community'],official=r['official'],estimate=float(p[i]),alternateEstimate=float(alt[i]) if alt is not None else None,
        quality=r['quality'],rawFeatures=features[i],imputed=[k for k in keys if values[i].get(k) is None],contributions=parts[i].tolist(),
        signedErrors={t:float(p[i]-r[t]) if r[t] is not None else None for t in ('community','official')},
        absoluteErrors={t:float(abs(p[i]-r[t])) if r[t] is not None else None for t in ('community','official')},
        featureArtifact=r['input']+'/features.json.gz',inputArtifact=r['primaryArtifact']) for i,r in enumerate(rows)]
    atomic_json(directory/'predictions.json',predictions)
    # Refit ablations on locked conditions and inspect heldout only in this final
    # batch, never use those scores for another choice.
    ablations=[]
    for key in keys:
        b=fit_model(values,rows,train,[k for k in keys if k!=key],bundle['ridge'],bundle['auxiliaryWeight'],bundle['method'],bundle['aggregation'],bundle.get('anchorReferences'));bp=predict(values,b)
        ablations.append(dict(omitted=key,heldout=report_metrics(rows,bp,np.asarray([r['split']=='heldout' for r in rows]),meta),parameters=b['parameters']))
    protection_after=protections();atomic_json(directory/'protected-after.json',protection_after)
    protected=protection_after==read(directory/'protected-before.json')
    paired={};rng=np.random.default_rng(2601126)
    for split in ('validation','heldout'):
        eligible=[i for i,r in enumerate(rows) if r['split']==split and r['community'] is not None];groups=sorted({rows[i]['group'] for i in eligible});paired[split]={}
        for name,bp in baseline_predictions.items():
            if not eligible:continue
            deltas=[]
            for _ in range(2000):
                draw=Counter(rng.choice(groups,len(groups),replace=True));selected=[i for i in eligible for _ in range(draw[rows[i]['group']])]
                deltas.append(float(np.mean([abs(p[i]-rows[i]['community'])-abs(bp[i]-rows[i]['community']) for i in selected])))
            paired[split][name]=dict(deltaMAE=float(np.mean([abs(p[i]-rows[i]['community'])-abs(bp[i]-rows[i]['community']) for i in eligible])),interval95=np.quantile(deltas,[.025,.975]).tolist(),groups=len(groups),n=len(eligible))
    result=dict(format=FORMAT,selected=development['selected'],metrics=metrics,allDescriptive=report_metrics(rows,p,np.ones(len(rows),bool),meta),baselines=baselines,pairedDeltaMAE=paired,refittedHeldoutAblations=ablations,stability=stability,
        snapshotSensitivity=sensitivity,populations=populations(rows,meta),protectedStateUnchanged=protected,
        finalHeldoutOpened=True,finalUsedForSelection=False,softwareAcceptance='pending checks',formulaAcceptance='see construct and development-annotation audits',
        predictionAcceptance='research candidate only; not automatically accepted from MAE',publicationEligible=False)
    atomic_json(directory/'final.json',result)
    checkpoint(directory,'final-evaluated',dict(selected=development['selected'],finalHeldoutOpened=True,protectedStateUnchanged=protected,
        remaining=['Inspect formula evidence and annotation calibration','Run required software and formula checks','Write limitations and acceptance report']))
    print(f'Final evaluation: {directory}/final.json; protected state unchanged: {protected}')


def explain(directory,chart_id,*,contract=None,bundle=None):
    if contract is None:contract=read(directory/'contract.json')
    r=contract.get(chart_id) if isinstance(contract,dict) and 'rows' not in contract else next((r for r in contract['rows'] if r['id']==chart_id),None)
    if r is None:raise ValueError('Chart ID not in frozen corpus')
    if bundle is None:bundle=read(directory/'candidate.json')
    record=read(directory/r['featureArtifact']) if r.get('featureArtifact') else read(directory/r['input']/'features.json.gz')['primary']
    keys=bundle['features'];k=len(keys);values=record['features']
    if bundle['aggregation']=='mean':values={a:float(np.mean([e['values'][a] for e in record['evidence']])) if v is not None else None for a,v in values.items()}
    z=design(matrix([values],keys),bundle)[0];p=np.asarray(bundle['parameters']);terms=z[1:]*p[1:];by_axis=terms[:k].copy()
    if bundle['method'] in ('spline','convex-spline','floored-spline'):by_axis+=terms[k:]
    elif bundle['method']=='specialist':
        raw=design(matrix([values],keys),dict(bundle,method='additive'))[0,1:];maximum=raw.max();selected=raw==maximum;by_axis[selected]+=terms[-1]/selected.sum()
    evidence=record['evidence'];local=[dict(startMs=e['startMs'],endMs=e['endMs'],sources=e['sources'],contributions={}) for e in evidence];imputed={}
    for j,axis in enumerate(keys):
        if values[axis] is None:imputed[axis]=float(by_axis[j]);continue
        masses=np.zeros(len(evidence))
        if bundle['aggregation']=='mean':masses=np.asarray([e['values'][axis] for e in evidence])/len(evidence)
        elif axis=='aim' or (axis=='burst' and bundle['formulas'].get('burstSupported',{}).get('variant','').endswith('-opportunity')):
            field='aimOpportunities' if axis=='aim' else 'burstOpportunities'
            opportunities=[(v,i) for i,e in enumerate(evidence) for v in (e.get(field) or [])]
            spec=bundle['formulas'].get('entryControl',bundle['formulas']) if axis=='aim' else bundle['formulas']['burstSupported']
            budget=max(spec.get('minimumSupportActions',8.),len(opportunities)*spec['tailFraction']);remaining=budget
            for value,i in sorted(opportunities,reverse=True):
                take=min(1.,remaining);masses[i]+=take*value/budget;remaining-=take
                if remaining<=1e-12:break
        else:
            coordination_key=next((key for key in ('coordinationIrregular','coordinationMemory','coordinationDependency') if bundle['formulas'].get(key)),None)
            override={'multi':'multiEvidence','multi_geometry':'multiGeometry','trajectory':'arcRoleContext','arc':'entryControl','coordination':coordination_key,'endurance':'enduranceBounded','burst':'burstSupported'}.get(axis)
            spec=dict(bundle['formulas'],**bundle['formulas'].get(override,{})) if override else bundle['formulas']
            duration=np.asarray([(e['endMs']-e['startMs'])/1000 for e in evidence]);budget=max(spec['minimumSupportSeconds'],duration.sum()*spec['tailFraction']);remaining=budget
            for i in sorted(range(len(evidence)),key=lambda i:evidence[i]['values'][axis],reverse=True):
                take=min(duration[i],remaining);masses[i]=take*evidence[i]['values'][axis]/budget;remaining-=take
                if remaining<=1e-12:break
        if masses.sum()>0:
            for i,mass in enumerate(masses):
                if mass:local[i]['contributions'][axis]=float(by_axis[j]*mass/masses.sum())
        elif by_axis[j]>1e-10:raise ValueError('Nonzero observed contribution has no segment support: '+axis)
    for e in local:e['totalContribution']=sum(e['contributions'].values())
    plan=read(directory/r['input']/'execution.json.gz');join_trace(local,plan,r['quality']['tier'])
    accounted=float(p[0])+sum(imputed.values())+sum(e['totalContribution'] for e in local)
    if abs(accounted-float(z@p))>1e-8:raise ValueError('Segment contribution ledger does not reconcile')
    ranked=sorted(local,key=lambda e:e['totalContribution'],reverse=True)
    return dict(point_details(values,bundle),id=chart_id,terms=terms.tolist(),features=values,
        quality=r['quality'],featureAvailability=record.get('featureAvailability',{}),measurementScope=bundle.get('multiScope'),inputScopes=bundle.get('inputScopes',{}),segments=ranked[:10],allSegments=local,accountedEstimate=accounted,
        executionArtifact=r['input']+'/execution.json.gz',sourceArtifact=r['input']+'/source.json.gz',burstArtifact=r.get('burstArtifact'),enduranceArtifact=r.get('enduranceArtifact'),entryControlArtifact=r.get('entryControlArtifact'),dependencyArtifact=r.get('dependencyArtifact'),memoryArtifact=r.get('memoryArtifact'),multiEvidenceArtifact=r.get('multiEvidenceArtifact'),multiGeometryArtifact=r.get('multiGeometryArtifact'),referenceArtifact=r.get('referenceArtifact'),roleContextArtifact=r.get('roleContextArtifact'),
        note='Intercept + imputed population terms + all segment terms exactly reconcile. Segment allocation distributes each axis by supported measurement mass; it is not causal attribution. Missing terms are population expectations, never observed demand.')


def parser(parent):
    q=parent.add_parser('a-study',help='Run an isolated A study without waiting for whole-corpus B acceptance or changing deployment.')
    q.add_argument('action',choices=('freeze','extract','refine-multi','refine-reading','refine-rhythm','refine-local-multi','develop','finalize','explain','report','status','retrain-coordination'))
    q.add_argument('--directory',type=Path,required=True,help='Independent study directory; frozen inputs and candidate outputs only.')
    q.add_argument('--limit',type=int,default=0,help='Extract at most this many pending charts, serially; zero means all pending charts.')
    q.add_argument('--replicates',type=int,default=200,help='Training-family bootstrap replicates, serial CPU only.')
    q.add_argument('--chart-id',help='Frozen chart ID for traceable explanation.')
    q.add_argument('--output',type=Path,help='Write explanation JSON to this file.')
    q.add_argument('--resume-final',action='store_true',help='Resume an interrupted final evaluation with exactly the same locked candidate and bootstrap settings.')
    q.add_argument('--contract',type=Path,help='Frozen 510/100 development contract for coordination retraining.')
    q.add_argument('--model',type=Path,help='Explicit parent A model for coordination retraining; defaults to the selected model.')
    q.add_argument('--snapshot',type=Path,help='Matching frozen parent feature/input snapshot for coordination retraining.')


def main(args):
    if args.action=='retrain-coordination':
        from arcaea.model.coordination_retrain import main as retrain
        return retrain(args)
    directory=args.directory.resolve()
    atomic_json(directory/'process.json',dict(pid=os.getpid(),pgid=os.getpgid(0),startedEpoch=time.time(),command=sys.argv))
    if args.action=='freeze':freeze(directory)
    elif args.action=='extract':extract(directory,args.limit)
    elif args.action=='refine-multi':refine_multi(directory)
    elif args.action=='refine-reading':refine_reading(directory)
    elif args.action=='refine-rhythm':refine_rhythm(directory)
    elif args.action=='refine-local-multi':refine_local_multi(directory)
    elif args.action=='develop':development(directory)
    elif args.action=='finalize':
        if args.replicates<20:raise ValueError('Use at least 20 group bootstrap replicates')
        finalize(directory,args.replicates,args.resume_final)
    elif args.action=='explain':
        if not args.chart_id:raise ValueError('Explanation requires --chart-id')
        result=explain(directory,args.chart_id)
        if args.output:atomic_json(args.output,result);print(f'Explanation: {args.output}')
        else:print(json.dumps(result,indent=2,ensure_ascii=False))
    elif args.action=='report':
        from arcaea.model.independent_report import render
        render(directory)
    else:print(json.dumps(read(directory/'checkpoint.json'),indent=2))
    return 0
