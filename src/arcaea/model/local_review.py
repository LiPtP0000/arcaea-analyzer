"""A fixed, append-only single-person pilot. Never manufactures human answers."""
from __future__ import annotations
import bisect, copy, hashlib, math, random, sqlite3
from arcaea.common import json_codec as json
from collections import Counter
from pathlib import Path
import numpy as np
import arcaea.common.json_codec as json
from arcaea.common.runtime import AXES
from arcaea.model.local import VERSION

SCHEMA='''
CREATE TABLE IF NOT EXISTS aspect_studies(id TEXT PRIMARY KEY,manifest TEXT NOT NULL,opened INTEGER NOT NULL DEFAULT 24,frozen INTEGER NOT NULL DEFAULT 0,sealed INTEGER NOT NULL DEFAULT 0);
CREATE TABLE IF NOT EXISTS aspect_tasks(id TEXT PRIMARY KEY,study_id TEXT NOT NULL REFERENCES aspect_studies(id),position INTEGER NOT NULL,role TEXT NOT NULL,payload TEXT NOT NULL,private_payload TEXT NOT NULL,UNIQUE(study_id,position));
CREATE TABLE IF NOT EXISTS aspect_answers(task_id TEXT NOT NULL REFERENCES aspect_tasks(id),revision INTEGER NOT NULL,submission_id TEXT NOT NULL UNIQUE,payload TEXT NOT NULL,created INTEGER NOT NULL,PRIMARY KEY(task_id,revision));
'''

def partition(song):return int(hashlib.sha256(('local-human-split/1:'+song).encode()).hexdigest()[:8],16)%3==0

def onset_pattern_windows(parsed,tempo,origin,excluded=()):
    """Rank question clips using discrete onsets, not contact-plan events.

    Eight-second candidates need 32 onsets across six one-second bins. Existing
    accepted musical tempo anchors exclude visual SV. No score labels enter.
    """
    times=[]
    for e in parsed['events']:
        if e.get('noinput',False):continue
        if e['kind'] in ('tap','hold'):times.append(e['time'])
        elif e['kind']=='arc':times.extend(e.get('taps',[]))
    times=sorted(set(times));anchors=tempo['anchors'];at=[a['time']+origin for a in anchors]
    if not times or not anchors:raise ValueError('No discrete onsets or musical tempo for clip selection')
    def beat(t):
        a=anchors[max(0,bisect.bisect_right(at,t)-1)]
        return a['beat']+(t-origin-a['time'])*a['bpm']/60000
    def entropy(counts):
        n=sum(counts.values())
        return -sum((c/n)*math.log2(c/n) for c in counts.values()) if n else 0.
    candidates=[]
    for start in range(int(math.ceil(times[0]/1000)*1000),int(times[-1]-8000)+1,1000):
        end=start+8000
        if any(start<hi and end>lo for lo,hi in excluded):continue
        local=times[bisect.bisect_left(times,start):bisect.bisect_left(times,end)]
        if len(local)<32 or len({int((t-start)/1000) for t in local})<6:continue
        gaps=[int(round(math.log2(beat(b)-beat(a))*12)) for a,b in zip(local,local[1:]) if 10<b-a<1000 and beat(b)>beat(a)]
        if len(gaps)<24:continue
        contexts={}
        for i in range(2,len(gaps)):contexts.setdefault(tuple(gaps[i-2:i]),Counter())[gaps[i]]+=1
        supported=[c for c in contexts.values() if sum(c.values())>=3]
        support=sum(sum(c.values()) for c in supported)
        conditional=sum(entropy(c)*sum(c.values()) for c in supported)/support if support else 0.
        marginal=entropy(Counter(gaps))
        candidates.append(dict(startMs=start,endMs=end,onsets=len(local),gapEntropy=marginal,conditionalEntropy=conditional,selectionScore=marginal+conditional))
    return sorted(candidates,key=lambda c:(-c['selectionScore'],c['startMs']))


def generate(records,charts,spec,*,selected_anchors=None,developer_songs=()):
    by_id={r['id']:r for r in records}; charts={c['id']:c for c in charts if c['id'] in by_id}
    if any(r.get('featureVersion')!=VERSION for r in records):raise ValueError('Need current local measurements')
    developer_songs=set(developer_songs)
    development=[i for i,c in charts.items() if (not partition(c['song_id']) or c['song_id'] in developer_songs) and not c.get('anchorOnly')]
    validation=[i for i,c in charts.items() if partition(c['song_id']) and c['song_id'] not in developer_songs and not c.get('anchorOnly')]
    if min(len(development),len(validation))<24:raise ValueError('Insufficient song-isolated source coverage')
    tasks=[];used=set();usage={i:0 for i in charts};window_cache={}
    study_id=spec.get('studyId','local-aspect-pilot-compact')
    task_prefix=spec.get('taskIdPrefix','aspect-compact')
    def ref(cid,axis):
        key=(cid,axis)
        if key in window_cache:return copy.deepcopy(window_cache[key])
        r=by_id[cid];rows=r['local']['rows'];a=AXES.index(axis)
        if not rows:raise ValueError('Human questions require visible playable material')
        values=np.array([row['loads'][a] for row in rows]);dt=np.array([(row['end']-row['time']) if row['active'] else 0 for row in rows])
        total=np.r_[0,np.cumsum(values*dt)];active=np.r_[0,np.cumsum(dt)]
        starts=list(range(0,max(1,len(rows)-31),16));starts.append(max(0,len(rows)-32))
        def support(i):
            j=min(len(rows),i+32);amount=active[j]-active[i]
            return (total[j]-total[i])/max(250,amount)*min(1,amount/4000)
        index=max(starts,key=lambda i:(support(i),-i));finish=min(len(rows),index+32)
        while index+1<finish and not rows[index]['active']:index+=1
        origin=r.get('timeOriginMs',0)
        value=dict(chartId=cid,title=charts[cid]['title'],difficulty=charts[cid]['difficulty'],startMs=rows[index]['time']+origin,endMs=rows[finish-1]['end']+origin,focusEndMs=rows[finish-1]['end']+origin,contextStartMs=rows[0]['time']+origin)
        window_cache[key]=value;return copy.deepcopy(value)
    def append(axis,role,refs,**extra):
        position=len(tasks);task=dict(id=f"{task_prefix}-{position+1:03d}",position=position,axis=axis,definitionVersion=VERSION,kind='pair' if len(refs)==2 else 'anchor',left=refs[0],**({'right':refs[1]} if len(refs)==2 else {}),**extra)
        tasks.append(dict(role=role,public=task,private=dict(songs=[charts[r['chartId']]['song_id'] for r in refs],sources=[dict(aff=charts[r['chartId']]['aff']) if 'aff' in charts[r['chartId']] else dict(path=charts[r['chartId']]['path']) for r in refs])))
        for r in refs:usage[r['chartId']]+=1
    if selected_anchors is not None:
        for anchor in selected_anchors:
            cid=anchor['chartId'];axis=anchor['axis']
            if cid not in development:raise ValueError('Nominated anchors must belong to development')
            reference=ref(cid,axis)
            if 'clip' in anchor:
                clip=anchor['clip'];start=clip['startMs'];end=clip['endMs'];r=by_id[cid];origin=r.get('timeOriginMs',0)
                if not np.isfinite([start,end]).all() or not 0<end-start<=8000 or start<r['local']['rows'][0]['time']+origin or end>r['local']['rows'][-1]['end']+origin:raise ValueError('Clip override must be a playable segment of at most eight seconds')
                reference.update(startMs=start,endMs=end,focusEndMs=end)
            append(axis,'anchor',[reference],anchorLevel='high')
            tasks[-1]['private'].update(rawValue=by_id[cid]['features'][axis],sampling='user-nominated-first-listed')
            if 'clip' in anchor:tasks[-1]['private'].update(sampling='user-nominated-discrete-onset-pattern',selectionAudit=copy.deepcopy(anchor['clip']))
    anchor_songs=set()
    for axis in (() if selected_anchors is not None else AXES):
        positive=[i for i in development if by_id[i]['features'][axis]>0] or development
        ordered=sorted(positive,key=lambda i:(by_id[i]['features'][axis],i))
        for name,quantile in [('medium',.5),('high',.85)]:
            center=round((len(ordered)-1)*quantile);radius=max(2,len(ordered)//10)
            candidates=ordered[max(0,center-radius):min(len(ordered),center+radius+1)]
            fresh=[i for i in candidates if charts[i]['song_id'] not in anchor_songs]
            if not fresh:fresh=[i for i in ordered if charts[i]['song_id'] not in anchor_songs]
            candidates=fresh or candidates
            # Select a typical supported eight-second window, not one 250ms spike.
            descriptors=[]
            for i in candidates:
                clip=ref(i,axis);r=by_id[i];origin=r.get('timeOriginMs',0)
                local=[v for v in r['local']['rows'] if clip['startMs']<=v['time']+origin<clip['endMs']]
                descriptors.append([np.mean([sum(v['contactPower']) for v in local]),np.mean([sum(v['power']) for v in local]),np.mean([v['loads'][AXES.index(axis)] for v in local])])
            matrix=np.log1p(descriptors);median=np.median(matrix,axis=0);scale=np.maximum(np.std(matrix,axis=0),.1)
            cid=min(range(len(candidates)),key=lambda j:(float(np.square((matrix[j]-median)/scale).sum()),usage[candidates[j]],candidates[j]))
            cid=candidates[cid];anchor_songs.add(charts[cid]['song_id'])
            append(axis,'anchor',[ref(cid,axis)],anchorLevel=name)
            tasks[-1]['private']['rawValue']=by_id[cid]['features'][axis]
            tasks[-1]['private']['sampling']='positive-mechanism-median' if name=='medium' else 'positive-mechanism-upper-typical'
    rng=random.Random(42017)
    avg={i:float(np.mean([sum(r['contactPower']) for r in by_id[i]['local']['rows']])) for i in validation}
    for axis in AXES:
        candidate=[]
        for i in sorted(validation):
            others=sorted((j for j in validation if charts[i]['song_id']!=charts[j]['song_id']),key=lambda j:(abs(avg[i]-avg[j]),j))[:12]
            for j in others:
                key=tuple(sorted((i,j)));contrast=abs(by_id[i]['features'][axis]-by_id[j]['features'][axis]);candidate.append((key,contrast))
        rng.shuffle(candidate)
        for pair_index in range(spec['validationPerAxis'][axis]):
            eligible=[p for p in candidate if (axis,p[0]) not in used]
            if not eligible:raise ValueError('Insufficient unique comparison pairs')
            contrast_sampling=pair_index%2==1
            key,_=min(eligible,key=lambda p:(sum(usage[i] for i in p[0]),-p[1] if contrast_sampling else 0))
            used.add((axis,key));order=list(key);rng.shuffle(order)
            append(axis,'validation',[ref(i,axis) for i in order])
            tasks[-1]['private']['sampling']='mechanism-contrast' if contrast_sampling else 'rate-matched-random'
    originals=[t for t in tasks if t['public']['kind']=='pair']
    for old in rng.sample(originals,spec['tasks']['repeats']):
        task=copy.deepcopy(old);task['public']['id']=f'{task_prefix}-{len(tasks)+1:03d}'
        task['private']['repeatOf']=old['public']['id'];task['role']='repeat';tasks.append(task)
    initial=spec['tasks']['anchors'];tail=tasks[initial:];rng.shuffle(tail);tasks=tasks[:initial]+tail
    for position,row in enumerate(tasks):row['public']['position']=position
    if len(tasks)!=sum(spec['tasks'].values()):raise ValueError('Pilot task budget changed')
    return dict(format='local-aspect-pilot/2',id=study_id,definitionVersion=VERSION,tasks=tasks,answersGenerated=0,phases=dict(development=initial,total=len(tasks)),raterContext=dict(familiarity='played-all',source='user-confirmed'),developerSongs=sorted({charts[i]['song_id'] for i in development}),validationSongs=sorted({charts[i]['song_id'] for i in validation}))

def install(db,manifest):
    db.executescript(SCHEMA)
    encoded=json.dumps(manifest,ensure_ascii=False,sort_keys=True)
    existing=db.execute('SELECT manifest FROM aspect_studies WHERE id=?',(manifest['id'],)).fetchone()
    if existing and existing[0]!=encoded:raise ValueError('Existing frozen question manifest differs; start a new study')
    with db:
        initial=manifest.get('phases',{}).get('development',min(16,len(manifest['tasks'])))
        db.execute('INSERT OR IGNORE INTO aspect_studies(id,manifest,opened) VALUES(?,?,?)',(manifest['id'],encoded,initial))
        for row in manifest['tasks']:
            t=row['public'];db.execute('INSERT OR IGNORE INTO aspect_tasks VALUES(?,?,?,?,?,?)',(t['id'],manifest['id'],t['position'],row['role'],json.dumps(t,ensure_ascii=False),json.dumps(row['private'],ensure_ascii=False)))


def latest(db):
    return {r[0]:json.loads(r[1]) for r in db.execute('SELECT a.task_id,a.payload FROM aspect_answers a WHERE a.revision=(SELECT max(b.revision) FROM aspect_answers b WHERE b.task_id=a.task_id)')}


def anchor_evidence(db,manifest):
    """Resolve actual saved receipts; inheritance never creates answer rows."""
    evidence=[];seen=set()
    for receipt in manifest.get('priorAnchors',[]):
        row=db.execute('SELECT payload,private_payload,role,study_id FROM aspect_tasks WHERE id=?',(receipt['taskId'],)).fetchone()
        answer=db.execute('SELECT payload FROM aspect_answers WHERE task_id=? AND revision=?',(receipt['taskId'],receipt['revision'])).fetchone()
        if not row or not answer or row[2]!='anchor' or row[3]!=receipt['studyId']:raise ValueError('Inherited anchor receipt is missing or belongs to another study')
        task=dict(role='anchor',public=json.loads(row[0]),private=json.loads(row[1]))
        evidence.append(dict(task=task,answer=json.loads(answer[0]),receipt=dict(receipt)))
        seen.add(receipt['taskId'])
    for task in manifest['tasks']:
        if task['role']!='anchor':continue
        tid=task['public']['id']
        if tid in seen:raise ValueError('Duplicate anchor evidence')
        seen.add(tid)
        row=db.execute('SELECT payload,revision FROM aspect_answers WHERE task_id=? ORDER BY revision DESC LIMIT 1',(tid,)).fetchone()
        evidence.append(dict(task=task,answer=json.loads(row[0]) if row else {},receipt=dict(studyId=manifest.get('id'),taskId=tid,revision=row[1] if row else None)))
    if len(seen)!=len(evidence):raise ValueError('Duplicate inherited anchor evidence')
    return evidence


def confirm_anchors(db,manifest,references):
    refs=dict(references);high=set()
    for item in anchor_evidence(db,manifest):
        t=item['task'];p=t['public'];answer=item['answer']
        if answer.get('rating',0)<4:raise ValueError('Developer anchors require suitable or very suitable ratings; neutral or negative feedback needs review before fitting')
        raw=t['private']['rawValue']
        if p['anchorLevel']=='absent' and raw>1e-9:raise ValueError('A positive mechanism cannot be confirmed as a zero anchor')
        if p['anchorLevel']=='high':
            if not np.isfinite(raw) or raw<=0:raise ValueError('High anchor must be positive')
            if p['axis'] in high:raise ValueError('Each axis needs one unambiguous high reference')
            high.add(p['axis'])
            refs[p['axis']]=raw
    if high!=set(AXES):raise ValueError('All eight axes need confirmed high references')
    return refs


def generate_followup(db,records,charts,spec,nominations):
    """Carry accepted developer receipts forward and retire nominated validation songs."""
    parent=db.execute('SELECT manifest,frozen,sealed FROM aspect_studies WHERE id=?',(nominations['parentStudyId'],)).fetchone()
    if not parent or parent[1] or parent[2]:raise ValueError('Follow-up requires an unfrozen developer study')
    original=json.loads(parent[0])
    if original.get('definitionVersion')!=VERSION:raise ValueError('Inherited anchors require the same measurement definition')
    touched=db.execute("SELECT COUNT(*) FROM aspect_answers a JOIN aspect_tasks t ON t.id=a.task_id WHERE t.study_id=? AND t.role IN ('validation','repeat')",(original['id'],)).fetchone()[0]
    if touched:raise ValueError('Validation has already been judged; it cannot be recycled into a developer follow-up')
    prior=[];high=set()
    for item in anchor_evidence(db,original):
        if not item['answer']:raise ValueError('Complete the original developer tasks first')
        if item['answer'].get('rating',0)>=4:
            prior.append(item['receipt'])
            if item['task']['public']['anchorLevel']=='high':high.add(item['task']['public']['axis'])
    missing=set(AXES)-high
    if set(nominations['axes'])!=missing:raise ValueError('Nominations must cover exactly the missing high-reference axes')
    by_id={c['id']:c for c in charts};songs=set(original['developerSongs']);selected=[]
    for axis in AXES:
        if axis not in missing:continue
        ids=nominations['axes'][axis]
        if not ids or any(cid not in by_id for cid in ids):raise ValueError('Unknown or empty nominated chart list')
        songs.update(by_id[cid]['song_id'] for cid in ids)
        chosen=dict(axis=axis,chartId=ids[0])
        if axis in nominations.get('clipOverrides',{}):chosen['clip']=nominations['clipOverrides'][axis]
        selected.append(chosen)
    follow_spec=copy.deepcopy(spec)
    follow_spec.update(studyId=nominations['studyId'],taskIdPrefix=nominations['taskIdPrefix'])
    follow_spec['tasks'].update(anchors=len(selected),development=0)
    manifest=generate(records,charts,follow_spec,selected_anchors=selected,developer_songs=songs)
    manifest.update(parentStudyId=original['id'],priorAnchors=prior,nominations=copy.deepcopy(nominations),validationPolicy='All nominated songs are developer-only, including their other difficulties; unseen validation pairs regenerated before any validation answer')
    return manifest
