"""Read-only P7A physical audit. Only this task's two directories may be written.
Run: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B research/p7a-solver-b-audit/audit.py
No solver, fitting, shared cache writer, or content hash is used.
"""
from pathlib import Path
import sys, os, json, gzip, csv, re, math, time, bisect, collections, importlib.util, resource
sys.dont_write_bytecode=True
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'runs/p7a-solver-b-audit'; HERE=Path(__file__).resolve().parent
READS={}; WRITES=[]
def boundary(event,args):
    if event!='open' or not isinstance(args[0],(str,bytes,os.PathLike)):return
    p=Path(os.fsdecode(args[0])).resolve();mode=args[1];flags=args[2]
    write=(isinstance(mode,str) and any(c in mode for c in 'wax+')) or (isinstance(flags,int) and flags & (os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC))
    if write:
        if not (p.is_relative_to(OUT) or p.is_relative_to(HERE)):raise PermissionError('P7A write boundary: '+str(p))
        WRITES.append(str(p.relative_to(ROOT)))
    elif (p.is_relative_to(ROOT) or p.suffix=='.aff') and not p.is_relative_to(OUT) and not p.is_relative_to(HERE) and p.is_file():
        st=p.stat();key=str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else str(p)
        READS.setdefault(key,[st.st_size,st.st_mtime_ns])
sys.addaudithook(boundary)
import numpy as np
spec=importlib.util.spec_from_file_location('p7a_frozen_motor',ROOT/'runs/p2-xray-joint/features.py')
f=importlib.util.module_from_spec(spec);spec.loader.exec_module(f)
PARAM=dict(rapidLowerMs=2,rapidUpperMs=130,packetMs=2,streamGapMs=120,streamMinNotes=4,
           releaseFloorMs=35,easyDistance=.75,easySpeedUnitsPerSecond=8,easyCrossDepth=.35,
           naturalSideDeadband=.05,peakSeconds=10,sliceSeconds=5,maximumNewBytes=100*1024**2)
SNAP=ROOT/'runs/a-deployment-728-parta-v2/inputs'
SLICES=['designant:future','testify:beyond','medusa:future','lamentrain:future','aethercrest:future','tasogare:eternal','bookmaker:beyond','gengaozo:future','gloryroad:future','breachoffaith:beyond','invertedworld:eternal','rekkaresonance:future','nullapophenia:future','magnolia:future','pentiment:beyond']
SPECIAL=list(dict.fromkeys(SLICES+['designant:beyond','abstrusedilemma:future','lamentrain:beyond','genocider:future','viciousheroism:beyond','alterego:eternal']))
def read(p):
    with gzip.open(p,'rt') if str(p).endswith('.gz') else open(p) as h:return json.load(h)
def write(name,x):
    p=OUT/name;p.parent.mkdir(parents=True,exist_ok=True)
    p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False))
def csvwrite(name,rows,fields=None):
    p=OUT/name;p.parent.mkdir(parents=True,exist_ok=True)
    fields=fields or list(dict.fromkeys(k for r in rows for k in r))
    with p.open('w',newline='') as h:
        w=csv.DictWriter(h,fieldnames=fields);w.writeheader();w.writerows(rows)
def guard():
    mem={s.split(':')[0]:int(s.split()[1])*1024 for s in Path('/proc/meminfo').read_text().splitlines() if s.startswith(('MemAvailable:','MemTotal:','SwapTotal:','SwapFree:'))}
    total=mem['MemTotal'];available=mem['MemAvailable']
    group=Path('/sys/fs/cgroup')/Path('/proc/self/cgroup').read_text().strip().split('::')[-1].lstrip('/')
    for p in [group,*group.parents]:
        if not str(p).startswith('/sys/fs/cgroup'):continue
        if (p/'memory.max').exists() and (p/'memory.max').read_text().strip()!='max':
            cap=int((p/'memory.max').read_text());total=min(total,cap)
            if (p/'memory.current').exists():available=min(available,cap-int((p/'memory.current').read_text()))
    assert available>=max(2*1024**3,total*.15),'WSL memory floor'
    assert not mem['SwapTotal'] or 1-mem['SwapFree']/mem['SwapTotal']<.9,'WSL swap floor'
    assert sum(p.stat().st_size for p in OUT.rglob('*') if p.is_file())<PARAM['maximumNewBytes'],'P7A output budget'
    return dict(effectiveMemoryBytes=total,availableBytes=available,peakRssKiB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)

def parse_aff(text):
    """Independent syntax scan retaining parser event ordinal, noinput and raw statement.
    Source's numerical judgment law is read from frozen source, not reimplemented.
    """
    body=re.sub(r'//[^\n]*','',text.split('\n-',1)[1] if '\n-' in text else text)
    pos=0;events=[];groups=0
    def space():
        nonlocal pos
        while pos<len(body) and body[pos].isspace():pos+=1
    def enclosed(a,b):
        nonlocal pos
        space();assert body[pos]==a,(pos,body[pos:pos+50]);pos+=1;start=pos;depth=1;quote=''
        while pos<len(body):
            c=body[pos];pos+=1
            if quote:
                if c=='\\':pos+=1
                elif c==quote:quote=''
            elif c in '\'"':quote=c
            elif c==a:depth+=1
            elif c==b:
                depth-=1
                if depth==0:return body[start:pos-1]
        raise ValueError('Unclosed AFF')
    def block(noinput=False,group=0):
        nonlocal pos,groups
        while True:
            space()
            if pos>=len(body):return
            if body[pos]=='}':pos+=1;space();assert body[pos]==';';pos+=1;return
            start=pos;kind='tap'
            if body[pos]!='(':
                m=re.match(r'[A-Za-z_][A-Za-z_0-9]*',body[pos:]);assert m,body[pos:pos+80]
                kind=m[0];pos+=len(kind)
            args=enclosed('(',')')
            if kind=='timinggroup':
                space();assert body[pos]=='{';pos+=1;groups+=1
                block(noinput or 'noinput' in re.split(r'[_ ,]',args),groups);continue
            space();children=''
            if body[pos]=='[':children=enclosed('[',']')
            space();assert body[pos]==';',body[pos:pos+60];pos+=1
            a=[q.strip() for q in args.split(',')]
            events.append(dict(index=len(events),kind=kind,args=a,children=children,noinput=noinput,group=group,raw=body[start:pos].strip()))
    block()
    def canonical_key(e):
        a=e['args'];k=e['kind'];note=k in ('tap','hold','arc')
        rank=0 if k=='timing' else 2 if note else 1
        try:t=float(a[0])
        except ValueError:t=-float('inf')
        numbers=[];text=''
        if note:
            end=float(a[1]) if k in ('hold','arc') else t
            lane=float(a[2] if k=='hold' else a[1]) if k in ('tap','hold') else 0.
            numbers=[0. if k=='tap' else 1. if k=='hold' else 2.,end-t,lane]
            numbers += [float(a[i]) if k=='arc' else 0. for i in (2,3,5,6,7)]
            if k=='arc':
                numbers += sorted(float(v)-t for v in re.findall(r'arctap\(\s*([-+.\d]+)\s*\)',e['children']))
                text=a[4]+'|'+a[9]+'|'+json.dumps(a[10:],separators=(',',':'))
        return (t,rank,numbers,text,e['group']) if note else (t,rank,[], '',0)
    events.sort(key=canonical_key)
    for i,e in enumerate(events):e['statement_index']=e['index'];e['index']=i
    return events

def raw_objects(events):
    out=[]
    def add(e,kind,t,end,x,y,score=1):out.append(dict(sourceIndex=e['index'],kind=kind,timeMs=float(t),endMs=float(end),point=[x,y],score=score,raw=e['raw']))
    for e in events:
        a=e['args'];k=e['kind']
        if not e['noinput'] and k in ('tap','hold'):
            t=float(a[0]);end=float(a[1]) if k=='hold' else t;lane=int(a[2] if k=='hold' else a[1])
            if k=='tap' or end>t:add(e,k,t,end,.5*lane-.75,0)
        if k=='arc' and not e['noinput']:
            t,end,x0,x1,y0,y1,col=map(float,[a[0],a[1],a[2],a[3],a[5],a[6],a[7]])
            if a[9]=='false' and col==3 and t==end:add(e,'sky',t,t,(x0+x1)/2,(1+4.5*y0)/8.5)
            else:
                for tt in sorted(map(float,re.findall(r'arctap\(\s*([-+.\d]+)\s*\)',e['children']))):add(e,'sky',tt,tt,float('nan'),float('nan'),0 if a[9]=='designant' else 1)
                if a[9]=='false' and end>t:add(e,'arc',t,end,x0,(1+4.5*y0)/8.5)
    return out

def event_peak(times,width=10_000_000,duration=None,domain_start=0):
    tt=np.sort(np.asarray(times,dtype=np.int64))
    if not len(tt):return dict(value=0.,start_ms=None,end_ms=None,count=0)
    # (end-width,end], with full window inside first-contact time domain.
    ends=np.unique(np.r_[domain_start+width,tt[tt>=domain_start+width]])
    if duration is not None:ends=ends[ends<=duration]
    if not len(ends):return dict(value=0.,start_ms=None,end_ms=None,count=0)
    counts=np.searchsorted(tt,ends,'right')-np.searchsorted(tt,ends-width,'right');i=int(np.argmax(counts))
    return dict(value=float(counts[i]/(width/1e6)),start_ms=float((ends[i]-width)/1000),end_ms=float(ends[i]/1000),count=int(counts[i]))
def phase0_curve(ats,end):
    edges=np.r_[np.arange(0,end,250000,dtype=np.int64),end];seconds=np.diff(edges)/1e6;mid=(edges[:-1]+edges[1:])/2
    rate=(np.searchsorted(ats,mid+250000,'right')-np.searchsorted(ats,mid-250000,'right'))/.5
    mass=np.r_[0,np.cumsum(rate*seconds)];span=np.r_[0,np.cumsum(seconds)]
    valid=np.flatnonzero(span[40:]-span[:-40]>=10-1e-8);j=int(valid[np.argmax((mass[40:]-mass[:-40])[valid])])
    return dict(value=float((mass[j+40]-mass[j])/10),start_ms=float(span[j]*1000),end_ms=float(span[j+40]*1000)),mid,seconds,rate

def occupation(cs,end):
    changes=collections.defaultdict(list)
    for c in cs:
        changes[c['start']].append((1,c['finger']));changes[c['end']].append((-1,c['finger']))
    prev=0;active=collections.Counter();spans=[];dur=collections.Counter();peak=0
    for t,rows in sorted(changes.items()):
        n=len(active)
        if t>prev:spans.append((prev,t,n));dur[n]+=(t-prev)/1e6
        for sign,finger in sorted(rows):
            active[finger]+=sign
            if active[finger]==0:del active[finger]
        peak=max(peak,len(active));prev=t
    if prev<end:spans.append((prev,end,0));dur[0]+=(end-prev)/1e6
    def area(t,cap=None):
        return sum(max(0,min(t,b)-a)/1e6*(min(n,cap) if cap else n) for a,b,n in spans if a<t)
    # piecewise-constant integral extrema occur at a boundary or boundary+10s.
    ee=np.unique([10_000_000,end]+[v+off for a,b,n in spans for v in (a,b) for off in (0,10_000_000) if 10_000_000<=v+off<=end])
    starts=np.array([a for a,b,n in spans],dtype=np.int64);stops=np.array([b for a,b,n in spans],dtype=np.int64);nums=np.array([n for a,b,n in spans])
    def integral(t,cap):
        values=np.minimum(nums,cap) if cap else nums;prefix=np.r_[0,np.cumsum((stops-starts)/1e6*values)];i=np.clip(np.searchsorted(stops,t,'right'),0,len(spans)-1)
        return prefix[i]+np.clip(t-starts[i],0,stops[i]-starts[i])/1e6*values[i]
    peaks={}
    for cap in (None,2):
        val=(integral(ee,cap)-integral(ee-10_000_000,cap))/10;i=int(np.argmax(val));peaks['raw' if cap is None else 'cap2']=dict(value=float(val[i]),start_ms=float((ee[i]-10_000_000)/1000),end_ms=float(ee[i]/1000))
    return dict(peak_fingers=peak,capped_peak_fingers=min(peak,2),seconds_by_fingers={str(n):float(v) for n,v in sorted(dur.items())},three_seconds=float(dur[3]),four_seconds=float(dur[4]),five_seconds=float(dur[5]),three_fraction=float(dur[3]/(end/1e6)),four_fraction=float(dur[4]/(end/1e6)),mean_fingers=area(end)/(end/1e6),mean_cap2=area(end,2)/(end/1e6),peak10s=peaks)

class Chart:
    def __init__(self,cid):
        self.cid=cid;folder=SNAP/cid.replace(':','--');self.p=read(folder/'execution.json.gz');self.s=read(folder/'source.json.gz')
        self.ob={o['id']:o for o in self.s['objects']};self.d=f.canonical(self.p,{k:v['kind'] for k,v in self.ob.items()})
        d=self.d;self.origin=d['originMs'];self.end=max(c['end'] for c in d['contacts']);self.by=d['by'];self.acts=d['actions'];self.ats=np.array([t for finger,t in self.acts]);self.arc=f.arc_intervals(d)
        self.byfinger=collections.defaultdict(list);self.hitby=collections.defaultdict(list);self.consumed=collections.defaultdict(list)
        for c in d['contacts']:self.byfinger[c['finger']].append(c)
        for cc in self.byfinger.values():cc.sort(key=lambda c:c['start'])
        self.starts={k:[c['start'] for c in v] for k,v in self.byfinger.items()}
        for h in self.p['report']['judgmentHits']:self.hitby[h['contact']].append(h)
        for h in self.p['report']['timelineAudit']['physicalInputConsumptions']:self.consumed[(self.by[h['contact']]['finger'],self.t(h['timeMs']))].append(h)
        self.action_contact={}
        for c in d['contacts']:self.action_contact[(c['finger'],c['start'])]=c
        for h in d['consumed']:self.action_contact[(self.by[h['contact']]['finger'],h['time'])]=self.by[h['contact']]
        self.clicks={hand:np.array(sorted(t for finger,t in self.consumed if finger[0]==hand)) for hand in ('L','R')}
        self.cool=[];active_cool={}
        for e in self.p['report']['timelineAudit']['dye']:
            t=self.t(e['timeMs']);color=e['color'];kind=e['kind']
            if kind=='cooldown-start':
                active_cool[color]=len(self.cool);self.cool.append(dict(start=t,end=t+1_000_000,contact=e['contact'],color=color))
            elif kind=='group-cooldown-clear' and color in active_cool:self.cool[active_cool.pop(color)]['end']=t
    def t(self,ms):return round((ms-self.origin)*1000)
    def info(self,finger,t):
        c=self.action_contact[(finger,t)];ledger=self.consumed.get((finger,t),[])
        if ledger:kinds=sorted(set(self.ob[h['source']]['kind'] for h in ledger));sources=[h['source'] for h in ledger]
        else:kinds=sorted({self.ob[h['source']]['kind'] for h in self.hitby[c['id']]});sources=sorted({h['source'] for h in self.hitby[c['id']]})
        return c,'+'.join(kinds) or 'unconsumed',sources,bool(ledger)
    def other(self,finger,t,target):
        hand='R' if finger[0]=='L' else 'L';fid=hand+'.index';cc=self.byfinger.get(fid,[]);j=bisect.bisect_right(self.starts.get(fid,[]),t)-1
        current=cc[j] if j>=0 else None;active=current is not None and current['start']<=t<current['end']
        locks=[]
        if active:
            if any(a<=t<b for a,b in self.arc.get(current['id'],[])):locks.append('Arc-owned')
            for h in self.hitby[current['id']]:
                o=self.ob[h['source']]
                if o['kind']=='hold' and self.t(o['timeMs'])<=t<self.t(o['endMs']):locks.append('Hold-contact');break
            if not locks:locks.append('contact-present')
            xy=f.point(current,t);release=0.
        elif current is not None:xy=f.point(current,current['end']);release=(t-current['end'])/1000
        else:xy=np.array([.25 if hand=='L' else .75,0.]);release=None
        distance=float(np.linalg.norm(target-xy));depth=max(0.,float(target[0]-.5) if hand=='L' else float(.5-target[0]))
        speed=distance/max(.001,release/1000) if release is not None else 0.
        cooling=[q['color'] for q in self.cool if self.by[q['contact']]['hand']==hand and q['start']<=t<q['end']]
        # Color cooldown is global per color, not a refractory period of a finger.
        # Report it, but do not block a free hand's tap on that basis alone.
        released=release is None or release>=PARAM['releaseFloorMs']
        reachable=distance<=PARAM['easyDistance'] and speed<=PARAM['easySpeedUnitsPerSecond'] and depth<=PARAM['easyCrossDepth']
        otherclick=self.clicks[hand];nxt=int(np.searchsorted(otherclick,t,'left'));future=float((otherclick[nxt]-t)/1000) if nxt<len(otherclick) else None
        state=','.join(locks) if active else 'free'
        if not active and release is not None and not released:state='just-released'
        return dict(other_hand=hand,other_hand_state=state,other_contact=current['id'] if current else None,other_x=float(xy[0]),other_y=float(xy[1]),other_release_ms=release,other_target_distance=distance,other_required_speed=speed,other_cross_depth=depth,other_color_cooldown=cooling,other_next_click_ms=future,other_position_observed=current is not None,easy_available=not active and released and reachable)
    def actions(self):
        rows=[];last={};prev=None
        for finger,t in self.acts:
            c,kind,sources,click=self.info(finger,t);xy=f.point(c,t);other=self.other(finger,t,xy)
            rows.append(dict(t_us=int(t),t_ms=t/1000,source_clock_ms=t/1000+self.origin,aff_ms=t/1000+self.origin+self.s['timeOriginMs'],dt_prev_ms=(t-prev)/1000 if prev is not None else None,event_type=kind,x=float(xy[0]),y=float(xy[1]),assigned_hand=finger[0],finger_id=finger,same_finger_ioi_ms=(t-last[finger])/1000 if finger in last else None,is_alternating=(finger[0]!=rows[-1]['assigned_hand'] if prev is not None and t-prev>2000 else None),is_discrete_click=click,contact=c['id'],source_ids=';'.join(sources),**other))
            last[finger]=t;prev=t
        packets=[]
        for r in rows:
            if not packets or r['t_us']-packets[-1][0]['t_us']>2000:packets.append([r])
            else:packets[-1].append(r)
        previous_packet=None
        for packet in packets:
            for r in packet:
                r['is_alternating']=(r['assigned_hand']!=previous_packet[0]['assigned_hand']) if len(packet)==1 and previous_packet is not None and len(previous_packet)==1 else None
                r['actual_packet_size']=len(packet)
            previous_packet=packet
        return rows
    def rapid(self,rows):
        last={};rapid=[]
        for r in rows:
            finger=r['finger_id'];t=r['t_us'];a=last.get(finger);last[finger]=t
            if a is None or not 2000<t-a<130000:continue
            clicks=self.clicks[r['other_hand']];between=int(np.searchsorted(clicks,t-2000,'left')-np.searchsorted(clicks,a+2000,'right'))
            exact=int(np.searchsorted(clicks,t,'left')-np.searchsorted(clicks,a,'right'))
            label='alternating_fast_stream' if between>0 else 'suspicious_false_jack' if r['easy_available'] else 'forced_same_finger_proxy'
            reason='intervening-opposite-discrete-click' if between else 'free-and-reachable' if r['easy_available'] else r['other_hand_state'] if r['other_hand_state']!='free' else 'distance-speed-or-cross-reach'
            rr=dict(id=self.cid,previous_t_ms=a/1000,burst_excess=130000/(t-a)-1,classification=label,reason=reason,opposite_clicks_between=between,opposite_clicks_exact=exact,**r)
            for distance,release,speed in [(.5,50,6),(.75,35,8),(1.,25,10)]:
                easy=r['other_hand_state'] in ('free','just-released') and (r['other_release_ms'] is None or r['other_release_ms']>=release) and r['other_target_distance']<=distance and r['other_required_speed']<=speed and r['other_cross_depth']<=PARAM['easyCrossDepth']
                rr['suspicious_'+str(distance)]=bool(not between and easy)
            rapid.append(rr)
        return rapid
    def streams(self,rows):
        # Source nominal packets prevent +/-25ms execution offsets splitting chords.
        discrete=sorted([o for o in self.s['objects'] if o['kind'] in ('tap','sky')],key=lambda o:o['timeMs'])
        packets=[]
        for o in discrete:
            if not packets or o['timeMs']-packets[-1][0]['timeMs']>2:packets.append([o])
            else:packets[-1].append(o)
        hit={h['source']:h for h in self.p['report']['timelineAudit']['physicalInputConsumptions']};ar={(r['finger_id'],r['t_us']):r for r in rows}
        runs=[];run=[]
        def finish():
            nonlocal run
            if len(run)>=4:runs.append(run)
            run=[]
        for packet in packets:
            if len(packet)!=1:finish();continue
            o=packet[0]
            if o['id'] not in hit:finish();continue
            h=hit[o['id']];fid=self.by[h['contact']]['finger'];t=self.t(h['timeMs']);r=ar[(fid,t)]
            if run and o['timeMs']-run[-1][0]['timeMs']>120:finish()
            run.append((o,r))
        finish();segments=[];repeated=0;same_events=0;alternations=0;transitions=0;unlocked=0;unnatural=0;eligible_events=0
        for index,run in enumerate(runs):
            rr=[r for o,r in run];ff=[r['finger_id'] for r in rr];hh=[q[0] for q in ff];alt=sum(a!=b for a,b in zip(hh,hh[1:]));alternations+=alt;transitions+=len(run)-1;eligible_events+=len(run)
            count=0;triples=0
            for finger,group in __import__('itertools').groupby(ff):
                length=len(list(group))
                if length>=3:count+=1;triples+=length
            repeated+=count;same_events+=triples;local_bad=local_unlocked=0
            for o,r in run:
                t=r['t_us'];locked=False
                for hand in ('L','R'):
                    fid=hand+'.index';cc=self.byfinger.get(fid,[]);j=bisect.bisect_right(self.starts.get(fid,[]),t)-1
                    if j<0:continue
                    c=cc[j]
                    if not c['start']<=t<c['end']:continue
                    if any(a<=t<b for a,b in self.arc.get(c['id'],[])):locked=True
                    if any(self.ob[h['source']]['kind']=='hold' and self.t(self.ob[h['source']]['timeMs'])<=t<self.t(self.ob[h['source']]['endMs']) for h in self.hitby[c['id']]):locked=True
                if not locked:
                    unlocked+=1;local_unlocked+=1
                    x=o['point'][0];bad=(r['assigned_hand']=='R' and x<.45) or (r['assigned_hand']=='L' and x>.55)
                    unnatural+=bad;local_bad+=bad
            segments.append(dict(id=self.cid,segment=index,start_ms=rr[0]['t_ms'],end_ms=rr[-1]['t_ms'],notes=len(run),transitions=len(run)-1,alternations=alt,alternation_rate=alt/(len(run)-1),same_finger_runs_ge3=count,events_in_runs_ge3=triples,unlocked_notes=local_unlocked,unnatural_side_notes=local_bad,source_ids=';'.join(o['id'] for o,r in run),fingers=';'.join(ff)))
        return dict(stream_segments=len(runs),stream_notes=eligible_events,stream_transitions=transitions,stream_alternations=alternations,alternation_rate=alternations/transitions if transitions else None,same_finger_runs_ge3=repeated,same_finger_run_event_fraction=same_events/eligible_events if eligible_events else None,unlocked_stream_notes=unlocked,unnatural_side_notes=unnatural,unnatural_side_fraction=unnatural/unlocked if unlocked else None),segments
    def rates(self):
        events=parse_aff((SNAP/self.cid.replace(':','--')/'chart.aff').read_text());raw=raw_objects(events)
        ob=[o for o in self.s['objects'] if not o['auxiliary']]
        assert len(raw)==len(ob),(self.cid,len(raw),len(ob))
        for a,b in zip(raw,ob):
            assert a['sourceIndex']==b['sourceIndex'] and a['kind']==b['kind'] and abs(a['timeMs']-b['timeMs']-self.s['timeOriginMs'])<1e-6,(self.cid,a,b)
        kinds=collections.Counter(o['kind'] for o in raw);judgments=self.s['judgments'];counts=collections.Counter(self.ob[j['source']]['kind'] for j in judgments)
        weighted=sum(self.ob[j['source']]['scorePerJudgment'] for j in judgments);assert abs(weighted-self.s['scoreCount'])<1e-7
        effective={h['contact'] for h in self.d['hits']}|{h['contact'] for h in self.d['consumed']}
        before=[(self.by[c]['finger'],self.by[c]['start']) for c in effective]+[(self.by[h['contact']]['finger'],h['time']) for h in self.d['consumed']]
        ph,mid,sec,rate=phase0_curve(self.ats,self.end)
        raw_begin=min(0,min(self.t(o['timeMs']) for o in ob))
        raw_end=max(self.end,max(self.t(o['endMs']) for o in ob))
        data=dict(raw_starts=len(raw),raw_kind_counts=dict(kinds),score_note_count=weighted,judgment_count=len(judgments),judgment_kind_counts=dict(counts),raw_aff_statements=len(events),raw_noinput_statements=sum(e['noinput'] for e in events),raw_vs_source_exact=True,
                  contacts=len(self.d['contacts']),path_knots=sum(len(c['path']) for c in self.p['contacts']),consumed_discrete=len(self.d['consumed']),effective_contacts=len(effective),event_union_before_dedup=len(before),effective_actual_downs=len(self.acts),dedup_removed=len(before)-len(self.acts),continuous_judgments=sum(counts[k] for k in ('arc','hold')),
                  raw_domain_start_ms=raw_begin/1000,raw_domain_end_ms=raw_end/1000,
                  phase0_peak10s=ph,peak10s_actual=event_peak(self.ats,duration=self.end),peak10s_before_dedup=event_peak([t for _,t in before],duration=self.end),peak10s_raw_starts=event_peak([self.t(o['timeMs']) for o in ob],duration=raw_end,domain_start=raw_begin),peak10s_discrete=event_peak([self.t(o['timeMs']) for o in ob if o['kind'] in ('tap','sky')],duration=raw_end,domain_start=raw_begin),peak10s_judgments=event_peak([self.t(j['timeMs']) for j in judgments],duration=raw_end,domain_start=raw_begin),occupation=occupation(self.d['contacts'],self.end))
        data['peak10s_actual_div2']=data['peak10s_actual']['value']/2
        for name,pk in [('phase0_window',ph),('raw_peak_window',data['peak10s_raw_starts']),('actual_peak_window',data['peak10s_actual'])]:
            a,b=pk['start_ms']*1000,pk['end_ms']*1000
            kk=collections.Counter(o['kind'] for o in ob if a<self.t(o['timeMs'])<=b)
            jj=collections.Counter(self.ob[j['source']]['kind'] for j in judgments if a<self.t(j['timeMs'])<=b)
            data[name]=dict(start_ms=a/1000,end_ms=b/1000,raw_starts_by_kind=dict(kk),judgments_by_kind=dict(jj),actual_downs=int(np.sum((self.ats>a)&(self.ats<=b))),discrete_consumptions=sum(a<t<=b for _,t in self.consumed))
        return data,events


def main():
    OUT.mkdir(exist_ok=True);write('process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),started=time.time(),command=sys.argv,parameters=PARAM,resources=guard()))
    contract=read(ROOT/'runs/a-development-20261126-r13/contract.json')['rows'];ids=read(ROOT/'runs/p5-pruned-candidate/protocol.json')['ids'];assert [q['id'] for q in contract]==ids and len(ids)==610
    ref={r['id']:r for r in read(ROOT/'runs/parta-v4-studies/structure/reference-inputs/inputs.json')['rows']}
    only=int(sys.argv[1]) if len(sys.argv)>1 else 610
    allrapid=[];charts=[];allsegments=[];slices=[];details={};allrates=[]
    phases={p.stem:read(p) for p in (ROOT/'runs/p6-systematic/phase0').glob('*.json')}
    p5=read(ROOT/'runs/p5-pruned-candidate/unregularized.json');b2=read(ROOT/'runs/p6-systematic/B2-rate.json');groups=['burst','endurance','aim','density','arc','coordination','rhythm','visual','tech','bonus']
    # Read group names from the actual study, without importing any fit runner.
    text=(ROOT/'research/ten-domain-rebuild/rebuild.py').read_text();m=re.search(r'GROUPS\s*=\s*\[([^\]]+)\]',text)
    if m:groups=re.findall(r"['\"]([^'\"]+)['\"]",m[1])
    # Explicit canonical ordering in research's report module is verified below.
    for index,cid in enumerate(ids[:only]):
        if index%20==0:guard()
        c=Chart(cid);actions=c.actions();rapid=c.rapid(actions);stream,segments=c.streams(actions);rates,raw=c.rates();ct=collections.Counter(q['classification'] for q in rapid)
        row=dict(id=cid,title=ref[cid]['title'],origin_ms=c.origin,source_time_origin_ms=c.s['timeOriginMs'],duration_seconds=c.end/1e6,rapid_count=len(rapid),alternating_fast_stream=ct['alternating_fast_stream'],forced_same_finger_proxy=ct['forced_same_finger_proxy'],suspicious_false_jack=ct['suspicious_false_jack'],rapid_discrete_click_count=sum(r['is_discrete_click'] for r in rapid),suspicious_discrete_click_count=sum(r['classification']=='suspicious_false_jack' and r['is_discrete_click'] for r in rapid),rapid_excess_sum=sum(r['burst_excess'] for r in rapid),suspicious_excess_sum=sum(r['burst_excess'] for r in rapid if r['classification']=='suspicious_false_jack'),strict_packet_classification_disagreements=sum(bool(r['opposite_clicks_exact'])!=bool(r['opposite_clicks_between']) for r in rapid),**stream)
        for label in ('alternating_fast_stream','forced_same_finger_proxy','suspicious_false_jack'):row[label+'_fraction']=row[label]/len(rapid) if rapid else None
        for distance in (.5,.75,1.):row['suspicious_sensitivity_'+str(distance)]=sum(r['suspicious_'+str(distance)] for r in rapid)
        for k in ('raw_starts','score_note_count','judgment_count','contacts','path_knots','consumed_discrete','effective_contacts','event_union_before_dedup','effective_actual_downs','dedup_removed','continuous_judgments'):row[k]=rates[k]
        for name in ('phase0_peak10s','peak10s_actual','peak10s_before_dedup','peak10s_raw_starts','peak10s_discrete','peak10s_judgments'):row[name]=rates[name]['value']
        for k in ('peak_fingers','capped_peak_fingers','three_seconds','four_seconds','five_seconds','three_fraction','four_fraction','mean_fingers','mean_cap2'):row[k]=rates['occupation'][k]
        row['peak10s_mean_fingers']=rates['occupation']['peak10s']['raw']['value'];row['peak10s_mean_cap2']=rates['occupation']['peak10s']['cap2']['value']
        row['phase0_rapid_count_match']=None;row['phase0_peak_match']=None
        if cid.replace(':','--') in phases:
            old=phases[cid.replace(':','--')];assert old['rapidCount']==len(rapid),(cid,old['rapidCount'],len(rapid));assert abs(old['peaks']['10']['actionDensity']['value']-rates['phase0_peak10s']['value'])<1e-7,(cid,old['peaks']['10'],rates['phase0_peak10s'])
            row['phase0_rapid_count_match']=True;row['phase0_peak_match']=True
        rates.update(id=cid,title=row['title'],rapid_counts=dict(ct),stream=stream)
        allrates.append(rates)
        if cid in SPECIAL:
            details[cid]=rates
            write('charts/'+cid.replace(':','--')+'.json',dict(summary=row,rates=rates,rapid_events=rapid,streams=segments))
        if cid in SLICES:
            # Maximum suspicious count first; otherwise maximum actual action count over 5s.
            sus=np.array([r['t_us'] for r in rapid if r['classification']=='suspicious_false_jack'])
            pk=event_peak(sus if len(sus) else c.ats,width=5_000_000,duration=c.end);a=pk['start_ms'];b=pk['end_ms']
            excerpt=[{k:v for k,v in r.items() if k!='t_us'} for r in actions if a<r['t_ms']<=b]
            csvwrite('slices/'+cid.replace(':','--')+'.csv',excerpt)
            write('slices/'+cid.replace(':','--')+'.json',dict(id=cid,selection='max-suspicious-5s' if len(sus) else 'max-actual-downs-5s',start_ms=a,end_ms=b,origin_ms=c.origin,source_time_origin_ms=c.s['timeOriginMs'],rows=excerpt))
            slices.append(dict(id=cid,start_ms=a,end_ms=b,events=len(excerpt),selection='suspicious' if len(sus) else 'pressure'))
        if cid=='designant:future':
            center=134681.25;excerpt=[r for r in actions if center-2000<=r['t_ms']<=center+2000]
            source_ids={o['id'] for o in c.s['objects'] if c.t(o['timeMs'])/1000<=center+2000 and c.t(o['endMs'])/1000>=center-2000}
            source_rows=[]
            rawby={e['index']:e for e in raw}
            for o in c.s['objects']:
                if o['id'] in source_ids:
                    source_rows.append(dict(source=o['id'],kind=o['kind'],aff_ms=o['timeMs']+c.s['timeOriginMs'],t_ms=c.t(o['timeMs'])/1000,end_ms=c.t(o['endMs'])/1000,point=o['point'],sourceIndex=o['sourceIndex'],raw_aff=rawby[o['sourceIndex']]['raw'],contacts=';'.join(sorted({h['contact'] for h in c.p['report']['judgmentHits'] if h['source']==o['id']}))))
            csvwrite('designant_57ms_actions_pm2s.csv',excerpt);csvwrite('designant_57ms_raw_pm2s.csv',source_rows)
            write('designant_57ms_pm2s.json',dict(center_ms=center,origin_ms=c.origin,source_time_origin_ms=c.s['timeOriginMs'],raw_source_events=source_rows,actions=excerpt,rapid_events=[r for r in rapid if abs(r['t_ms']-center)<=2000]))
        charts.append(row);allrapid.extend(rapid);allsegments.extend(segments)
        if (index+1)%20==0 or index==0:print('P7A',index+1,cid,'rapid',len(allrapid),'rssKiB',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,flush=True)
    csvwrite('chart_summary.csv',charts);csvwrite('rapid_events.csv',allrapid);csvwrite('stream_segments.csv',allsegments);csvwrite('slice_index.csv',slices)
    top20=sorted(charts,key=lambda q:(-q['suspicious_false_jack'],q['id']))[:20]
    top25=sorted([q for q in charts if q['stream_transitions']>0],key=lambda q:(q['alternation_rate'],-q['stream_transitions']))[:25]
    stable25=sorted([q for q in charts if q['stream_transitions']>=30],key=lambda q:(q['alternation_rate'],-q['stream_transitions']))[:25]
    csvwrite('false_jack_top20.csv',top20);csvwrite('alternation_lowest_top25.csv',top25);csvwrite('alternation_lowest_support30_top25.csv',stable25)
    csvwrite('special_charts.csv',[q for q in charts if q['id'] in SPECIAL]);write('special_rate_reconciliation.json',details)
    write('all_rate_reconciliation.json',allrates);write('chart_summary.json',charts)
    write('audit_summary.json',dict(parameters=PARAM,chart_count=len(charts),rapid_count=len(allrapid),classification=dict(collections.Counter(r['classification'] for r in allrapid)),stream_notes=sum(q['stream_notes'] for q in charts),stream_transitions=sum(q['stream_transitions'] for q in charts),stream_alternations=sum(q['stream_alternations'] for q in charts),no_stream_charts=sum(q['stream_transitions']==0 for q in charts),raw_aff_source_reconciliation_charts=len(charts),phase0_matches=sum(q['phase0_peak_match'] is True for q in charts),false_jack_top20=[q['id'] for q in top20],alternation_lowest_top25=[q['id'] for q in top25],slice_count=len(slices),resources=guard(),groups_candidate=groups))
    write('read_write_audit.json',dict(opened_existing_metadata=READS,written_paths=sorted(set(WRITES)),guard='Python audit hook rejects write opens outside P7A directories; no model/solver runner imports. Shell tool writes are separately constrained to P7A.',completed=time.time()))
    print('COMPLETE',len(charts),'charts',len(allrapid),'rapid',len(slices),'slices',flush=True)
if __name__=='__main__':main()
