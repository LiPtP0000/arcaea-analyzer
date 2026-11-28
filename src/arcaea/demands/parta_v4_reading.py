"""Isolated AFF-only reading constructs; no execution data or labels enter measurement.

Physical 2-second windows, sampled author paths, duration-tail aggregation.
Projected path interactions are AFF geometry proxies, not official rendering.
"""
import copy
import itertools
import math
import numpy as np
from arcaea.demands.independent import _arc_points,apply_aff_reading,musical_rhythm,tail

DEDASH=[dict(gap=g,distance=d) for g,d in itertools.product((100,200,350),(.12,.18,.30))]+[dict(gap=g,speed=v) for g,v in itertools.product((100,200,350),(2,4,8))]
DECOY=[dict(margin=m,window=w,distance=d,sameSide=s) for m,w,d,s in itertools.product((0.,.1),(1000,2000),(.15,.30),(False,True))]

def dedash_name(p):return 'g'+str(p['gap'])+('_d'+str(p['distance']) if 'distance' in p else '_v'+str(p['speed']))
def decoy_name(p):return f"m{p['margin']}_w{p['window']}_d{p['distance']}_s{int(p['sameSide'])}"
def playable(source):return [o for o in source['objects'] if o['kind']=='arc' and not o.get('auxiliary',False) and not o.get('noinput',False)]
def point(o,last=False):
 g=o['geometry'];return np.array([g['x1' if last else 'x0'],(1+4.5*g['y1' if last else 'y0'])/8.5])
def rate(times,ends,weights=None):
 order=np.argsort(times);ts=np.asarray(times)[order];w=np.ones(len(ts)) if weights is None else np.asarray(weights)[order]
 prefix=np.r_[0,np.cumsum(w)];return (prefix[np.searchsorted(ts,ends,side='left')]-prefix[np.searchsorted(ts,ends-2000,side='left')])/2

def dropped_heads(source,p):
 arcs=sorted(playable(source),key=lambda o:(o['timeMs'],o['endMs']));incoming={c['to'] for c in source.get('connections',[])};dropped=[]
 for i,o in enumerate(arcs):
  if o['id'] in incoming:continue
  prior=[a for a in arcs[:i] if a['geometry']['color']==o['geometry']['color'] and 0<=o['timeMs']-a['endMs']<=p['gap']]
  if not prior:continue
  # The most recent end, independent of B and song identity.
  end=max(a['endMs'] for a in prior);prior=[a for a in prior if a['endMs']==end]
  distance=min(float(np.linalg.norm(point(o)-point(a,True))) for a in prior);gap=o['timeMs']-end
  limit=p.get('distance',p.get('speed',0)*gap/1000)
  if distance<=limit+1e-10:dropped.append(o['id'])
 return dropped

def decoys(source,p):
 arcs=playable(source);guides=arcs+[o for o in source['objects'] if o['kind']=='trace' and 'geometry' in o];incoming={c['to'] for c in source.get('connections',[])};events=[]
 for o in arcs:
  if o['id'] in incoming:continue
  if (point(o)[0]-.5)*(point(o,True)[0]-.5)<0:continue # a continuous centre sweep is not a decoy
  x=point(o)[0];color=o['geometry']['color'];wrong=x-.5 if color==0 else .5-x if color==1 else -1
  if wrong<=p['margin']:continue
  guided=False
  for a in guides:
   if a['id']==o['id'] or a['geometry']['color']!=color:continue
   if not 0<=o['timeMs']-a['endMs']<=p['window']:continue
   ep=point(a,True)
   if np.linalg.norm(ep-point(o))>p['distance']+1e-10:continue
   if p['sameSide'] and ((ep[0]-.5)*(x-.5)<0):continue
   guided=True;break
  if not guided:events.append((o['timeMs'],wrong))
 return events

def readability(source,ends):
 """Temporal visibility plus sampled x/y path intersections/near overlaps.

 Four subdivisions per author segment; simultaneous on-screen approximation
 uses a fixed 2 s visibility window. Notes may obscure arc heads only when
 their projected x/y and nominal arrival are close. No centreline term.
 """
 arcs=sorted(playable(source),key=lambda o:o['timeMs']);paths=[_arc_points(o,np.linspace(o['timeMs'],o['endMs'],5)) for o in arcs]
 crossing=[];overlap=[];turns=[];hidden=[]
 for i,(o,path) in enumerate(zip(arcs,paths)):
  vectors=np.diff(path,axis=0)
  for u,v in zip(vectors[:-1],vectors[1:]):
   norm=np.linalg.norm(u)*np.linalg.norm(v)
   if norm>1e-12:
    angle=math.acos(float(np.clip(u@v/norm,-1,1)))
    if angle>math.pi/6:turns.append((o['timeMs'],angle/math.pi))
  # Explicit changes at touching or fragmented same-colour author joins.
  prior=[j for j in range(i) if arcs[j]['geometry']['color']==o['geometry']['color'] and 0<=o['timeMs']-arcs[j]['endMs']<=200 and np.linalg.norm(paths[j][-1]-path[0])<=.18]
  if prior:
   j=max(prior,key=lambda j:arcs[j]['endMs']);u=paths[j][-1]-paths[j][-2];v=path[1]-path[0];norm=np.linalg.norm(u)*np.linalg.norm(v)
   if norm>1e-12:
    angle=math.acos(float(np.clip(u@v/norm,-1,1)))
    if angle>math.pi/6:turns.append((o['timeMs'],angle/math.pi))
  for j in range(i):
   other=arcs[j]
   if other['endMs']<o['timeMs']-2000:continue
   q=paths[j]
   if (path.max(0)+.06<q.min(0)).any() or (q.max(0)+.06<path.min(0)).any():continue
   near=float(np.linalg.norm(path[:,None]-q[None,:],axis=2).min())<.06
   intersect=False
   for a,b in zip(path[:-1],path[1:]):
    for c,d in zip(q[:-1],q[1:]):
     def cross(u,v):return float(u[0]*v[1]-u[1]*v[0])
     denom=cross(b-a,d-c)
     if abs(denom)>1e-12:
      u=cross(c-a,d-c)/denom;v=cross(c-a,b-a)/denom
      if -1e-10<=u<=1+1e-10 and -1e-10<=v<=1+1e-10:intersect=True
   t=o['timeMs']
   if intersect and o['geometry']['color']!=other['geometry']['color']:crossing.append(t)
   if near or intersect:overlap.append(t);hidden.append(t)
 # Note/arc-head occlusion proxy; lone arc with no other objects stays zero.
 notes=[o for o in source['objects'] if o['kind'] in ('tap','sky') and not o.get('auxiliary',False)]
 for o,path in zip(arcs,paths):
  if any(abs(n['timeMs']-o['timeMs'])<=500 and np.linalg.norm(np.asarray(n['point'])-path[0])<.08 for n in notes):hidden.append(o['timeMs'])
 return dict(arc_crossing=rate(crossing,ends),arc_overlap=rate(overlap,ends),arc_turn=rate([t for t,w in turns],ends,[w for t,w in turns]),arc_hidden=rate(hidden,ends))

def musical_unique(onsets,anchors,ends):
 """Canonical musical_rhythm algebra, computing each onset token once.

 Canonical repeats the same median/snap calculation for each visible frame.
 Only this repeated work is cached; 33-event contexts and all losses match.
 """
 from collections import Counter,defaultdict
 times=[]
 for t in sorted(onsets):
  if not times or t-times[-1]>2:times.append(t)
 if len(times)<3:return np.zeros(len(ends))
 times=np.asarray(times,float);a=np.asarray([[v['time'],v['bpm'],v['beat']] for v in anchors],float)
 indices=np.maximum(0,np.searchsorted(a[:,0],times,side='right')-1)
 beats=a[indices,2]+(times-a[indices,0])*a[indices,1]/60000;gaps=np.diff(times);bgaps=np.diff(beats)
 encoded=[]
 for j in range(1,len(times)):
  gap=gaps[j-1];b=bgaps[j-1];cut=gap>max(1000.,4*np.median(gaps[max(0,j-32):j]))
  if gap<=10 or b<=0:encoded.append((cut,None,None));continue
  snap=math.floor(b*48+.5)/48
  if snap>0 and abs(b-snap)<=b*2/gap+1e-9:b=snap
  lg=math.log2(b);encoded.append((cut,math.floor(lg*12+.5),min(1.,max(0.,abs(lg-math.floor(lg+.5))-2/gap/math.log(2))/.4)))
 memo={};result=[]
 for hi in np.searchsorted(times,ends,side='left'):
  tokens=[];metrical=[]
  for cut,token,value in encoded[max(0,hi-34):max(0,hi-1)]:
   if cut:tokens.clear();metrical.clear();continue
   if token is not None:tokens.append(token);metrical.append(value)
  if len(tokens)<2:result.append(0.);continue
  key=(tuple(tokens),tuple(metrical))
  if key not in memo:
   all_counts=Counter(tokens);dictionaries=[defaultdict(Counter) for _ in range(9)]
   for i,token in enumerate(tokens):
    for order in range(1,min(8,i)+1):dictionaries[order][tuple(tokens[i-order:i])][token]+=1
   uncertainty=[]
   for i in range(1,len(tokens)):
    counts=all_counts
    for order in range(1,min(8,i)+1):
     following=dictionaries[order][tuple(tokens[i-order:i])]
     if sum(following.values())>=4:counts=following
    n=sum(counts.values());uncertainty.append(sum(-v/n*math.log2(v/n) for v in counts.values()))
   memo[key]=min(1.,len(tokens)/16)*float(np.mean(uncertainty))+float(np.mean(metrical))
  result.append(memo[key])
 return np.asarray(result)

def measure(source,record,spec,reading_facts,rhythm_facts,text=None):
 if text is not None:source=aff_context(source,text,reading_facts['reading']['visual']['baseBpm'])
 origin=source.get('timeOriginMs',0);ends=np.array([e['endMs']-origin for e in record['evidence']]);seconds=np.array([(e['endMs']-e['startMs'])/1000 for e in record['evidence']]);curves={};dropped={}
 # Exact native reading reconstruction with only color-side rows removed.
 clean=copy.deepcopy(reading_facts);clean['reading']['colorSideRows']=[];core=copy.deepcopy(record);core.setdefault('presentation',{});apply_aff_reading(core,clean,spec)
 curves['reading_core']=np.array([e['values']['reading'] for e in core['evidence']])
 incoming={v['to'] for v in source.get('connections',[])};onsets=[o for o in source['objects'] if not o.get('auxiliary',False) and (o['kind'] in ('tap','sky','hold') or o['kind']=='arc' and o['id'] not in incoming)]
 cache={};rhythm_anchors,_=rhythm_unit(source,rhythm_facts['rhythm']['pattern']['tempo']['anchors'])
 curves['rhythm_control']=musical_unique([o['timeMs'] for o in onsets],rhythm_anchors,ends)
 for p in DEDASH:
  name=dedash_name(p);drop=set(dropped_heads(source,p));dropped[name]=sorted(drop);times=sorted(o['timeMs'] for o in onsets if o['id'] not in drop)
  key=tuple(sorted(drop))
  if key not in cache:cache[key]=(rate(times,ends),musical_unique(times,rhythm_anchors,ends))
  curves['density_dedash_'+name],curves['rhythm_dedash_'+name]=cache[key]
 for p in DECOY:
  events=decoys(source,p);curves['decoy_'+decoy_name(p)]=rate([t for t,w in events],ends)
 curves.update(readability(source,ends));curves.update(projected_readability(source,reading_facts,ends));curves['arc_hidden_clearlead']=native_arc_visibility(reading_facts,ends)
 # Fixed once: each event/s contributes 1 dimensionless recognition unit.
 curves['reading_v4']=curves['reading_core']+curves['decoy_'+decoy_name(DECOY[0])]+sum(curves[k] for k in ('arc_crossing','arc_overlap','arc_turn','arc_hidden'))
 curves['reading_v4_screen']=curves['reading_core']+curves['decoy_'+decoy_name(DECOY[0])]+curves['arc_screen_crossing']+curves['arc_screen_overlap']+curves['arc_turn']+curves['arc_hidden_clearlead']
 values={k:tail(v,seconds,.2,4.) for k,v in curves.items()}
 return values,{k:np.asarray(v).tolist() for k,v in curves.items()},dropped

def native_arc_visibility(facts,ends):
 notes=[n for n in facts['reading']['visual']['perNote'] if n.get('kind')=='arc']
 return rate([n['time'] for n in notes],ends,[max(0.,1-n['clearLeadMs']/500) if n.get('occludedFraction',0)>0 else 0. for n in notes])

def projected_readability(source,facts,ends):
 """Perspective projection, fixed camera and explicit group-normalised scroll.

 Pairwise reference view is 1s before the later head; paths are clipped to
 its next 2s and sampled into four segments. AFF group tracks are used when supplied, rootScroll otherwise. Camera and
 scenecontrol animations are not reproduced: exploratory visibility proxy.
 """
 knots=facts['reading']['visual'].get('rootScroll',[]) or [dict(time=0,rate=1)]
 kt=np.array([k['time'] for k in knots]);kr=np.array([k['rate'] for k in knots]);kp=np.r_[0,np.cumsum(np.diff(kt)*kr[:-1])]
 tracks={}
 for group,rows in source.get('projectionTimings',{}).items():
  tt=np.array([r['time'] for r in rows]);rr=np.array([r['rate'] for r in rows]);tracks[int(group)]=(tt,rr,np.r_[0,np.cumsum(np.diff(tt)*rr[:-1])])
 def scroll(ts,group=0):
  tt,rr,pp=tracks.get(group,tracks.get(0,(kt,kr,kp)));ix=np.maximum(0,np.searchsorted(tt,ts,side='right')-1);return pp[ix]+(ts-tt[ix])*rr[ix]
 theta=math.atan(.5);f=math.tan(math.radians(25));cs=math.cos(theta);sn=math.sin(theta)
 def projected(o,now):
  a=max(now,o['timeMs']);b=min(now+2000,o['endMs'])
  if b<=a:return None
  ts=np.linspace(a,b,5);points=_arc_points(o,ts);d=.1*(scroll(ts,o.get('group',0))-scroll(now,o.get('group',0)));ry=8.5*points[:,1]-9;rz=-d-9;depth=-ry*sn-rz*cs
  if (depth<=.1).any():return None
  return np.c_[(8.5*points[:,0]-4.25)/(depth*f),(ry*cs-rz*sn)/(depth*f)]
 arcs=sorted(playable(source),key=lambda o:o['timeMs']);crossings=[];overlaps=[]
 for i,o in enumerate(arcs):
  now=o['timeMs']-1000;p=projected(o,now)
  if p is None:continue
  for other in arcs[:i]:
   if other['endMs']<now or other['timeMs']>now+2000:continue
   q=projected(other,now)
   if q is None:continue
   if (p.max(0)+.04<q.min(0)).any() or (q.max(0)+.04<p.min(0)).any():continue
   near=np.linalg.norm(p[:,None]-q[None,:],axis=2).min()<.04;hit=False
   for a,b in zip(p[:-1],p[1:]):
    for c,d in zip(q[:-1],q[1:]):
     def cross(u,v):return float(u[0]*v[1]-u[1]*v[0])
     denom=cross(b-a,d-c)
     if abs(denom)>1e-12:
      u=cross(c-a,d-c)/denom;v=cross(c-a,b-a)/denom
      if -1e-10<=u<=1+1e-10 and -1e-10<=v<=1+1e-10:hit=True
   if hit and o['geometry']['color']!=other['geometry']['color']:crossings.append(now)
   if near or hit:overlaps.append(now)
 return dict(arc_screen_crossing=rate(crossings,ends),arc_screen_overlap=rate(overlaps,ends))

def aff_context(source,text,base_bpm):
 """Recover visible true traces and group-normalised scroll from AFF text.

 noinput prevents scoring, not visibility; its true traces may guide. Explicit
 hidegroup groups are omitted. No scenecontrol/camera animation is simulated.
 """
 from arcaea.aff.transforms import parse_text
 out=copy.deepcopy(source);tracks={};origin=source.get('timeOriginMs',0);counter=0
 def walk(nodes,group=0,hidden=False,noinput=False):
  nonlocal counter
  for node in nodes:
   if node['kind']=='timinggroup':
    counter+=1;walk(node['nodes'],counter,hidden or 'hidegroup' in node['args'],noinput or 'noinput' in node['args']);continue
   a=node.get('args',[])
   if node['kind']=='timing':tracks.setdefault(group,[]).append(dict(time=float(a[0])-origin,rate=float(a[1])/base_bpm))
   if node['kind']=='arc' and len(a)>=10 and a[9]=='true' and not hidden:
    out['objects'].append(dict(id='visual-trace-'+str(group)+'-'+str(len(out['objects'])),kind='trace',timeMs=float(a[0])-origin,endMs=float(a[1])-origin,group=group,noinput=noinput,geometry=dict(x0=float(a[2]),x1=float(a[3]),curve=a[4],y0=float(a[5]),y1=float(a[6]),color=float(a[7]))))
 walk(parse_text(text)['nodes']);out['projectionTimings']={k:sorted(v,key=lambda a:a['time']) for k,v in tracks.items()};return out

def rhythm_unit(source,anchors):
 """Chart-fixed beat-unit reference from ORIGINAL onset beat gaps.

 Uniform BPM/beat notation scaling cancels exactly; timing anchors and their
 relative tempo changes remain. The reference is not recomputed per variant.
 """
 incoming={c['to'] for c in source.get('connections',[])}
 onsets=sorted(o['timeMs'] for o in source['objects'] if not o.get('auxiliary',False) and (o['kind'] in ('tap','sky','hold') or o['kind']=='arc' and o['id'] not in incoming))
 times=[]
 for t in onsets:
  if not times or t-times[-1]>2:times.append(t)
 if len(times)<2:return anchors,onsets
 a=np.array([[v['time'],v['bpm'],v['beat']] for v in anchors]);times=np.asarray(times);ix=np.maximum(0,np.searchsorted(a[:,0],times,side='right')-1);beats=a[ix,2]+(times-a[ix,0])*a[ix,1]/60000;gaps=np.diff(beats);positive=gaps[gaps>1e-12];reference=float(np.median(positive)) if len(positive) else 1.
 return [dict(v,bpm=v['bpm']/reference,beat=v['beat']/reference) for v in anchors],onsets

def strict_dedash_agreement(source,plan,parameters,dropped):
 """Validation only: same contact really consumed the matching prior arc.

 Requires contact spanning previous author end through new author head; merely
 pressing a fresh head early inside its judgement window is insufficient.
 """
 objects={o['id']:o for o in playable(source)};contacts={c['id']:c for c in plan['contacts']};by_source={};by_contact={}
 for hit in plan['report']['judgmentHits']:
  by_source.setdefault(hit['source'],[]).append(hit);by_contact.setdefault(hit['contact'],set()).add(hit['source'])
 resolved=held=0
 for sid in dropped:
  o=objects[sid];p=parameters
  prev=[a for a in objects.values() if a['id']!=sid and a['geometry']['color']==o['geometry']['color'] and 0<=o['timeMs']-a['endMs']<=p['gap']]
  if not prev:continue
  end=max(a['endMs'] for a in prev);prev=[a for a in prev if a['endMs']==end]
  a=min(prev,key=lambda a:float(np.linalg.norm(point(o)-point(a,True))))
  hits=by_source.get(sid,[])
  if not hits:continue
  resolved+=1
  for h in hits:
   c=contacts.get(h['contact'])
   if c and a['id'] in by_contact.get(c['id'],set()) and c['startMs']<=a['endMs'] and c['endMs']>=o['timeMs']:
    held+=1;break
 return dict(strictResolved=resolved,strictAlreadyHeld=held)
