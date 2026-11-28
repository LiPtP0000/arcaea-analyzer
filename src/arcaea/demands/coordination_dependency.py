"""Conditional inter-hand geometry and required-press phase constraints.

No solver, game judgment or execution price is changed. Temporal phase is a
declared structural hypothesis, not a measured physiological coordination cost.
"""
from collections import defaultdict
import numpy as np
from arcaea.demands.coordination_witness import series,position,PARAMETERS as GEOMETRY
from arcaea.demands.independent import tail

VERSION='source-interhand-dependency/1'
PARAMETERS=dict(GEOMETRY,packetMs=2.,maximumPeriodMs=2000.,temporalWeight=1.,tailFraction=.2,minimumSupportSeconds=4.)
VARIANTS=('legacy','current-time','rest-reset','spatial-only','batch-spatial','spatial-phase')
PRIMARY=VARIANTS[-1]


def packets(source,plan,parameters):
    objects={o['id']:o for o in source['objects']};contacts={c['id']:c for c in plan['contacts']};actual=defaultdict(set);missing=[];events=[]
    for h in plan['report'].get('judgmentHits',[]):
        actual[h['contact']].add(h['source']);o=objects.get(h['source']);c=contacts.get(h['contact'])
        if o and o['kind'] in ('tap','sky') and (c is None or c.get('pressSource')!=o['id']):missing.append(dict(timeMs=h['timeMs'],sourceIds=[o['id']],reason='missing-required-press-provenance'))
    for c in plan['contacts']:
        o=objects.get(c.get('pressSource'))
        if not o or o['kind'] not in ('tap','sky'):continue
        if o['id'] not in actual[c['id']]:missing.append(dict(timeMs=c['startMs'],sourceIds=[o['id']],reason='press-without-source-hit'));continue
        events.append(dict(timeMs=float(c['startMs']),hand=0 if c['finger'].startswith('L.') else 1,sourceIds=[o['id']],contactIds=[c['id']]))
    result=[]
    for hand in (0,1):
        current=[]
        for e in sorted((e for e in events if e['hand']==hand),key=lambda e:e['timeMs']):
            if current and e['timeMs']-current[-1]['timeMs']<=parameters['packetMs']:
                current[-1]['sourceIds']+=e['sourceIds'];current[-1]['contactIds']+=e['contactIds']
            else:current.append(dict(e))
        result+=current
    return sorted(result,key=lambda e:(e['timeMs'],e['hand'])),missing


def phase_cycles(events,parameters):
    """Rate-free interleaving index 4*phase*(1-phase), averaged per cycle.

    Each witness needs two consecutive opposite-hand packets. Synchronous
    packets have phase zero. Interleaving midway has phase one-half. Multiple
    packets in the same opposite-hand cycle are averaged, not counted as load.
    """
    by_hand=[[e for e in events if e['hand']==h] for h in (0,1)];cycles=[]
    for hand in (0,1):
        other=by_hand[1-hand];times=np.asarray([e['timeMs'] for e in other]);grouped=defaultdict(list)
        for e in by_hand[hand]:
            t=e['timeMs'];i=int(np.searchsorted(times,t,side='right')-1)
            # Coincident and near-coincident packets are a synchronization
            # constraint, with zero interleaving departure in this hypothesis.
            nearest=min((j for j in (i,i+1) if 0<=j<len(other)),key=lambda j:abs(times[j]-t),default=None)
            sync=nearest is not None and abs(times[nearest]-t)<=parameters['packetMs']
            if sync:i=nearest if nearest+1<len(other) else nearest-1
            if i<0 or i+1>=len(other):continue
            a,b=times[i:i+2];period=b-a
            if period<=parameters['packetMs'] or period>parameters['maximumPeriodMs']:continue
            phase=0. if sync else float((t-a)/period)
            if not 0<=phase<=1:continue
            grouped[i].append(dict(timeMs=t,phase=phase,value=4*phase*(1-phase),sourceIds=e['sourceIds'],contactIds=e['contactIds']))
        for i,w in grouped.items():
            a,b=other[i:i+2];cycles.append(dict(hand=hand,startMs=a['timeMs'],endMs=b['timeMs'],value=float(np.mean([e['value'] for e in w])),
                anchors=[a,b],events=w,sourceIds=sorted({s for e in [a,b]+w for s in e['sourceIds']}),contactIds=sorted({s for e in [a,b]+w for s in e['contactIds']})))
    return sorted(cycles,key=lambda c:(c['startMs'],c['hand']))


def episodes(plan,parameters):
    result=[]
    for c in sorted(plan['contacts'],key=lambda c:c['startMs']):
        if result and c['startMs']-result[-1][1]<=parameters['eventRecencyMs']:result[-1][1]=max(result[-1][1],c['endMs'])
        else:result.append([c['startMs'],c['endMs']])
    return result


def reset_cross(plan,measured,parameters):
    """Change state memory only; preserve original event geometry and order."""
    work=episodes(plan,parameters);starts=np.asarray([a for a,b in work]);previous=0.;episode=None;events=[];values=measured['continuous'].copy()
    for old in measured['events']:
        e=dict(old);current=int(np.searchsorted(starts,e['timeMs'],side='right')-1)
        if current!=episode:previous=0.
        e.update(previousCross=previous,value=e['crossed']+abs(e['crossed']-previous),episode=current,stateReset=current!=episode)
        values[e['frame']]=max(values[e['frame']],e['value']);events.append(e);previous=e['crossed'];episode=current
    return dict(values=values,continuous=measured['continuous'],events=events,episodes=work)


def batch_spatial(plan,measured,parameters):
    """Observe simultaneous hand poses together, not one stale old hand first."""
    work=episodes(plan,parameters);work_starts=np.asarray([a for a,b in work]);previous=0.;episode=None;last=[{},{}];groups=defaultdict(list);events=[];values=measured['continuous'].copy()
    for c in plan['contacts']:groups[c['startMs']].append(c)
    for t,cs in sorted(groups.items()):
        current=int(np.searchsorted(work_starts,t,side='right')-1);reset=current!=episode
        if reset:previous=0.;last=[{},{}]
        episode=current
        for c in cs:last[0 if c['finger'].startswith('L.') else 1][c['finger']]=c
        active=[[c for c in hand.values() if t-c['endMs']<=parameters['eventRecencyMs']] for hand in last]
        if not all(active):continue
        points=[np.mean([position(c,min(t,c['endMs'])) for c in hand],axis=0) for hand in active];crossed=max(0.,points[0][0]-points[1][0]);value=crossed+abs(crossed-previous)
        frame=int(cs[0]['_dependencyFrame']);values[frame]=max(values[frame],value)
        events.append(dict(frame=frame,timeMs=float(t),contactIds=sorted(c['id'] for hand in active for c in hand),points=[v.tolist() for v in points],crossed=float(crossed),previousCross=float(previous),value=float(value),episode=current,stateReset=reset))
        previous=crossed
    return dict(values=values,continuous=measured['continuous'],events=events,episodes=work)


def cycle_curve(cycles,starts,ends,context_start=-np.inf,context_end=np.inf):
    changes=defaultdict(lambda:[0.,0]);mass=np.zeros(len(starts))
    for c in cycles:
        if c['startMs']<context_start or c['endMs']>context_end:continue
        changes[c['startMs']][0]+=c['value'];changes[c['startMs']][1]+=1
        changes[c['endMs']][0]-=c['value'];changes[c['endMs']][1]-=1
    times=sorted(changes);value=0.;count=0
    for a,b in zip(times,times[1:]):
        value+=changes[a][0];count+=changes[a][1]
        if count:
            overlap=np.maximum(0,np.minimum(ends,b)-np.maximum(starts,a));mass+=overlap*max(0.,value)/count
    return mass/(ends-starts)


def measure(source,plan,local,parameters=None):
    p=dict(PARAMETERS if parameters is None else parameters);origin=source.get('timeOriginMs',0.)
    evidence=local['evidence'];starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence])
    known=np.asarray([e['values']['coordination'] is not None for e in evidence]);safe=dict(plan,contacts=[c for c in plan['contacts'] if c['id'] not in local['invalidContacts']])
    baseline=series(safe,starts,ends,p,'contact-start');current=series(safe,starts,ends,p,'current-time');rest=reset_cross(safe,current,p)
    spatial=reset_cross(safe,series(safe,starts,ends,dict(p,relativeVelocityWeight=0.),'current-time'),p)
    batch_plan=dict(safe,contacts=[dict(c,_dependencyFrame=int(np.clip(np.searchsorted(ends,c['startMs'],side='right'),0,len(ends)-1))) for c in safe['contacts']]);batched=batch_spatial(batch_plan,spatial,p)
    ps,missing=packets(source,safe,p);cycles=phase_cycles(ps,p);phase_known=known.copy()
    for m in missing:phase_known&=~((starts<m['timeMs']+2000)&(ends>m['timeMs']-2000))
    for cycle in cycles:
        support=(starts<cycle['endMs'])&(ends>cycle['startMs']);cycle['observed']=bool(phase_known[support].all())
    # Propagation is simultaneous, so an initially unknown support does not
    # recursively contaminate unrelated later cycles through iteration order.
    for cycle in cycles:
        if not cycle['observed']:phase_known[(starts<cycle['endMs'])&(ends>cycle['startMs'])]=False
    temporal=cycle_curve(cycles,starts,ends)
    curves={'legacy':baseline['values'],'current-time':current['values'],'rest-reset':rest['values'],'spatial-only':spatial['values'],'batch-spatial':batched['values'],'spatial-phase':batched['values']+p['temporalWeight']*temporal}
    masks={v:phase_known if v==PRIMARY else known for v in VARIANTS}
    def aggregate(part,variant):
        a=part.get('focusStartMs',part.get('startMs',-np.inf))-origin;b=part.get('focusEndMs',part.get('endMs',np.inf))-origin
        selected=(starts<b)&(ends>a);dt=np.maximum(0,np.minimum(ends,b)-np.maximum(starts,a))/1000
        if not selected.any():return dict(value=None,reason='empty-fixed-clip')
        mask=masks[variant]
        if not mask[selected].all():return dict(value=None,reason='unresolved-local-or-phase-context')
        values=curves[variant]
        if variant==PRIMARY and np.isfinite(a+b):
            context=part.get('contextStartMs',part.get('startMs',a+origin))-origin
            values=batched['values']+p['temporalWeight']*cycle_curve(cycles,starts,ends,context,b)
        return dict(value=tail(values[selected],dt[selected],p['tailFraction'],p['minimumSupportSeconds']),reason=None,
            seconds=float(dt[selected].sum()))
    return dict(version=VERSION,parameters=p,curves={k:v.tolist() for k,v in curves.items()},known={k:v.tolist() for k,v in masks.items()},
        events=dict(legacy=baseline['events'],currentTime=current['events'],reset=rest['events'],spatial=spatial['events'],batched=batched['events']),episodes=spatial['episodes'],
        packets=ps,cycles=cycles,temporalCurve=temporal.tolist(),missingPressProvenance=missing,aggregate=aggregate)
