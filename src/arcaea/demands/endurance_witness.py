"""Path-activity history and conservative unknown-history intervals.

The activity index is an explicit model, not a force/energy measurement.
Contacts, positions, required presses and observation masks remain traceable.
No B search, judgment implementation, labels or score model is imported.
"""
from collections import defaultdict
import math
import numpy as np
from arcaea.demands.independent import tail

VERSION='fixed-path-bounded-endurance/1'
PARAMETERS=dict(referencePower=8.,loadSeconds=30.,recoverySeconds=4.,freshSeconds=3.,
                controlEquivalentRate=1.,movementReference=.5,positionTolerance=1e-8,
                tailFraction=.2,minimumSupportSeconds=4.)
VARIANTS=('legacy-bounded','activity-global','activity-per-hand','activity-local-interaction')


def advance(state,driver,seconds,parameters):
    state=np.asarray(state,float);driver=np.asarray(driver,float)
    tau=np.where(driver>=state,parameters['loadSeconds'],parameters['recoverySeconds'])
    return driver+(state-driver)*np.exp(-seconds/tau)


def bounded_history(power,known,seconds,parameters):
    """Order-preserving flow bounds; unknown forcing ranges over [0,1].

    Bounds are not measurements at either endpoint or their midpoint. All
    completions of the unknown input share the current forcing in the hot
    and cold models. Interval subtraction is conservative about correlation.
    """
    power=np.asarray(power,float);known=np.asarray(known,bool);seconds=np.asarray(seconds,float)
    if power.ndim==1:power=power[:,None]
    if known.ndim==1:known=np.broadcast_to(known[:,None],power.shape)
    if power.shape!=known.shape or len(seconds)!=len(power) or (seconds<=0).any():raise ValueError('Invalid bounded history grid')
    if parameters['referencePower']<=0 or min(parameters['loadSeconds'],parameters['recoverySeconds'])<=0 or parameters['freshSeconds']<0:raise ValueError('Invalid history parameters')
    if not np.isfinite(power[known]).all() or (power[known]<0).any():raise ValueError('Known activity must be finite and nonnegative')
    u=np.zeros_like(power);u[known]=power[known]/(parameters['referencePower']+power[known])
    lower=np.where(known,u,0.);upper=np.where(known,u,1.);edges=np.r_[0.,np.cumsum(seconds)]
    lo=np.zeros((len(power)+1,power.shape[1]));hi=lo.copy();extra_lo=np.zeros_like(power);extra_hi=np.zeros_like(power)
    for i in range(len(power)):
        lo[i+1]=advance(lo[i],lower[i],seconds[i],parameters);hi[i+1]=advance(hi[i],upper[i],seconds[i],parameters)
        cutoff=max(0.,edges[i+1]-parameters['freshSeconds']);j=max(0,int(np.searchsorted(edges,cutoff,side='right')-1));cl=np.zeros(power.shape[1]);cu=cl.copy()
        for k in range(j,i+1):
            dt=edges[k+1]-max(edges[k],cutoff);cl=advance(cl,lower[k],dt,parameters);cu=advance(cu,upper[k],dt,parameters)
        # Before the fresh window the two histories are the same random
        # variable, not independent intervals that can acquire false width.
        if edges[i+1]<=parameters['freshSeconds']+1e-12:continue
        extra_lo[i]=np.maximum(0.,lo[i+1]-cu);extra_hi[i]=np.maximum(0.,hi[i+1]-cl)
    return dict(stateLower=lo[1:],stateUpper=hi[1:],extraLower=extra_lo,extraUpper=extra_hi)


def activity(source,plan,starts,ends,known,parameters,include_terminal=False):
    """Integrate union occupancy and path travel once per physical finger.

    Compatible duplicate contacts and collinear path subdivision are invariant.
    Conflicting paths of one finger make the affected frame unknown. Required
    fresh presses are counted in the actual clipped frame, never inherited from
    an action-rate window preceding a developer clip.
    """
    starts=np.asarray(starts,float);ends=np.asarray(ends,float);duration=(ends-starts)/1000;n=len(starts)
    known=np.asarray(known,bool).copy();occupation=np.zeros((n,2));travel=np.zeros((n,2));presses=np.zeros((n,2));traces=defaultdict(set);issues=[]
    groups=defaultdict(list);objects={o['id']:o for o in source['objects']};hit_sources=defaultdict(set)
    for h in plan['report'].get('judgmentHits',[]):hit_sources[h['contact']].add(h['source'])
    press_keys=set()
    def dirty(a,b,reason):
        known[(starts<max(b,a+1e-7))&(ends>a)]=False;issues.append(dict(startMs=float(a),endMs=float(b),reason=reason))
    for c in plan['contacts']:
        h=0 if c['finger'].startswith('L.') else 1;path=c.get('path',[])
        if not path:dirty(c['startMs'],c['endMs'],'missing-contact-path');continue
        ts=np.asarray([p['timeMs'] for p in path]);ps=np.asarray([p['point'] for p in path])
        if not np.isfinite(ts).all() or not np.isfinite(ps).all() or (np.diff(ts)<0).any():dirty(c['startMs'],c['endMs'],'malformed-path');continue
        if any(b==a and np.linalg.norm(q-p)>parameters['positionTolerance'] for a,b,p,q in zip(ts[:-1],ts[1:],ps[:-1],ps[1:])):
            dirty(c['startMs'],c['endMs'],'zero-time-path-jump');continue
        groups[c['finger']].append((c,ts,ps))
        obj=objects.get(c.get('pressSource'));t=c['startMs'];key=(c['finger'],t,c.get('pressSource'))
        if obj and obj['kind'] in ('tap','sky') and key not in press_keys:
            if obj['id'] not in hit_sources[c['id']]:dirty(t,t,'missing-required-press-hit')
            elif starts[0]<=t<ends[-1] or (include_terminal and t==ends[-1]):
                ix=min(n-1,int(np.searchsorted(ends,t,side='right')));presses[ix,h]+=1;traces[ix].add(c['id'])
            press_keys.add(key)
    contact_by_id={c['id']:c for c in plan['contacts']}
    for h in plan['report'].get('judgmentHits',[]):
        obj=objects.get(h['source']);c=contact_by_id.get(h['contact'])
        if obj and obj['kind'] in ('tap','sky') and (c is None or c.get('pressSource')!=obj['id']):dirty(h['timeMs'],h['timeMs'],'missing-required-press-provenance')
    for finger,cs in groups.items():
        hand=0 if finger.startswith('L.') else 1;cs.sort(key=lambda v:v[0]['startMs']);active=[];cursor=0
        cuts=np.unique(np.concatenate([starts,ends]+[np.r_[c['startMs'],c['endMs'],ts] for c,ts,ps in cs]))
        cuts=cuts[(cuts>=starts[0])&(cuts<=ends[-1])];frame=0
        for a,b in zip(cuts[:-1],cuts[1:]):
            while frame+1<n and ends[frame]<=a+1e-9:frame+=1
            active=[v for v in active if v[0]['endMs']>a]
            while cursor<len(cs) and cs[cursor][0]['startMs']<=a:
                if cs[cursor][0]['endMs']>a:active.append(cs[cursor])
                cursor+=1
            if not active:continue
            points=[]
            for c,ts,ps in active:
                pa=np.asarray([np.interp(a,ts,ps[:,k]) for k in range(2)]);pb=np.asarray([np.interp(b,ts,ps[:,k]) for k in range(2)])
                points.append((pa,pb));traces[frame].add(c['id'])
            if any(max(np.linalg.norm(pa-points[0][0]),np.linalg.norm(pb-points[0][1]))>parameters['positionTolerance'] for pa,pb in points[1:]):dirty(a,b,'conflicting-same-finger-paths');continue
            occupation[frame,hand]+=(b-a)/1000/duration[frame]
            travel[frame,hand]+=np.linalg.norm(points[0][1]-points[0][0])/duration[frame]
    rate=presses/duration[:,None];power=rate+parameters['controlEquivalentRate']*occupation+travel/parameters['movementReference']
    return dict(power=power,known=known,pressRate=rate,occupation=occupation,travelRate=travel,contacts={i:sorted(v) for i,v in traces.items()},issues=issues)


def measure(source,plan,local,base,parameters,start=None,end=None):
    original=local['evidence'];origin=source.get('timeOriginMs',0.);first=original[0]['startMs'];last=original[-1]['endMs']
    a=max(first,start) if start is not None else first;b=min(last,end) if end is not None else last
    if b<=a:raise ValueError('Empty endurance context')
    edges=np.unique(np.r_[a,[e['startMs'] for e in original if a<e['startMs']<b],b]);starts=edges[:-1];ends=edges[1:];dt=np.diff(edges)/1000
    indices=np.searchsorted([e['endMs'] for e in original],starts,side='right');known=np.asarray([original[i]['values']['aim'] is not None for i in indices])
    actual=activity(source,plan,starts-origin,ends-origin,known,parameters,include_terminal=end is None);known=actual['known']
    legacy_challenge=[]
    for i in indices:
        e=base['evidence'][i]['values'];h=original[i]['values']
        legacy_challenge.append(e['density']/parameters['referencePower']+e['occupation']*.15+sum(math.log2(1+h[k]) for k in ('aim','arc'))+h['coordination']+h['multi'] if h['aim'] is not None else np.nan)
    legacy_challenge=np.asarray(legacy_challenge);occupation=np.asarray([base['evidence'][i]['values']['occupation'] for i in indices])
    rates=[]
    for hand in ('L.','R.'):
        ts=np.sort([c['startMs'] for c in plan['contacts'] if c['finger'].startswith(hand) and (start is None or c['startMs']>=start-origin)])
        # Legacy two-second window is retained only in the diagnostic control.
        rates.append((np.searchsorted(ts,ends-origin)-np.searchsorted(ts,ends-origin-2000))/2.)
    powers={'legacy-bounded':(np.maximum(*rates)+occupation)[:,None],
            'activity-global':actual['power'].max(1)[:,None],
            'activity-per-hand':actual['power'],'activity-local-interaction':actual['power']}
    variants={};histories={}
    for variant,power in powers.items():
        state=histories['activity-per-hand'] if variant=='activity-local-interaction' else bounded_history(power,known,dt,parameters);histories[variant]=state
        challenge=power/parameters['referencePower'] if variant=='activity-local-interaction' else np.broadcast_to(legacy_challenge[:,None],power.shape)
        lo=np.max(state['extraLower']*challenge,axis=1);hi=np.max(state['extraUpper']*challenge,axis=1)
        # Local readout itself must be known; history bounds cannot repair an
        # unknown local challenge or assign it a fictitious zero.
        lo[~known]=np.nan;hi[~known]=np.nan;variants[variant]=dict(lower=lo,upper=hi)
    return dict(version=VERSION,parameters=parameters,startMs=starts,endMs=ends,known=known,activity=actual,variants=variants,histories=histories)


def summarize(record,variant,focus_start=None,focus_end=None):
    starts=record['startMs'];ends=record['endMs'];p=record['parameters'];a=starts[0] if focus_start is None else focus_start;b=ends[-1] if focus_end is None else focus_end
    selected=(ends>a)&(starts<b);dt=np.maximum(0,np.minimum(ends,b)-np.maximum(starts,a))/1000
    if not selected.any():return dict(lower=None,upper=None,value=None,reason='empty-target')
    bounds=record['variants'][variant];lo=bounds['lower'][selected];hi=bounds['upper'][selected]
    if not np.isfinite(lo).all() or not np.isfinite(hi).all():return dict(lower=None,upper=None,value=None,reason='unknown-local-challenge')
    lower=tail(lo,dt[selected],p['tailFraction'],p['minimumSupportSeconds']);upper=tail(hi,dt[selected],p['tailFraction'],p['minimumSupportSeconds'])
    exact=bool(np.max(abs(hi-lo))<1e-10)
    return dict(lower=lower,upper=upper,value=lower if exact else None,reason=None if exact else 'bounded-unknown-history',exact=exact)
