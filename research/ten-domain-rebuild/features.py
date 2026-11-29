"""Label-free geometry of the accepted B execution; independent research only.

Coordinates describe the exported execution, including explicitly modelled air
transfers. They do not establish anatomical posture or unavoidable difficulty.
"""
from collections import defaultdict
import math
import numpy as np

VERSION = 'b-geometry-ten-domains/1'
PARAMETERS = dict(stepSeconds=.25, eventWindowSeconds=.125,
                  crowdRadius=.25, midline=.5, shortTransferLimitSeconds=2.,
                  tailFraction=.2, minimumSupportSeconds=4.,
                  multiMinimumDistinctFingers=3, multiMinimumExtraDowns=4,
                  multiWindowSeconds=.5, multiSupportSeconds=1.)
DEFINITIONS = {
    'tech_side': 'Upper time-tail of squared index midline overreach plus squared L/R x-order inversion; free transfers interpolated only inside observed hand envelopes, gaps <=2s.',
    'tech_crowd': 'Upper time-tail exp(-two-hand distance/.25), plus same-hand pair close-contact and relative displacement. No starts/s or absolute movement speed term.',
    'tech_event': 'Upper action-tail mean squared overreach and opposite-hand inversion at actual effective starts; minimum8 actions, no action-rate multiplier.',
    'aim_pure': 'P2 inter-contact action-tail with its crossing multiplier removed; pure distance divided by available time.',
    'arc_complex': 'P2 frame Arc load weighted by reversal, actual tracking reacquisition and opposite-hand actual start rate; regular long drags receive .25 base weight.',
    'bonus_event': 'Maximum trailing .5s mass of extra-finger effective downs while >=3 distinct fingers are active; extra down weighted by log1p(previous same-finger displacement/.5). At least4 such downs/chart; duration is not an activation criterion.',
    'bonus_dynamic': 'Upper1%/minimum1s tail of >2-finger simultaneous path and same-hand relative displacement plus actual extra downs; no static occupancy mass.',
    'coord_context': 'P2 phase-deviation frame times (1 + sqrt(opposite-hand Arc activity)); adds actual asynchronous control context, no density-only floor.',
    'visual': 'Retain P2 scroll and projection occlusion as subfeatures of one visual domain; remove short-clear-lead. Tail compression and upper-slope regularization are fitted separately.',
}


def measure(plan, kinds, old, f):
    d = f.canonical(plan, kinds)
    cs = d['contacts']; end = max(c['end'] for c in cs)
    edges = np.r_[np.arange(0, end, f.STEP, dtype=np.int64), end]
    seconds = np.diff(edges)/1e6; ends = edges[1:]; mid = (edges[:-1]+ends)//2
    n = len(seconds); byfinger = defaultdict(list)
    for c in cs: byfinger[c['finger']].append(c)
    # Position envelopes include modelled air transfers, never extrapolation.
    def positions(times):
        result = {}
        for finger, cc in byfinger.items():
            cc = sorted(cc, key=lambda c: c['start'])
            xy = np.full((len(times), 2), np.nan)
            for c in cc:
                ix = np.flatnonzero((times >= c['start']) & (times < c['end']))
                if len(ix):
                    # Match canonical lower_bound on the full knot sequence:
                    # first duplicate at its time, last duplicate immediately
                    # after it. Deduplicating times cannot preserve both sides.
                    ts=c['ts'];points=c['xy']
                    if len(ts)==1:xy[ix]=points[0]/1e9
                    else:
                        hi=np.clip(np.searchsorted(ts[1:],times[ix],'left')+1,1,len(ts)-1)
                        dt=ts[hi]-ts[hi-1]
                        ratio=np.divide(times[ix]-ts[hi-1],dt,out=np.zeros(len(ix)),where=dt!=0)
                        ratio=np.clip(ratio,0,1)
                        xy[ix]=points[hi-1]/1e9+ratio[:,None]*(points[hi]-points[hi-1])/1e9
            for a,b in zip(cc,cc[1:]):
                gap = b['start']-a['end']
                if not 0 < gap <= 2_000_000: continue
                ix = np.flatnonzero((times >= a['end']) & (times < b['start']))
                t = (times[ix]-a['end'])/gap
                xy[ix] = a['xy'][-1]/1e9 + t[:,None]*(b['xy'][0]-a['xy'][-1])/1e9
            result[finger] = xy
        return result
    def spatial(pos):
        left = pos.get('L.index', np.full((len(next(iter(pos.values()))),2),np.nan))
        right = pos.get('R.index', np.full_like(left,np.nan))
        side = np.nan_to_num(np.maximum(0,left[:,0]-.5))**2 + np.nan_to_num(np.maximum(0,.5-right[:,0]))**2
        crossing = np.nan_to_num(np.maximum(0,left[:,0]-right[:,0]))**2
        crowd = np.nan_to_num(np.exp(-np.linalg.norm(left-right,axis=1)/.25))
        return side+crossing, crowd
    pos = positions(mid); side,crowd = spatial(pos)
    event_times = np.array([t for _,t in d['actions']],dtype=np.int64)
    evside,evcrowd = spatial(positions(event_times))
    event_score = evside + .1*evcrowd
    aim = []
    for cc in byfinger.values():
        cc = sorted(cc,key=lambda c:c['start'])
        for a,b in zip(cc,cc[1:]):
            distance = np.linalg.norm((b['xy'][0]-a['xy'][-1])/1e9)
            aim.append(math.log2(1+distance/.5)/max(.035,(b['start']-a['end'])/1e6))
    # Exact contact sweep catches 8ms taps; never infer multi from 250ms frames.
    changes = defaultdict(list)
    for c in cs:
        if c['end']>c['start']:
            changes[c['start']].append((1,c));changes[c['end']].append((-1,c))
    active = {}; previous = 0; instant = []; dynamic = np.zeros(n)
    multi_seconds = 0.; peak = 0; relative = np.zeros(n)
    previous_contact = {}
    transfer = {}
    for cc in byfinger.values():
        for c in sorted(cc,key=lambda c:c['start']):
            a = previous_contact.get(c['finger'])
            transfer[c['id']] = float(np.linalg.norm((c['xy'][0]-a['xy'][-1])/1e9)) if a else 0.
            previous_contact[c['finger']] = c
    for time, events in sorted(changes.items()):
        if len(active)>2 and time>previous:
            multi_seconds += (time-previous)/1e6
            cuts = {previous,time}
            cuts.update(edges[np.searchsorted(edges,previous,'right'):np.searchsorted(edges,time)])
            for c in active.values():
                cuts.update(c['ts'][np.searchsorted(c['ts'],previous,'right'):np.searchsorted(c['ts'],time)])
            cuts = sorted(cuts)
            for a,b in zip(cuts,cuts[1:]):
                dis = {finger:f.point(c,b,True)-f.point(c,a,True) for finger,c in active.items()}
                rel = sum(float(np.linalg.norm(v-w)) for finger,v in dis.items() for g,w in dis.items() if finger<g and finger[0]==g[0])/.5
                k = min(n-1,int(a//f.STEP));relative[k] += rel
                dynamic[k] += rel + sum(float(np.linalg.norm(v)) for v in dis.values())/.5
        for sign,c in sorted(events,key=lambda q:q[0]):
            if sign<0: active.pop(c['finger'],None)
        for sign,c in sorted(events,key=lambda q:q[0]):
            if sign>0: active[c['finger']] = c
        peak = max(peak,len(active))
        if len(active)>2:
            downs = [c for sign,c in events if sign>0 and not c['finger'].endswith('.index')]
            for c in downs:
                instant.append((time,1+math.log1p(transfer[c['id']]/.5)))
                dynamic[min(n-1,time//f.STEP)] += 1
        previous = time
    event_curve = np.zeros(n)
    if instant:
        ts = np.array([q[0] for q in instant]);mass=np.r_[0,np.cumsum([q[1] for q in instant])]
        # Evaluate at actual event endpoints to retain short coincident packets.
        hi = np.searchsorted(ts,ts,'right');lo = np.searchsorted(ts,ts-500_000,'left')
        peak_event = float(np.max(mass[hi]-mass[lo])) if len(instant)>=4 else 0.
        for t,v in instant:event_curve[min(n-1,t//f.STEP)] += v
    else: peak_event = 0.
    # Existing accepted ergonomic episodes are diagnostics, not fitted cost IDs.
    ergo = [q for q in plan['fingerPolicy'].get('multiFingerSegments',[]) if q.get('basis')=='ergonomic' and q.get('usedInPlan')]
    tracking = f.arc_intervals(d); arc_active = {h:np.zeros(n) for h in ('L','R')}
    acquisitions = np.zeros(n);reversal = np.zeros(n)
    for cid, intervals in tracking.items():
        c=d['by'][cid]
        for a,b in intervals:
            arc_active[c['hand']] += ((mid>=a)&(mid<b))
            acquisitions[min(n-1,a//f.STEP)] += 1
            # Angle between +/-125ms chords, invariant to speed magnitude.
            ix = np.flatnonzero((mid>=a)&(mid<b))
            for i in ix:
                t=mid[i];p=f.point(c,t)
                u=p-f.point(c,max(a,t-125_000));v=f.point(c,min(b,t+125_000))-p
                norm=np.linalg.norm(u)*np.linalg.norm(v)
                if norm>1e-12:reversal[i] += (1-np.clip(np.dot(u,v)/norm,-1,1))/2
    def rolling(events,width=2_000_000):
        if not events:return np.zeros(n)
        ts=np.array(sorted(events));return (np.searchsorted(ts,ends,'right')-np.searchsorted(ts,ends-width,'right'))/(width/1e6)
    rates={h:rolling([t for finger,t in d['actions'] if finger[0]==h]) for h in ('L','R')}
    opposite=np.maximum(arc_active['L']*rates['R'],arc_active['R']*rates['L'])
    acq=np.cumsum(acquisitions);lo=np.searchsorted(ends,ends-2_000_000,'right')
    acq=(acq-np.r_[0,acq][lo])/2
    arc=old['x'][:,list(f.KEYS+f.VISUAL_KEYS).index('arc_control')]
    coord=old['x'][:,list(f.KEYS+f.VISUAL_KEYS).index('coordination')]
    complexity=arc*(.25 + .5*reversal + .2*np.sqrt(acq) + .2*np.sqrt(opposite))
    curves=dict(tech_side=side,tech_crowd=crowd+.1*relative/seconds,
                arc_complex=complexity,coord_context=coord*(1+np.sqrt(opposite)),
                bonus_dynamic=dynamic/seconds,bonus_event=event_curve/seconds)
    scalars={k:round(f.tail(v,seconds),10) for k,v in curves.items()}
    scalars.update(tech_event=round(f.tail(event_score,np.ones(len(event_score)),minimum=8),10),
                   aim_pure=round(f.tail(aim,np.ones(len(aim)),minimum=8),10),
                   bonus_event=peak_event,
                   bonus_dynamic=round(f.tail(dynamic/seconds,seconds,.01,1),10))
    audit=dict(peakFingers=peak,multiSeconds=multi_seconds,extraDowns=len(instant),
               usedErgoSegments=len(ergo),ergonomics=plan['measurements'].get('ergonomics'),
               actualActions=len(d['actions']),originMs=d['originMs'],
               geometryScope='2D exported contacts and bounded linear air-transfer proxy; not anatomical posture')
    return dict(features=scalars,curves=curves,seconds=seconds,ends=ends,audit=audit)
