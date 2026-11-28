"""Crossing-state memory requires an uninterrupted joint hand context."""
from collections import defaultdict
import numpy as np
from arcaea.demands.coordination_witness import position,series
from arcaea.demands.coordination_dependency import episodes,cycle_curve,PARAMETERS
from arcaea.demands.independent import tail

VERSION='joint-supported-coordination-memory/1'
VARIANTS=('episode-memory','joint-memory','visible-context','cross-only')
PRIMARY='visible-context'


def spatial(plan,continuous,parameters,*,transition=True,context_start=-np.inf):
    work=episodes(plan,parameters);starts=np.asarray([a for a,b in work]);groups=defaultdict(list);last=[{},{}];previous=None;support_end=-np.inf;episode=None;events=[];resets=[];values=np.asarray(continuous).copy()
    for c in plan['contacts']:groups[c['startMs']].append(c)
    for t,cs in sorted(groups.items()):
        current=int(np.searchsorted(starts,t,side='right')-1);expired=previous is not None and t>support_end
        if current!=episode:last=[{},{}];previous=None
        elif expired:previous=None;resets.append(dict(timeMs=float(t),reason='joint-context-expired',previousJointSupportEndMs=float(support_end)))
        episode=current
        for c in cs:last[0 if c['finger'].startswith('L.') else 1][c['finger']]=c
        active=[[c for c in hand.values() if t-c['endMs']<=parameters['eventRecencyMs']] for hand in last]
        if t<context_start:previous=None;continue
        if not all(active):previous=None;support_end=-np.inf;continue
        points=[np.mean([position(c,min(t,c['endMs'])) for c in hand],axis=0) for hand in active];crossed=float(max(0.,points[0][0]-points[1][0]));change=abs(crossed-previous) if previous is not None and transition else 0.;value=crossed+change
        support_end=min(max(c['endMs'] for c in hand) for hand in active)+parameters['eventRecencyMs'];frame=int(cs[0]['_dependencyFrame']);values[frame]=max(values[frame],value)
        events.append(dict(frame=frame,timeMs=float(t),contactIds=sorted(c['id'] for hand in active for c in hand),points=[p.tolist() for p in points],crossed=crossed,previousCross=previous,transition=change,value=value,jointSupportEndMs=float(support_end),episode=current,stateReset=previous is None))
        previous=crossed
    return dict(values=values,events=events,resets=resets,episodes=work)


def measure(source,plan,local,prior,parameters=None):
    p=dict(PARAMETERS if parameters is None else parameters);origin=source.get('timeOriginMs',0.);evidence=local['evidence'];starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence]);safe=dict(plan,contacts=[dict(c,_dependencyFrame=int(np.clip(np.searchsorted(ends,c['startMs'],side='right'),0,len(ends)-1))) for c in plan['contacts'] if c['id'] not in local['invalidContacts']])
    continuous=series(safe,starts,ends,dict(p,relativeVelocityWeight=0.),'current-time')['continuous'];joint=spatial(safe,continuous,p);cross=spatial(safe,continuous,p,transition=False);temporal=np.asarray(prior['temporalCurve']);known=np.asarray(prior['known']['spatial-phase']);curves={'episode-memory':np.asarray(prior['curves']['spatial-phase']),'joint-memory':joint['values']+p['temporalWeight']*temporal,'visible-context':joint['values']+p['temporalWeight']*temporal,'cross-only':cross['values']+p['temporalWeight']*temporal}
    def aggregate(part,variant):
        a=part.get('focusStartMs',part.get('startMs',-np.inf))-origin;b=part.get('focusEndMs',part.get('endMs',np.inf))-origin;selected=(starts<b)&(ends>a);dt=np.maximum(0,np.minimum(ends,b)-np.maximum(starts,a))/1000
        if not selected.any():return dict(value=None,reason='empty-fixed-clip')
        if not known[selected].all():return dict(value=None,reason='unresolved-local-or-phase-context')
        values=curves[variant]
        if np.isfinite(a+b):
            context=part.get('contextStartMs',part.get('startMs',a+origin))-origin;phase=cycle_curve(prior['cycles'],starts,ends,context,b)
            if variant=='visible-context':values=spatial(safe,continuous,p,context_start=context)['values']+p['temporalWeight']*phase
            elif variant=='cross-only':values=cross['values']+p['temporalWeight']*phase
            elif variant=='joint-memory':values=joint['values']+p['temporalWeight']*phase
            else:values=np.asarray(prior['curves']['batch-spatial'])+p['temporalWeight']*phase
        return dict(value=tail(values[selected],dt[selected],p['tailFraction'],p['minimumSupportSeconds']),reason=None,seconds=float(dt[selected].sum()))
    return dict(version=VERSION,parameters=p,curves={v:q.tolist() for v,q in curves.items()},known=known.tolist(),continuous=continuous.tolist(),events=dict(joint=joint['events'],crossOnly=cross['events']),resets=joint['resets'],episodes=joint['episodes'],aggregate=aggregate)
