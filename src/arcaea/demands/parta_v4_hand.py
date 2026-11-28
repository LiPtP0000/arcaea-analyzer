"""Isolated v4 hand-layer measurements on frozen, replayed B plans.

No labels or chart identity enter these definitions. Source nominal task time
is used for coordination; physical contact time is used for execution loads.
"""
from collections import Counter, defaultdict
import math
import numpy as np

from arcaea.demands.coordination_irregular import measure as irregular
from arcaea.demands.coordination_memory import spatial
from arcaea.demands.coordination_witness import position, series, PARAMETERS as GEOMETRY
from arcaea.demands.independent import tail
from arcaea.demands.entry_control import measure as entry_measure
from arcaea.demands.local_evidence import measure_local
from arcaea.execution.selection import physical_input_consumptions

VERSION='parta-v4-hand-study/1'
KAPPAS=(.25,.5,1.)
PARAMETERS=dict(windowSeconds=2.,eventRecencyMs=300.,sameFingerGapMs=130.,
                hardcarryPressesPer2s=(12,16),tailFraction=.2,minimumSupportSeconds=4.)


def rate(times,ends,weights=None,window=2000.):
    """Trailing [end-window,end) event rate, per second."""
    order=np.argsort(times);ts=np.asarray(times,float)[order]
    weight=np.ones(len(ts)) if weights is None else np.asarray(weights,float)[order]
    prefix=np.r_[0.,np.cumsum(weight)]
    return (prefix[np.searchsorted(ts,ends,side='left')]-prefix[np.searchsorted(ts,np.asarray(ends)-window,side='left')])/(window/1000)


def coordination(source,plan,local):
    measured=irregular(source,plan,local);origin=source.get('timeOriginMs',0.)
    ends=np.asarray([e['endMs']-origin for e in local['evidence']])
    known=np.asarray(measured['known']);curve=np.asarray([0. if x is None else x for x in measured['curve']])
    packets=measured['packets'];rates=[rate([e['timeMs'] for e in packets if e['hand']==h],ends) for h in (0,1)]
    # Each required press belongs to at most one opposite-hand cycle.
    events=[dict(e,period=c['endMs']-c['startMs'],hand=c['hand']) for c in measured['cycles'] for e in c['events']]
    irregular_rate=rate([e['timeMs'] for e in events],ends,[e['value'] for e in events])
    supported=[e for e in events if e['period']<=2000.]
    supported_rate=rate([e['timeMs'] for e in supported],ends,[e['value'] for e in supported])
    curves=dict(coordination_rate_R1=curve*(rates[0]+rates[1]),
                coordination_rate_R2=curve*np.minimum(*rates),
                coordination_rate_R3=irregular_rate,coordination_rate_R4=supported_rate)
    for v in curves.values():v[~known]=np.nan
    phase_mass=Counter()
    for e in events:
        phi=min(e['phase'],1-e['phase'])
        key=('quarter' if abs(phi-.25)<=.025 else 'third' if abs(phi-1/3)<=.025
             else 'sixth' if abs(phi-1/6)<=.025 else 'other')
        phase_mass[key]+=e['value']
    return curves,dict(events=len(events),phaseJMass=dict(phase_mass),
                       R3R4Identical=bool(np.array_equal(irregular_rate,supported_rate)),
                       missing=len(measured['missing']))


def contexts(source,plan,times,recency=300.):
    """Recent pose plus actual active Arc holder, evaluated at requested times.

    A modifier affects the positioning hand only when the *other* hand has an
    actually active Arc at the crossed side. Released poses can diagnose
    crossing, but cannot fabricate an active Arc holder.
    """
    objects={o['id']:o for o in source['objects']};arc_by_contact=defaultdict(list)
    for hit in plan['report'].get('judgmentHits',[]):
        obj=objects.get(hit.get('source'))
        if obj and obj['kind']=='arc' and not obj.get('auxiliary',False):arc_by_contact[hit['contact']].append(obj)
    ordered=sorted(plan['contacts'],key=lambda c:c['startMs']);last={};cursor=0;result=[None]*len(times)
    for ix in np.argsort(times,kind='stable'):
        t=float(times[ix])
        while cursor<len(ordered) and ordered[cursor]['startMs']<=t+1e-9:
            contact=ordered[cursor];last[contact['finger']]=contact;cursor+=1
        active=[[c for f,c in last.items() if f.startswith(side) and t-c['endMs']<=recency+1e-9] for side in ('L.','R.')]
        if not all(active):result[ix]=dict(depth=0.,affected=[0.,0.],holders=[]);continue
        xs=[float(np.mean([position(c,min(t,c['endMs']))[0] for c in cs])) for cs in active]
        depth=max(0.,xs[0]-xs[1]);holders=[];affected=[0.,0.]
        if depth>0:
            for hand in (0,1):
                for c in active[hand]:
                    is_arc=c['startMs']<=t<c['endMs'] and any(o['timeMs']<=t<o['endMs'] for o in arc_by_contact[c['id']])
                    x=position(c,t)[0]
                    on_crossed_side=x>xs[1] if hand==0 else x<xs[0]
                    if is_arc and on_crossed_side:
                        affected[1-hand]=depth;holders.append(c['id'])
        result[ix]=dict(depth=float(depth),affected=affected,holders=sorted(set(holders)))
    return result


def backhand(source,plan,local,entry,spec):
    origin=source.get('timeOriginMs',0.);starts=np.asarray([e['startMs']-origin for e in local['evidence']]);ends=np.asarray([e['endMs']-origin for e in local['evidence']]);n=len(ends)
    p=dict(GEOMETRY,relativeVelocityWeight=0.)
    safe=dict(plan,contacts=[dict(c,_dependencyFrame=int(np.clip(np.searchsorted(ends,c['startMs'],side='right'),0,n-1))) for c in plan['contacts'] if c['id'] not in local['invalidContacts']])
    continuous=series(safe,starts,ends,p,'current-time')['continuous']
    depth=spatial(safe,continuous,p,transition=False)['values']
    mid_context=contexts(source,safe,(starts+ends)/2)
    curves=dict(backhand_depth=depth,backhand_time_fraction=(depth>0).astype(float))
    contacts={c['id']:c for c in plan['contacts']}
    event_contacts=sorted(safe['contacts'],key=lambda c:c['startMs'])
    event_context=contexts(source,safe,[c['startMs'] for c in event_contacts])
    curves['backhand_rate']=rate([c['startMs'] for c,ctx in zip(event_contacts,event_context) if ctx['depth']>0],ends)
    entries=entry['partitionEntries'];times=[e['endMs']-origin for e in entries];entry_context=contexts(source,safe,times)
    aim_values={k:[] for k in KAPPAS};aim_frames={k:defaultdict(list) for k in KAPPAS};affected_entries=0;witness=[]
    for e,ctx in zip(entries,entry_context):
        current=next((contacts[c] for c in e['contactIds'] if c in contacts),None)
        if current is None or e['preferredLoad'] is None or not e['observed']:continue
        hand=0 if current['finger'].startswith('L.') else 1;b=ctx['affected'][hand]
        if b>0:
            affected_entries+=1
            if len(witness)<12:witness.append(dict(timeMs=e['endMs'],positioningHand=hand,positioningContact=current['id'],arcHoldingContacts=ctx['holders'],depth=b))
        ix=int(np.clip(np.searchsorted(ends,e['endMs']-origin,side='right'),0,n-1));value=e['preferredLoad']['value']
        for k in KAPPAS:
            changed=value*(1+k*min(b,1.));aim_values[k].append(changed);aim_frames[k][ix].append(changed)
    aim_points={}
    for k in KAPPAS:
        suffix=f'k{round(100*k):03d}';key='aim_backhand_'+suffix
        curves[key]=np.asarray([float(np.mean(aim_frames[k][i])) if aim_frames[k][i] else 0. for i in range(n)])
        aim_points[key]=tail(aim_values[k],np.ones(len(aim_values[k])),.2,8.) if all(e['observed'] and e['preferredLoad'] is not None for e in entries) else None
    # Baseline production burst counts contact activations, not just tap/sky.
    rates=[rate([c['startMs'] for c in safe['contacts'] if c['finger'].startswith(side)],ends) for side in ('L.','R.')]
    excess=[np.maximum(0,r-spec['burstRate']) for r in rates]
    affected=np.asarray([ctx['affected'] for ctx in mid_context])
    # Short presses may lie between frame midpoints: retain their actual Arc
    # holder context in that frame, just as the spatial diagnostic does.
    for c,ctx in zip(event_contacts,event_context):
        ix=int(np.clip(np.searchsorted(ends,c['startMs'],side='right'),0,n-1));affected[ix]=np.maximum(affected[ix],ctx['affected'])
    for k in KAPPAS:
        curves[f'burst_backhand_k{round(100*k):03d}']=np.maximum(excess[0]*(1+k*np.minimum(affected[:,0],1)),excess[1]*(1+k*np.minimum(affected[:,1],1)))
    return curves,aim_points,dict(aimOpportunities=len(entries),affectedAimOpportunities=affected_entries,witnesses=witness,
                               modifier='Only the positioning/repeating hand opposite an actually active crossed Arc holder')


def hardcarry(source,plan,local):
    origin=source.get('timeOriginMs',0.);ends=np.asarray([e['endMs']-origin for e in local['evidence']]);objects={o['id']:o for o in source['objects']};contacts={c['id']:c for c in plan['contacts']}
    ledger,provenance=physical_input_consumptions(source,plan['report']);events=[]
    for item in ledger:
        c=contacts.get(item.get('contact'));o=objects.get(item.get('source'))
        if c and o and o['kind'] in ('tap','sky'):
            events.append(dict(timeMs=c['startMs'],finger=c['finger'],hand=0 if c['finger'].startswith('L.') else 1,contact=c['id']))
    events.sort(key=lambda e:(e['timeMs'],e['finger']));last={};repeat=np.zeros(len(events),bool)
    for i,e in enumerate(events):
        old=last.get(e['finger']);repeat[i]=old is not None and 2.<e['timeMs']-old<=PARAMETERS['sameFingerGapMs'];last[e['finger']]=e['timeMs']
    segments=plan.get('fingerPolicy',{}).get('multiFingerSegments',[])
    unused=[s for s in segments if s.get('basis')=='ergonomic' and not s.get('usedInPlan',False)]
    all_times=[e['timeMs'] for e in events];denominator=rate(all_times,ends)
    by_hand=[np.asarray([e['timeMs'] for e in events if e['hand']==h]) for h in (0,1)]
    has_extras=any(not c['finger'].endswith('.index') for c in plan['contacts']);curves={};narrow_criteria={}
    for threshold in PARAMETERS['hardcarryPressesPer2s']:
        flags=repeat.copy();ergonomic_count=0
        for i,e in enumerate(events):
            t=e['timeMs'];near=any(s['startMs']-1000<=t<=s['endMs']+1000 for s in unused)
            ts=by_hand[e['hand']];count=np.searchsorted(ts,t+1e-7)-np.searchsorted(ts,t-2000)
            same_hand=[v for v in events[max(0,i-40):i+1] if v['hand']==e['hand'] and v['timeMs']>=t-2000]
            only_index=all(v['finger'].endswith('.index') for v in same_hand)
            ergonomic=bool(count>=threshold and only_index and (near or has_extras))
            flags[i]|=ergonomic;ergonomic_count+=ergonomic
        numerator=rate(all_times,ends,flags.astype(float));suffix='' if threshold==12 else '_N16'
        curves['hardcarry_rate'+suffix]=numerator
        curves['hardcarry_fraction'+suffix]=np.divide(numerator,denominator,out=np.zeros_like(numerator),where=denominator>0)
        narrow_criteria[str(threshold)]=dict(flaggedPresses=int(flags.sum()),ergonomicContextPresses=int(ergonomic_count))
    policy=plan.get('fingerPolicy',{});cost=plan.get('measurements',{}).get('cost',{})
    return curves,dict(physicalPresses=len(events),rapidSameFingerPresses=int(repeat.sum()),
                       contactsPerFinger=dict(Counter(c['finger'] for c in plan['contacts'])),
                       multiFingerSegments=dict(Counter((s.get('basis','unknown')+('/used' if s.get('usedInPlan') else '/unused')) for s in segments)),
                       extraEpisodes=len(policy.get('extraEpisodes',[])),executionWork=cost,criteria=narrow_criteria,
                       physicalProvenance=provenance,semantics='Observed chosen-plan repetition, not proof of avoidable human effort')


def measure(source,plan,text,base,spec):
    local=measure_local(source,plan,base,spec)
    entry=entry_measure(source,plan,text,local,spec['entryControl'])
    coord_curves,coord_audit=coordination(source,plan,local)
    back_curves,aim_points,back_audit=backhand(source,plan,local,entry,spec)
    hard_curves,hard_audit=hardcarry(source,plan,local)
    curves=dict(coord_curves,**back_curves,**hard_curves)
    dt=np.asarray([(e['endMs']-e['startMs'])/1000 for e in base['evidence']])
    known=np.asarray([e['values']['aim'] is not None for e in local['evidence']])
    for key,curve in curves.items():
        if not key.startswith('coordination_rate'):curve[~known]=np.nan
    features={key:tail(values,dt,.2,4.) if np.isfinite(values).all() else None for key,values in curves.items()}
    features.update(aim_points)
    old_aim=entry['partitionPreferredAim'](-math.inf,math.inf)['value'];old_arc=entry['arc'](-math.inf,math.inf)['value']
    old_burst=tail([e['values']['burst'] or 0. for e in local['evidence']],dt,.2,4.) if known.all() else None
    old_coord=irregular(source,plan,local)['aggregate']()['value']
    baseline=dict(aim=old_aim,arc=old_arc,burst=old_burst,coordination=old_coord)
    delta={key:abs(value-base['features'][key]) if value is not None and base['features'][key] is not None else 0. if value is base['features'][key] else None for key,value in baseline.items()}
    if any(v is None or v>1e-9 for v in delta.values()):raise ValueError('Frozen hand baseline does not reproduce: '+str(delta))
    return dict(version=VERSION,features=features,curves={k:[float(x) if np.isfinite(x) else None for x in v] for k,v in curves.items()},
                baseline=baseline,baselineDifferences=delta,audit=dict(coordination=coord_audit,backhand=back_audit,hardcarry=hard_audit))
