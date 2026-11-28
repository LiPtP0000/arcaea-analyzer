"""Local support in a frozen B replay; no search or judgment-rule changes.

Complete local input coverage is weaker than a complete technique explanation.
It permits measuring the supplied path in a segment, not declaring that path
optimal or human validated. Unknown intervals always remain null.
"""
from collections import Counter,defaultdict
import math
import numpy as np
from arcaea.demands.independent import HAND,hand_series,tail

VERSION='fixed-replay-local-support/1'


def _interval(item,objects,contacts):
    if 'startMs' in item:
        return float(item['startMs']),float(item.get('endMs',item['startMs']))
    if 'timeMs' in item:return float(item['timeMs']),float(item['timeMs'])
    if item.get('contact') in contacts:
        c=contacts[item['contact']];return c['startMs'],c['endMs']
    sources=[objects[s] for s in item.get('sources',[]) if s in objects]
    if sources:return min(s['timeMs'] for s in sources),max(s['endMs'] for s in sources)
    return None


def local_support(source,plan,evidence,context_seconds=2.):
    """Read saved checker evidence and independently reconcile its hit IDs.

    Current rules are never loaded. Ordinary precision-risk warnings are
    reported, not converted into a difficulty feature or a missing hit.
    """
    origin=source.get('timeOriginMs',0);starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence]);mask=np.ones(len(starts),bool)
    objects={o['id']:o for o in source['objects']};contacts={c['id']:c for c in plan['contacts']};dirty=[];unlocated=[]
    def reject(item,reason):
        interval=_interval(item,objects,contacts)
        if interval is None or not all(math.isfinite(t) for t in interval):unlocated.append(reason);return
        a,b=interval;dirty.append(dict(startMs=min(a,b),endMs=max(a,b),reason=reason))
    report=plan['report']
    for item in report.get('issues',[])+report.get('sourceIssues',[])+report.get('timelineAudit',{}).get('ambiguities',[]):reject(item,item.get('rule',item.get('kind','saved-unresolved')))
    judgments={j['id']:j for j in source['judgments']};hits=report.get('judgmentHits',[]);count=Counter(h['judgment'] for h in hits);by_id={h['judgment']:h for h in hits}
    for j in judgments.values():
        hit=by_id.get(j['id']);valid=hit is not None and count[j['id']]==1 and hit.get('source')==j['source'] and hit.get('contact') in contacts
        if valid:
            c=contacts[hit['contact']];valid=c['startMs']-1e-7<=hit['timeMs']<=c['endMs']+1e-7
        if not valid:
            windows=j.get('contactWindows',[]);a=min((w[0] for w in windows),default=j['timeMs']);b=j.get('deadlineMs',j['timeMs'])
            reject(dict(startMs=a,endMs=b),'missing-or-inconsistent-source-hit')
    for hit in hits:
        if hit['judgment'] not in judgments:unlocated.append('unknown-source-judgment-hit')
    episodes={e['contact']:e for e in plan.get('fingerPolicy',{}).get('extraEpisodes',[])}
    invalid_contacts=[]
    for c in plan['contacts']:
        path=c.get('path',[]);times=[p['timeMs'] for p in path]
        valid=bool(path) and all(math.isfinite(v) for p in path for v in [p['timeMs'],*p['point']]) and all(b>=a for a,b in zip(times,times[1:])) and c['endMs']>=c['startMs']
        if not valid:invalid_contacts.append(c['id']);reject(c,'malformed-contact-path')
        if c['finger'] not in ('L.index','R.index'):
            ep=episodes.get(c['id'],{});admitted=ep.get('status','').startswith('necessary-') and bool(ep.get('certificates'))
            if not admitted:reject(c,'unadmitted-extra-finger-contact')
    if unlocated:mask[:]=False
    context=context_seconds*1000
    for d in dirty:mask&=~((starts<d['endMs']+context)&(ends>d['startMs']-context))
    risks=np.zeros(len(mask),int)
    for item in report.get('warnings',[]):
        interval=_interval(item,objects,contacts)
        if interval:
            a,b=interval;risks+=((starts<b+context)&(ends>a-context))
    return dict(mask=mask,dirty=dirty,unlocated=unlocated,risks=risks,invalidContacts=invalid_contacts,
        origin=origin,starts=starts,ends=ends,contextSeconds=context_seconds)


def measure_local(source,plan,base,spec,context_seconds=2.):
    support=local_support(source,plan,base['evidence'],context_seconds)
    starts,ends=support['starts'],support['ends'];mask=support['mask'];dt=(ends-starts)/1000
    # Invalid paths are excluded from numerical interpolation, and their spans
    # are already unknown in the observation mask. They are never treated as
    # absent physical demand.
    safe_plan=dict(plan,contacts=[c for c in plan['contacts'] if c['id'] not in support['invalidContacts']])
    direct={k:np.asarray([e['values'][k] for e in base['evidence']]) for k in ('density','occupation','multi_required')}
    traces=defaultdict(list);arrays,opportunities,moves=hand_series(source,safe_plan,starts,ends,direct,spec,traces)
    finite=np.logical_and.reduce([np.isfinite(v) for v in arrays.values()]);mask=mask&finite
    prefix=np.logical_and.accumulate(mask)
    masks={k:(prefix if k=='endurance' else mask).copy() for k in HAND}
    for move in moves:
        # A contact-to-contact movement depends on its actual release/arrival
        # boundary, even if that boundary is earlier than the clip window.
        a,b=move['startMs'],move['timeMs'];move['observed']=bool(mask[move['frame']]) and not support['unlocated'] and not any(a<=d['endMs'] and b>=d['startMs'] for d in support['dirty'])
        move['startMs']+=support['origin'];move['timeMs']+=support['origin']
    by_frame=defaultdict(list)
    for m in moves:by_frame[m['frame']].append(m)
    source_ids=defaultdict(set);judgment_ids=defaultdict(list)
    for h in plan['report'].get('judgmentHits',[]):
        i=int(np.clip(np.searchsorted(ends,h['timeMs'],side='right'),0,len(ends)-1))
        source_ids[i].add(h['source']);judgment_ids[i].append(h['judgment'])
    evidence=[]
    for i,e in enumerate(base['evidence']):
        evidence.append(dict(startMs=e['startMs'],endMs=e['endMs'],values={k:float(arrays[k][i]) if masks[k][i] else None for k in HAND},
            sourceIds=sorted(source_ids[i]),judgmentIds=judgment_ids[i],contactIds=sorted(set(traces[i])),riskFlags=int(support['risks'][i]),aimMoves=by_frame[i]))
    return dict(version=VERSION,evidence=evidence,summary={k:dict(observedSeconds=float(dt[masks[k]].sum()),totalSeconds=float(dt.sum()),
        wholeChartObserved=bool(masks[k].all()),observedTail=tail(arrays[k][masks[k]],dt[masks[k]],spec['tailFraction'],spec['minimumSupportSeconds']) if masks[k].any() else None) for k in HAND},
        contactSources={c['id']:sorted({h['source'] for h in plan['report'].get('judgmentHits',[]) if h['contact']==c['id']}) for c in plan['contacts']},
        sourceLedger=dict(expected=len(source['judgments']),hitEntries=len(plan['report'].get('judgmentHits',[]))),
        unlocalized=support['unlocated'],dirtyIntervals=support['dirty'],invalidContacts=support['invalidContacts'],contextSeconds=context_seconds,
        scope='Numerical demand of fixed paths in locally covered intervals; not full technique explanation or human-optimal execution',
        globalQuality=base['quality'])


def clip(record,part,axis,spec):
    a=part.get('focusStartMs',part.get('startMs',0.));b=part.get('focusEndMs',part.get('endMs',math.inf))
    selected=[e for e in record['evidence'] if e['endMs']>a and e['startMs']<b]
    if not selected:return dict(value=None,reason='empty-fixed-clip',observedSeconds=0.,seconds=0.)
    seconds=[max(0,min(b,e['endMs'])-max(a,e['startMs']))/1000 for e in selected];known=[e['values'][axis] is not None for e in selected]
    observed=sum(dt for dt,k in zip(seconds,known) if k)
    if not all(known):return dict(value=None,reason='unresolved-local-context',observedSeconds=observed,seconds=sum(seconds))
    if axis=='aim':
        moves=[m for e in selected for m in e['aimMoves'] if a<=m['timeMs']<b]
        if any(not m['observed'] for m in moves):return dict(value=None,reason='unresolved-movement-boundary',observedSeconds=observed,seconds=sum(seconds))
        values=[m['value'] for m in moves];value=tail(values,np.ones(len(values)),spec['tailFraction'],8.)
    else:value=tail([e['values'][axis] for e in selected],seconds,spec['tailFraction'],spec['minimumSupportSeconds'])
    return dict(value=value,reason=None,observedSeconds=observed,seconds=sum(seconds),
                startMs=a,endMs=b,contactIds=sorted({c for e in selected for c in e['contactIds']}))
