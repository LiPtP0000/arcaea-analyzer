"""Offline A measurements. Never solve, repair, reprice, or select B with labels.

Missing execution measurements stay null. This module deliberately does not
import the production extractor, model selector, registry, or review writer.
"""
from __future__ import annotations
from collections import Counter, defaultdict
import math
import numpy as np
from arcaea.aff.transforms import parse_text

VERSION = 'independent-demand-timeline/6'
DIRECT = ('density', 'occupation', 'trajectory', 'rhythm', 'reading', 'multi_required')
HAND = ('burst', 'aim', 'arc', 'coordination', 'multi', 'endurance')
DEFAULTS = dict(stepSeconds=.25, windowSeconds=2., tailFraction=.2,
                minimumSupportSeconds=4., fatigueLoadSeconds=30.,
                fatigueRecoverySeconds=4., freshSeconds=3., fatigueRateReference=8.,
                targetWidth=.5, movementFloorSeconds=.035, burstRate=5.)


def tail(values, seconds, fraction=.2, minimum=4.):
    """Upper-tail mean with at least four seconds of evidence, no peak term.

    Short clips are padded by *known absent time* only for this aggregation.
    Missing measurements are never passed to this function.
    """
    values=np.asarray(values,float); seconds=np.asarray(seconds,float)
    if not len(values) or not seconds.sum(): return 0.
    budget=max(minimum, fraction*seconds.sum()); remaining=budget; mass=0.
    for i in np.argsort(-values,kind='stable'):
        used=min(remaining,seconds[i]);mass+=used*values[i];remaining-=used
        if remaining<=1e-12:break
    return float(mass/budget)


def history_increment(power, challenge, seconds, spec):
    """Historical vs fresh restart under identical recent forcing.

    The fresh counterfactual starts at zero freshSeconds before each endpoint.
    Exact exponential integration on the measurement grid; recovery also acts
    during quiet periods. Only extra history multiplies the local challenge.
    """
    power=np.asarray(power,float);challenge=np.asarray(challenge,float)
    driver=power/(spec['fatigueRateReference']+power)
    states=np.zeros(len(driver)+1);out=np.zeros(len(driver));edges=np.r_[0,np.cumsum(seconds)]
    def advance(state,u,dt):
        tau=spec['fatigueLoadSeconds'] if u>=state else spec['fatigueRecoverySeconds']
        return u+(state-u)*math.exp(-dt/tau)
    for i,u in enumerate(driver):
        states[i+1]=advance(states[i],u,seconds[i])
        cutoff=max(0.,edges[i+1]-spec['freshSeconds']);j=max(0,int(np.searchsorted(edges,cutoff,side='right')-1))
        cold=0.
        for k in range(j,i+1):cold=advance(cold,driver[k],edges[k+1]-max(edges[k],cutoff))
        out[i]=max(0.,states[i+1]-cold)*challenge[i]
    return out


def quality(row,plan):
    report=plan.get('report',{});finger=plan.get('fingerPolicy',{})
    errors=report.get('counts',{}).get('error',10**9)
    ambiguous=len(report.get('timelineAudit',{}).get('ambiguities',[]))
    replay=errors==0 and ambiguous==0 and report.get('coverage',0)>=1-1e-10 and finger.get('accepted',False)
    explained=row.get('explanationStatus')=='trace-complete'
    # Complete explanation is a distinct, stricter tier, never inferred from replay.
    return dict(tier='explained' if replay and explained else 'replay-only' if replay else 'unreliable',
                usable=replay, explanationComplete=explained, errors=errors, ambiguities=ambiguous,
                coverage=report.get('coverage',0), risks=report.get('counts',{}).get('risk',0),
                fingerStatus=finger.get('status'), executionWeight=1. if replay and explained else .75 if replay else .35)


def _rhythm(times,bpm,ends,window):
    """Conditional organisation, not note rate. Equal IOIs have a real zero."""
    out=np.zeros(len(ends));times=np.asarray(times);bpm=np.asarray(bpm)
    if len(times)<3:return out
    gaps=np.diff(times);beats=gaps*bpm[1:]/60000
    # 2ms source rounding is below the token resolution.
    tokens=np.round(np.log2(np.maximum(beats,1e-6))*8).astype(int)
    for i,end in enumerate(ends):
        hi=np.searchsorted(times,end,side='left');lo=max(1,hi-33)
        tok=tokens[lo-1:hi-1];gs=gaps[lo-1:hi-1];bs=beats[lo-1:hi-1]
        if len(tok)<2:continue
        # A long silence marks a phrase boundary rather than an exotic rhythm.
        cuts=np.flatnonzero(gs>max(1000,4*np.median(gs)))
        if len(cuts):tok=tok[cuts[-1]+1:];bs=bs[cuts[-1]+1:]
        if len(tok)<2:continue
        entropy=0.;counts=defaultdict(Counter)
        for a,b in zip(tok[:-1],tok[1:]):counts[int(a)][int(b)]+=1
        for c in counts.values():
            n=sum(c.values());entropy+=n*sum(-v/n*math.log2(v/n) for v in c.values())/max(1,len(tok)-1)
        metrical=np.abs(np.log2(np.maximum(bs,1e-6))-np.round(np.log2(np.maximum(bs,1e-6))))
        irregular=float(np.mean(np.maximum(0.,metrical-.03)))
        # Conditional surprise is attenuated until repeated transitions exist.
        out[i]=entropy*min(1.,len(tok)/16)+irregular
    return out


def _presentation(text,objects,ends,origin):
    """AFF-only presentation proxies; unsupported display semantics are flagged.

    These are not a recreation of the renderer: occlusion is geometric overlap
    among concurrently visible targets, expressed as a *fraction*, not count.
    """
    program=parse_text(text);timings={0:[]};display=[];unknown=[];group_id=0
    def walk(nodes,group=0,noinput=False):
        nonlocal group_id
        for node in nodes:
            k=node['kind']
            if k=='timinggroup':
                group_id+=1;g=group_id;timings[g]=[]
                args=node['args'].strip()
                if args and args!='noinput':unknown.append('timinggroup:'+args)
                walk(node['nodes'],g,noinput or 'noinput' in args);continue
            a=node['args']
            if k=='timing':timings[group].append((float(a[0])-origin,float(a[1])))
            elif k in ('camera','scenecontrol'):
                display.append((float(a[0])-origin,k))
                unknown.append(k+(':'+a[1] if k=='scenecontrol' and len(a)>1 else ''))
    walk(program['nodes'])
    for events in timings.values():events.sort()
    root=timings[0] or [(0.,120.)]
    # Dominant root tempo by duration within actual chart, no timing count proxy.
    lower=min((o['timeMs'] for o in objects),default=0);upper=max((o['endMs'] for o in objects),default=1)
    durations=Counter()
    for j,(t,b) in enumerate(root):durations[b]+=max(0,min(upper,root[j+1][0] if j+1<len(root) else upper)-max(lower,t))
    base=max(durations,key=durations.get) if durations else 120.;base=abs(base) or 120.
    slow=np.zeros(len(ends));sv=np.zeros(len(ends));occlusion=np.zeros(len(ends));camera=np.zeros(len(ends))
    for i,end in enumerate(ends):
        visible=[o for o in objects if end-2000<=o['timeMs']<end]
        if not visible:continue
        slow_v=[];sv_v=[]
        points=np.asarray([o['point'] for o in visible]);t=np.asarray([o['timeMs'] for o in visible])
        overlaps=(np.linalg.norm(points[:,None]-points[None,:],axis=2)<.08)&(np.abs(t[:,None]-t[None,:])>25)
        blocked=int(overlaps.any(axis=1).sum())
        for o in visible:
            events=timings.get(o['group'],[]) or root
            vals=[b for t,b in events if o['timeMs']-500<=t<=o['timeMs']]
            previous=[b for t,b in events if t<=o['timeMs']-500]
            vals=([previous[-1]] if previous else [events[0][1]])+vals
            speeds=np.asarray(vals)/base
            slow_v.append(max(0.,math.log(.75/max(.05,abs(speeds[-1])))) if speeds[-1]!=0 else 0.)
            sv_v.append(float(np.mean(np.abs(np.diff(speeds)))) if len(speeds)>1 else 0.)
        slow[i]=np.mean(slow_v);sv[i]=np.mean(sv_v);occlusion[i]=blocked/len(visible)
        camera[i]=min(1.,sum(end-2000<=t<end for t,k in display)/4)
    return slow+sv+occlusion+camera,dict(unsupportedPresentation=sorted(set(unknown)),
        approximation='Timing ratios, projected overlap fraction and presentation-event exposure; not an official renderer')


def _arc_points(o,ts):
    g=o['geometry'];s=np.clip((ts-o['timeMs'])/max(1e-8,o['endMs']-o['timeMs']),0,1)
    curve=g['curve']
    def ease(k):return np.sin(s*np.pi/2) if k=='i' else 1-np.cos(s*np.pi/2)
    if curve=='b':q=s*s*(3-2*s);sx=sy=q
    elif curve in ('si','so'):sx=ease(curve[-1]);sy=s
    elif curve in ('sisi','siso','sosi','soso'):sx=ease(curve[1]);sy=ease(curve[3])
    else:sx=sy=s
    return np.c_[g['x0']+(g['x1']-g['x0'])*sx,
                  (1+4.5*(g['y0']+(g['y1']-g['y0'])*sy))/8.5]


MULTI_CONTROL_DEFAULTS=dict(hitWindowPaddingMs=26.,velocityHalfWindowMs=10.,precisionFloorWidth=.01,skyWidthFactor=.8,entryWindowMs=500.,entryWeight=.1,entryLimit=4.)


def multi_control(source,plan,starts,ends,necessary,spec,certificate_contacts_only=False,parameters=None,contact_ids_by_certificate=None):
    """Evaluate every certified interval, including short no-roll packets."""
    n=len(starts);mid=(starts+ends)/2;result=np.zeros(n);objects={o['id']:o for o in source['objects']};by_contact=defaultdict(list)
    for h in plan['report'].get('judgmentHits',[]):by_contact[h['contact']].append(h)
    contacts=plan['contacts'];p=dict(MULTI_CONTROL_DEFAULTS if parameters is None else parameters)
    for certificate in plan.get('fingerPolicy',{}).get('certificates',[]):
        a,b=certificate['startMs'],certificate['endMs'];sources=set(certificate.get('sources',[]))
        explicit=(contact_ids_by_certificate or {}).get(certificate.get('id'))
        selected_contacts=([c for c in contacts if c['id'] in explicit] if explicit is not None else [c for c in contacts if any(h.get('source') in sources and a-p['hitWindowPaddingMs']<=h['timeMs']<=b+p['hitWindowPaddingMs'] for h in by_contact[c['id']])]) if certificate_contacts_only else contacts
        indices=np.flatnonzero((starts<max(b,a+1e-6))&(ends>a))
        for ix in indices:
            t=float(np.clip(mid[ix],a,b));active={};precision=[]
            for c in selected_contacts:
                matched=[h for h in by_contact[c['id']] if h.get('source') in sources and a-p['hitWindowPaddingMs']<=h['timeMs']<=b+p['hitWindowPaddingMs']]
                if not matched and not c['startMs']<=t<c['endMs']:continue
                sample=t if c['startMs']<=t<c['endMs'] else float(min(matched,key=lambda h:abs(h['timeMs']-t))['timeMs'])
                ts=np.asarray([p['timeMs'] for p in c['path']]);ps=np.asarray([p['point'] for p in c['path']])
                if not len(ts):continue
                point=np.array([np.interp(sample,ts,ps[:,k]) for k in range(2)])
                half=p['velocityHalfWindowMs'];speed=np.array([(np.interp(sample+half,ts,ps[:,k])-np.interp(sample-half,ts,ps[:,k]))/(2*half/1000) for k in range(2)])
                active[c['finger']]=(c['finger'],point,speed)
                precision.extend(max(0.,math.log2(1/max(p['precisionFloorWidth'],objects[h['source']].get('width',1.)*(p['skyWidthFactor'] if objects[h['source']]['kind'] in ('sky','arc') else 1.)))) for h in matched if h['source'] in objects)
            active=list(active.values());extra=min(necessary[ix],max(0,len(active)-2))
            if not extra:continue
            spans=[];motions=[]
            for h in ('L.','R.'):
                cs=[v for v in active if v[0].startswith(h)]
                for i in range(len(cs)):
                    for j in range(i):
                        spans.append(float(np.linalg.norm(cs[i][1]-cs[j][1])))
                        motions.append(float(np.linalg.norm(cs[i][2]-cs[j][2])))
            fingers={v[0] for v in active}
            entry=sum(abs(c['startMs']-t)<p['entryWindowMs'] or abs(c['endMs']-t)<p['entryWindowMs'] for c in selected_contacts if c['finger'] in fingers)
            value=extra*(math.log2(1+max(spans,default=0)/spec['targetWidth'])+math.log2(1+max(motions,default=0))+
                         float(np.mean(precision) if precision else 0)+p['entryWeight']*min(entry,p['entryLimit']))
            result[ix]=max(result[ix],value)
    return result


def apply_aff_reading(record,facts,spec):
    """Replace the rejected overlap proxy by AFF-only visual recognition facts.

    Occlusion contributes through lost final clear lead, rather than also
    counting every earlier overlap as new difficulty. Bounded remaining-time
    error uses RMS within each window. Color conflict is averaged in physical
    time, independently of opportunity density and BPM notation.
    """
    if facts.get('executionSearchUsed') is not False:raise ValueError('AFF-only reading facts must not use execution search')
    native=facts['reading'];visual=native['visual']['perNote'];late=native['lateRows']
    if len(visual)!=len(late):raise ValueError('Visual and scroll opportunity ledgers differ')
    opportunities=[];origin=facts.get('timeOriginMs',0)
    for a,b in zip(visual,late):
        if abs(a['time']-b['time'])>1e-6 or a['group']!=b['group']:raise ValueError('Mismatched visual/scroll opportunity')
        lost=max(0.,1-a['clearLeadMs']/500)
        value=b['slow']+b['sv']+lost
        opportunities.append((a['time']+origin,value,b.get('sv',0.)))
    times=np.asarray([v[0] for v in opportunities]);loads=np.asarray([v[1] for v in opportunities]);order=np.argsort(times,kind='stable');times=times[order];loads=loads[order]
    sv=np.asarray([v[2] for v in opportunities])[order]
    prefix=np.r_[0,np.cumsum(loads)];svsum=np.r_[0,np.cumsum(sv)];svsquare=np.r_[0,np.cumsum(sv**2)]
    color=native.get('colorSideRows',[])
    color_start=np.asarray([r['time']+origin for r in color]);color_end=np.asarray([r['end']+origin for r in color]);color_load=np.asarray([r.get('conflict',0.) for r in color])
    values=[];seconds=[]
    for e in record['evidence']:
        hi=np.searchsorted(times,e['endMs'],side='left');lo=np.searchsorted(times,e['endMs']-1000*spec['windowSeconds'],side='left')
        value=float((prefix[hi]-prefix[lo])/(hi-lo)) if hi>lo else 0.
        if hi>lo:
            # RMS retains brief bounded arrival-prediction shocks; constant SV gives zero.
            value+=max(0.,float(np.sqrt(max(0.,(svsquare[hi]-svsquare[lo])/(hi-lo)))-(svsum[hi]-svsum[lo])/(hi-lo)))
        duration=np.maximum(0.,np.minimum(color_end,e['endMs'])-np.maximum(color_start,e['endMs']-1000*spec['windowSeconds']))
        value+=float(duration@color_load/(1000*spec['windowSeconds']))
        e['values']['reading']=value;values.append(value);seconds.append((e['endMs']-e['startMs'])/1000)
    record['features']['reading']=tail(values,seconds,spec['tailFraction'],spec['minimumSupportSeconds'])
    record['version']='independent-demand-timeline/4';record['presentation'].update(method='aff-remaining-time-color-side-rms/2',
        approximation='Existing AFF scroll and projected visibility engine; final clear lead plus bounded time-prediction error. Not the official renderer.',
        factsArtifact='aff-reading.json.gz',opportunities=len(opportunities))
    return record


def musical_rhythm(onsets,anchors,ends):
    """Supported context organisation under the AFF musical-tempo reference."""
    times=[]
    for t in sorted(onsets):
        if not times or t-times[-1]>2:times.append(t)
    times=np.asarray(times,float);result=np.zeros(len(ends))
    if len(times)<3:return result
    a=np.asarray([[v['time'],v['bpm'],v['beat']] for v in anchors],float)
    indices=np.maximum(0,np.searchsorted(a[:,0],times,side='right')-1)
    beats=a[indices,2]+(times-a[indices,0])*a[indices,1]/60000
    gaps=np.diff(times);bgaps=np.diff(beats)
    for frame,end in enumerate(ends):
        hi=np.searchsorted(times,end,side='left');lo=max(1,hi-33);tokens=[];metrical=[]
        for j in range(lo,hi):
            gap=gaps[j-1];b=bgaps[j-1]
            if gap>max(1000.,4*np.median(gaps[max(0,j-32):j])):
                tokens.clear();metrical.clear();continue
            if gap<=10 or b<=0:continue
            snap=math.floor(b*48+.5)/48
            if snap>0 and abs(b-snap)<=b*2/gap+1e-9:b=snap
            lg=math.log2(b);tokens.append(math.floor(lg*12+.5))
            metrical.append(min(1.,max(0.,abs(lg-math.floor(lg+.5))-2/gap/math.log(2))/.4))
        if len(tokens)<2:continue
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
        # Equal intervals have no entropy; sparse context evidence attenuates
        # its own uncertainty rather than creating a near-constant offset.
        result[frame]=min(1.,len(tokens)/16)*float(np.mean(uncertainty))+float(np.mean(metrical))
    return result


def apply_aff_rhythm(record,facts,spec):
    if facts.get('executionSearchUsed') is not False:raise ValueError('Musical facts must be AFF-only')
    ends=np.asarray([e['endMs']-facts.get('timeOriginMs',0) for e in record['evidence']]);anchors=facts['rhythm']['pattern']['tempo']['anchors']
    values=musical_rhythm(facts['onsets'],anchors,ends);seconds=[]
    for e,value in zip(record['evidence'],values):e['values']['rhythm']=float(value);seconds.append((e['endMs']-e['startMs'])/1000)
    record['features']['rhythm']=tail(values,seconds,spec['tailFraction'],spec['minimumSupportSeconds'])
    record['version']='independent-demand-timeline/5';record['rhythmMethod']='musical-beat-supported-context/1';return record


def local_multi(record,source,plan,spec,apply=False):
    """Read existing replay evidence; never invent or replay a B certificate.

    A chart may have incomplete arcs elsewhere while all of its certified extra
    finger episodes already replay. Only complete coverage of those known
    episodes permits a chart-level *certified-episode* multi intensity.
    Partial episodes are diagnostic only, with unknown intervals excluded.
    """
    certificates=plan.get('fingerPolicy',{}).get('certificates',[]);report=plan['report'];issues=report.get('issues',[])+report.get('sourceIssues',[])+report.get('timelineAudit',{}).get('ambiguities',[])+report.get('warnings',[])
    hits=report.get('judgmentHits',[]);clean=[];rejected=[]
    for c in certificates:
        a,b=c['startMs'],c['endMs'];blocked=any(e.get('startMs',-1e30)<=b+2000 and e.get('endMs',1e30)>=a-2000 for e in issues)
        down=set(c.get('downSources',[]));actual={h.get('source') for h in hits if a-26<=h['timeMs']<=b+26}
        episodes=[e for e in plan.get('fingerPolicy',{}).get('extraEpisodes',[]) if c.get('id') in e.get('certificates',[])]
        admitted=bool(episodes) and all(e.get('status','').startswith('necessary-') for e in episodes)
        if not blocked and down<=actual and admitted:clean.append(c)
        else:rejected.append(dict(certificate=c.get('id'),reason='Saved issue/ambiguity/risk within two seconds, missing certified source hit, or unadmitted extra-finger episode'))
    evidence=record['evidence'];origin=source.get('timeOriginMs',0);starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence]);dt=(ends-starts)/1000
    necessary=np.asarray([e['values']['multi_required'] for e in evidence]);values=multi_control(source,plan,starts,ends,necessary,spec) if clean else None
    selected=np.zeros(len(dt),bool)
    for c in clean:selected|=(starts<max(c['endMs'],c['startMs']+1e-6))&(ends>c['startMs'])
    observed=tail(values[selected],dt[selected],spec['tailFraction'],spec['minimumSupportSeconds']) if values is not None and selected.any() else None
    complete=bool(certificates) and len(clean)==len(certificates)
    if apply and complete and record['features']['multi'] is None:
        record['features']['multi']=tail(values,dt,spec['tailFraction'],spec['minimumSupportSeconds'])
        for e,v in zip(evidence,values):e['values']['multi']=float(v)
        record.setdefault('featureAvailability',{})['multi']='All known Source-certified extra-finger episodes pass local fixed-replay checks; other mechanisms remain missing'
    return dict(certificates=len(certificates),cleanCertificates=len(clean),allKnownEpisodesReplayed=complete,
        observedIntensity=observed,observedSeconds=float(dt[selected].sum()),rejected=rejected,
        semantics='Conditional fixed-replay evidence in Source-certified episodes; not a complete whole-chart or human-optimal hand explanation',
        clean=[dict(id=c.get('id'),startMs=c['startMs']+origin,endMs=c['endMs']+origin,sources=c.get('sources',[])) for c in clean])


def hand_series(source,plan,starts,ends,direct,spec,traces=None):
    """Physical measurements on a supplied plan; caller owns reliability masks.

    This function never certifies or repairs the plan. Unreliable provisional
    values must be masked before they are exposed as observations.
    """
    objects=[o for o in source['objects'] if not o.get('auxiliary',False)]
    starts=np.asarray(starts);ends=np.asarray(ends);dt=(ends-starts)/1000;mid=(starts+ends)/2;n=len(dt)
    rate=np.asarray(direct['density']);occ=np.asarray(direct['occupation']);necessary=np.asarray(direct['multi_required'])
    window=spec['windowSeconds']*1000
    traces=defaultdict(list) if traces is None else traces
    contacts=plan.get('contacts',[]);by_finger=defaultdict(list);objects_by_id={o['id']:o for o in objects}
    hand_onsets=[[],[]];aim_events=defaultdict(list);aim_moves=[];burst=np.zeros(n);aim=np.zeros(n);arc=np.zeros(n)
    count=np.zeros((n,2));position=np.zeros((n,2,2));vel=np.zeros((n,2,2));multi=np.zeros(n)
    active_by_frame=defaultdict(list)
    hits=plan['report'].get('judgmentHits',[]);by_contact=defaultdict(list)
    for hit in hits:by_contact[hit['contact']].append(hit)
    for c in contacts:
        by_finger[c['finger']].append(c);h=0 if c['finger'].startswith('L.') else 1
        hand_onsets[h].append(c['startMs']);path=c['path']
        ts=np.asarray([p['timeMs'] for p in path]);ps=np.asarray([p['point'] for p in path])
        if not len(ts):continue
        ids=np.flatnonzero((mid>=c['startMs'])&(mid<c['endMs']))
        points=np.c_[np.interp(mid[ids],ts,ps[:,0]),np.interp(mid[ids],ts,ps[:,1])]
        speeds=np.c_[(np.interp(mid[ids]+10,ts,ps[:,0])-np.interp(mid[ids]-10,ts,ps[:,0]))/.02,
                     (np.interp(mid[ids]+10,ts,ps[:,1])-np.interp(mid[ids]-10,ts,ps[:,1]))/.02]
        count[ids,h]+=1;position[ids,h]+=points;vel[ids,h]+=speeds
        arcs=list({v['source']:objects_by_id[v['source']] for v in by_contact[c['id']] if v.get('source') in objects_by_id and objects_by_id[v['source']]['kind']=='arc'}.values())
        for j,ix in enumerate(ids):
            active_by_frame[int(ix)].append((c['finger'],points[j],speeds[j]))
            traces[int(ix)].append(c['id'])
            if any(o['timeMs']<=mid[ix]<o['endMs'] for o in arcs):
                # Normal acceleration adds control of bends, not entry jumps.
                before=np.array([np.interp(mid[ix]-20,ts,ps[:,k]) for k in range(2)])
                after=np.array([np.interp(mid[ix]+20,ts,ps[:,k]) for k in range(2)])
                acceleration=(after-2*points[j]+before)/.02**2
                v=speeds[j];normal=abs(v[0]*acceleration[1]-v[1]*acceleration[0])/(np.linalg.norm(v)+1e-9)
                arc[ix]+=math.log2(1+np.linalg.norm(v)/spec['targetWidth'])+.15*math.log2(1+normal)
    hand_rates=[]
    for h in (0,1):
        t=np.sort(hand_onsets[h]);r=(np.searchsorted(t,ends)-np.searchsorted(t,ends-window))/spec['windowSeconds'];hand_rates.append(r)
        burst=np.maximum(burst,np.maximum(0,r-spec['burstRate']))
    for finger,cs in by_finger.items():
        cs.sort(key=lambda c:c['startMs'])
        for previous,current in zip(cs[:-1],cs[1:]):
            if not previous['path'] or not current['path']:continue
            available=max(spec['movementFloorSeconds'],(current['startMs']-previous['endMs'])/1000)
            distance=np.linalg.norm(np.asarray(current['path'][0]['point'])-previous['path'][-1]['point'])
            consumed=[objects_by_id[h['source']] for h in by_contact[current['id']] if h.get('source') in objects_by_id]
            width=spec['targetWidth']*min((o.get('width',1.)*(.8 if o['kind'] in ('sky','arc') else 1.) for o in consumed),default=1.)
            bits=math.log2(1+distance/max(.01,width));value=bits/available
            ix=int(np.clip(np.searchsorted(ends,current['startMs'],side='right'),0,n-1))
            aim_events[ix].append(value);traces[ix].extend([previous['id'],current['id']])
            aim_moves.append(dict(frame=ix,value=float(value),previous=previous['id'],contact=current['id'],startMs=previous['endMs'],timeMs=current['startMs'],distance=float(distance),width=float(width),availableSeconds=float(available)))
    for ix,values in aim_events.items():aim[ix]=float(np.mean(values))
    position=np.divide(position,count[:,:,None],out=np.zeros_like(position),where=count[:,:,None]>0)
    both=(count[:,0]>0)&(count[:,1]>0)
    cross=np.maximum(0,position[:,0,0]-position[:,1,0])
    norm=np.linalg.norm(vel,axis=2);different=np.linalg.norm(vel[:,0]-vel[:,1],axis=1)/(norm.sum(1)+.1)
    # The dependency gate needs both hands; two independent speeds are absent.
    coord=both*(cross+.5*different*np.minimum(1,np.minimum(norm[:,0],norm[:,1])))
    # Brief discrete actions can fall between grid midpoints. Evaluate their
    # inter-hand geometry at actual input events as well as held intervals.
    last=[None,None];previous_cross=0.
    for c in sorted(contacts,key=lambda c:c['startMs']):
        h=0 if c['finger'].startswith('L.') else 1;last[h]=c
        if last[1-h] is None or c['startMs']-last[1-h]['endMs']>300:continue
        points=[np.asarray(v['path'][0]['point']) for v in last]
        crossed=max(0.,points[0][0]-points[1][0]);dependency=crossed+abs(crossed-previous_cross)
        ix=int(np.clip(np.searchsorted(ends,c['startMs'],side='right'),0,n-1));coord[ix]=max(coord[ix],dependency);previous_cross=crossed
    multi=multi_control(source,plan,starts,ends,necessary,spec)
    physical=rate/spec['fatigueRateReference']+occ*.15+np.log2(1+aim)+np.log2(1+arc)+coord+multi
    power=np.maximum(hand_rates[0],hand_rates[1])+occ
    endurance=history_increment(power,physical,dt,spec)
    return dict(burst=burst,aim=aim,arc=arc,coordination=coord,multi=multi,endurance=endurance),aim_events,aim_moves


def measure(source,plan,text,q,spec=None):
    spec=dict(DEFAULTS if spec is None else spec);objects=[o for o in source['objects'] if not o.get('auxiliary',False)]
    begin=min((o['timeMs'] for o in objects),default=0.);finish=max((o['endMs'] for o in objects),default=begin+1000.)
    if finish<=begin:finish=begin+1000
    if finish-begin>3600000:raise ValueError('A study supports at most one hour per chart')
    step=spec['stepSeconds']*1000;edges=np.r_[np.arange(begin,finish,step),finish]
    starts=edges[:-1];ends=edges[1:];dt=np.diff(edges)/1000;mid=(starts+ends)/2;n=len(dt)
    incoming={v['to'] for v in source.get('connections',[])}
    onsets=sorted([o for o in objects if o['kind'] in ('tap','sky','hold') or o['kind']=='arc' and o['id'] not in incoming],key=lambda o:o['timeMs'])
    times=np.asarray([o['timeMs'] for o in onsets]);bpms=np.asarray([o['onsetBpm'] for o in onsets])
    window=spec['windowSeconds']*1000
    rate=(np.searchsorted(times,ends,side='left')-np.searchsorted(times,ends-window,side='left'))/spec['windowSeconds']
    occ=np.zeros(n);trajectory=np.zeros(n)
    for o in objects:
        if o['kind'] not in ('arc','hold'):continue
        occ+=np.maximum(0,np.minimum(ends,o['endMs'])-np.maximum(starts,o['timeMs']))/np.diff(edges)
        if o['kind']=='arc' and o['endMs']>o['timeMs']:
            indices=np.flatnonzero((mid>=o['timeMs'])&(mid<o['endMs']))
            if len(indices):
                a=_arc_points(o,mid[indices]-10);b=_arc_points(o,mid[indices]+10)
                speed=np.linalg.norm(b-a,axis=1)/.02
                trajectory[indices]+=np.log2(1+speed/spec['targetWidth'])
    rhythm=_rhythm(times,bpms,ends,window)
    reading,presentation=_presentation(text,objects,ends,source.get('timeOriginMs',0))
    # Necessary-extra certificates depend on Source geometry, not selected hands.
    necessary=np.zeros(n);certificates=plan.get('fingerPolicy',{}).get('certificates',[])
    for c in certificates:
        a,b=c['startMs'],c['endMs'];extra=c.get('extraBeyondTwo',max(0,c.get('minimumDistinctFingers',2)-2))
        if b<=a:b=a+spec['stepSeconds']*1000
        necessary=np.maximum(necessary,extra*((starts<b)&(ends>a)))
    arrays=dict(density=rate,occupation=occ,trajectory=trajectory,rhythm=rhythm,reading=reading,multi_required=necessary)
    traces=defaultdict(list)
    for o in onsets:traces[int(np.clip(np.searchsorted(ends,o['timeMs'],side='right'),0,n-1))].append(o['id'])
    if q['usable']:
        hand,aim_events,aim_moves=hand_series(source,plan,starts,ends,arrays,spec,traces)
        arrays.update(hand)
    features={k:tail(v,dt,spec['tailFraction'],spec['minimumSupportSeconds']) for k,v in arrays.items()}
    if q['usable']:
        # Aim is per movement opportunity, not per second or per chart action.
        opportunities=[v for values in aim_events.values() for v in values]
        features['aim']=tail(opportunities,np.ones(len(opportunities)),spec['tailFraction'],8.)
    for k in HAND:features.setdefault(k,None)
    # All evidence rows retain local zeros and absent values, not just hot spots.
    evidence=[dict(startMs=float(starts[i]+source.get('timeOriginMs',0)),endMs=float(ends[i]+source.get('timeOriginMs',0)),
                   values={k:float(v[i]) for k,v in arrays.items()},sources=traces[i],
                   aimOpportunities=aim_events.get(i,[]) if q['usable'] else None) for i in range(n)]
    return dict(version='independent-demand-timeline/3',features=features,quality=q,presentation=presentation,
                seconds=float(dt.sum()),evidence=evidence,
                necessaryMulti=bool(certificates),multiCertificateCount=len(certificates),
                handMissingReason=None if q['usable'] else 'Incomplete replay, ambiguous dye order, or unadmitted finger scope')
