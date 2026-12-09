"""Local Source-certified extra-contact intensity on unchanged saved B paths.

This recovers a conditional certified-family measurement, not proof of all
human multi-finger techniques or a globally valid execution.
"""
from collections import Counter,defaultdict
import math
import numpy as np
from arcaea.demands.independent import multi_control,tail,local_multi,MULTI_CONTROL_DEFAULTS
from arcaea.demands.local_evidence import _interval,clip as legacy_clip
from arcaea.demands.entry_control import SourceGeometry,point,PARAMETERS as GEOMETRY

VERSION='fixed-source-local-multi-evidence/3'
VARIANTS=('legacy-frozen','localized-risk-gate','localized-hard-gate','verified-source-gate','required-interval','packet-only')
PRIMARY=VARIANTS[-1]
PARAMETERS=dict(MULTI_CONTROL_DEFAULTS,contextSeconds=2.,geometryTolerance=1e-7,registeredPacketMs=2.,analyzerUnitScale=850.,controlReleaseDistanceUnits=200.)


def verify_control(control,source,plan,geometry,parameters,*,excursion=False):
    """Check actual continuous support under the frozen registered premise.

    The supplied Source certificate remains a premise; this is not a new
    completeness proof for Source's protection-token or necessity detection.
    """
    objects={o['id']:o for o in source['objects']};js={j['id']:j for j in source['judgments']};by_j=defaultdict(list)
    for h in plan['report'].get('judgmentHits',[]):by_j[h['judgment']].append(h)
    reasons=[];witnesses=[];eps=parameters['geometryTolerance'];a,b=control.get('requiredSpanMs',[0.,0.]);first=js.get(control.get('firstJudgment'));last=js.get(control.get('lastJudgment'))
    if first is None or last is None or not a<b:return dict(observed=False,reasons=['missing-control-boundary'],contacts=[])
    if first.get('contactWindows')!=control.get('firstWindows',first.get('contactWindows') if excursion else None) or last.get('contactWindows')!=control.get('lastWindows',last.get('contactWindows') if excursion else None):reasons.append('control-window-premise-mismatch')
    fw=first.get('contactWindows',[]);lw=last.get('contactWindows',[])
    if not fw or not lw or abs(fw[-1][1]-a)>eps or abs(lw[0][0]-b)>eps:reasons.append('control-required-span-mismatch')
    proof=control.get('noProximityRelease',{})
    if proof.get('method')!='monotone-coordinate-rectangle-lower-bound':reasons.append('unsupported-control-release-premise')
    for pair in proof.get('pairs',[]):
        ids=pair.get('sources',[]);interval=pair.get('intervalMs',[]);boxes=[]
        if len(ids)!=2 or len(interval)!=2 or any(s not in objects for s in ids):reasons.append('invalid-control-release-pair');continue
        for sid in ids:
            o=objects[sid];lo,hi=interval;inside=o['timeMs']<=lo and hi<=o['endMs'];q=geometry.target(o,lo if inside else o['timeMs']);r=geometry.target(o,hi if inside else o['endMs']);boxes.append([min(q[0],r[0]),max(q[0],r[0]),min(q[1],r[1]),max(q[1],r[1])])
        if not np.allclose(boxes,pair.get('sourceBoxes',[]),atol=eps,rtol=0):reasons.append('control-release-source-box-mismatch');continue
        x,y=boxes;dx=max(0.,x[0]-y[1],y[0]-x[1]);dy=max(0.,x[2]-y[3],y[2]-x[3]);lower=math.hypot(dx,dy)*parameters['analyzerUnitScale']
        if lower<parameters['controlReleaseDistanceUnits']+eps or abs(lower-pair.get('minimumDistanceLowerBoundUnits',math.inf))>eps:reasons.append('control-proximity-release-not-excluded')
    relevant=[j for j in js.values() if j['source'] in control.get('sources',[]) and any(w[0]<=b and w[1]>=a for w in j.get('contactWindows',[]))]
    relevant={j['id']:j for j in relevant+[first,last]};contacts={c['id']:c for c in plan['contacts']};owners=set()
    for j in relevant.values():
        hits=by_j[j['id']]
        if len(hits)!=1 or hits[0]['source']!=j['source'] or hits[0]['contact'] not in contacts:reasons.append('missing-unique-control-hit:'+j['id']);continue
        h=hits[0];c=contacts[h['contact']];o=objects.get(j['source']);path=c.get('path',[])
        valid=bool(path) and all(math.isfinite(v) for q in path for v in [q['timeMs'],*q['point']]) and all(y['timeMs']>=x['timeMs'] for x,y in zip(path,path[1:]))
        if not valid or o is None or int(o.get('geometry',{}).get('color',-100))!=control.get('color') or not c['startMs']<=h['timeMs']<=c['endMs'] or not any(w[0]-eps<=h['timeMs']<=w[1]+eps for w in j.get('contactWindows',[])):reasons.append('invalid-control-hit:'+j['id']);continue
        region=geometry.region(o,h['timeMs']);pose=point(c,h['timeMs'])
        if region is None or not (region[0]-eps<=pose[0]<=region[1]+eps and region[2]-eps<=pose[1]<=region[3]+eps):reasons.append('control-source-geometry-mismatch:'+j['id']);continue
        owners.add(c['id']);witnesses.append(dict(source=j['source'],judgment=j['id'],contact=c['id'],finger=c['finger'],timeMs=h['timeMs'],point=pose.tolist(),role='registered-control' if excursion else 'continuous-control'))
    if excursion:
        # This family permits protected releases and regrabs; each registered hit
        # above is checked, rather than claiming a continuous owner.
        for cid in owners:
            contact=contacts[cid]
            if contact['finger'] not in ('L.index','R.index'):
                ep=next((e for e in plan.get('fingerPolicy',{}).get('extraEpisodes',[]) if e['contact']==cid),{})
                if not ep.get('status','').startswith('necessary-') or not (ep.get('certificates') or set(ep.get('admissionSources',[]))&set(control.get('sources',[]))):reasons.append('unadmitted-excursion-control')
    elif len(owners)!=1:reasons.append('control-not-held-by-one-continuous-contact')
    else:
        contact=contacts[next(iter(owners))]
        if not contact['startMs']<=a<b<=contact['endMs']:reasons.append('control-lifetime-does-not-cover-required-span')
        if contact['finger'] not in ('L.index','R.index'):
            ep=next((e for e in plan.get('fingerPolicy',{}).get('extraEpisodes',[]) if e['contact']==contact['id']),{})
            if not ep.get('status','').startswith('necessary-') or not ep.get('certificates'):reasons.append('unadmitted-continuous-extra-contact')
    return dict(observed=not reasons,reasons=reasons,contacts=witnesses,requiredSpanMs=[a,b])


def verify_packet(certificate,source,plan,geometry,parameters):
    """Independently reconcile each saved registered no-roll witness."""
    c=certificate;objects={o['id']:o for o in source['objects']};contacts={v['id']:v for v in plan['contacts']};judgments={j['id']:j for j in source['judgments']};hits=plan['report'].get('judgmentHits',[]);counts=Counter(h['judgment'] for h in hits);reasons=[];witnesses=[]
    down=c.get('downSources',[]);controls=c.get('controls',[])
    excursion=c.get('kind')=='protection-budget-excursion-bound'
    count=c.get('minimumDistinctFingers',0) if excursion else len(controls)+len(down)
    if excursion:
        if (not down or c.get('lockedColorCount')!=len(controls) or
            c.get('requiredColoredLifts',0)<=c.get('tokenUpperBound',float('inf')) or
            c.get('separatedPacketCount')!=len(c.get('packetMultiplicities',[]))):
            reasons.append('invalid-protection-budget-premise')
    if c.get('kind') not in ('distinct-down-no-roll','contiguous-color-control-and-downs','protection-budget-excursion-bound'):return dict(observed=False,reasons=['unsupported-certificate-family'],contacts=[])
    if bool(controls)!=(c.get('kind') in ('contiguous-color-control-and-downs','protection-budget-excursion-bound')):reasons.append('certificate-family-members-mismatch')
    if len(set(down))!=len(down) or c.get('minimumDistinctFingers')!=count or c.get('extraBeyondTwo')!=count-2 or count<=2 or len({x.get('color') for x in controls})!=len(controls):reasons.append('inconsistent-source-count-proof')
    eps=parameters['geometryTolerance'];a,b=c.get('allowedDownIntervalMs',[c['startMs']-26,c['endMs']+26]);fingers=[]
    times=[objects[sid]['timeMs'] for sid in down if sid in objects]
    if down and not excursion and (len(times)!=len(down) or max(times,default=0)-min(times,default=0)>parameters['registeredPacketMs']+eps or abs(min(times,default=0)-c['startMs'])>eps or abs(max(times,default=0)-c['endMs'])>eps):reasons.append('inconsistent-registered-packet-time')
    episodes={e['contact']:e for e in plan.get('fingerPolicy',{}).get('extraEpisodes',[])}
    for sid in down:
        obj=objects.get(sid);expected=[j for j in judgments.values() if j['source']==sid];matched=[h for h in hits if h['source']==sid and a-eps<=h['timeMs']<=b+eps]
        if obj is None or obj['kind'] not in ('tap','sky') or len(expected)!=1 or len(matched)!=1:
            reasons.append('missing-unique-required-press:'+sid);continue
        h=matched[0];contact=contacts.get(h['contact']);j=expected[0]
        if counts[h['judgment']]!=1 or h['judgment']!=j['id'] or contact is None:
            reasons.append('inconsistent-source-judgment:'+sid);continue
        windows=j.get('contactWindows',[])
        if windows and not any(w[0]-eps<=contact['startMs']<=w[1]+eps for w in windows):reasons.append('fresh-down-outside-source-window:'+sid);continue
        path=contact.get('path',[]);valid=bool(path) and all(math.isfinite(v) for q in path for v in [q['timeMs'],*q['point']]) and all(y['timeMs']>=x['timeMs'] for x,y in zip(path,path[1:]))
        if not valid or contact.get('pressSource')!=sid or not a-eps<=contact['startMs']<=b+eps or not contact['startMs']-eps<=h['timeMs']<=contact['endMs']+eps:
            reasons.append('invalid-fresh-contact:'+sid);continue
        region=geometry.region(obj,h['timeMs']);pose=point(contact,h['timeMs'])
        if region is None or not (region[0]-eps<=pose[0]<=region[1]+eps and region[2]-eps<=pose[1]<=region[3]+eps):reasons.append('source-geometry-mismatch:'+sid);continue
        finger=contact['finger'];ep=episodes.get(contact['id'],{})
        if finger not in ('L.index','R.index') and not (ep.get('status','').startswith('necessary-') and (c['id'] in ep.get('certificates',[]) or sid in ep.get('admissionSources',[]))):reasons.append('unadmitted-extra-contact:'+contact['id']);continue
        fingers.append(finger);witnesses.append(dict(source=sid,judgment=h['judgment'],contact=contact['id'],finger=finger,timeMs=h['timeMs'],point=pose.tolist(),region=[float(v) if math.isfinite(v) else None for v in region]))
    control_witnesses=[]
    for control in controls:
        verified=verify_control(control,source,plan,geometry,parameters,excursion=excursion);control_witnesses.append(verified);reasons+=verified['reasons'];witnesses+=verified['contacts']
        owners={e['finger'] for e in verified['contacts']}
        if excursion:fingers.extend(owners)
        elif len(owners)==1:fingers.append(next(iter(owners)))
        ra,rb=control.get('requiredSpanMs',[0.,0.])
        if down and not excursion and not (ra<a-eps and rb>b+eps):reasons.append('control-does-not-lock-entire-allowed-down-window')
    span=[c['startMs'],c['endMs']] if down else [max((x.get('requiredSpanMs',[0.,0.])[0] for x in controls),default=0.),min((x.get('requiredSpanMs',[0.,0.])[1] for x in controls),default=0.)]
    if not down and (not span[0]<span[1] or not span[0]<=c['startMs']<=c['endMs']<=span[1]):reasons.append('missing-shared-continuous-required-span')
    if (len(set(fingers))<count if excursion else len(set(fingers))!=count):reasons.append('insufficient-distinct-physical-fingers')
    if excursion and any(not x.get('requiredSpanMs',[0.,0.])[0]<=span[0]<=span[1]<=x.get('requiredSpanMs',[0.,0.])[1] for x in controls):reasons.append('excursion-outside-required-control-span')
    support=[min([span[0]]+[h['timeMs'] for h in witnesses]),max([span[1]]+[h['timeMs'] for h in witnesses])]
    return dict(observed=not reasons,reasons=reasons,contacts=witnesses,controls=control_witnesses,effectiveRequiredSpanMs=span,supportSpanMs=support)


def measure(source,plan,text,record,local,spec,parameters=None):
    p=dict(PARAMETERS if parameters is None else parameters);geometry=SourceGeometry(source,text,dict(GEOMETRY,geometryTolerance=p['geometryTolerance']));origin=source.get('timeOriginMs',0.)
    spec=dict(spec,**{k:p[k] for k in ('targetWidth','tailFraction','minimumSupportSeconds') if k in p})
    evidence=record['evidence'];starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence]);dt=(ends-starts)/1000;certificates=plan.get('fingerPolicy',{}).get('certificates',[])
    objects={o['id']:o for o in source['objects']};contacts={c['id']:c for c in plan['contacts']};report=plan['report'];hard=report.get('issues',[])+report.get('sourceIssues',[])+report.get('timelineAudit',{}).get('ambiguities',[]);risks=report.get('warnings',[])
    def localized(items):
        result=[]
        for item in items:
            interval=_interval(item,objects,contacts);result.append(dict(interval=list(interval) if interval and all(math.isfinite(t) for t in interval) else None,rule=item.get('rule',item.get('kind','saved-unresolved'))))
        return result
    hi=localized(hard)+[dict(interval=[e['startMs'],e['endMs']],rule=e['reason']) for e in local['dirtyIntervals']]
    hi += [dict(interval=None,rule=r) for r in local['unlocalized']]
    ri=localized(risks);legacy=local_multi(record,source,plan,spec,apply=False);legacy_clean={c['id'] for c in legacy['clean']};packets=[];by_variant={v:[] for v in VARIANTS};padding=p['contextSeconds']*1000
    necessary_certificates=[c for c in certificates if c.get('basis','necessary')!='ergonomic']
    def blocks(items,span):
        x,y=span
        return [e for e in items if e['interval'] is None or e['interval'][0]<=y+padding and e['interval'][1]>=x-padding]
    for cert in necessary_certificates:
        a,b=cert['startMs'],cert['endMs'];verification=verify_packet(cert,source,plan,geometry,p)
        hard_blocks=blocks(hi,[a,b]);risk_blocks=blocks(ri,[a,b])
        verified_blocks=blocks(hi,verification.get('supportSpanMs') or [a,b]);verified_risks=blocks(ri,verification.get('supportSpanMs') or [a,b])
        down=set(cert.get('downSources',[]));actual={h['source'] for h in report.get('judgmentHits',[]) if a-p['hitWindowPaddingMs']<=h['timeMs']<=b+p['hitWindowPaddingMs']};eps=[e for e in plan.get('fingerPolicy',{}).get('extraEpisodes',[]) if cert['id'] in e.get('certificates',[]) or set(cert.get('sources',[]))&set(e.get('admissionSources',[]))];admitted=bool(eps) and all(e.get('status','').startswith('necessary-') for e in eps);basic=down<=actual and admitted
        clean={'legacy-frozen':cert['id'] in legacy_clean,'localized-risk-gate':basic and not hard_blocks and not risk_blocks,'localized-hard-gate':basic and not hard_blocks,
            'verified-source-gate':basic and not verified_blocks and verification['observed'],'required-interval':basic and not verified_blocks and verification['observed'],'packet-only':basic and not verified_blocks and verification['observed']}
        for v in VARIANTS:
            if clean[v]:by_variant[v].append(cert)
        packets.append(dict(certificate=cert,eligible=clean,hardBlocks=hard_blocks,riskFlags=risk_blocks,verificationHardBlocks=verified_blocks,verificationRiskFlags=verified_risks,verification=verification))
    # Actual adopted ergonomic episodes (usedInPlan=True) contribute separately from
    # registered necessary-family completeness; unused ergonomic candidates add nothing.
    adopted_ergonomic=[q for q in plan.get('fingerPolicy',{}).get('multiFingerSegments',[]) if q.get('basis')=='ergonomic' and q.get('usedInPlan')]
    by_contact=defaultdict(list)
    for h in report.get('judgmentHits',[]):by_contact[h['contact']].append(h)
    ergonomic_episodes=[]
    for seg in adopted_ergonomic:
        a,b=float(seg['startMs']),float(seg['endMs'])
        aux=[c for c in plan['contacts'] if c['finger'] not in ('L.index','R.index') and c['startMs']<=b and c['endMs']>=a]
        if not aux:continue
        seg_contacts={c['id']:c for c in aux}
        for c in aux:
            hand=c['finger'][0]
            peers=[(max(0.,c['startMs']-d['endMs'],d['startMs']-c['endMs']),d) for d in plan['contacts'] if d['finger']==hand+'.index' and max(0.,c['startMs']-d['endMs'],d['startMs']-c['endMs'])<=140.]
            if peers:
                _,d=min(peers,key=lambda q:q[0]);seg_contacts[d['id']]=d
            for d in plan['contacts']:
                if d['startMs']<=c['endMs'] and d['endMs']>=c['startMs']:seg_contacts[d['id']]=d
        span=[min([a]+[c['startMs'] for c in aux]),max([b]+[c['endMs'] for c in aux])]
        ergonomic_episodes.append(dict(segment=seg,spanMs=span,contacts=list(seg_contacts.values()),hardBlocks=blocks(hi,span),riskFlags=blocks(ri,span)))
    necessary=np.asarray([e['values']['multi_required'] for e in evidence]);curves={};features={};masks={};global_usable=record['quality']['usable'];mid=(starts+ends)/2
    for v in VARIANTS:
        intervals=v in ('required-interval',PRIMARY);certs=[];need=necessary.copy();contact_ids={}
        for cert in by_variant[v]:
            packet=next(q for q in packets if q['certificate']['id']==cert['id']);span=packet['verification'].get('effectiveRequiredSpanMs',[cert['startMs'],cert['endMs']]) if intervals else [cert['startMs'],cert['endMs']];certs.append(dict(cert,startMs=span[0],endMs=span[1]));contact_ids[cert['id']]={h['contact'] for h in packet['verification']['contacts']}
            if intervals:need[(starts<max(span[1],span[0]+1e-6))&(ends>span[0])]=np.maximum(need[(starts<max(span[1],span[0]+1e-6))&(ends>span[0])],cert['extraBeyondTwo'])
        selected=dict(plan,fingerPolicy=dict(plan.get('fingerPolicy',{}),certificates=certs));curve=multi_control(source,selected,starts,ends,need,spec,certificate_contacts_only=v==PRIMARY,parameters=p,contact_ids_by_certificate=contact_ids if v==PRIMARY else None) if certs else np.zeros(len(starts))
        ergo_clean=[];ergo_blocked=[]
        if v!='legacy-frozen' and ergonomic_episodes:
            for ep in ergonomic_episodes:
                ok=(not ep['hardBlocks']) and (v!='localized-risk-gate' or not ep['riskFlags'])
                if not ok:ergo_blocked.append(ep);continue
                ergo_clean.append(ep);a,b=ep['spanMs'];indices=np.flatnonzero((starts<max(b,a+1e-6))&(ends>a))
                for ix in indices:
                    t=float(np.clip(mid[ix],a,b));active={};precision=[]
                    for c in ep['contacts']:
                        ts=np.asarray([q['timeMs'] for q in c['path']]);ps=np.asarray([q['point'] for q in c['path']])
                        if not len(ts):continue
                        inside=c['startMs']<=t<=c['endMs']
                        is_aux=c['finger'] not in ('L.index','R.index')
                        if not inside:
                            if is_aux:
                                if not (c['startMs']<=b and c['endMs']>=a and min(abs(t-c['startMs']),abs(t-c['endMs']))<=140.):continue
                            else:
                                if min(abs(t-c['startMs']),abs(t-c['endMs']))>140.:continue
                        sample=float(np.clip(t,ts[0],ts[-1]))
                        pt=np.array([np.interp(sample,ts,ps[:,k]) for k in range(2)])
                        half=p['velocityHalfWindowMs'];speed=np.array([(np.interp(sample+half,ts,ps[:,k])-np.interp(sample-half,ts,ps[:,k]))/(2*half/1000) for k in range(2)])
                        active[c['finger']]=(c['finger'],pt,speed)
                        matched=[h for h in by_contact[c['id']] if a-p['hitWindowPaddingMs']<=h['timeMs']<=b+p['hitWindowPaddingMs']]
                        precision.extend(max(0.,math.log2(1/max(p['precisionFloorWidth'],objects[h['source']].get('width',1.)*(p['skyWidthFactor'] if objects[h['source']]['kind'] in ('sky','arc') else 1.)))) for h in matched if h['source'] in objects)
                    act_list=list(active.values());aux_cnt=sum(1 for f,_,_ in act_list if f not in ('L.index','R.index'))
                    extra=max(max(0,len(act_list)-2),aux_cnt)
                    if not extra:continue
                    spans=[];motions=[]
                    for hand in ('L.','R.'):
                        cs=[q for q in act_list if q[0].startswith(hand)]
                        for i in range(len(cs)):
                            for j in range(i):
                                spans.append(float(np.linalg.norm(cs[i][1]-cs[j][1])))
                                motions.append(float(np.linalg.norm(cs[i][2]-cs[j][2])))
                    fingers={q[0] for q in act_list}
                    entry=sum(abs(c['startMs']-t)<p['entryWindowMs'] or abs(c['endMs']-t)<p['entryWindowMs'] for c in ep['contacts'] if c['finger'] in fingers)
                    value=extra*(math.log2(1+max(spans,default=0)/spec['targetWidth'])+math.log2(1+max(motions,default=0))+
                                 float(np.mean(precision) if precision else 0)+p['entryWeight']*min(entry,p['entryLimit']))
                    curve[ix]=max(curve[ix],value)
        finite=np.isfinite(curve);ergo_complete=not ergo_blocked
        complete_necessary=bool(necessary_certificates) and len(by_variant[v])==len(necessary_certificates)
        complete_ergo=(not necessary_certificates) and bool(ergo_clean) and global_usable
        complete=(complete_necessary or complete_ergo) and ergo_complete and finite.all()
        feature=tail(curve,dt,spec['tailFraction'],spec['minimumSupportSeconds']) if complete else 0. if (not necessary_certificates and not ergonomic_episodes and global_usable) else None
        # Keep the exact frozen historical feature, including any earlier
        # conditional availability, instead of quietly rebuilding the control.
        if v=='legacy-frozen':feature=record['features']['multi']
        known=np.asarray([e['values']['multi'] is not None for e in local['evidence']])
        for cert in certs:known|=(starts<max(cert['endMs'],cert['startMs']+1e-6))&(ends>cert['startMs'])
        for ep in ergo_clean:a,b=ep['spanMs'];known|=(starts<max(b,a+1e-6))&(ends>a)
        for cert in necessary_certificates:
            if cert not in by_variant[v]:known&=~((starts<max(cert['endMs'],cert['startMs']+1e-6))&(ends>cert['startMs']))
        for ep in ergo_blocked:a,b=ep['spanMs'];known&=~((starts<max(b,a+1e-6))&(ends>a))
        known&=finite;curves[v]=[float(x) if ok else None for x,ok in zip(curve,finite)];features[v]=feature;masks[v]=known.tolist()
    def aggregate(part,variant):
        if variant=='legacy-frozen':return legacy_clip(local,part,'multi',spec)
        a=part.get('focusStartMs',part.get('startMs',-np.inf))-origin;b=part.get('focusEndMs',part.get('endMs',np.inf))-origin;selected=(starts<b)&(ends>a);weights=np.maximum(0,np.minimum(ends,b)-np.maximum(starts,a))/1000
        if not selected.any():return dict(value=None,reason='empty-fixed-clip')
        if not np.asarray(masks[variant])[selected].all():return dict(value=None,reason='unresolved-local-multi-evidence')
        return dict(value=tail(np.asarray(curves[variant])[selected],weights[selected],spec['tailFraction'],spec['minimumSupportSeconds']),reason=None)
    return dict(version=VERSION,parameters=p,packets=packets,ergonomicEpisodes=[dict(spanMs=e['spanMs'],hardBlocks=e['hardBlocks'],riskFlags=e['riskFlags'],contactCount=len(e['contacts'])) for e in ergonomic_episodes],curves=curves,known=masks,features=features,localizedHard=hi,localizedRisks=ri,
        availability={v:dict(cleanCertificates=len(by_variant[v]),totalCertificates=len(necessary_certificates),adoptedErgonomicEpisodes=len(ergonomic_episodes),allCertifiedEpisodesObserved=bool(necessary_certificates) and len(by_variant[v])==len(necessary_certificates)) for v in VARIANTS},
        aggregate=aggregate,scope='Conditional intensity of registered Source-certified episodes and adopted ergonomic multi-finger episodes; missing other hand demands and unmodeled necessity families remain unresolved')


def same_hand_arc_control(source, plan, minimum_ms, sample_ms, speed_reference):
    """Measure same-hand overlap of distinct, scored Arc targets and fingers."""
    from arcaea.demands.multi_geometry import paired_arc_motion

    arcs = {o['id']: o for o in source['objects']
            if o['kind'] == 'arc' and o.get('judgmentCount', 0) > 0 and not o.get('auxiliary')}
    owners = defaultdict(set)
    for hit in plan['report']['judgmentHits']:
        if hit['source'] in arcs:
            owners[hit['contact']].add(hit['source'])

    spans = []
    for c in plan['contacts']:
        for sid in sorted(owners[c['id']]):
            obj = arcs[sid]
            start = max(c['startMs'], obj['timeMs'])
            end = min(c['endMs'], obj['endMs'])
            if end - start >= minimum_ms:
                spans.append((start, end, sid, c))
    spans.sort(key=lambda span: span[0])
    seconds = motion = 0.
    active = []
    for start, end, sid, c in spans:
        active = [span for span in active if span[1] - start >= minimum_ms]
        for _, other_end, other_sid, d in active:
            stop = min(end, other_end)
            if (c['finger'][0] == d['finger'][0] and c['finger'] != d['finger']
                    and sid != other_sid and arcs[sid]['geometry']['color'] != arcs[other_sid]['geometry']['color']):
                seconds += (stop - start) / 1000
                motion += paired_arc_motion(c, d, start, stop, sample_ms, speed_reference)
        active.append((start, end, sid, c))
    return seconds, motion
