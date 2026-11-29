"""Unsupervised event diagnostics and bounded local physical gates.

No labels, chart names, global quantiles, solver costs or solver calls enter here.
Time origin is the first executed contact, as in the frozen P5 features.
"""
from collections import defaultdict, Counter
from common import *

PARAMETERS = dict(binSeconds=.25, localWindowSeconds=.5, actionReferencePerSecond=8.,
                  motionReferencePerSecond=.5, urgencyFloor=.2, visualFloors=[.1,.2],
                  poolingFraction=.2, poolingMinimumSeconds=4., eventMinimum=8,
                  climaxWindowsSeconds=[8,10,12])

def corr(x, lag):
    x=np.asarray(x)
    if len(x)<=lag or np.std(x[:-lag])<1e-12 or np.std(x[lag:])<1e-12: return None
    return float(np.corrcoef(x[:-lag],x[lag:])[0,1])

def positions(d, times):
    out={};times=np.asarray(times)
    for finger in sorted({c['finger'] for c in d['contacts']}):
        cc=sorted([c for c in d['contacts'] if c['finger']==finger],key=lambda c:c['start'])
        xy=np.full((len(times),2),np.nan)
        for c in cc:
            ix=np.flatnonzero((times>=c['start'])&(times<c['end']))
            if not len(ix): continue
            if len(c['ts'])==1: xy[ix]=c['xy'][0]/1e9;continue
            hi=np.clip(np.searchsorted(c['ts'][1:],times[ix],'left')+1,1,len(c['ts'])-1)
            dt=c['ts'][hi]-c['ts'][hi-1]
            ratio=np.divide(times[ix]-c['ts'][hi-1],dt,out=np.zeros(len(ix)),where=dt!=0)
            xy[ix]=c['xy'][hi-1]/1e9+np.clip(ratio,0,1)[:,None]*(c['xy'][hi]-c['xy'][hi-1])/1e9
        for a,b in zip(cc,cc[1:]):
            gap=b['start']-a['end']
            if not 0<gap<=2000000: continue
            ix=np.flatnonzero((times>=a['end'])&(times<b['start']))
            t=(times[ix]-a['end'])/gap
            xy[ix]=a['xy'][-1]/1e9+t[:,None]*(b['xy'][0]-a['xy'][-1])/1e9
        out[finger]=xy
    return out

def spatial(pos, n):
    l=pos.get('L.index',np.full((n,2),np.nan));rr=pos.get('R.index',np.full((n,2),np.nan))
    side=np.nan_to_num(np.maximum(0,l[:,0]-.5))**2+np.nan_to_num(np.maximum(0,.5-rr[:,0]))**2+np.nan_to_num(np.maximum(0,l[:,0]-rr[:,0]))**2
    crowd=np.nan_to_num(np.exp(-np.linalg.norm(l-rr,axis=1)/.25))
    return side+.1*crowd

def peak(v, seconds, width):
    # Only full windows; fixed physical duration, no short-window inflation.
    count=int(round(width/.25)); mass=np.r_[0,np.cumsum(v*seconds)]
    span=np.r_[0,np.cumsum(seconds)]
    valid=np.flatnonzero(span[count:]-span[:-count]>=width-1e-8)
    if not len(valid): return dict(value=0.,startSeconds=None,endSeconds=None)
    score=(mass[count:]-mass[:-count])/width; j=int(valid[np.argmax(score[valid])])
    return dict(value=float(score[j]),startSeconds=float(span[j]),endSeconds=float(span[j+count]))

def extract(cid, *, candidates=False):
    plan,source=s.plan_source(cid);kinds={o['id']:o['kind'] for o in source['objects']}
    d=f.canonical(plan,kinds);old,tech=frames(cid);ends=old['ends'];seconds=old['seconds'];mid=ends-seconds*5e5
    actions=d['actions'];ats=np.array([t for _,t in actions]);n=len(ends)
    # Centered .5s count of actual effective downs; sustained judgment ticks do not count.
    def rate(t):
        return (np.searchsorted(ats,t+250000,'right')-np.searchsorted(ats,t-250000,'right'))/.5
    pos=positions(d,mid);motion=np.zeros(n)
    displacements=[];iois=[];speeds=[];sequences=[]
    for finger,xy in pos.items():
        valid=np.isfinite(xy).all(1)
        delta=np.linalg.norm(np.diff(xy,axis=0),axis=1)/.25
        ok=valid[1:]&valid[:-1];motion[1:]+=np.where(ok,delta,0.)
        cc=sorted([c for c in d['contacts'] if c['finger']==finger],key=lambda c:c['start'])
        sequence=[]
        for a,b in zip(cc,cc[1:]):
            gap=(b['start']-a['start'])/1e6
            if gap<=0:continue
            ds=(b['xy'][0]-a['xy'][-1])/1e9;displacements.append(ds);sequence.append(ds)
            iois.append(gap);speeds.append(float(np.linalg.norm(ds)/max(.035,(b['start']-a['end'])/1e6)))
        if sequence: sequences.append(np.array(sequence))
    load=rate(mid);g_rate=np.clip(load/8,0,1);g_hybrid=np.maximum(g_rate,np.clip(motion/.5,0,1))
    facts=s.read(s.VISUAL/(cid.replace(':','--')+'-aff-reading.json.gz'))
    notes=sorted(facts['reading']['visual']['perNote'],key=lambda q:q['time'])
    nts=np.array([round((q['time']-d['originMs'])*1000) for q in notes])
    vals={ 'visual_scroll':np.array([q['svError']+max(0.,np.log2(max(25.,q['visibleMs'])/1025.)) for q in notes]),
           'visual_occlusion':np.array([q['occludedFraction'] for q in notes]) }
    note_rate=rate(nts); note_motion=np.interp(nts,mid,motion)
    rapid=[]
    for finger in sorted({a for a,t in actions}):
        tt=[t for h,t in actions if h==finger]
        for a,b in zip(tt,tt[1:]):
            if b-a>2000:
                value=max(0.,130000/(b-a)-1)
                if value>0:
                    kk=Counter(h['kind'] for h in d['hits'] if abs(h['time']-b)<=2000 and d['by'][h['contact']]['finger']==finger)
                    rapid.append(dict(timeSeconds=b/1e6,ioiMs=(b-a)/1000,value=value,finger=finger,hitKinds=dict(kk)))
    oldkeys=list(f.KEYS+f.VISUAL_KEYS);curves={k:old['x'][:,oldkeys.index(k)] for k in oldkeys}
    rapid_sorted=sorted(rapid,key=lambda q:q['value'],reverse=True)
    vdist={k:dict(mean=float(v.mean()) if len(v) else 0.,p50=float(np.quantile(v,.5)) if len(v) else 0.,p90=float(np.quantile(v,.9)) if len(v) else 0.,p99=float(np.quantile(v,.99)) if len(v) else 0.,maximum=float(v.max()) if len(v) else 0.,activeFraction=float(np.mean(v>0)) if len(v) else 0.) for k,v in dict(vals,localActionRate=note_rate,localMotion=note_motion).items()}
    simultaneous=Counter(t for _,t in actions)
    alternate=[h[0] for h,t in actions if simultaneous[t]==1]
    movement=np.array(displacements)
    def sequence_corr(lag, x=False):
        vv=[seq[:,0] if x else np.linalg.norm(seq,axis=1) for seq in sequences if len(seq)>lag]
        if not vv:return None
        left=np.concatenate([v[:-lag] for v in vv]);right=np.concatenate([v[lag:] for v in vv])
        if min(np.std(left),np.std(right))<1e-12:return None
        return float(np.corrcoef(left,right)[0,1])
    regular=dict(displacementLag={str(lag):sequence_corr(lag) for lag in (1,2,4)},
      displacementXLag={str(lag):sequence_corr(lag,True) for lag in (1,2,4)},
      speedVariance=float(np.var(speeds)) if speeds else 0.,intervalVariance=float(np.var(iois)) if iois else 0.,
      alternationFraction=float(np.mean(np.array(alternate[1:])!=np.array(alternate[:-1]))) if len(alternate)>1 else None,
      cycleAutocorrelation={str(lag):corr(load,lag*4) for lag in (1,2,4)})
    peaks={str(w):{k:peak(v,seconds,w) for k,v in dict(actionDensity=load,motion=motion,burst=curves['burst_same_finger'],endurance=curves['endurance'],aim=curves['aim_transfer']).items()} for w in (6,8,10,12)}
    audit=dict(id=cid,originMs=d['originMs'],durationSeconds=float(seconds.sum()),effectiveActions=len(actions),
      actionRateDistribution=dict(zip(['p50','p90','p99','max'],np.quantile(load,[.5,.9,.99,1]).tolist())),
      rapidCount=len(rapid),rapidSum=float(sum(q['value'] for q in rapid)),rapidTop=rapid_sorted[:30],rapidEvents=rapid,
      burstFrameExtrema=[dict(endSeconds=float(ends[i]/1e6),raw=float(curves['burst_same_finger'][i])) for i in np.argsort(-curves['burst_same_finger'])[:12]],
      subfeatures=dict(visual=vdist,technique={k:float(f.tail(v,seconds)) for k,v in tech.items()}),regularity=regular,peaks=peaks)
    if not candidates:return audit
    variants={}
    for name,gamma,shape in [('B0-short-window',1.,'rate'),('B1-g10-rate',.1,'rate'),('B1-g20-rate',.2,'rate'),('B1-g20-hybrid',.2,'hybrid')]:
        base=np.clip(note_rate/8,0,1)
        if shape=='hybrid':base=np.maximum(base,np.clip(note_motion/.5,0,1))
        gate=gamma+(1-gamma)*base
        lo=np.searchsorted(nts,ends-500000,'right');hi=np.searchsorted(nts,ends,'right')
        features={}
        for key,v in vals.items():
            c=np.r_[0,np.cumsum(v*gate)];curve=np.divide(c[hi]-c[lo],hi-lo,out=np.zeros(n),where=hi>lo)
            features[key]=round(f.tail(curve,seconds),10)
        variants[name]=features
    event_times=ats;event_raw=spatial(positions(d,event_times),len(event_times))
    for name,base in [('B2-rate',g_rate),('B2-hybrid',g_hybrid)]:
        gate=.2+.8*base;fg={k:round(f.tail(v*gate,seconds),10) for k,v in tech.items()}
        evbase=np.clip(rate(event_times)/8,0,1)
        if name.endswith('hybrid'):evbase=np.maximum(evbase,np.clip(np.interp(event_times,mid,motion)/.5,0,1))
        fg['tech_event']=round(f.tail(event_raw*(.2+.8*evbase),np.ones(len(ats)),minimum=8),10)
        variants[name]=fg
    # Single extra subfeature of existing burst domain, no ninth axis.
    for w in (8,10,12):
        variants['C-climax'+str(w)]={'burst_climax':peaks[str(w)]['actionDensity']['value']}
    return audit,variants
