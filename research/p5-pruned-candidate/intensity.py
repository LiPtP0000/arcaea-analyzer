"""One label-free correction: absolute parallel action intensity, local peak pooling."""
import numpy as np
PARAMETERS=dict(windowUs=2000000,stepUs=125000,peakFraction=.2,movementReference=.5)
DEFINITION='For each 125ms sample, average over trailing 2s: sum directions continuous duty*(opposite effective discrete down+release rate + opposite inter-contact travel/.5 per second)*(1+tracking travel/.5 per tracking second). Pool largest 20% of all windows (minimum one). Continuous acquisitions excluded from discrete actions; no action-share or whole-song active mean.'
def measure(plan,kinds,f):
    d=f.canonical(plan,kinds);cs=d['contacts'];by=d['by'];step=PARAMETERS['stepUs'];window=PARAMETERS['windowUs']
    continuous={cid:list(v) for cid,v in f.arc_intervals(d).items()}
    for hit in d['hits']:
        if hit['kind']=='hold':
            c=by[hit['contact']];continuous[c['id']]=[(c['start'],c['end'])]
    end=max(c['end'] for c in cs);times=np.arange(step//2,end,step)
    if not len(times):return 0.
    duty={h:np.zeros(len(times)) for h in 'LR'};motion={h:np.zeros(len(times)) for h in 'LR'}
    for cid,intervals in continuous.items():
        c=by[cid];h=c['hand']
        for a,b in intervals:
            for i in np.flatnonzero((times>=a)&(times<b)):
                lo=max(a,times[i]-step//2);hi=min(b,times[i]+step//2)
                duty[h][i]=1
                motion[h][i]+=np.linalg.norm(f.point(c,hi)-f.point(c,lo))/max(1e-9,(hi-lo)/1e6)
    events={h:[] for h in 'LR'}
    for finger,t in d['actions']:
        contacts=[c for c in cs if c['finger']==finger and c['start']<=t<=c['end']]
        if not contacts:continue
        if any(any(a<=t<b for a,b in continuous.get(c['id'],[])) for c in contacts):continue
        c=min(contacts,key=lambda c:abs(c['start']-t));h=finger[0]
        previous=[q for q in cs if q['finger']==finger and q['end']<=t and q['id']!=c['id']]
        travel=0.
        if previous:
            prev=max(previous,key=lambda q:q['end'])
            if t-prev['end']<=window:travel=np.linalg.norm(f.point(c,t)-f.point(prev,prev['end']))/.5
        events[h].append((t,1+travel));events[h].append((c['end'],1.))
    rate={h:np.zeros(len(times)) for h in 'LR'}
    for h in 'LR':
        for t,value in events[h]:rate[h][np.clip(int(t//step),0,len(times)-1)]+=value/(step/1e6)
    coupling=duty['L']*(1+motion['L']/.5)*rate['R']+duty['R']*(1+motion['R']/.5)*rate['L']
    # Full 2s denominator prevents short windows from inflating pressure.
    peaks=np.convolve(coupling,np.ones(window//step)/(window//step),mode='full')[:len(times)]
    count=max(1,int(np.ceil(len(peaks)*PARAMETERS['peakFraction'])))
    return float(np.sort(peaks)[-count:].mean())
