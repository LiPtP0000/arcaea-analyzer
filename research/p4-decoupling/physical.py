"""Label-free B contact features plus whitelisted authored root timing; no labels or authored geometry."""
from collections import defaultdict
import numpy as np

DEFINITIONS = {
 'coord_role_split':'Mean over active 125ms bins of sqrt(continuous-role duty * opposite discrete-action share), summed both directions. Hold or dye-owned Arc only; opposite continuous starts excluded.',
 'coord_async_switch':'Per-action mean nonuniform inter-hand phase deviation plus continuous-role reversal fraction. Uniform synchronous or 1:1 alternating packets are neutral.',
 'coord_kinematic_decouple':'Mean over simultaneous moving contact samples of speed asymmetry and non-mirror direction mismatch; normalized by total two-hand speed. No absolute speed or crossed-position burden.',
 'arc_fixed':'Tracking-time mean log1p(speed/.5) weighted by .1 baseline + direction change + nonlinear speed change; plus per-tracking-second acquisition and short-episode fractions. No opposite-hand events.',
 'rhythm_jump':'Within phrases (gaps <=.6s), mean excess adjacent absolute log2 IOI ratio above .1; uniform pulse zero.',
 'rhythm_entropy':'Conditional entropy of quantized phrase-local IOI transitions, normalized by log2(9); uniform pulse zero.',
 'rhythm_syncopation':'Positive excess accent weak-phase fraction above all-packet weak-phase baseline times (1+maximum local 2s accent weak-phase fraction)/2. Accent=chord, sky, tracking acquisition, restart. Beat phase from whitelisted root-group AFF timing only, integrated positive BPM; no authored geometry enters. Without timing (synthetic controls only), phrase-local pulse fallback.'}
PARAMETERS=dict(accentNeutrality='subtract phrase packet weak-phase baseline',stepUs=125000,phraseGapUs=600000,packetToleranceUs=2000,jumpDeadzone=.1,clockSubdivision=4,arcBase=.1,arcChordHalfWidthSteps=1)


def rhythm(times, accents, clock=None):
    times=np.asarray(times); gaps=np.diff(times)/1e6
    jumps=[];pairs=[];weak=[];weak_times=[];background=[]
    cuts=np.r_[0,np.flatnonzero(gaps>.6)+1,len(times)]
    for a,b in zip(cuts,cuts[1:]):
        g=gaps[a:b-1]
        if not len(g):continue
        z=np.clip(np.rint(np.log2(g/np.median(g))*2),-4,4).astype(int)+4
        if len(g)>1:
            jumps.extend(np.maximum(0,abs(np.diff(np.log2(g)))-.1))
            pairs.extend(zip(z[:-1],z[1:]))
        beat=4*np.median(g)*1e6
        for i in range(a,b):
            phase=(((times[i]-times[a])/beat) if clock is None else clock(times[i]))%1
            off=float(min(phase,1-phase)>.08)
            background.append(off)
            if accents[i]:
                weak.append(off);weak_times.append(times[i])
    counts=np.zeros((9,9))
    for a,b in pairs:counts[a,b]+=1
    total=counts.sum(); entropy=0.
    for row in counts:
        if row.sum():
            p=row[row>0]/row.sum();entropy-=row.sum()/max(1,total)*np.sum(p*np.log2(p))/np.log2(9)
    concentration=0.
    if weak:
        wt=np.asarray(weak_times);wv=np.asarray(weak)
        concentration=max(wv[max(0,np.searchsorted(wt,t-2e6)):i+1].mean() for i,t in enumerate(wt))
    return dict(rhythm_jump=float(np.mean(jumps)) if jumps else 0.,rhythm_entropy=float(entropy),
                rhythm_syncopation=float(max(0.,np.mean(weak)-np.mean(background))*(1+concentration)/2) if weak else 0.)


def arc_measure(d,f):
    step=PARAMETERS['stepUs'];arc_values=[];arc_seconds=0.;acquisitions=0;short=0;tracking=[]
    for cid,intervals in f.arc_intervals(d).items():
        c=d['by'][cid]
        for a,b in intervals:
            acquisitions+=1;short+=(b-a)<500000;arc_seconds+=(b-a)/1e6;tracking.append(a)
            # Quadrature samples every 125ms, including short episodes.
            for t in np.arange(a+(min(step,b-a)//2),b,step):
                p=f.point(c,t);u=p-f.point(c,max(a,t-step));v=f.point(c,min(b,t+step))-p
                nu=np.linalg.norm(u);nv=np.linalg.norm(v)
                turn=(1-np.clip(np.dot(u,v)/(nu*nv),-1,1))/2 if nu*nv>1e-12 else 0.
                speed=(nu+nv)/max(1e-6,(min(b,t+step)-max(a,t-step))/1e6)
                nonlinear=abs(nu-nv)/max(1e-9,nu+nv)
                arc_values.append((np.log1p(speed/.5)*(.1+turn+nonlinear),min(step,b-a)/1e6))
    arc=sum(v*w for v,w in arc_values)/max(1e-9,sum(w for _,w in arc_values))
    arc+=np.log1p(acquisitions/max(1.,arc_seconds))*(short/max(1,acquisitions)+.25)
    return float(arc),tracking


def measure(plan,kinds,f,clock=None):
    d=f.canonical(plan,kinds);cs=d['contacts'];step=PARAMETERS['stepUs']
    end=max(c['end'] for c in cs)
    times=np.arange(step//2,end,step)
    if not len(times):times=np.array([end//2])
    n=len(times)
    continuous={cid:list(v) for cid,v in f.arc_intervals(d).items()}
    for hit in d['hits']:
        if hit['kind']=='hold':
            c=d['by'][hit['contact']];continuous[c['id']]=[(c['start'],c['end'])]
    duty={h:np.zeros(n) for h in 'LR'};vel={h:np.zeros((n,2)) for h in 'LR'};present={h:np.zeros(n) for h in 'LR'}
    tracking=[];arc_values=[];arc_seconds=0.;acquisitions=0;short=0
    for c in cs:
        ix=np.flatnonzero((times>=c['start'])&(times<c['end']))
        for i in ix:
            a=max(c['start'],times[i]-step//2);b=min(c['end'],times[i]+step//2)
            vel[c['hand']][i]+=(f.point(c,b)-f.point(c,a))/max(1e-6,(b-a)/1e6)
            present[c['hand']][i]+=1
    for cid,intervals in continuous.items():
        c=d['by'][cid]
        for a,b in intervals:
            duty[c['hand']][(times>=a)&(times<b)]=1
    arc,tracking=arc_measure(d,f)
    actions=d['actions'];packets=f.packets(t for _,t in actions)
    active=np.zeros(n,bool)
    for t in packets:active|=abs(times-t)<=300000
    active|=(duty['L']+duty['R'])>0
    discrete={h:np.zeros(n) for h in 'LR'};all_down={h:np.zeros(n) for h in 'LR'}
    for finger,t in actions:
        i=np.searchsorted(times,t);i=min(max(0,i),n-1);h=finger[0];all_down[h][i]+=1
        cont=any(c['finger']==finger and any(a<=t<b for a,b in continuous.get(c['id'],[])) for c in cs if c['start']<=t<c['end'])
        if not cont:discrete[h][i]+=1
    denom=all_down['L']+all_down['R']
    share={h:np.divide(discrete[h],denom,out=np.zeros(n),where=denom>0) for h in 'LR'}
    role=np.sqrt(duty['L']*share['R'])+np.sqrt(duty['R']*share['L'])
    role_sign=np.sign(duty['L']*share['R']-duty['R']*share['L']);rs=role_sign[role_sign!=0]
    switches=float(np.mean(rs[1:]!=rs[:-1])) if len(rs)>1 else 0.
    phase=[]
    for h in 'LR':
        own=f.packets(t for finger,t in actions if finger[0]==h);other=f.packets(t for finger,t in actions if finger[0]!=h)
        for a,b in zip(own,own[1:]):
            if not 0<b-a<=600000:continue
            tt=other[(other>=a)&(other<=b)]
            for t in tt:
                p=(t-a)/(b-a);phase.append(max(0,min(p,abs(p-.5),1-p)-2000/(b-a))*2)
    both=(present['L']>0)&(present['R']>0)
    l=vel['L'];r=vel['R'];nl=np.linalg.norm(l,axis=1);nr=np.linalg.norm(r,axis=1)
    mirror=r*np.array([-1,1]);delta=np.minimum(np.linalg.norm(l-r,axis=1),np.linalg.norm(l-mirror,axis=1))
    dec=np.divide(delta+abs(nl-nr),2*(nl+nr),out=np.zeros(n),where=(nl+nr)>1e-9)
    accents=[]
    for i,t in enumerate(packets):
        aa=[finger for finger,at in actions if abs(at-t)<=2000]
        accents.append(len(aa)>1 or any(abs(at-t)<=2000 for at in tracking) or
                       any(abs(hit['time']-t)<=2000 and hit['kind']=='arctap' for hit in d['hits']) or
                       (i>0 and t-packets[i-1]>300000))
    features=dict(coord_role_split=float(role[active].mean()) if active.any() else 0.,
                  coord_async_switch=(float(np.mean(phase)) if phase else 0.)+switches,
                  coord_kinematic_decouple=float(dec[both].mean()) if both.any() else 0.,arc_fixed=float(arc),
                  **rhythm(packets,accents,clock))
    return features
