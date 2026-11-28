"""Density controls, frozen single-axis revisions, and blinded fatigue clips.

The statistical remainder is signed and is not a physiological zero scale.
Only AFF facts enter the measurements; official labels enter total fits only.
"""
from __future__ import annotations
import bisect,copy,math
from collections import Counter
import numpy as np
from arcaea.demands.endurance_study import ControlledDesign
from arcaea.common.runtime import AXES


def weighted_tail(values,weights,fraction=.1):
    values=np.asarray(values,dtype=float);weights=np.asarray(weights,dtype=float)
    need=weights.sum()*fraction
    if need<=0:return 0.
    total=0.;remaining=need
    for i in np.argsort(-values,kind='stable'):
        take=min(remaining,weights[i]);total+=take*values[i];remaining-=take
        if remaining<=1e-12:break
    return float(total/need)


def contact_bin_counts(rows):
    """Invert the exact eight-bin/two-second count window (250ms full bins)."""
    counts=[];previous=np.zeros(2)
    for i,r in enumerate(rows):
        rate=np.array(r['contact']);count=2*(rate-previous)+(counts[i-8] if i>=8 else 0)
        counts.append(count);previous=rate
    return np.array(counts)


def fresh_clip_rows(rows,counts,start,end):
    """Reset the two-second contact window too; no invisible pre-clip actions."""
    indices=[i for i,r in enumerate(rows) if r['time']>=start and r['end']<=end]
    if not indices or rows[indices[0]]['time']!=start or rows[indices[-1]]['end']!=end:raise ValueError('Fatigue clips must align with full evidence bins')
    result=[];prefix=np.vstack((np.zeros(2),np.cumsum(counts[indices],axis=0)))
    for j,i in enumerate(indices):
        if rows[i]['end']-rows[i]['time']!=250:raise ValueError('Contact inversion requires full 250ms bins')
        if np.min(counts[i])<-.000001:raise ValueError('Contact window inversion produced negative counts')
        r=dict(rows[i]);r['contact']=((prefix[j+1]-prefix[max(0,j-7)])/2).tolist();r['contactCount']=counts[i].tolist();result.append(r)
    return result


def state_summary(rows,tau=30,*,start=None,end=None,target_start=None):
    """Re-extracted contact+occupation driver, exact partial-bin recovery.

    Fresh-start comparison resets the same driver for the last three seconds.
    The two-second action window is an upstream fact, shared by all controls.
    """
    local=[]
    for r in rows:
        a=max(r['time'],start) if start is not None else r['time']
        b=min(r['end'],end) if end is not None else r['end']
        if b>a:local.append((a,b,r))
    if not local:return dict(density=0.,occupation=0.,state=0.,persistence=0.,seconds=0.,activeSeconds=0.,focusPower=0.)
    powers=np.array([np.array(r['contact'])+r['occupied'] for a,b,r in local]);peak=float(powers.max(initial=0))
    states=[np.zeros(2)];times=[local[0][0]];maximum=0.;extra=0.;duration=0.;active=0.;contacts=0.;occupation=0.;focus=0.;focus_dt=0.
    for i,(a,b,r) in enumerate(local):
        dt=(b-a)/1000;decay=np.exp(-dt/tau);states.append(states[-1]*decay+powers[i]*(1-decay));times.append(b)
        if target_start is None or b>target_start:maximum=max(maximum,float(states[-1].max()))
        duration+=dt;active+=dt*bool(r['active']);contacts+=sum(r['contactCount']) if 'contactCount' in r else sum(r['contact'])*dt;occupation+=sum(r['occupied'])*dt
        take=max(0.,b-max(a,local[-1][1]-8000))/1000;focus+=float(max(r.get('work',powers[i])))*take;focus_dt+=take
        cutoff=b-3000
        if r['active'] and peak and cutoff>times[0] and (target_start is None or b>target_start):
            j=bisect.bisect_right(times,cutoff,hi=i+1)-1
            old=states[j]*np.exp(-(cutoff-times[j])/1000/tau)+powers[j]*(1-np.exp(-(cutoff-times[j])/1000/tau))
            extra=max(extra,float((old*np.exp(-3/tau)*powers[i]/peak**2).max()))
    return dict(density=contacts/duration,occupation=occupation/duration,state=maximum,persistence=extra,seconds=duration,activeSeconds=active,focusPower=focus/max(focus_dt,1e-9))


def aim_measure(events,start=-math.inf,end=math.inf):
    values=[float(a['bits']) for a in events if start<=a['time']<end and 0<a['dt']<=2]
    return [float(np.mean(values)) if values else 0.,weighted_tail(values,np.ones(len(values)))]


def reading_measure(notes,rows,start=-math.inf,end=math.inf):
    """Decompose the existing local pressure; replace peak/tail by time mean."""
    notes=sorted(notes,key=lambda n:n['time']);times=[n['time'] for n in notes];total=np.zeros(3);duration=0.
    for r in rows:
        dt=max(0.,min(end,r['end'])-max(start,r['time']))/1000 if r['active'] else 0.
        if not dt:continue
        local=notes[bisect.bisect_left(times,r['end']-2000):bisect.bisect_left(times,r['end'])]
        if local:
            pressure=np.array([[max(0.,math.log(.75/max(.05,n['speed'])))/.0738,n['svError']/.0753,max(0.,1-n['clearLeadMs']/500)/.0448 if n['occludedFraction']>0 else 0.] for n in local])
            total+=pressure.mean(0)*dt
        duration+=dt
    return (total/max(duration,1e-9)).tolist()


def discrete_onsets(events,origin=0):
    times=[]
    for e in events:
        if e.get('noinput'):continue
        if e['kind'] in ('tap','hold'):times.append(e['time']-origin)
        elif e['kind']=='arc':times.extend(t-origin for t in e.get('taps',[]))
    groups=[]
    for t in sorted(times):
        if not groups or t-groups[-1]>2:groups.append(t)
    return groups


def rhythm_measure(onsets,tempo,start,end):
    anchors=tempo['anchors'];at=[a['time'] for a in anchors]
    def beat(t):
        a=anchors[max(0,bisect.bisect_right(at,t)-1)]
        return a['beat']+(t-a['time'])*a['bpm']/60000
    local=onsets[bisect.bisect_left(onsets,start):bisect.bisect_left(onsets,end)]
    gaps=[];irregular=[]
    for a,b in zip(local,local[1:]):
        if not 10<b-a<1000:continue
        v=beat(b)-beat(a)
        if v<=0:continue
        lg=math.log2(v);gaps.append(int(math.floor(lg*12+.5)));irregular.append(min(1.,max(0.,abs(lg-round(lg))-2/(b-a)/math.log(2))/.4))
    def entropy(counts):
        n=sum(counts.values());return -sum(v/n*math.log2(v/n) for v in counts.values()) if n else 0.
    contexts={}
    for i in range(2,len(gaps)):contexts.setdefault(tuple(gaps[i-2:i]),Counter())[gaps[i]]+=1
    supported=[v for v in contexts.values() if sum(v.values())>=3];n=sum(sum(v.values()) for v in supported)
    conditional=sum(entropy(v)*sum(v.values()) for v in supported)/n if n else 0.
    return [float(np.mean(irregular)) if irregular else 0.,entropy(Counter(gaps))+conditional]


def measure_evidence(evidence,taus=(12,30,60),clip=None):
    origin=evidence['timeOriginMs'];onsets=discrete_onsets(evidence['events'],origin);branches=[]
    for branch in evidence['branches']:
        rows=branch['input'];start,end=(clip[0]-origin,clip[1]-origin) if clip else (rows[0]['time'],rows[-1]['end'])
        state={t:state_summary(rows,t,start=start,end=end) for t in taus}
        if clip:rhythm=rhythm_measure(onsets,branch['tempo'],start,end)
        else:
            intervals=[(a,min(a+8000,end)) for a in np.arange(start,end,4000)]
            supported=[(a,b) for a,b in intervals if b-a>=4000]
            rhythm=np.mean([rhythm_measure(onsets,branch['tempo'],a,b) for a,b in supported],axis=0).tolist() if supported else [0.,0.]
        branches.append(dict(state=state,aim=aim_measure(branch['aim'],start,end),reading=reading_measure(branch['notes'],rows,start,end),rhythm=rhythm))
    first=taus[0]
    return dict(axes={axis:np.mean([b[axis] for b in branches],axis=0).tolist() for axis in ('aim','reading','rhythm')},
                states={t:float(np.mean([b['state'][t]['state'] for b in branches])) for t in taus},
                persistence={t:float(np.mean([b['state'][t]['persistence'] for b in branches])) for t in taus},
                **{k:float(np.mean([b['state'][first][k] for b in branches])) for k in ('density','occupation','seconds','activeSeconds','focusPower')})


def projection(density,log_state,training):
    """No official labels, held-out inputs or clipping enter projection fitting."""
    d=np.log1p(density);s=np.asarray(log_state);use=np.asarray(training,dtype=bool)
    if not use.any():raise ValueError('Projection requires training rows')
    variance=float(np.var(d[use]));slope=max(0.,float(np.mean((d[use]-d[use].mean())*(s[use]-s[use].mean()))/variance)) if variance else 0.
    intercept=float(s[use].mean()-slope*d[use].mean());fitted=intercept+slope*d
    return s-fitted,dict(intercept=intercept,slope=slope,trainingRows=int(use.sum()))


def axis_coordinates(measurement,axis):
    v=measurement['axes'][axis]
    return [float(np.mean(v))] if axis=='aim' else v


def matched_density_pairs(charts,density,outer,max_ratio=1.15):
    """Both charts held out of the same fit; choose neighbours without labels."""
    pairs=set()
    for i,c in enumerate(charts):
        if density[i]<=0:continue
        eligible=[j for j,d in enumerate(charts) if j!=i and d['song_id']!=c['song_id'] and outer[j]==outer[i] and density[j]>0 and max(density[i],density[j])/min(density[i],density[j])<=max_ratio]
        if eligible:
            j=min(eligible,key=lambda j:(abs(math.log(density[i]/density[j])),charts[j]['id']));pairs.add(tuple(sorted((i,j))))
    return sorted(pairs)


def density_pair_metrics(labels,predictions,pairs):
    # 7.x is an interval, so its point-label ordering is deliberately excluded.
    valid=[(a,b) for a,b in pairs if min(labels[a],labels[b])>=8]
    deltas=[abs((predictions[a]-predictions[b])-(labels[a]-labels[b])) for a,b in valid]
    decisive=[(a,b) for a,b in valid if abs(labels[a]-labels[b])>=.2-1e-9]
    return dict(pairs=len(valid),deltaMAE=float(np.mean(deltas)) if deltas else None,decisivePairs=len(decisive),orderAccuracy=float(np.mean([(predictions[a]-predictions[b])*(labels[a]-labels[b])>0 for a,b in decisive])) if decisive else None)


def study_arms():
    arms=[dict(id='legacy',split='legacy',axis=None)]
    for mode in ('density','density-legacy','density-residual','density-positive-residual','density-persistence','density-duration','density-residual-occupation'):
        arms.append(dict(id=mode,split=mode,axis=None))
    for axis in ('aim','reading','rhythm'):
        for split in ('legacy','density-residual'):
            arms.append(dict(id=split+'-rebuild-'+axis,split=split,axis=axis))
    return [dict(a,mode='none' if a['split'] in ('density','density-duration') else 'legacy',omit=[],scale='train-max',density=False) for a in arms]


class SeparationDesign(ControlledDesign):
    def __init__(self,records,low,measurements,taus):
        super().__init__(records,low,{},dict.fromkeys(taus,1.))
        self.measurements=measurements

    def matrix(self,arm,tau,training):
        if arm['split']=='legacy' and not arm['axis']:return super().matrix(arm,tau,training)
        tr=np.asarray(training,dtype=bool);split=arm['split'];axis=arm['axis'];x=self.base.copy();keep=[0];columns=[dict(feature='intercept',axis=None)];meta=dict(columns=columns,references={})
        def append(raw,name,group,log=True):
            nonlocal x
            raw=np.asarray(raw,dtype=float);v=np.log1p(raw) if log else raw;reference=max(1e-9,float(np.max(abs(v[tr]))));x=np.column_stack((x,v/reference));keep.append(x.shape[1]-1);columns.append(dict(feature=name,axis=group));meta['references'][name]=reference
        if split=='legacy':
            raw=self.legacy[tau];reference=max(1e-9,float(raw[tr].max()));x[:,self.endurance_column]=np.log1p(raw)/np.log1p(reference);meta['references']['endurance']=reference
        for i,d in enumerate(self.low['definition'],1):
            if AXES[d['axis']]==axis or d['axis']==1 and split!='legacy':continue
            keep.append(i);columns.append(dict(feature=d['feature'],axis=AXES[d['axis']]))
        if split!='legacy':
            density=np.array([m['density'] for m in self.measurements]);append(density,'density',None)
            if split in ('density-residual','density-positive-residual','density-residual-occupation'):
                remainder,model=projection(density,np.log1p(self.legacy[tau]),tr);meta['densityProjection']=model
                if split=='density-positive-residual':remainder=np.maximum(0.,remainder)
                append(remainder,'endurance-remainder','endurance',log=False)
            elif split=='density-legacy':append(self.legacy[tau],'legacy-state','endurance')
            elif split=='density-persistence':append([m['persistence'][tau] for m in self.measurements],'persistence','endurance')
            if split=='density-duration':append([m['activeSeconds'] for m in self.measurements],'active-duration',None)
            if split=='density-residual-occupation':append([m['occupation'] for m in self.measurements],'occupation',None)
        if axis:
            a=np.array([axis_coordinates(m,axis) for m in self.measurements])
            for j in range(a.shape[1]):append(a[:,j],axis+'-revised-'+str(j+1),axis)
        return x[:,keep],meta
