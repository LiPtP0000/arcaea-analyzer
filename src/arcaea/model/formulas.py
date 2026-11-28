"""Explicit mechanism formulas followed by a separately fitted risk conversion.

Human comparisons calibrate formula parameters. Official constants calibrate only
the total conversion. All measurements and both radar views remain AFF-derived.
"""
from __future__ import annotations
import copy
from collections import Counter,defaultdict
import numpy as np
from scipy.signal import lfilter
from arcaea.common.runtime import AXES

PHYSICAL=np.array([True,False,True,True,False,True,True,False])
FIELDS=('exposure','presses','rate','occupied','aimDistance','aimPressure','aimCount',
        'movement','cross','arcSpeed','arcTurn','coordination','rhythm','multi','reading','work')

def supported_cadences(contacts):
    """Four actual hand actions support cadence; rests cannot dilute a short run."""
    result=[]
    for hand in (0,1):
        times=np.sort(contacts[contacts[:,1]==hand,0]);rates=np.zeros(len(times))
        for i in range(max(0,len(times)-3)):
            for j in range(i+1,len(times)):
                span=times[j]-times[i]
                if span>1000 or times[j]-times[j-1]>500:break
                if j-i<3:continue
                rate=(j-i)*1000/max(150,span)
                rates[i:j+1]=np.maximum(rates[i:j+1],rate)
        result.extend(zip(times,np.full(len(times),hand),rates))
    return np.asarray(result,dtype=float).reshape((-1,3))

def supported_burst_loads(contacts,threshold,exponent):
    """Short runs carry partial evidence; three intervals support full load.

    Speed and support must come from the same contiguous run. The old 150 ms
    minimum span bounds a two-action packet without discarding it altogether.
    """
    result=[]
    for hand in (0,1):
        times=np.sort(contacts[contacts[:,1]==hand,0]);loads=np.zeros(len(times))
        for i in range(max(0,len(times)-1)):
            for j in range(i+1,len(times)):
                span=times[j]-times[i]
                if span>1000 or times[j]-times[j-1]>500:break
                rate=(j-i)*1000/max(150,span)
                value=min(1.,(j-i)/3)*max(0.,rate-threshold)**exponent
                loads[i:j+1]=np.maximum(loads[i:j+1],value)
        result.extend(zip(times,np.full(len(times),hand),loads))
    return np.asarray(result,dtype=float).reshape((-1,3))

def active_arc_moments(d,*,precision=False):
    """Integrate motion, then divide by actual hand control time in each frame."""
    n=len(d['time']);means=np.zeros((n,2,3));seconds=np.zeros((n,2))
    if not n:return means,seconds
    if 'ledger' not in d:raise ValueError('Active Arc control requires a motion ledger')
    for hand in (0,1):
        events=d['ledger']['motion'];select=events[:,2]==hand
        if precision:
            if 'motionPrecision' not in d['ledger']:raise ValueError('Arc tolerance evidence required; re-extract the AFF')
            pressure=d['ledger']['motionPrecision']
            if pressure.shape!=(len(events),) or not np.isfinite(pressure).all() or (pressure<0).any() or (pressure>1).any():raise ValueError('Invalid Arc tolerance pressure')
            events=events.copy();events[:,3]*=1+.5*pressure
        events=events[select]
        if not len(events):continue
        values=np.c_[events[:,3],events[:,4],events[:,3]*events[:,4],np.ones(len(events))]
        times=np.r_[events[:,0],events[:,1]];changes=np.r_[values,-values]
        order=np.argsort(times,kind='stable');times=times[order];rates=np.cumsum(changes[order],axis=0)
        active=rates[:,3]>0;rates[~active,:3]=0;rates[:,3]=active
        integrals=np.vstack((np.zeros(4),np.cumsum(rates[:-1]*np.diff(times)[:,None]/1000,axis=0)))
        def at(queries):
            indices=np.searchsorted(times,queries,side='right')-1;valid=indices>=0;indices=np.maximum(0,indices)
            result=integrals[indices]+rates[indices]*(queries-times[indices])[:,None]/1000
            result[~valid]=0;return result
        mass=np.maximum(0,at(d['end'])-at(d['time']))
        seconds[:,hand]=mass[:,3]
        means[:,hand]=np.divide(mass[:,:3],mass[:,3,None],out=np.zeros((n,3)),where=mass[:,3,None]>1e-12)
    return means,seconds

def geometric_arc_turns(d):
    """Speed-weighted corners after the existing .015 spatial simplification."""
    if 'arcCorners' not in d['ledger']:raise ValueError('Geometric Arc corners required; re-extract the AFF')
    values=np.zeros((len(d['time']),2));events=d['ledger']['arcCorners']
    for hand in (0,1):
        selected=events[(events[:,1]==hand)&(events[:,0]>=d['time'][0])&(events[:,0]<=d['end'][-1])]
        selected=selected[np.argsort(selected[:,0],kind='stable')]
        times=selected[:,0];prefix=np.r_[0,np.cumsum(selected[:,2])]
        lo=np.searchsorted(times,d['end']-2000,side='left');hi=np.searchsorted(times,d['end'],side='left')
        hi[-1]=np.searchsorted(times,d['end'][-1],side='right')
        values[:,hand]=(prefix[hi]-prefix[lo])/2
    return values

def note_window_rhythm(onsets,anchors,queries,include_last=True,phrase=False,*,reference=False):
    """Intrinsic rhythm uses up to 32 intervals, independent of playback speed."""
    result=np.zeros((len(queries),2))
    if len(onsets)<2:return result
    if not len(anchors):raise ValueError('Missing musical tempo')
    if not reference:
        from arcaea.demands.rhythm_native import evaluate
        accelerated=evaluate(onsets,anchors,queries,include_last,phrase)
        if accelerated is not None:return accelerated
    indices=np.maximum(0,np.searchsorted(anchors[:,0],onsets,side='right')-1)
    beats=anchors[indices,2]+(onsets-anchors[indices,0])*anchors[indices,1]/60000
    gaps=np.diff(onsets);beat_gaps=np.diff(beats)
    long_gaps=np.zeros(len(gaps),dtype=bool)
    if phrase:
        for i,gap in enumerate(gaps):
            previous=gaps[max(0,i-32):i];previous=previous[previous>10]
            if len(previous):long_gaps[i]=gap>=4*np.median(previous)
    def entropy(counts):
        total=sum(counts.values())
        return -sum((n/total)*np.log2(n/total) for n in counts.values()) if total else 0.
    previous_hi=-1
    for frame,end in enumerate(queries):
        hi=np.searchsorted(onsets,end,side='right' if include_last and frame+1==len(queries) else 'left')
        if hi==previous_hi:
            result[frame]=result[frame-1];continue
        previous_hi=hi
        tokens=[];phrases=[];metrical=[];phrase_id=0
        for j in range(max(1,hi-32),hi):
            gap=gaps[j-1];b=beat_gaps[j-1]
            if gap<=10 or b<=0 or (long_gaps[j-1] if phrase else b>=2):
                phrase_id+=1
                if phrase:tokens.clear();phrases.clear();metrical.clear()
                continue
            lg=np.log2(b);residual=max(0,abs(lg-np.floor(lg+.5))-2/gap/np.log(2.))
            metrical.append(min(1,residual/.4))
            tokens.append(int(np.floor(lg*12+.5)));phrases.append(phrase_id)
        if phrase:
            selected=Counter(tokens)
            for order in range(min(8,len(tokens)-1),0,-1):
                key=tokens[-1-order:-1]
                following=Counter(tokens[j] for j in range(order,len(tokens)) if tokens[j-order:j]==key)
                if sum(following.values())>=2:selected=following;break
            result[frame]=[np.mean(metrical) if metrical else 0,entropy(selected) if len(tokens)>1 else 0]
            continue
        counts=Counter(tokens);first=defaultdict(Counter);second=defaultdict(Counter)
        for j,token in enumerate(tokens):
            if j and phrases[j-1]==phrases[j]:first[tokens[j-1]][token]+=1
            if j>=2 and phrases[j-2]==phrases[j]:second[tuple(tokens[j-2:j])][token]+=1
        variations=[]
        for j in range(1,len(tokens)):
            if phrases[j-1]!=phrases[j]:continue
            selected=counts
            if sum(first[tokens[j-1]].values())>=3:selected=first[tokens[j-1]]
            if j>=2 and phrases[j-2]==phrases[j] and sum(second[tuple(tokens[j-2:j])].values())>=3:selected=second[tuple(tokens[j-2:j])]
            variations.append(entropy(selected))
        result[frame]=[np.mean(metrical) if metrical else 0,np.mean(variations) if variations else 0]
    return result

def joint_onset_pattern(events,ends,start):
    """Mixing joint and single onsets requires different simultaneous hand roles."""
    groups=[]
    for time,hand in sorted(events.tolist()):
        if groups and time-groups[-1][0]<=2:groups[-1][1]|=1<<int(hand)
        else:groups.append([time,1<<int(hand)])
    if not groups:return np.zeros(len(ends))
    times=np.array([a[0] for a in groups]);masks=np.array([a[1] for a in groups])
    prefix=np.r_[0,np.cumsum(masks==3)]
    lo=np.searchsorted(times,np.maximum(start,ends-2000),side='left');hi=np.searchsorted(times,ends,side='left')
    hi[-1]=np.searchsorted(times,ends[-1],side='right')
    fraction=np.divide(prefix[hi]-prefix[lo],hi-lo,out=np.zeros(len(ends)),where=hi>lo)
    return 4*fraction*(1-fraction)

def encode(record):
    risk=record['risk']
    if risk['version']!='execution-risk-facts/4':raise ValueError('Unsupported risk measurements')
    branches=[]
    for orientation,rows in enumerate([risk['rows']]+([risk['mirrorRows']] if 'mirrorRows' in risk else [])):
        d={k:np.asarray([r[k] for r in rows],dtype=float).reshape((-1,3 if k=='multi' else 2)) for k in FIELDS}
        d['axisExposure']=np.asarray([r['axisExposure'] for r in rows],dtype=float).reshape((-1,2,8))
        d['rhythmHistogram']=np.asarray([r['rhythmHistogram'] for r in rows],dtype=float)
        d['multiActivation']=np.asarray([r['multiActivation'] for r in rows],dtype=float)
        d.update(time=np.asarray([r['time'] for r in rows],dtype=float),end=np.asarray([r['end'] for r in rows],dtype=float))
        d['reading'][:,1]=np.where(np.abs(d['reading'][:,1])<1e-10,0,d['reading'][:,1])
        if any(not np.isfinite(v).all() for v in d.values()):raise ValueError('Nonfinite risk facts')
        if any((v<0).any() for k,v in d.items() if k not in ('time','end')):raise ValueError('Negative risk facts')
        ledger=risk.get('mirrorLedger' if orientation else 'ledger')
        if ledger is not None:
            d['ledger']={k:np.asarray(ledger[k],dtype=float).reshape((-1,2 if k=='contacts' else 5)) for k in ('contacts','transfers','motion')}
            if 'motionPrecision' in ledger:d['ledger']['motionPrecision']=np.asarray(ledger['motionPrecision'],dtype=float)
            if 'arcCorners' in ledger:d['ledger']['arcCorners']=np.asarray(ledger['arcCorners'],dtype=float).reshape((-1,3))
            columns=len(ledger['reading'][0]) if ledger['reading'] else 6
            d['ledger']['reading']=np.asarray(ledger['reading'],dtype=float).reshape((-1,columns))
            if 'readingSpatial' in ledger:d['ledger']['readingSpatial']=np.asarray(ledger['readingSpatial'],dtype=float).reshape((-1,5))
            if 'aimAcquisitions' in ledger:
                columns=len(ledger['aimAcquisitions'][0]) if ledger['aimAcquisitions'] else 8
                d['ledger']['aimAcquisitions']=np.asarray(ledger['aimAcquisitions'],dtype=float).reshape((-1,columns))
            d['ledger']['cross']=np.asarray(ledger['cross'],dtype=float).reshape((-1,2))
            d['ledger']['onsets']=np.asarray(ledger['onsets'],dtype=float)
            d['ledger']['tempo']=np.asarray([[a['time'],a['bpm'],a['beat']] for a in ledger['tempo']],dtype=float).reshape((-1,3))
            sample_keys=('time','seconds','extra','independent','rms','spread')
            if ledger['multiSamples'] and all('independentRate' in a for a in ledger['multiSamples']):sample_keys+=('independentRate',)
            d['ledger']['multiSamples']=np.asarray([[a[k] for k in sample_keys] for a in ledger['multiSamples']],dtype=float).reshape((-1,len(sample_keys)))
            d['ledger']['multiAnchored']=np.asarray([a['time'] for a in ledger['multiAnchored']],dtype=float)
            clicks=[]
            for hand in (0,1):
                times=sorted({a[0] for a in ledger['contactEvents'] if a[1] is not None and a[1]>=0 and int(a[1])%2==hand and a[2] in ('ground','sky','hold')})
                last=-np.inf
                for t in times:
                    if t-last>2:clicks.append((t,hand));last=t
            d['ledger']['coordContacts']=np.asarray(clicks,dtype=float).reshape((-1,2))
            # Hand mirroring leaves the musical sequence unchanged. Share only
            # this label-free computation, while keeping every hand ledger separate.
            d['_rhythmMemo']=branches[0]['_rhythmMemo'] if branches and all(
                np.array_equal(d['ledger'][key],branches[0]['ledger'][key]) for key in ('onsets','tempo')) else {}
        branches.append(d)
    return branches

def slice_branch(d,start,end,*,cold=False):
    """Clip in the canonical time base; retain only actual task exposure.

    For cold fatigue clips, remove contacts before the clip from its initial rate
    window. The last eight-second focus is already beyond all local windows.
    """
    use=(d['end']>start)&(d['time']<end)
    r={k:v[use].copy() for k,v in d.items() if k not in ('ledger','rhythmNotes','arcAcceleration','arcControlMoments','arcPrecisionMoments','arcGeometricTurns','_rhythmMemo','_spatialMemo','multiRateParts','pairedMultiRateParts','coordTempo','coordJoint','arcWorkWindow','fatiguePhysicalChallenge')}
    if 'ledger' in d:r['ledger']=d['ledger']
    if '_rhythmMemo' in d:r['_rhythmMemo']=d['_rhythmMemo']
    if not len(r['time']):return r
    fraction=np.maximum(0,np.minimum(r['end'],end)-np.maximum(r['time'],start))/np.maximum(1e-12,r['end']-r['time'])
    sustained=r['exposure']-r['presses']
    if 'ledger' in d:
        events=d['ledger']['contacts']
        for j,(a,b) in enumerate(zip(r['time'],r['end'])):
            a=max(a,start);b=min(b,end)
            present=(events[:,0]>=a)&((events[:,0]<=b) if j==len(r['time'])-1 else (events[:,0]<b))
            for hand in (0,1):r['presses'][j,hand]=np.sum(present&(events[:,1]==hand))
    r['exposure']=r['presses']+sustained*fraction[:,None]
    r['axisExposure']*=fraction[:,None,None]
    for axis in (0,4):r['axisExposure'][:,:,axis]=r['presses']
    r['axisExposure'][:,:,1]=r['exposure']
    r['time']=np.maximum(r['time'],start);r['end']=np.minimum(r['end'],end)
    if 'ledger' in r:
        r['ledger']=dict(r['ledger'])
        events=r['ledger']['contacts'];use=(events[:,0]>=start)&(events[:,0]<=end)
        r['ledger']['burstCadences']=supported_cadences(events[use])
    if cold:
        for j,b in enumerate(r['end']):
            if b-2000>=start:continue
            if 'ledger' in d:
                events=d['ledger']['contacts'];pre=(events[:,0]<start)&(events[:,0]>=b-2000)
                lost=np.array([np.sum(pre&(events[:,1]==h)) for h in (0,1)])/2
                crossings=d['ledger']['cross'];before_cross=(crossings[:,0]<start)&(crossings[:,0]>=b-2000)
                lost_cross=np.array([np.sum(before_cross&(crossings[:,1]==h)) for h in (0,1)])/2
                r['cross'][j]=np.maximum(0,r['cross'][j]-lost_cross)
                r['work'][j]=np.maximum(0,r['work'][j]-lost_cross)
                transfers=d['ledger']['transfers'];before=(transfers[:,0]<start)&(transfers[:,0]>=b-2000)
                motions=d['ledger']['motion']
                seconds=np.maximum(0,np.minimum(start,motions[:,1])-np.maximum(b-2000,motions[:,0]))/2000
                for h in (0,1):
                    move=float(transfers[before&(transfers[:,1]==h),4].sum())/.25/2
                    arc=float(np.sum(seconds[motions[:,2]==h]*motions[motions[:,2]==h,3]))
                    r['movement'][j,h]=max(0,r['movement'][j,h]-move)
                    r['work'][j,h]=max(0,r['work'][j,h]-move-arc/.25)
            else:
                pre=(d['time']<start)&(d['end']>b-2000)
                lost=np.sum(d['presses'][pre],axis=0)/2
            r['rate'][j]=np.maximum(0,r['rate'][j]-lost)
            r['work'][j]=np.maximum(0,r['work'][j]-lost)
    return r

def work_power(d,f):
    """Press, movement and contact-constraint units remain separately visible."""
    if 'workOverride' in d:return d['workOverride']
    constraint=d['cross']+d['occupied']+np.maximum(0,d['occupied']-1)
    arc=np.maximum(0,d['work']-d['rate']-d['movement']-constraint)
    window=f.get('workWindowMode','active-only')
    if window not in ('active-only','continuous-estimate','task-continuous'):raise ValueError('Unknown work-window mode')
    if window!='active-only' and len(d['time']) and 'ledger' in d:
        if 'arcWorkWindow' not in d:
            values=np.zeros_like(d['rate'])
            for hand in (0,1):
                events=d['ledger']['motion'];events=events[events[:,2]==hand]
                if not len(events):continue
                starts=np.maximum(events[:,0],d['time'][0]);valid=events[:,1]>starts;events=events[valid];starts=starts[valid]
                if not len(events):continue
                times=np.r_[starts,events[:,1]];changes=np.r_[events[:,3],-events[:,3]]
                order=np.argsort(times,kind='stable');times=times[order];rates=np.cumsum(changes[order])
                integral=np.r_[0,np.cumsum(rates[:-1]*np.diff(times))]
                def at(queries):
                    indices=np.searchsorted(times,queries,side='right')-1;valid=indices>=0;indices=np.maximum(0,indices)
                    result=integral[indices]+rates[indices]*(queries-times[indices]);result[~valid]=0;return result
                values[:,hand]=np.maximum(0,at(d['end'])-at(d['end']-2000))/2000/.25
            d['arcWorkWindow']=values
        arc=d['arcWorkWindow']
    value=(d['rate']+f.get('workMovementWeight',1)*d['movement']+
                    f.get('workArcWeight',f.get('workMovementWeight',1))*arc+
                    f.get('workConstraintWeight',1)*constraint)
    if window=='continuous-estimate':return value
    active=(d['exposure'].sum(axis=1)>0)[:,None] if window=='task-continuous' else d['exposure']>0
    return np.where(active,value,0)

def history(d,f,*,reference=False):
    """Exact exponential loading/recovery; lag and capacity grace are explicit."""
    n=len(d['time']);out=np.zeros((n,2))
    if not n:return out
    tau=float(f['fatigueTauSeconds']);fresh=float(f['freshWindowSeconds'])
    grace=f.get('fatigueGraceMode','lag')
    if grace not in ('lag','capacity'):raise ValueError('Unknown fatigue grace mode')
    if grace=='capacity':fresh=0
    if tau<=0 or fresh<0:raise ValueError('Invalid fatigue time constants')
    dt=(d['end']-d['time'])/1000
    power=work_power(d,f);activation=f.get('fatigueActivation','load-threshold')
    if activation not in ('load-threshold','state-reserve'):raise ValueError('Unknown fatigue activation')
    threshold=0 if activation=='state-reserve' else f['fatigueThreshold']
    exponent=f.get('fatigueLoadExponent',2)
    if exponent not in (1,2):raise ValueError('Fatigue load exponent must be one or two')
    driver_mode=f.get('fatigueDriver','excess-power')
    if driver_mode not in ('excess-power','excess-fraction','saturating-power'):raise ValueError('Unknown fatigue driver')
    if driver_mode in ('excess-fraction','saturating-power') and (activation!='load-threshold' or f.get('fatigueResponse','absolute')!='absolute'):raise ValueError('Fractional workload uses a direct bounded state')
    driver=np.where(power<=f['workReference']*threshold,0,np.maximum(0,power/f['workReference']-threshold)**exponent)
    if driver_mode=='saturating-power':driver=np.divide(power,power+f['workReference']*threshold,out=np.zeros_like(power),where=power>0)**2
    if driver_mode=='excess-fraction':driver=np.divide(np.maximum(0,power-f['workReference']*threshold),power,out=np.zeros_like(power),where=power>0)
    dynamics=f.get('fatigueDynamics','single')
    if dynamics not in ('single','asymmetric'):raise ValueError('Unknown fatigue dynamics')
    mode=f.get('fatigueMode','normal')
    if mode not in ('normal','no-recovery','hold-on-recovery'):raise ValueError('Unknown fatigue recovery control')
    if mode=='hold-on-recovery' and dynamics!='asymmetric':raise ValueError('Holding recovery requires asymmetric dynamics')
    if dynamics=='asymmetric' and mode!='no-recovery':
        recovery=float(f['fatigueRecoverySeconds'])
        if not 0<recovery<=tau:raise ValueError('Recovery must be no slower than loading')
        if not reference and mode!='hold-on-recovery':
            from arcaea.demands.history_native import integrate
            accelerated=integrate(power,np.r_[d['time'][0],d['end']],f['workReference'],threshold,tau,recovery,fresh,exponent,driver_mode)
            if accelerated is not None:return accelerated
        states=np.zeros((n+1,2));hazard=np.zeros((n+1,2));rates=np.zeros((n,2))
        for i in range(n):
            rates[i]=np.where(driver[i]>=states[i],1/tau,0 if mode=='hold-on-recovery' else 1/recovery)
            decay=np.exp(-rates[i]*dt[i])
            states[i+1]=states[i]*decay+driver[i]*(1-decay)
            hazard[i+1]=hazard[i]+rates[i]*dt[i]
        edges=np.r_[d['time'][0],d['end']];cutoff=d['end']-fresh*1000;valid=cutoff>edges[0]
        indices=np.clip(np.searchsorted(edges,cutoff,side='right')-1,0,n-1)
        seconds=np.maximum(0,cutoff-edges[indices])/1000
        decay=np.exp(-rates[indices]*seconds[:,None])
        state_at_cutoff=states[indices]*decay+driver[indices]*(1-decay)
        hazard_at_cutoff=hazard[indices]+rates[indices]*seconds[:,None]
        out[valid]=state_at_cutoff[valid]*np.exp(-(hazard[1:][valid]-hazard_at_cutoff[valid]))
        return out
    states=np.zeros((n+1,2))
    # All but the final chart bin are full 250ms frames. lfilter is single-threaded.
    no_recovery=f.get('fatigueMode')=='no-recovery'
    if no_recovery:
        states[1:]=np.cumsum(driver*dt[:,None]/tau,axis=0)
    elif n>1 and np.allclose(dt[:-1],dt[0],rtol=0,atol=1e-12):
        decay=np.exp(-dt[0]/tau)
        states[1:]=lfilter([1-decay],[1,-decay],driver,axis=0)
        if dt[-1]!=dt[0]:
            decay=np.exp(-dt[-1]/tau);states[-1]=states[-2]*decay+driver[-1]*(1-decay)
    else:
        for i in range(n):
            decay=np.exp(-dt[i]/tau);states[i+1]=states[i]*decay+driver[i]*(1-decay)
    edges=np.r_[d['time'][0],d['end']];cutoff=d['end']-fresh*1000
    valid=cutoff>edges[0]
    indices=np.clip(np.searchsorted(edges,cutoff,side='right')-1,0,n-1)
    decay=np.exp(-np.maximum(0,cutoff-edges[indices])/1000/tau)
    if no_recovery:
        out[valid]=states[indices[valid]]+driver[indices[valid]]*(cutoff[valid]-edges[indices[valid]])[:,None]/1000/tau
    else:out[valid]=(states[indices[valid]]*decay[valid,None]+driver[indices[valid]]*(1-decay[valid,None]))*np.exp(-fresh/tau)
    return out

def fatigue_response(d,f):
    h=history(d,f)
    if f.get('fatigueGraceMode')=='capacity':
        if f.get('fatigueDriver') not in ('excess-fraction','saturating-power') or f.get('fatigueResponse')!='absolute':raise ValueError('Capacity grace requires a bounded workload and direct state')
        reserve=-np.expm1(-f['freshWindowSeconds']/f['fatigueTauSeconds'])
        return np.maximum(0,(h-reserve)/(1-reserve))
    reserve=f.get('fatigueActivation')=='state-reserve'
    excess=np.maximum(0,h-f['fatigueThreshold']) if reserve else h
    response=f.get('fatigueResponse','absolute')
    if response=='relative':
        u=np.maximum(0,work_power(d,f)/f['workReference']-(0 if reserve else f['fatigueThreshold']))**f.get('fatigueLoadExponent',2)
        denominator=h+u+(f['fatigueThreshold'] if reserve else f['fatigueThreshold']**f.get('fatigueLoadExponent',2))
        return np.divide(excess,denominator,out=np.zeros_like(h),where=denominator>0)
    if response!='absolute':raise ValueError('Unknown fatigue response')
    return excess

def raw_axes(d,f):
    n=len(d['time']);q=np.zeros((n,2,8))
    if f.get('burstRateMode','window-2s') not in ('window-2s','supported-press','weighted-support'):raise ValueError('Unknown burst cadence')
    rate=np.where(d['presses']>0,d['rate'],0)
    q[:,:,0]=np.maximum(0,rate-f['burstThreshold'])**f['burstExponent']
    if n and f.get('burstRateMode') in ('supported-press','weighted-support') and 'ledger' in d:
        ledger=d['ledger']
        if f['burstRateMode']=='weighted-support':
            contacts=ledger['contacts'];contacts=contacts[(contacts[:,0]>=d['time'][0])&(contacts[:,0]<=d['end'][-1])]
            events=supported_burst_loads(contacts,f['burstThreshold'],f['burstExponent'])
        else:
            if 'burstCadences' not in ledger:ledger['burstCadences']=supported_cadences(ledger['contacts'])
            events=ledger['burstCadences'];events=events[(events[:,0]>=d['time'][0])&(events[:,0]<=d['end'][-1])]
        bins=np.minimum(n-1,np.searchsorted(d['end'],events[:,0],side='right'));indices=bins*2+events[:,1].astype(int)
        values=events[:,2] if f['burstRateMode']=='weighted-support' else np.maximum(0,events[:,2]-f['burstThreshold'])**f['burstExponent']
        sums=np.bincount(indices,weights=values,minlength=n*2).reshape((n,2))
        counts=np.bincount(indices,minlength=n*2).reshape((n,2))
        q[:,:,0]=np.divide(sums,counts,out=np.zeros((n,2)),where=counts>0)
    if n and 'ledger' in d:
        aim_mode=f.get('aimWidthMode','shared')
        if aim_mode not in ('shared','target-width','centred-target','precision-width'):raise ValueError('Unknown acquisition width mode')
        events=d['ledger']['aimAcquisitions' if aim_mode!='shared' else 'transfers'];use=(events[:,0]>=d['time'][0])&(events[:,0]<=d['end'][-1]);events=events[use]
        bins=np.minimum(n-1,np.searchsorted(d['end'],events[:,0],side='right'))
        indices=bins*2+events[:,1].astype(int)
        if aim_mode!='shared':
            widths=events[:,4]*np.where(events[:,6]==0,.4,1)
            precision_mode=f.get('aimPrecisionMode','projected')
            if precision_mode not in ('projected','target-type'):raise ValueError('Unknown acquisition precision mode')
            precision=np.array([1.,.98,.96])[events[:,6].astype(int)] if precision_mode=='target-type' else events[:,5]
            bits=precision*np.log2(1+events[:,7 if aim_mode=='centred-target' else 2]/widths)
            if aim_mode=='precision-width':bits*=1+f.get('aimPrecisionWeight',0)*np.maximum(0,np.log2(.5/widths))
            ratio=np.divide(.2,events[:,3],out=np.zeros(len(events)),where=events[:,3]>0)
        else:
            bits=events[:,2];ratio=np.divide(events[:,3],events[:,2],out=np.zeros(len(events)),where=events[:,2]>0)
        response=f.get('aimResponse','raw')
        if response in ('deadline','capacity-ratio'):
            if not np.isfinite(f['aimCapacity']) or f['aimCapacity']<0:raise ValueError('Invalid aim capacity')
            capacity=np.divide(.2*f['aimCapacity'],ratio,out=np.zeros(len(events)),where=ratio>0)
            if response=='deadline':bits=np.maximum(0,bits-capacity)
            else:bits=np.divide(bits*bits,bits+capacity,out=np.zeros_like(bits),where=bits+capacity>0)
        elif response!='raw':raise ValueError('Unknown aim response')
        values=bits*ratio**f['aimTimeExponent']
        sums=np.asarray(np.bincount(indices,weights=values,minlength=n*2),dtype=float).reshape((n,2))
        counts=np.bincount(indices,minlength=n*2).reshape((n,2))
        q[:,:,2]=np.divide(sums,counts,out=np.zeros_like(sums),where=counts>0)
        # Clipped boundary bins use the exact transfer ledger as their opportunities.
        d['axisExposure'][:,:,2]=counts
    turn=d['arcTurn'];speed=d['arcSpeed'];arc_mode=f.get('arcControlMode','angular-rate');arc_time=f.get('arcTimeMode','frame')
    if arc_mode not in ('angular-rate','normal-acceleration','geometric-turns'):raise ValueError('Unknown arc control mode')
    if arc_mode=='geometric-turns' and arc_time!='active-control':raise ValueError('Geometric Arc turns require active control time')
    if arc_time=='active-control':
        if 'arcControlMoments' not in d:d['arcControlMoments']=active_arc_moments(d)
        means,_=d['arcControlMoments'];speed=means[:,:,0]
        turn=means[:,:,2 if arc_mode=='normal-acceleration' else 1]
    elif arc_time!='frame':raise ValueError('Unknown Arc control time')
    elif arc_mode=='normal-acceleration':
        if 'arcAcceleration' not in d:
            acceleration=np.zeros((n,2))
            if n and 'ledger' in d:
                for start,end,hand,speed,angular in d['ledger']['motion']:
                    lo=np.searchsorted(d['end'],start,side='right');hi=np.searchsorted(d['time'],end,side='left')
                    for frame in range(lo,min(n,hi)):
                        seconds=max(0,min(end,d['end'][frame])-max(start,d['time'][frame]))/1000
                        dt=(d['end'][frame]-d['time'][frame])/1000
                        if dt>0:acceleration[frame,int(hand)]+=seconds*speed*angular/dt
            else:acceleration=d['arcSpeed']*d['arcTurn']
            d['arcAcceleration']=acceleration
        turn=d['arcAcceleration']
    q[:,:,3]=speed+f['arcTurnWeight']*turn
    if arc_mode=='geometric-turns' and n:
        if 'arcPrecisionMoments' not in d:d['arcPrecisionMoments']=active_arc_moments(d,precision=True)
        if 'arcGeometricTurns' not in d:d['arcGeometricTurns']=geometric_arc_turns(d)
        means,seconds=d['arcPrecisionMoments']
        q[:,:,3]=means[:,:,0]+f['arcTurnWeight']*d['arcGeometricTurns']*(seconds>0)
    rhythm=d['rhythm']
    rhythm_mode=f.get('rhythmWindowMode','window-4s')
    if rhythm_mode in ('notes-32','phrase-32') and n and 'ledger' in d:
        ledger=d['ledger'];notes=ledger['onsets'];notes=notes[(notes>=d['time'][0])&(notes<=d['end'][-1])]
        memo=d.setdefault('_rhythmMemo',{});key=(rhythm_mode,float(d['time'][0]),tuple(d['end']))
        if key not in memo:memo[key]=note_window_rhythm(notes,ledger['tempo'],d['end'],phrase=rhythm_mode=='phrase-32')
        rhythm=memo[key]
    elif rhythm_mode not in ('window-4s','notes-32','phrase-32'):raise ValueError('Unknown rhythm window')
    q[:,:,4]=(rhythm[:,0]+f['rhythmVariationWeight']*rhythm[:,1])[:,None]*(d['presses']>0)
    speed=d['arcSpeed'];turn=d['arcTurn']
    motion=np.minimum(1,speed[:,0]/.5)*np.minimum(1,speed[:,1]/.5)*np.abs(turn[:,0]-turn[:,1])/(turn[:,0]+turn[:,1]+1)
    q[:,:,5]=d['coordination']+f.get('coordMotionWeight',0)*motion[:,None]
    coord_mode=f.get('coordinationMode','variation')
    if coord_mode=='hand-patterns' and n and 'ledger' in d:
        if 'coordTempo' not in d:
            events=d['ledger']['coordContacts'];times=[events[events[:,1]==h,0] for h in (0,1)];values=np.zeros(n)
            for frame,end in enumerate(d['end']):
                means=[]
                for hand in (0,1):
                    t=times[hand];lo=np.searchsorted(t,max(d['time'][0],end-2000),side='left');hi=np.searchsorted(t,end,side='right' if frame+1==n else 'left')
                    gaps=np.diff(t[lo:hi]);gaps=gaps[(gaps>2)&(gaps<1000)]
                    if len(gaps)<2:break
                    means.append(float(gaps.mean()))
                if len(means)==2:values[frame]=2*min(means)/sum(means)*abs(np.log2(means[0]/means[1]))
            d['coordTempo']=values
        q[:,:,5]+=d['coordTempo'][:,None]*(d['presses']>0)
    elif coord_mode not in ('variation','hand-patterns'):raise ValueError('Unknown hand pattern mode')
    if f.get('coordJointWeight',0) and n and 'ledger' in d:
        if 'coordJoint' not in d:d['coordJoint']=joint_onset_pattern(d['ledger']['coordContacts'],d['end'],d['time'][0])
        q[:,:,5]+=f['coordJointWeight']*d['coordJoint'][:,None]*(d['presses']>0)
    multi=d['multi'];multi_mode=f.get('multiControlMode','relative-ratio');split_multi='multiAnchoredWeight' in f
    if split_multi and (multi_mode not in ('independent-rate','paired-independent-rate') or not np.isfinite(f['multiAnchoredWeight']) or f['multiAnchoredWeight']<0):raise ValueError('Invalid separate anchored control weight')
    if split_multi and n and 'ledger' not in d:raise ValueError('Separate anchored control requires the motion ledger')
    if multi_mode in ('independent-rate','paired-independent-rate') and n and 'ledger' in d:
        cache_key='pairedMultiRateParts' if multi_mode=='paired-independent-rate' else 'multiRateParts'
        if cache_key not in d:
            parts=np.zeros((n,2));duration=(d['end']-d['time'])/1000
            for sample in d['ledger']['multiSamples']:
                start,seconds,extra,independent,rms,spread=sample[:6]
                if multi_mode=='paired-independent-rate' and len(sample)<7:raise ValueError('Same-pair multi motion required; re-extract the AFF')
                demand=sample[6] if multi_mode=='paired-independent-rate' else extra*independent*np.log2(1+rms/.5)
                end=start+seconds*1000;lo=np.searchsorted(d['end'],start,side='right');hi=np.searchsorted(d['time'],end,side='left')
                for frame in range(lo,min(n,hi)):
                    overlap=max(0,min(end,d['end'][frame])-max(start,d['time'][frame]))/1000
                    if duration[frame]>0:parts[frame,0]+=overlap/duration[frame]*demand
            events=d['ledger']['multiAnchored'];events=events[(events>=d['time'][0])&(events<=d['end'][-1])]
            events=np.sort(events);lo=np.searchsorted(events,d['end']-2000,side='left');hi=np.searchsorted(events,d['end'],side='left')
            hi[-1]=np.searchsorted(events,d['end'][-1],side='right')
            parts[:,1]=(hi-lo)/2*(d['multi'][:,0]>0)
            d[cache_key]=parts
        multi=multi.copy();multi[:,1]=d[cache_key][:,0]+(0 if split_multi else f.get('multiActivationSeconds',.2))*d[cache_key][:,1]
    elif multi_mode not in ('relative-ratio','independent-rate','paired-independent-rate'):raise ValueError('Unknown multi control mode')
    q[:,:,6]=(multi@np.asarray(f['multiWeights']))[:,None]
    if split_multi and n:q[:,:,6]+=f['multiAnchoredWeight']*d[cache_key][:,1,None]
    reading=d['reading'].copy();reading_count=np.ones(n)
    reading_threshold=f.get('readingThreshold',0)
    threshold_mode=f.get('readingThresholdMode','window')
    if threshold_mode not in ('window','event'):raise ValueError('Unknown recognition threshold mode')
    if not np.isfinite(reading_threshold) or reading_threshold<0:raise ValueError('Invalid reading threshold')
    if n and 'ledger' in d and 'reading' in d['ledger']:
        events=d['ledger']['reading'];times=events[:,0]
        # Prefix sums preserve the exact original two-second recognition window.
        deficits=np.maximum(0,1-events[:,2]/500)*np.where(events[:,1]==1,f.get('readingArcWeight',1),1)
        reading_mode=f.get('readingLeadMode','late-clear')
        if reading_mode=='recognition-budget':
            memory=f.get('readingMemoryCredit',0.)
            if not np.isfinite(memory) or not 0<=memory<=1:raise ValueError('Invalid recognition memory credit')
            if events.shape[1]<6:raise ValueError('Visible-time evidence required; re-extract reading facts')
            clear=events[:,5]*(1-events[:,4]);effective=events[:,2]+memory*np.maximum(0,clear-events[:,2])
            deficits=np.maximum(0,1-effective/500)*np.where(events[:,1]==1,f.get('readingArcWeight',1),1)
        elif reading_mode=='occlusion-union':
            late=np.maximum(0,1-events[:,2]/500)
            deficits=(1-(1-late)*(1-events[:,4]))*np.where(events[:,1]==1,f.get('readingArcWeight',1),1)
        elif reading_mode!='late-clear':raise ValueError('Unknown reading lead mode')
        if threshold_mode=='event':deficits=np.maximum(0,deficits-reading_threshold)
        prefix=np.vstack((np.zeros(3),np.cumsum(np.c_[deficits,events[:,3],np.ones(len(events))],axis=0)))
        lo=np.searchsorted(times,d['end']-2000,side='left');hi=np.searchsorted(times,d['end'],side='left')
        hi[-1]=np.searchsorted(times,d['end'][-1],side='right')
        sums=prefix[hi]-prefix[lo]
        reading_count=sums[:,2]
        reading=np.divide(sums[:,:2],sums[:,2,None],out=np.zeros((n,2)),where=sums[:,2,None]>0)
        reading[:,1]=np.where(np.abs(reading[:,1])<1e-10,0,reading[:,1])
    if threshold_mode=='event' and n and 'ledger' in d:reading_threshold=0
    q[:,:,7]=(np.maximum(0,reading[:,0]-reading_threshold)+f['readingSVWeight']*reading[:,1])[:,None]
    spatial_weight=f.get('readingSpatialWeight',0.)
    if not np.isfinite(spatial_weight) or spatial_weight<0:raise ValueError('Invalid spatial reading weight')
    if spatial_weight>0 and n:
        if 'ledger' not in d or 'readingSpatial' not in d['ledger']:raise ValueError('Spatial visual evidence required; re-extract reading facts')
        from arcaea.demands.spatial_native import evaluate
        memo=d.setdefault('_spatialMemo',{});key=(float(d['time'][0]),tuple(d['end']))
        if key not in memo:
            tokens=d['ledger']['readingSpatial'];tokens=tokens[(tokens[:,0]>=d['time'][0])&(tokens[:,0]<=d['end'][-1])]
            memo[key]=evaluate(tokens,d['end'])
        q[:,:,7]+=spatial_weight*(memo[key]*(reading_count>0))[:,None]
    h=fatigue_response(d,f)
    q[:,:,1]=h*work_power(d,f)/f['workReference']
    if f.get('enduranceReadout','work')=='state':q[:,:,1]=h
    elif f.get('enduranceReadout','work')=='physical':
        units=np.asarray([f['fatigueChallengeReferences'][a] for k,a in enumerate(AXES) if PHYSICAL[k]])
        if (units<=0).any():raise ValueError('Invalid fatigue challenge unit')
        base=rate/f['fatigueDensityReference']+f['fatigueOccupationWeight']*d['occupied']
        challenge=base+np.max(q[:,:,PHYSICAL]/units,axis=2)
        q[:,:,1]=h*challenge
    elif f.get('enduranceReadout','work')!='work':raise ValueError('Unknown endurance readout')
    return q,h

def weighted_quantile(values,weights,quantile=.95):
    values=np.asarray(values).reshape(-1);weights=np.asarray(weights).reshape(-1)
    if weights.sum()<=0:return 0.
    order=np.argsort(values,kind='stable');cumulative=np.cumsum(weights[order])
    return float(values[order[min(len(order)-1,np.searchsorted(cumulative,quantile*cumulative[-1],side='left'))]])

def summarize(branches,f,*,start=None,end=None,focus=None,cold=False):
    if f.get('enduranceSummary','rms') not in ('rms','peak'):raise ValueError('Unknown endurance intensity')
    intensity=np.zeros(8);burden=np.zeros(8)
    for original in branches:
        d=slice_branch(original,start,end,cold=cold) if start is not None else original
        q,_=raw_axes(d,f)
        exposure=d['exposure'].copy()
        if focus is not None:exposure[d['end']<=focus]=0
        for k in range(8):
            opportunities=d['axisExposure'][:,:,k].copy()
            if k==3 and f.get('arcTimeMode')=='active-control':opportunities=d['arcControlMoments'][1].copy()
            if focus is not None:opportunities[d['end']<=focus]=0
            mass=opportunities.sum()
            if k==1 and f.get('enduranceSummary')=='peak':
                value=float(q[:,:,k][opportunities>0].max(initial=0))
            else:value=float(np.sqrt(np.sum(q[:,:,k]**2*opportunities)/mass)) if mass>0 else 0
            intensity[k]+=value/len(branches)
            burden[k]+=float(np.sum(q[:,:,k]*exposure))/len(branches)
    return dict(intensity=dict(zip(AXES,intensity.tolist())),burden=dict(zip(AXES,burden.tolist())))

def typed_tasks(d,q,base,h,total):
    """Each execution task carries only the mechanisms it actually exposes.

    History remains the state of the original time line; splitting opportunities
    must neither repeat its integration nor reset it at task boundaries.
    """
    if 'ledger' not in d:raise ValueError('Typed tasks require the actual motion ledger')
    arc=active_arc_moments(d)[1]
    control=np.maximum(0,d['exposure']-d['presses'])
    other=np.maximum(0,control-arc)
    acquired=d['axisExposure'][:,:,2]
    occupied_base=float(total.get('basicTaskCost',0.))+total['densityOccupationWeight']*d['occupied']
    definitions=((d['presses'],np.zeros_like(control),base,(0,4,5,6,7)),
                 (arc,arc,occupied_base,(3,5,6,7)),
                 (other,other,occupied_base,(5,6)),
                 (acquired,np.zeros_like(control),np.zeros_like(base),(2,)))
    pieces=[]
    for exposure,sustained,density,axes in definitions:
        active=exposure>0
        values=np.zeros_like(q);values[:,:,axes]=q[:,:,axes]
        pieces.append((values[active,None,:],density[active,None],h[active,None],
                       exposure[active,None],sustained[active,None]))
    return tuple(np.concatenate([p[k] for p in pieces],axis=0) for k in range(5))

def arc_control_tasks(d,q,base,h):
    """Preserve exposure and history; charge Arc only on sustained control."""
    control=np.maximum(0,d['exposure']-d['presses']);press=d['exposure']-control
    discrete=q.copy();discrete[:,:,3]=0
    return (np.concatenate((discrete,q)),np.concatenate((base,base)),np.concatenate((h,h)),
            np.concatenate((press,control)),np.concatenate((np.zeros_like(control),control)))

def packed(branches,f,reference,total):
    result=[];refs=np.asarray([reference[a] for a in AXES])
    if (refs<=0).any() or not np.isfinite(refs).all():raise ValueError('Invalid frozen units')
    if total.get('multiResponse','power')=='presence-severity' and total.get('normalization','linear')!='linear':raise ValueError('Presence/severity uses linear human units')
    basic=float(total.get('basicTaskCost',0.))
    if not np.isfinite(basic) or basic<0:raise ValueError('Invalid basic task cost')
    task_mode=total.get('taskExposureMode','unified')
    if task_mode not in ('unified','typed','arc-control'):raise ValueError('Unknown task exposure mode')
    for d in branches:
        raw,h=raw_axes(d,f);q=raw/refs
        if total.get('normalization','linear')=='log-unit':q=np.log1p(q)/np.log(2.)
        fatigue_normalization=total.get('fatigueNormalization','raw')
        if fatigue_normalization=='reference':
            if f.get('enduranceReadout')!='state':raise ValueError('Reference fatigue normalization requires an independent state readout')
            h=h/reference['endurance']
        elif fatigue_normalization!='raw':raise ValueError('Unknown fatigue normalization')
        q[:,:,1]=0
        base=basic+np.where(d['presses']>0,d['rate'],0)/total['densityRateReference']+total['densityOccupationWeight']*d['occupied']
        result.append(typed_tasks(d,q,base,h,total) if task_mode=='typed' else arc_control_tasks(d,q,base,h) if task_mode=='arc-control' else
                      (q,base,h,d['exposure'],d['exposure']-d['presses']))
    return result

def forward_encoded(encoded,parameters,*,details=False,omit=None,aggregation='sum',coupling='risk-mixture',density_curvature='linear',combination='local-compound',cognitive_curvature='shared',curvature_mode='shared',mechanism_response='power',exposure_normalization_power=0.,multi_response='power',finite_slope_axes=()):
    """Eight weights, compound, p, a, b, control exposure and shared curvature."""
    weights=np.asarray(parameters[:8],dtype=float);compound,p,a,b,continuous,curvature=map(float,parameters[8:14])
    dimension=(34 if mechanism_response=='anchor-spline' else 20 if curvature_mode=='per-axis' else 14)+int(density_curvature=='independent')
    if curvature_mode not in ('shared','per-axis') or len(parameters)!=dimension:raise ValueError('Invalid mechanism curvature parameters')
    if any(not np.isfinite(v) or v<=0 for v in parameters[13:]):raise ValueError('Invalid mechanism curvature')
    if curvature_mode=='per-axis' and cognitive_curvature!='shared':raise ValueError('Conflicting mechanism curvature')
    if mechanism_response not in ('power','anchored-hinge','shifted-power','linear-tail-power','anchor-spline'):raise ValueError('Unknown mechanism response')
    if mechanism_response!='power' and (curvature_mode!='per-axis' or density_curvature!='linear'):raise ValueError('Anchored response requires per-axis shapes and linear density')
    if coupling not in ('risk-mixture','local-load'):raise ValueError('Unknown fatigue coupling')
    if (weights<0).any() or (coupling=='risk-mixture' and weights[1]>1) or compound<0 or p<=0 or a<=0 or b<=0 or continuous<=0 or curvature<=0:raise ValueError('Invalid risk conversion')
    if aggregation not in ('sum','exposure-mean'):raise ValueError('Unknown risk aggregation')
    if density_curvature not in ('linear','shared','independent'):raise ValueError('Unknown density curvature')
    if density_curvature=='independent' and (curvature_mode!='per-axis' or mechanism_response!='power'):raise ValueError('Independent density requires per-axis power responses')
    if combination not in ('local-compound','separate-mechanisms'):raise ValueError('Unknown risk combination')
    if cognitive_curvature not in ('shared','linear'):raise ValueError('Unknown cognitive curvature')
    if not np.isfinite(exposure_normalization_power) or not 0<=exposure_normalization_power<=1 or (exposure_normalization_power and aggregation!='sum'):raise ValueError('Invalid exposure normalization power')
    raw_mass=sum(float(branch[3].sum()) for branch in encoded)/max(1,len(encoded))
    if multi_response not in ('power','presence-severity') or (multi_response!='power' and (mechanism_response!='power' or curvature_mode!='per-axis')):raise ValueError('Invalid multi-finger cost response')
    if len(set(finite_slope_axes))!=len(finite_slope_axes) or any(a not in AXES or a=='endurance' for a in finite_slope_axes):raise ValueError('Invalid finite-slope axes')
    if finite_slope_axes and (curvature_mode!='per-axis' or mechanism_response!='power' or multi_response!='power'):raise ValueError('Finite-slope axes require per-axis power responses')
    fresh=loaded=base_risk=mass=0.;single=np.zeros(8)
    for branch in encoded:
        q,base,h,exposure=branch[:4]
        if density_curvature!='linear':base=base**(parameters[20] if density_curvature=='independent' else curvature)
        if len(branch)>4:exposure=exposure+(continuous-1)*branch[4]
        q=q.copy()
        if omit is not None:q[:,:,AXES.index(omit)]=0
        powers=np.full(8,curvature)
        if curvature_mode=='per-axis' and mechanism_response!='anchor-spline':powers[2:]=parameters[14:20]
        if cognitive_curvature=='linear':powers[[4,7]]=1
        if mechanism_response=='anchor-spline':
            shapes=np.ones((8,3));shapes[[0,2,3,4,5,6,7]]=np.asarray(parameters[13:]).reshape((7,3))
            s0,s2,s3=shapes.T
            response=(s0*np.minimum(q,.05)+np.clip(q-.05,0,.95)+s2*np.clip(q-1,0,1)+s3*np.maximum(q-2,0))/(.05*s0+.95)
        elif mechanism_response=='anchored-hinge':response=np.minimum(q,1)+powers*np.maximum(q-1,0)
        elif mechanism_response=='linear-tail-power':response=np.minimum(q,1)**powers+powers*np.maximum(q-1,0)
        elif mechanism_response=='shifted-power':response=np.expm1(powers*np.log1p(q))/np.expm1(powers*np.log(2.))
        else:response=q**powers
        for axis in finite_slope_axes:
            k=AXES.index(axis);response[:,:,k]=np.expm1(powers[k]*np.log1p(q[:,:,k]))/np.expm1(powers[k]*np.log(2.))
        if multi_response=='presence-severity':response[:,:,6]=np.where(q[:,:,6]>0,(1+powers[6]*q[:,:,6])/(1+powers[6]),0)
        terms=response*weights
        maximum=np.max(terms,axis=2)
        clean=base+maximum+compound*(np.sum(terms,axis=2)-maximum)
        effective_history=h*(weights[1] if coupling=='local-load' else 1)
        if omit=='endurance':effective_history=np.zeros_like(effective_history)
        fatigued=terms.copy();fatigued[:,:,PHYSICAL]*=1+effective_history[:,:,None]
        maximum=np.max(fatigued,axis=2)
        burden=base*(1+effective_history)+maximum+compound*(np.sum(fatigued,axis=2)-maximum)
        if combination=='separate-mechanisms':
            r0=float(np.sum(exposure*(base**p+np.sum(terms**p,axis=2))))
            r1=float(np.sum(exposure*((base*(1+effective_history))**p+np.sum(fatigued**p,axis=2))))
        else:r0=float(np.sum(exposure*clean**p));r1=float(np.sum(exposure*burden**p))
        n=len(encoded);fresh+=r0/n;loaded+=r1/n
        mass+=float(exposure.sum())/n
        base_risk+=float(np.sum(exposure*base**p))/n
        single+=np.sum(exposure[:,:,None]*terms**p,axis=(0,1))/n
    divisor=mass if aggregation=='exposure-mean' else raw_mass**exposure_normalization_power if raw_mass>0 else 1.
    if divisor>0:
        fresh/=divisor;loaded/=divisor;base_risk/=divisor;single/=divisor
    extra=max(0.,loaded-fresh);risk=loaded if coupling=='local-load' else fresh+(0 if omit=='endurance' else weights[1]*extra)
    single[1]=extra if coupling=='local-load' else weights[1]*extra
    c=lambda r:float(a*np.log1p(r/b))
    estimate=c(risk)
    if not details:return estimate
    return dict(estimate=estimate,risk=risk,freshRisk=fresh,fatigueExtraRisk=extra,
                freshEstimate=c(fresh),fatigueEstimateIncrement=estimate-c(fresh),
                baseRisk=base_risk,baseEquivalent=c(base_risk),
                singleAxisRisk=dict(zip(AXES,single.tolist())),
                singleAxisEquivalent=dict(zip(AXES,[c(v) for v in single])),
                calibration=dict(a=a,b=b),parameters=list(map(float,parameters)))

def score(branches,bundle,**kwargs):
    m=bundle['predictor']['riskModel']
    return forward_encoded(packed(branches,m['formulas'],m['reference'],m['total']),m['parameters'],aggregation=m['total'].get('riskAggregation','sum'),coupling=m['total'].get('fatigueCoupling','risk-mixture'),density_curvature=m['total'].get('densityCurvature','linear'),combination=m['total'].get('riskCombination','local-compound'),cognitive_curvature=m['total'].get('cognitiveCurvature','shared'),curvature_mode=m['total'].get('curvatureMode','shared'),mechanism_response=m['total'].get('mechanismResponse','power'),exposure_normalization_power=m['total'].get('exposureNormalizationPower',0.),multi_response=m['total'].get('multiResponse','power'),finite_slope_axes=m['total'].get('finiteSlopeAxes',()),**kwargs)

def initial_parameters():return [1.]*8+[.25,2.,1.5,1.,1.,1.]
