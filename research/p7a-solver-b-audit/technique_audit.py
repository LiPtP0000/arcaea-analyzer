"""Frozen B2-rate accounting and label-free geometry partitions; never fit."""
from audit import *
def positions(d,times):
    times=np.asarray(times);out={}
    for finger in sorted({c['finger'] for c in d['contacts']}):
        cc=sorted([c for c in d['contacts'] if c['finger']==finger],key=lambda c:c['start']);xy=np.full((len(times),2),np.nan)
        for c in cc:
            ii=np.flatnonzero((times>=c['start'])&(times<c['end']))
            if not len(ii):continue
            if len(c['ts'])==1:xy[ii]=c['xy'][0]/1e9;continue
            hi=np.clip(np.searchsorted(c['ts'][1:],times[ii],'left')+1,1,len(c['ts'])-1);delta=c['ts'][hi]-c['ts'][hi-1]
            ratio=np.divide(times[ii]-c['ts'][hi-1],delta,out=np.zeros(len(ii)),where=delta!=0)
            xy[ii]=c['xy'][hi-1]/1e9+np.clip(ratio,0,1)[:,None]*(c['xy'][hi]-c['xy'][hi-1])/1e9
        for a,b in zip(cc,cc[1:]):
            gap=b['start']-a['end']
            if not 0<gap<=2_000_000:continue
            ii=np.flatnonzero((times>=a['end'])&(times<b['start']));ratio=(times[ii]-a['end'])/gap
            xy[ii]=a['xy'][-1]/1e9+ratio[:,None]*(b['xy'][0]-a['xy'][-1])/1e9
        out[finger]=xy
    return out

def geom(d,ts):
    p=positions(d,ts);left=p.get('L.index',np.full((len(ts),2),np.nan));right=p.get('R.index',np.full_like(left,np.nan))
    side=np.nan_to_num(np.maximum(0,left[:,0]-.5))**2+np.nan_to_num(np.maximum(0,.5-right[:,0]))**2+np.nan_to_num(np.maximum(0,left[:,0]-right[:,0]))**2
    crowd=np.nan_to_num(np.exp(-np.linalg.norm(left-right,axis=1)/.25))
    return side,crowd,left,right

def contexts(c,ts):
    owned=np.zeros(len(ts),bool);static=np.zeros(len(ts),bool);continuous=np.zeros(len(ts),bool)
    for cid,spans in c.arc.items():
        contact=c.by[cid]
        for a,b in spans:
            ii=np.flatnonzero((ts>=a)&(ts<b));owned[ii]=True;continuous[ii]=True
            for j in ii:
                lo=max(a,ts[j]-50_000);hi=min(b,ts[j]+50_000)
                speed=float(np.linalg.norm(f.point(contact,hi)-f.point(contact,lo)))/max(1e-6,(hi-lo)/1e6)
                if speed<=.1:static[j]=True
    for cid,hits in c.hitby.items():
        contact=c.by[cid]
        for sid in {h['source'] for h in hits if c.ob[h['source']]['kind']=='hold'}:
            o=c.ob[sid];continuous|=(ts>=max(contact['start'],c.t(o['timeMs'])))&(ts<min(contact['end'],c.t(o['endMs'])))
    return owned,static,continuous

def contact_masks(c,ts):
    present={hand:np.zeros(len(ts),bool) for hand in ('L','R')}
    for contact in c.d['contacts']:
        if contact['finger'] in ('L.index','R.index'):
            present[contact['hand']] |= (ts>=contact['start'])&(ts<contact['end'])
    side,crowd,left,right=geom(c.d,ts)
    observed=np.isfinite(left).all(1)&np.isfinite(right).all(1)
    both=present['L']&present['R']
    return dict(both_contacts_present=both,air_proxy_used=observed&~both)

def tail_partition(values,weights,masks,minimum=4):
    values=np.asarray(values);weights=np.asarray(weights);budget=max(minimum,.2*weights.sum());remaining=budget;mass=0.;parts=collections.Counter()
    for i in np.argsort(-values,kind='stable'):
        used=min(remaining,weights[i]);v=float(used*values[i]);mass+=v
        for k,mask in masks.items():
            if mask[i]:parts[k]+=v
        remaining-=used
        if remaining<=1e-12:break
    return dict(value=float(mass/budget),retained_mass=float(mass),mass_fraction={k:float(parts[k]/mass) if mass else None for k in masks})

def main():
    guard();p5=read(ROOT/'runs/p5-pruned-candidate/unregularized.json');b2=read(ROOT/'runs/p6-systematic/B2-rate.json');features=read(ROOT/'runs/p5-pruned-candidate/features.json');physical=read(ROOT/'runs/p6-systematic/physical-features.json')
    print('physical keys',list(physical)[:3],flush=True)
    out={};flat=[];allframe=[]
    for cid in ['medusa:future','designant:future','lamentrain:future','testify:beyond','aethercrest:future','tasogare:eternal','gengaozo:future','abstrusedilemma:future']:
        c=Chart(cid);slug=cid.replace(':','--')
        with np.load(ROOT/'runs/p2-xray-joint/frames'/(slug+'.npz')) as z:ends=z['ends'];seconds=z['seconds']
        with np.load(ROOT/'runs/p3-axis-rebuild/frames'/(slug+'.npz')) as z:curves={str(k):z['x'][:,i] for i,k in enumerate(z['keys']) if str(k) in ('tech_side','tech_crowd')}
        mid=ends-seconds*500000;ats=c.ats
        def rate(t):return (np.searchsorted(ats,t+250000,'right')-np.searchsorted(ats,t-250000,'right'))/.5
        rates=rate(mid);gate=.2+.8*np.clip(rates/8,0,1);side,crowd,l,r=geom(c.d,mid);arc,static,cont=contexts(c,mid)
        # P3 geometry uses floor((edge0+edge1)/2); P6 gates use real midpoints.
        cached_side_max_error=float(np.max(abs(side-curves['tech_side'])))
        assert cached_side_max_error<1e-6
        active_side=(side>1e-12);masks=dict(arc_owned=arc,static_arc_owned=static,moving_arc_only=arc&~static,no_arc=~arc,no_continuous=~cont,high_rate=rates>=8,high_rate_static_arc=(rates>=8)&static,**contact_masks(c,mid))
        partitions={}
        for key,values in curves.items():
            baseline=tail_partition(values,seconds,masks);gated=tail_partition(values*gate,seconds,masks)
            assert abs(baseline['value']-features[cid][key])<1e-8
            partitions[key]=dict(baseline=baseline,b2_rate=gated)
        evside,evcrowd,el,er=geom(c.d,ats);event=evside+.1*evcrowd;evgate=.2+.8*np.clip(rate(ats)/8,0,1);ea,es,ec=contexts(c,ats)
        emasks=dict(arc_owned=ea,static_arc_owned=es,moving_arc_only=ea&~es,no_arc=~ea,no_continuous=~ec,high_rate=rate(ats)>=8,high_rate_static_arc=(rate(ats)>=8)&es,**contact_masks(c,ats))
        partitions['tech_event']=dict(baseline=tail_partition(event,np.ones(len(ats)),emasks,8),b2_rate=tail_partition(event*evgate,np.ones(len(ats)),emasks,8))
        assert abs(partitions['tech_event']['baseline']['value']-features[cid]['tech_event'])<1e-8
        # Existing per-chart physical files hold precisely the no-fit B2 gated values.
        pp=read(ROOT/'runs/p6-systematic/physical'/(slug+'.json'))
        for key in partitions:assert abs(partitions[key]['b2_rate']['value']-pp['variants']['B2-rate'][key])<1e-8,(cid,key)
        i=p5['ids'].index(cid);j=b2['ids'].index(cid)
        score=dict(p5_technique=p5['contributions'][i][5],b2_technique=b2['contributions'][j][5],technique_delta=b2['contributions'][j][5]-p5['contributions'][i][5],total_prediction_delta=b2['pred'][j]-p5['pred'][i])
        rawframes=[]
        for k in np.argsort(-side*gate)[:16]:
            rawframes.append(dict(id=cid,t_ms=float(mid[k]/1000),side=float(side[k]),b2_side=float(side[k]*gate[k]),action_rate=float(rates[k]),arc_owned=bool(arc[k]),static_arc_owned=bool(static[k]),L_x=float(l[k,0]) if np.isfinite(l[k,0]) else None,R_x=float(r[k,0]) if np.isfinite(r[k,0]) else None))
        out[cid]=dict(scores=score,partitions=partitions,high_side_frames=rawframes,cached_side_midpoint_max_error=cached_side_max_error)
        for key,pair in partitions.items():
            for variant,part in pair.items():flat.append(dict(id=cid,feature=key,variant=variant,value=part['value'],**part['mass_fraction']))
        allframe.extend(rawframes)
        print('TECH',cid,score,flush=True)
    write('technique_rate_audit.json',dict(method='Recompute existing physical gates and partition retained upper-tail mass; no new execution and no refit',static_arc_speed_units_per_second=.1,charts=out));csvwrite('technique_tail_partitions.csv',flat);csvwrite('technique_high_side_frames.csv',allframe)
    write('technique_read_write_audit.json',dict(reads=READS,writes=sorted(set(WRITES)),resources=guard()))
if __name__=='__main__':main()
