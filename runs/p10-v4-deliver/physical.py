"""Preregistered P10 constructs. Physics uses contacts and actual inputs only."""
from common import *
import collections, math
from solver_b import probes, native, replay_pass, position, distance
sys.path.insert(0,str(ROOT/'runs/p8e-release'))
from physical_extract import motor,extract
DIR=OUT/'phase1_solver_b'

def near(plan):
    last={};out=[]
    for c in sorted(plan['contacts'],key=lambda c:(c['startMs'],c['id'])):
        if c['pressSource'] is None:continue
        a=last.get(c['finger']);last[c['finger']]=c
        if a and c['startMs']>a['startMs'] and distance(position(a,a['startMs']),position(c,c['startMs']))<.15:
            out.append(dict(a=a['id'],b=c['id'],dt=(c['startMs']-a['startMs'])/1000))
    return out

def candidates(plan,source):
    d=motor.canonical(plan,{o['id']:o['kind'] for o in source['objects']});cs=d['contacts'];end=max(c['end'] for c in cs)
    edges=np.r_[np.arange(0,end,motor.STEP,dtype=np.int64),end];seconds=np.diff(edges)/1e6;ends=edges[1:]
    ts=collections.defaultdict(list)
    for f,t in d['actions']:ts[f].append(t)
    pairs=sorted((b,b-a) for tt in ts.values() for a,b in zip(tt,tt[1:]) if b-a>2000)
    times=np.array([t for t,dt in pairs]);dt=np.array([dt for t,dt in pairs],float)
    hi=np.searchsorted(times,ends,'right');lo=np.searchsorted(times,ends-2000000,'right');out={};audit={}
    for ms in (130,165,180):
        p=1 if ms==130 else 1.5;v=np.maximum(0,ms*1000/dt-1)**p;pref=np.r_[0,np.cumsum(v)];curve=(pref[hi]-pref[lo])/2
        out['burst_'+str(ms)]=round(motor.tail(curve,seconds),10)
        audit['trigger_'+str(ms)]=float((dt<ms*1000).mean())
    ats=np.array([t for _,t in d['actions']]);groups=collections.defaultdict(list)
    for c in cs:groups[c['finger']].append(c)
    values=[];rates=[]
    for cc in groups.values():
        cc.sort(key=lambda c:c['start'])
        for a,b in zip(cc,cc[1:]):
            distance=float(np.linalg.norm((b['xy'][0]-a['xy'][-1])/1e9))
            values.append(math.log2(1+distance/.5)/max(.035,(b['start']-a['end'])/1e6))
            t=b['start'];rates.append((np.searchsorted(ats,t,'right')-np.searchsorted(ats,t-2000000,'right'))/2)
    v=np.array(values);r=np.array(rates);out['aim_v0']=round(motor.tail(v,np.ones(len(v)),minimum=8),10)
    for r0,name in ((3.5,'aim_gate_r35'),(4.5,'aim_gate_r45')):
        out[name]=round(motor.tail(v*r**3/(r**3+r0**3),np.ones(len(v)),minimum=8),10)
    return out,audit

def features():
    rows=read(DIR/'inputs-label-free.json')['rows'];raw=read(OUT/'phase0_baseline/b0-raw.json.gz');values={};audits={}
    for i,row in enumerate(rows):
        guard();cid=row['id'];folder=Path(row['folder']);p=read(folder/'execution.json.gz');s=read(folder/'source.json.gz');v,a=candidates(p,s)
        assert abs(v['aim_v0']-raw[cid]['aim_pure'])<1e-8,(cid,v['aim_v0'],raw[cid]['aim_pure'])
        assert abs(v['burst_130']-raw[cid]['burst_same_finger'])<1e-8,(cid,v['burst_130'],raw[cid]['burst_same_finger'])
        values[cid]=v;audits[cid]=a
        if (i+1)%50==0:print('CONSTRUCT',i+1,flush=True)
    write(OUT/'construct-raw.json',values);write(OUT/'construct-audit.json',audits)
    # All descriptive bands are fixed membership only; no target values shape features.
    labelrows=read(OUT/'phase0_baseline/rows.json');y=np.array([r['community'] if r['community'] is not None else r['official'] for r in labelrows]);ids=[r['id'] for r in labelrows];high=y>=10
    stats={};old=np.array([values[c]['aim_v0'] for c in ids]);rate=np.array([raw[c]['input_rate'] for c in ids])
    for name in ('burst_165','burst_180','aim_gate_r35','aim_gate_r45'):
        v=np.array([values[c][name] for c in ids]);g=dict(quantiles={band:np.quantile(v[m],[.1,.5,.9]).tolist() for band,m in [('ge11',y>=11),('9to10',(y>=9)&(y<10)),('lt9',y<9)]},ge10InputRateSpearman=float(spearmanr(v[high],rate[high]).statistic),ge10InputRatePearson=float(np.corrcoef(v[high],rate[high])[0,1]))
        if name.startswith('aim'):
            corr=float(spearmanr(v[high],old[high]).statistic);va=values['tempestissimo:beyond'];vb=values['sayonarahatsukoi:future'];ratio=va[name]/vb[name];oldratio=va['aim_v0']/vb['aim_v0']
            g.update(oldSpearmanGe10=corr,tempestSayonaraRatio=float(ratio),oldRatio=float(oldratio),passed=bool(corr>=.96 and ratio>oldratio))
        else:g.update(tempestTrigger=audits['tempestissimo:beyond'],passed=True)
        stats[name]=g
        changed={cid:dict(r,**{('aim_pure' if name.startswith('aim') else 'burst_same_finger'):values[cid][name]}) for cid,r in raw.items()}
        write(OUT/f'raw/{name}.json.gz',changed)
    write(OUT/'construct-raw.json',values);write(OUT/'construct-audit.json',audits);write(OUT/'phase1-constructs.json',stats)
    print('PHYSICS',stats,flush=True)

def solve(curve):
    import shutil
    build=DIR/'build';build.mkdir(parents=True,exist_ok=True)
    if not (build/'analyzer-engine').exists():shutil.copy2(ROOT/'build/current/analyzer-engine',build/'analyzer-engine')
    off=.18 if curve=='B1f-q18' else .16
    for name in ('execution','judgment','techniques'):
        rule=read(ROOT/f'rules/{name}.json')
        if name=='execution':rule['solverProfile']=dict(name='b1_recalibrated',repeatMultiplier=4.,movingRepeatMultiplier=1.,fastCurve='quad',tauOn=.09,tauOff=off)
        write(DIR/f'profiles/{curve}/{name}.json',rule)
    for name in ('execution','judgment','techniques'):
        rule=read(ROOT/f'rules/{name}.json')
        if name=='execution':rule['solverProfile']=dict(name='b1_recalibrated',repeatMultiplier=4.,movingRepeatMultiplier=1.)
        write(DIR/f'profiles/global/{name}.json',rule)
    rows=read(DIR/'inputs-label-free.json')['rows'];members=read(OUT/'phase0_baseline/rows.json');low={r['id']:(r['community'] if r['community'] is not None else r['official'])<9 for r in members}
    baseline_raw=read(OUT/'phase0_baseline/b0-raw.json.gz')
    raw={};total=dict(near=0,split=0,slow=0,slowSplit=0,oldFast=0,globalFast=0,newFast=0);sentinels={};drift=None
    for i,row in enumerate(rows):
        guard();cid=row['id'];slug=cid.replace(':','--');folder=Path(row['folder']);old=read(folder/'execution.json.gz');source=read(folder/'source.json.gz');target=DIR/f'candidates/{curve}/{slug}.json.gz'
        if target.exists():new=read(target)
        else:
            new,_=native('roles',row,old,curve,cid);new,_=native('check',row,new,curve,'independent '+cid);assert replay_pass(new);write(target,new)
        assert replay_pass(new)
        owners={c['id']:c['finger'][0] for c in new['contacts']}
        if low.get(cid,False):
            for p in near(old):
                split=owners[p['a']]!=owners[p['b']];total['near']+=1;total['split']+=int(split)
                if p['dt']>=.18:total['slow']+=1;total['slowSplit']+=int(split)
        oldp=probes(old,source);newp=probes(new,source)
        if cid.startswith('designant:'):
            gt=DIR/f'candidates/global/{slug}.json.gz'
            if gt.exists():global_plan=read(gt)
            else:
                global_plan,_=native('roles',row,old,'global','same-source global '+cid);global_plan,_=native('check',row,global_plan,'global','global replay '+cid);assert replay_pass(global_plan);write(gt,global_plan)
            gp=probes(global_plan,source)
        else:gp=read(ROOT/f'runs/p9-v2-ab/phase1_solver_b/candidates/r40/{slug}.json.gz')['probes']
        counts=[sum(e['dtMs']<=120 for e in p['idleEvents']) for p in (oldp,gp,newp)]
        for k,v in zip(('oldFast','globalFast','newFast'),counts):total[k]+=v
        if cid in ('nullapophenia:future','gengaozo:future'):sentinels[cid]=counts
        unchanged=(old['contacts']==new['contacts'] and old['report']['judgmentHits']==new['report']['judgmentHits'] and old['report']['timelineAudit']['physicalInputConsumptions']==new['report']['timelineAudit']['physicalInputConsumptions'])
        if unchanged and not cid.startswith('designant:'):
            raw[cid]=baseline_raw[cid]
            if cid=='vexaria:future':drift={k:0. for k in ('tech_side','tech_crowd','tech_event')}
        else:
            # Reuse AFF-only facts, never label-bearing feature caches.
            factsPath=folder/'aff-reading.json.gz'
            if factsPath.exists():facts=read(factsPath)
            else:
                factsTarget=OUT/'facts'/f'{slug}.json.gz'
                if factsTarget.exists():facts=read(factsTarget)
                else:
                    from arcaea.app.pipeline import native as call
                    facts=call('aff-reading',folder/'chart.aff',work=OUT/'workers');write(factsTarget,facts)
            raw[cid]=extract(new,source,facts)['p8d']
            if cid=='vexaria:future':
                b0=extract(old,source,facts)['p8d'];drift={k:abs(raw[cid][k]-b0[k])/max(1e-15,abs(b0[k])) for k in ('tech_side','tech_crowd','tech_event')}
        if (i+1)%25==0:print(curve,i+1,flush=True)
    total.update(allNearChangeRate=total['split']/total['near'],slowNearChangeRate=total['slowSplit']/total['slow'],retention=(total['oldFast']-total['newFast'])/(total['oldFast']-total['globalFast']))
    write(OUT/f'raw/{curve}.json.gz',raw);write(OUT/f'phase1-{curve}.json',dict(totals=total,sentinels=sentinels,vexaria=drift,replays=728,OOFRequiredByPreregistration=True))
    print('PHYSICS',curve,total,flush=True)
if __name__=='__main__':
    if sys.argv[1]=='constructs':features()
    else:solve(sys.argv[1])
