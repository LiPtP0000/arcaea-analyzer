"""Refresh only changed physical inputs; unchanged 726 replays remain reusable."""
from common import *
import shutil
from physical import candidates,near,extract
from solver_b import native,probes,replay_pass
DIR=OUT/'phase1_solver_b';OLD=OUT/'designant-only'

def counts(plan,source):return sum(e['dtMs']<=120 for e in probes(plan,source)['idleEvents'])
def near_counts(plan,new):
    owners={c['id']:c['finger'][0] for c in new['contacts']};out=dict(near=0,split=0,slow=0,slowSplit=0)
    for p in near(plan):
        split=owners[p['a']]!=owners[p['b']];out['near']+=1;out['split']+=int(split)
        if p['dt']>=.18:out['slow']+=1;out['slowSplit']+=int(split)
    return out

def main():
    guard();assert not read(DIR/'active-native.json')['active'];shutil.copy2(ROOT/'build/current/analyzer-engine',DIR/'build/analyzer-engine')
    changed=read(OUT/'DATA_REVISION.json')['changedIds'];manifest={r['id']:r for r in read(DIR/'inputs-label-free.json')['rows']};previous={r['id']:r for r in read(OLD/'phase1_solver_b/inputs-label-free.json')['rows']};labels={r['id']:r for r in read(OUT/'phase0_baseline/rows.json')}
    for cid in changed:
        row=manifest[cid];folder=Path(row['folder']);plan=read(folder/'execution.json.gz');global_plan,_=native('roles',row,plan,'global',cid+' global');global_plan,_=native('check',row,global_plan,'global',cid+' global replay');assert replay_pass(global_plan);write(DIR/f'candidates/global/{cid.replace(":","--")}.json.gz',global_plan)
    for curve in ('B1f-q18','B1f-q16'):
        raw=read(OLD/f'raw/{curve}.json.gz');report=read(OLD/f'phase1-{curve}.json');t=report['totals']
        for cid in changed:
            row=manifest[cid];folder=Path(row['folder']);plan=read(folder/'execution.json.gz');source=read(folder/'source.json.gz');oldfolder=Path(previous[cid]['folder']);old=read(oldfolder/'execution.json.gz');oldsource=read(oldfolder/'source.json.gz');oldcandidate=read(OLD/f'candidates/{curve}/{cid.replace(":","--")}.json.gz');oldglobal=read(ROOT/f'runs/p9-v2-ab/phase1_solver_b/candidates/r40/{cid.replace(":","--")}.json.gz')['probes']
            candidate,_=native('roles',row,plan,curve,cid+' '+curve);candidate,_=native('check',row,candidate,curve,cid+' independent '+curve);assert replay_pass(candidate);write(DIR/f'candidates/{curve}/{cid.replace(":","--")}.json.gz',candidate)
            raw[cid]=extract(candidate,source,read(folder/'aff-reading.json.gz'))['p8d']
            oldcounts=dict(oldFast=counts(old,oldsource),globalFast=sum(e['dtMs']<=120 for e in oldglobal['idleEvents']),newFast=counts(oldcandidate,oldsource))
            g=read(DIR/f'candidates/global/{cid.replace(":","--")}.json.gz');newcounts=dict(oldFast=counts(plan,source),globalFast=counts(g,source),newFast=counts(candidate,source))
            r=labels[cid];y=r['community'] if r['community'] is not None else r['official']
            if y<9:oldcounts.update(near_counts(old,oldcandidate));newcounts.update(near_counts(plan,candidate))
            for k in oldcounts:t[k]+=newcounts[k]-oldcounts[k]
            print('PHYSICAL REFRESH',curve,cid,flush=True)
        t.update(allNearChangeRate=t['split']/t['near'],slowNearChangeRate=t['slowSplit']/t['slow'],retention=(t['oldFast']-t['newFast'])/(t['oldFast']-t['globalFast']))
        report.update(refreshedInputs=changed,unchangedValidatedReplays=726,replays=728);write(OUT/f'raw/{curve}.json.gz',raw);write(OUT/f'phase1-{curve}.json',report)
    raw=read(OUT/'phase0_baseline/b0-raw.json.gz');values=read(OLD/'construct-raw.json');audits=read(OLD/'construct-audit.json')
    for cid in changed:
        folder=Path(manifest[cid]['folder']);values[cid],audits[cid]=candidates(read(folder/'execution.json.gz'),read(folder/'source.json.gz'));assert abs(values[cid]['aim_v0']-raw[cid]['aim_pure'])<1e-8;assert abs(values[cid]['burst_130']-raw[cid]['burst_same_finger'])<1e-8
    rows=read(OUT/'phase0_baseline/rows.json');ids=[r['id'] for r in rows];y=np.array([r['community'] if r['community'] is not None else r['official'] for r in rows]);high=y>=10;old=np.array([values[c]['aim_v0'] for c in ids]);rate=np.array([raw[c]['input_rate'] for c in ids]);stats={}
    for name in ('burst_165','burst_180','aim_gate_r35','aim_gate_r45'):
        v=np.array([values[c][name] for c in ids]);g=dict(quantiles={band:np.quantile(v[m],[.1,.5,.9]).tolist() for band,m in [('ge11',y>=11),('9to10',(y>=9)&(y<10)),('lt9',y<9)]},ge10InputRateSpearman=float(spearmanr(v[high],rate[high]).statistic),ge10InputRatePearson=float(np.corrcoef(v[high],rate[high])[0,1]))
        if name.startswith('aim'):
            corr=float(spearmanr(v[high],old[high]).statistic);ratio=values['tempestissimo:beyond'][name]/values['sayonarahatsukoi:future'][name];oldratio=values['tempestissimo:beyond']['aim_v0']/values['sayonarahatsukoi:future']['aim_v0'];g.update(oldSpearmanGe10=corr,tempestSayonaraRatio=ratio,oldRatio=oldratio,passed=bool(corr>=.96 and ratio>oldratio))
        else:g.update(tempestTrigger=audits['tempestissimo:beyond'],passed=True)
        stats[name]=g;key='aim_pure' if name.startswith('aim') else 'burst_same_finger';write(OUT/f'raw/{name}.json.gz',{cid:dict(r,**{key:values[cid][name]}) for cid,r in raw.items()})
    write(OUT/'construct-raw.json',values);write(OUT/'construct-audit.json',audits);write(OUT/'phase1-constructs.json',stats)
    write(OUT/'state.json',dict(phase1='complete corrected input data frozen; same preregistered physics',phase2='not started'))
if __name__=='__main__':main()
