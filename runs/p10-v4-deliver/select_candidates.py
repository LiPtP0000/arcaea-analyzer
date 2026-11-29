"""Candidate selection uses only 610 development rows and fixed family folds."""
from common import *
from paired_bootstrap import bootstrap
import model_runtime as runtime
from itertools import combinations

def diagnostics(name):
    rows=read(OUT/'phase0_baseline/rows.json');ids=[r['id'] for r in rows];splits=read(OUT/'phase0_baseline/splits_610_3x8.json');raw=read(OUT/f'raw/{name}.json.gz');records=[]
    for seed in range(3):
        for fold in range(8):
            m=read(OUT/f'evaluation/{name}/cv/{seed}-{fold}.json.gz')['model'];train=np.array(splits['assignments'][seed])!=fold
            r=runtime.forward(raw,ids,m);x=np.array(r['normalized'])[train];keys=m['features'];k=len(keys);vif={};weights={}
            for key in ('input_rate','aim_pure','burst_same_finger'):
                j=keys.index(key);a=x[:,j];other=np.c_[np.ones(len(a)),np.delete(x,j,1)];res=a-other@np.linalg.lstsq(other,a,rcond=None)[0];sse=float(res@res);sst=float((a-a.mean())@(a-a.mean()));vif[key]=sst/sse if sse>1e-20 else None
                weights[key]=[m['parameters'][1+s*k+j] for s in range(2)]
            records.append(dict(seed=seed,fold=fold,vif=vif,weights=weights,minimumCoefficient=float(min(m['parameters'][1:]))))
    write(OUT/f'diagnostics/{name}.json',records)
    return dict(vif={key:dict(min=min(vals),median=float(np.median(vals)),max=max(vals)) for key in ('input_rate','aim_pure','burst_same_finger') for vals in [[r['vif'][key] for r in records]]},weights={key:[dict(min=min(vals),median=float(np.median(vals)),max=max(vals)) for s in range(2) for vals in [[r['weights'][key][s] for r in records]]] for key in ('input_rate','aim_pure','burst_same_finger')},nonnegative=bool(min(r['minimumCoefficient'] for r in records)>=-1e-10))

def compare(names,contrasts):
    rows=read(OUT/'phase0_baseline/rows.json');records={n:read(OUT/f'evaluation/{n}/summary.json') for n in names}
    b=bootstrap(rows,{n:v['pred'] for n,v in records.items()},contrasts);b['OOF']='610 development charts only; mean of three held-family predictions. 118 reserved test labels excluded from selection.'
    write(OUT/'paired-family-bootstrap-3000.json',b)
    return records,b

def gate(candidate,reference,records,boot,diag,changed):
    d=boot['contrasts'][candidate+' - '+reference];a=records[candidate]['metrics'];b=records[reference]['metrics'];main=d['all']['metrics']
    benefit=bool((main['mae']['ci95'][1]<0 and main['rmse']['delta']<=0) or (main['rmse']['ci95'][1]<0 and main['mae']['delta']<=0))
    firewall=all(d[g]['metrics'][m]['ci95'][0]<=0 for g in ('community','officialOnly') for m in ('mae','rmse'))
    tail=all(a['community'][k]<=b['community'][k]+1e-12 for k in ('rmse','p95','extremeCount'))
    low=a['<9']['mae']-b['<9']['mae']<=.003+1e-12
    bias=all(abs(a[g]['bias'])<=abs(b[g]['bias'])+1e-12 for g in ('<9','≥11'))
    healthy=diag['nonnegative'] and all(diag['vif'][key]['max']<=10 for key in changed)
    result=dict(benefit=benefit,firewall=bool(firewall),communityTail=bool(tail),lowMaeCap=bool(low),endpointBias=bool(bias),collinearity=bool(healthy))
    result['passed']=all(result.values());return result

def changed_features(name):
    return ['input_rate','aim_pure','burst_same_finger'] if 'B1f' in name else ['burst_same_finger'] if 'burst' in name else ['aim_pure']

def run(name,spec):
    specs=read(OUT/'phase2_model_a/specifications.json');specs[name]=spec;write(OUT/'phase2_model_a/specifications.json',specs)
    child([OUT/'evaluate.py','run',name],OUT/f'logs/eval-{name}.log')
    print('OOF COMPLETE',name,flush=True)

def joint_raw(parts):
    base=read(OUT/'phase0_baseline/b0-raw.json.gz');bname=next((n for n in parts if n.startswith('B1f')),None)
    raw=read(OUT/f'raw/{bname}.json.gz') if bname else base
    burst=next((n for n in parts if n.startswith('burst_')),None);aim=next((n for n in parts if n.startswith('aim_gate')),None)
    if bname and (burst or aim):
        from physical import candidates
        manifest=read(OUT/'phase1_solver_b/inputs-label-free.json')['rows']
        for row in manifest:
            cid=row['id'];plan=read(OUT/f'phase1_solver_b/candidates/{bname}/{cid.replace(":","--")}.json.gz');source=read(Path(row['folder'])/'source.json.gz');v,_=candidates(plan,source)
            if burst:raw[cid]['burst_same_finger']=v[burst]
            if aim:raw[cid]['aim_pure']=v[aim]
    else:
        for n in parts:
            if n.startswith('burst_') or n.startswith('aim_gate'):
                values=read(OUT/f'raw/{n}.json.gz');key='burst_same_finger' if n.startswith('burst') else 'aim_pure'
                for cid in raw:raw[cid][key]=values[cid][key]
    return raw

def main():
    for curve in ('B1f-q18','B1f-q16'):assert read(OUT/f'phase1-{curve}.json')['replays']==728
    write(OUT/'PHYSICS_FROZEN.json',dict(curves=['B1f-q18','B1f-q16'],constructs=read(OUT/'phase1-constructs.json'),parameters=read(OUT/'PREREGISTERED.json')['fixed'],shapeSelectionUsesLabels=False))
    write(OUT/'phase1_solver_b/B1_FROZEN.json',dict(curves=['B1f-q18','B1f-q16'],frozen=True))
    write(OUT/'state.json',dict(phase1='complete preregistered physics gates frozen',phase2='610 development only'))
    spec=read(OUT/'phase2_model_a/specifications.json')['Base-P10'];physics=read(OUT/'phase1-constructs.json')
    candidates=['B1f-q18','B1f-q16','burst_165','burst_180','aim_gate_r35','aim_gate_r45']
    for name in candidates:run(name,spec)
    names=['Original-P8D','Ref-P8D-clean','Base-P10',*candidates];contrasts=[(n,'Base-P10') for n in candidates]+[('Ref-P8D-clean','Original-P8D'),('Base-P10','Original-P8D'),('Base-P10','Ref-P8D-clean')]
    records,b=compare(names,contrasts);diags={n:diagnostics(n) for n in ['Base-P10',*candidates]};gates={n:gate(n,'Base-P10',records,b,diags[n],changed_features(n)) for n in candidates}
    for n in candidates:
        gates[n]['statisticalL2']=gates[n]['passed']
        gates[n]['physicalEligibility']=bool(physics[n]['passed']) if n in physics else True
        gates[n]['passed']=gates[n]['statisticalL2'] and gates[n]['physicalEligibility']
    winners=[]
    for branch in [('B1f-q18','B1f-q16'),('burst_165','burst_180'),('aim_gate_r35','aim_gate_r45')]:
        passing=[n for n in branch if n in gates and gates[n]['passed']]
        if passing:winners.append(min(passing,key=lambda n:(records[n]['metrics']['all']['mae'],records[n]['metrics']['all']['rmse'])))
    joint=[];accepted=[]
    if len(winners)>=2:
        for count in range(2,len(winners)+1):
            for parts in combinations(winners,count):
                name='+'.join(parts);write(OUT/f'raw/{name}.json.gz',joint_raw(parts));run(name,spec);names.append(name);joint.append(name)
                refs=['Base-P10',*parts]
                if count>2:refs+=['+'.join(p) for p in combinations(parts,count-1)]
                contrasts.extend((name,ref) for ref in refs);records,b=compare(names,contrasts);diags[name]=diagnostics(name)
                results={ref:gate(name,ref,records,b,diags[name],changed_features(name)) for ref in refs};gates[name]=dict(passed=all(g['passed'] for g in results.values()),contrasts=results)
                if gates[name]['passed']:accepted.append(name)
    selected=min(accepted or winners or ['Base-P10'],key=lambda n:(records[n]['metrics']['all']['mae'],records[n]['metrics']['all']['rmse']))
    decision=dict(selected=selected,independentWinners=winners,joint=joint,variants=names,gates=gates,diagnostics=diags,physicalExclusions={n:g for n,g in physics.items() if not g['passed']},selectionScope='610 development OOF only; 118 test not used; no independent confirmation claim')
    write(OUT/'decision.json',decision);write(OUT/'FINAL_FROZEN.json',dict(selected=selected,parts=selected.split('+'),trainingRows=610,testRows=118,lockedAt=time.time(),testLabelsUsedForSelection=False))
    print('FINAL LOCKED',selected,gates,flush=True)
if __name__=='__main__':main()
