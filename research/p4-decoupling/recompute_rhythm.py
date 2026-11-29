"""Declared mechanism correction after initial OOF; retains prior evidence."""
from experiment import *
import shutil

def main():
    rows,_=setup();prior=OUT.parent/'p4-before-accent-neutrality'
    assert not prior.exists()
    OUT.rename(prior);OUT.mkdir()
    s.write(OUT/'amendment.json',dict(reason='Two mechanism controls: uniform equally-accented subdivisions require a weak-phase baseline; Arc reversal at quadrature bin boundary requires overlapping chords.',previousRun=str(prior.relative_to(r.ROOT)),scope='rhythm_syncopation and arc_fixed change; reuse only variants without either feature.',confirmatory=False))
    features=s.read(prior/'features.json')
    for i,row in enumerate(rows):
        s.guard_resources();cid=row['id'];plan,source=s.plan_source(cid);kinds={o['id']:o['kind'] for o in source['objects']};d=f.canonical(plan,kinds)
        packets=f.packets(t for _,t in d['actions']);tracking=[a for intervals in f.arc_intervals(d).values() for a,b in intervals]
        action_times=np.array([at for _,at in d['actions']]);hit_times=np.array([h['time'] for h in d['hits'] if h['kind']=='arctap'])
        accents=[]
        for j,t in enumerate(packets):
            accents.append(np.count_nonzero(abs(action_times-t)<=2000)>1 or any(abs(at-t)<=2000 for at in tracking) or np.any(abs(hit_times-t)<=2000) or (j>0 and t-packets[j-1]>300000))
        values=ph.rhythm(packets,accents,clock_for(cid,d['originMs']))
        values['arc_fixed']=ph.arc_measure(d,f)[0]
        features[cid].update(values)
        extracted=s.read(prior/'extracted'/(cid.replace(':','--')+'.json'));extracted.update(values)
        s.write(OUT/'extracted'/(cid.replace(':','--')+'.json'),extracted)
        if (i+1)%50==0:print('rhythm-neutrality',i+1,flush=True)
    s.write(OUT/'features.json',features)
    for name,v in VARIANTS.items():
        if v.get('rhythmNew') or v.get('arc'):continue
        shutil.copytree(prior/'cv'/name,OUT/'cv'/name)
        shutil.copy2(prior/(name+'.json'),OUT/(name+'.json'))
    print('Correction complete; run experiment.py fit, report.py, tests',flush=True)
if __name__=='__main__':main()
