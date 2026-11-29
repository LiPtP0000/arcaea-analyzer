"""Serial, resumable P4 development study; never imports production selection."""
from pathlib import Path
import sys,os,time,re
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ten-domain-rebuild'))
import rebuild as r
from rebuild import np,s,f,ind
import physical as ph
OLD=r.OUT
AFFROOT=(r.ROOT/'../arcaea-b50/build/aff-research/current/songs').resolve()
DIFFICULTY=dict(past=0,present=1,future=2,beyond=3,eternal=4,inscribed=3)
def aff_path(cid):
    song,diff=cid.split(':');index=str(DIFFICULTY[diff]);folder=AFFROOT/song
    named=folder/(song+'_'+index+'.aff')
    return named if named.exists() else folder/(index+'.aff')
def setup():
    rows=s.read(s.CONTRACT)['rows']
    assert len(rows)==610
    slugs={q['id'].replace(':','--') for q in rows}
    allow={str(aff_path(q['id'])) for q in rows}
    def audit(event,args):
        if event!='open' or not isinstance(args[0],(str,bytes,os.PathLike)):return
        path=os.fsdecode(args[0])
        if path.endswith('.aff') and str(Path(path).resolve()) not in allow:
            raise ValueError('AFF outside frozen development whitelist')
        if str(s.SNAPSHOT/'inputs')+'/' in path:
            slug=path.split(str(s.SNAPSHOT/'inputs')+'/',1)[1].split('/',1)[0]
            if slug not in slugs:raise ValueError('Non-development B access')
        if str(s.VISUAL)+'/' in path:
            if Path(path).name.removesuffix('-aff-reading.json.gz') not in slugs:
                raise ValueError('Non-development visual cache access')
    if not getattr(setup,'installed',False):
        sys.addaudithook(audit);setup.installed=True
    ref=s.read(s.REFERENCE);lookup={q['id']:q for q in ref['rows']}
    return [lookup[q['id']] for q in rows],ref['parentModel']
def clock_for(cid,origin):
    timing=[];depth=0
    with aff_path(cid).open() as stream:
        for line in stream:
            if depth==0:
                m=re.match(r'\s*timing\(([-+.0-9]+),([-+.0-9]+),([-+.0-9]+)\)',line)
                if m:
                    t,bpm,meter=map(float,m.groups())
                    if bpm>0:timing.append((t,bpm,meter))
            depth+=line.count('{')-line.count('}')
    assert timing,cid
    timing=sorted({t:(t,b,m) for t,b,m in timing}.values())
    tt=np.array([x[0] for x in timing]);bb=np.array([x[1] for x in timing])
    beat=np.r_[0,np.cumsum(np.diff(tt)*bb[:-1]/60000)]
    def phase(t):
        ms=t/1000+origin;i=max(0,np.searchsorted(tt,ms,side='right')-1)
        return beat[i]+(ms-tt[i])*bb[i]/60000
    return phase

OUT=r.ROOT/'runs/p4-decoupling'
COORD=['coord_role_split','coord_async_switch','coord_kinematic_decouple']
RHYTHM=['rhythm_jump','rhythm_entropy','rhythm_syncopation']
BASE=dict(balance=0.,density=0.,tech=True,bonus=True,tail=True,splitBonus=True,tailPenaltyGroups=[])
VARIANTS={
 'base-tech-split':dict(BASE),
 'arc-fix':dict(BASE,arc=True),
 'new-coord':dict(BASE,arc=True,coord=True),
 'combined-unregularized':dict(BASE,arc=True,coord=True,rhythmNew=True),
 **{'combined-'+name:dict(BASE,arc=True,coord=True,rhythmNew=True,balance=x,density=x) for name,x in [('xlight',.002),('light',.01),('light-med',.02)]},
 'arc-upper-penalty':dict(BASE,arc=True,tailPenaltyGroups=['arc']),
 'base-no-compression':dict(BASE,compress=False),
 'base-burst-only':dict(BASE,visualCompress=False),
 'base-visual-only':dict(BASE,burstCompress=False),
 **{'drop-'+key:dict(BASE,arc=True,coord=True,rhythmNew=True,drop=key) for key in COORD+RHYTHM},
}
_original_inputs=r.inputs

def inputs(features,ids,train,name):
    v=VARIANTS[name]
    ff,mapping,state=_original_inputs(features,ids,train,name)
    for cid,row in zip(ids,ff):
        x=features[cid]
        # Base retains original P2 Arc and coordination. Compression and Arc
        # changes are separate switches, unlike the P3 bundled tail branch.
        del row['arc_complex'];del row['coord_context']
        row['arc_fixed' if v.get('arc') else 'arc_control']=x['arc_fixed' if v.get('arc') else 'arc_control']
        if v.get('coord'):
            row.update({k:x[k] for k in COORD})
        else:row['coordination']=x['coordination']
        if v.get('rhythmNew'):
            del row['rhythm'];row.update({k:x[k] for k in RHYTHM})
        if not v.get('compress',True) or not v.get('burstCompress',True):row['burst_same_finger']=x['burst_same_finger']
        if not v.get('compress',True) or not v.get('visualCompress',True):
            for k in ('visual_scroll','visual_occlusion'):row[k]=x[k]
        if v.get('drop'):del row[v['drop']]
    mapping={k:('arc' if k.startswith('arc_') else 'coordination' if k.startswith('coord') else 'rhythm' if k.startswith('rhythm') else mapping[k]) for k in ff[0]}
    return ff,mapping,state

_fit=r.fit
def fit(ff,rows,train,parent,mapping,v):
    b=_fit(ff,rows,train,parent,mapping,v)
    b['decouplingSpecification']=dict(method='p4-decoupling/1',parameters=ph.PARAMETERS,definitions=ph.DEFINITIONS)
    b['regularizationSpecification']['upperSlopePenaltyGroups']=v['tailPenaltyGroups']
    b['regularizationSpecification']['upperSlopePenalty']=.02 if v['tailPenaltyGroups'] else 0.
    return b

def configure():
    r.OUT=OUT;r.VARIANTS.clear();r.VARIANTS.update(VARIANTS);r.inputs=inputs;r.fit=fit


def main():
    import argparse
    p=argparse.ArgumentParser();p.add_argument('action',choices=['extract','fit']);a=p.parse_args()
    configure();rows,parent=setup();OUT.mkdir(exist_ok=True)
    protocol=dict(format='p4-decoupling/1',variants=VARIANTS,parameters=ph.PARAMETERS,definitions=ph.DEFINITIONS,
                  ids=[q['id'] for q in rows],seeds=[0,1,2],folds=8,bootstrapDraws=3000,bootstrapSeed=931,
                  scaling='Positive q90, spline q75, bonus q95; all training only; exact P2 family folds',
                  selection='Repeated development exploration. No heldout access. No production or frontend writes.',
                  rhythmClock='Root-group positive AFF BPM integrated continuously; timing-only whitelist. Scroll gimmicks can differ from perceived musical pulse.',
                  maximumNewBytes=150000000)
    path=OUT/'protocol.json'
    if path.exists():assert s.read(path)==protocol
    s.write(path,protocol);s.write(OUT/'process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),started=time.time(),command=sys.argv))
    if a.action=='extract':
        features=s.read(OLD/'features.json')
        for i,row in enumerate(rows):
            cid=row['id'];path=OUT/'extracted'/(cid.replace(':','--')+'.json')
            if path.exists():values=s.read(path)
            else:
                s.guard_resources();plan,source=s.plan_source(cid)
                origin=min(c['startMs'] for c in plan['contacts'])
                values=ph.measure(plan,{o['id']:o['kind'] for o in source['objects']},f,clock_for(cid,origin));s.write(path,values)
            assert all(np.isfinite(v) and v>=0 for v in values.values())
            features[cid].update(values)
            if (i+1)%10==0:print('extract',i+1,flush=True)
        s.write(OUT/'features.json',features)
    else:
        r.OUT=OUT;r.VARIANTS.update(VARIANTS);r.inputs=inputs;r.fit=fit
        features=s.read(OUT/'features.json');r.baseline(rows,features);r.evaluate(rows,parent,features,list(VARIANTS))
if __name__=='__main__':main()
