"""Preregistered sequential pruning, exact P2 family folds; no production writes."""
from pathlib import Path
import sys,os,time,copy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'p4-decoupling'))
import experiment as p4
from experiment import r,s,f,np,ind
import intensity
OUT=r.ROOT/'runs/p5-pruned-candidate'
BASE=dict(p4.BASE,visualCompress=False,arc=True,coord=False,rhythmNew=True,coordMode='old',rhythmMode='entropy')
VARIANTS={}
original=p4.inputs

def inputs(features,ids,train,name):
    v=VARIANTS[name];ff,mapping,state=original(features,ids,train,name)
    for row,cid in zip(ff,ids):
        del row['bonus_dynamic_component'];mapping.pop('bonus_dynamic_component',None)
        for key in list(row):
            if key.startswith('coord') or key.startswith('rhythm'):del row[key]
        ck={'old':['coordination'],'async':['coord_async_switch'],'intensity':['coord_async_switch','coord_role_split_intensity']}[v['coordMode']]
        rk={'old':['rhythm'],'entropy':['rhythm_entropy'],'full':p4.RHYTHM,'entropy+jump':['rhythm_entropy','rhythm_jump']}[v['rhythmMode']]
        row.update({k:features[cid][k] for k in ck+rk})
    mapping={k:('coordination' if k.startswith('coord') else 'rhythm' if k.startswith('rhythm') else mapping[k]) for k in ff[0]}
    # Retain only instant training gate/scale as actual model state.
    for k in ('bonusComponentScales','bonusComponentRawGates'):state[k]=state[k][:1]
    for k in ('bonusScales','bonusGate','bonusGateQuantile'):state.pop(k,None)
    state['trainingActivation']=float(np.mean([row['bonus_instant']>1e-10 for row,tr in zip(ff,train) if tr]))
    return ff,mapping,state

def fit(*args):
    b=p4.fit(*args);b['prunedSpecification']=dict(method='p5-pruned-candidate/1',parameters=intensity.PARAMETERS,definition=intensity.DEFINITION)
    return b

def configure():
    p4.VARIANTS.clear();p4.VARIANTS.update(VARIANTS);r.VARIANTS.clear();r.VARIANTS.update(VARIANTS);r.OUT=OUT;r.inputs=inputs;r.fit=fit

def register(name,**kw):VARIANTS[name]=dict(BASE,**kw)

def flat(m):
    return dict(communityMAE=m['community']['mae'],communityRMSE=m['community']['rmse'],communitySpearman=m['community']['spearman'],officialMAE=m['officialOnly']['mae'])

def choose(names):
    # Mean ranks of the four primary metrics, with accuracy tie broken by MAE.
    metrics={n:flat(s.read(OUT/(n+'.json'))['metrics']) for n in names}
    keys=['communityMAE','communityRMSE','communitySpearman','officialMAE']
    scores={n:sum(sorted(names,key=lambda n:(-1 if k=='communitySpearman' else 1)*metrics[n][k]).index(n) for k in keys) for n in names}
    return min(names,key=lambda n:(scores[n],metrics[n]['communityMAE']))

def main():
    rows,parent=p4.setup();OUT.mkdir(exist_ok=True)
    protocol=dict(method='p5-pruned-candidate/1',ids=[q['id'] for q in rows],seeds=[0,1,2],folds=8,bootstrapDraws=3000,bootstrapSeed=931,parameters=intensity.PARAMETERS,definition=intensity.DEFINITION,
      stages=['coord old/async/intensity at entropy rhythm, arc-fix','rhythm old/entropy/full/entropy+jump at chosen coord','arc fix/upper-penalty at chosen coord+rhythm','lambda 0/.002/.01 at chosen features; no center'],
      selection='Equal rank sum community MAE/RMSE/Spearman and official MAE; tie community MAE. Intensity additionally must be within .0005 MAE/RMSE/official and .002 Spearman of both controls, with >=2/3 seeds MAE noninferior to best control; correlations input_rate/aim_pure >=0. Simpler rhythm preferred if all metric differences <= same tolerances. Regularization must meet same tolerances vs lambda0.',
      limitations='Repeated development selection, not nested selection CV or independent confirmation; bootstrap unadjusted for selection.',maximumNewBytes=180000000)
    if (OUT/'protocol.json').exists():assert s.read(OUT/'protocol.json')==protocol
    s.write(OUT/'protocol.json',protocol);s.write(OUT/'process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),started=time.time(),command=sys.argv))
    path=OUT/'features.json'
    if not path.exists():
        features=s.read(p4.OUT/'features.json')
        for i,q in enumerate(rows):
            s.guard_resources();plan,src=s.plan_source(q['id']);features[q['id']]['coord_role_split_intensity']=intensity.measure(plan,{o['id']:o['kind'] for o in src['objects']},f)
            if i%25==0:print('intensity',i,flush=True)
        s.write(path,features)
    features=s.read(path);r.OUT=OUT;r.baseline(rows,features)
    def run(names):
        configure();s.write(OUT/'variants.json',VARIANTS);r.evaluate(rows,parent,features,names)
    def eligible(n,ref):
        a=flat(s.read(OUT/(n+'.json'))['metrics']);b=flat(s.read(OUT/(ref+'.json'))['metrics'])
        return all(a[k]<=b[k]+.0005 for k in ['communityMAE','communityRMSE','officialMAE']) and a['communitySpearman']>=b['communitySpearman']-.002
    for name,mode in [('coord-old','old'),('coord-async-only','async'),('coord-async+intensity','intensity')]:register(name,coordMode=mode)
    run(list(VARIANTS));s.write(OUT/'clean-base.json',s.read(OUT/'coord-old.json'));controls=['coord-old','coord-async-only'];coord=choose(controls)
    from scipy.stats import spearmanr
    corr={k:float(spearmanr([features[q['id']]['coord_role_split_intensity'] for q in rows],[features[q['id']][k] for q in rows]).statistic) for k in ['input_rate','aim_pure']}
    name='coord-async+intensity';aa=s.read(OUT/(name+'.json'));bb=s.read(OUT/(coord+'.json'))
    stable=sum(s.metrics(rows,np.array(a))['community']['mae']<=s.metrics(rows,np.array(b))['community']['mae']+.0005 for a,b in zip(aa['perSeedPredictions'],bb['perSeedPredictions']))>=2
    if all(eligible(name,n) for n in controls) and stable and min(corr.values())>=0:coord=choose(controls+[name])
    cm=VARIANTS[coord]['coordMode'];rhythms=[]
    for mode in ['old','entropy','full','entropy+jump']:
        name='rhythm-'+mode;register(name,coordMode=cm,rhythmMode=mode);rhythms.append(name)
    run(rhythms);rhythm=choose(rhythms)
    if eligible('rhythm-entropy',rhythm):rhythm='rhythm-entropy'
    rm=VARIANTS[rhythm]['rhythmMode']
    for name,penalty in [('arc-fix',[]),('arc-upper-penalty',['arc'])]:register(name,coordMode=cm,rhythmMode=rm,tailPenaltyGroups=penalty)
    run(['arc-fix','arc-upper-penalty']);arc=choose(['arc-fix','arc-upper-penalty'])
    for name,lam in [('unregularized',0.),('xlight',.002),('light',.01)]:register(name,coordMode=cm,rhythmMode=rm,tailPenaltyGroups=VARIANTS[arc]['tailPenaltyGroups'],balance=lam,density=lam)
    run(['unregularized','xlight','light']);final=choose([n for n in ['unregularized','xlight','light'] if eligible(n,'unregularized')])
    s.write(OUT/'selection.json',dict(coord=coord,rhythm=rhythm,arc=arc,final=final,intensityCorrelations=corr,intensitySeedStable=stable))
    s.write(OUT/'pruned-best.json',s.read(OUT/'unregularized.json'));s.write(OUT/'final-candidate.json',s.read(OUT/(final+'.json')))
if __name__=='__main__':main()
