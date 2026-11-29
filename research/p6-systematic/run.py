"""One-command, serial, resumable P6 orthogonal and nested experiments."""
from model import *
from local_physics import PARAMETERS
from scipy.stats import spearmanr
import subprocess

A1={f'A1-p{p:.2f}':dict(p=p,alpha=1.) for p in (1.,1.15,1.30,1.50,1.75,2.)}
A2={f'A2-a{a:.2f}-p{p:.2f}':dict(p=p,alpha=a) for a in (.5,.75) for p in (1.30,1.50,1.75,2.)}
BC=['B0-short-window','B1-g10-rate','B1-g20-rate','B1-g20-hybrid','B2-rate','B2-hybrid','C-climax8','C-climax10','C-climax12']

def protocol(rows):
    spec=dict(method='p6-systematic/1',ids=[q['id'] for q in rows],seeds=[0,1,2],folds=8,
      foldAssignment='Exact frozen P5/P2 song/version family assignment; s.folds unchanged',
      gridA=dict(A1=A1,A2=A2),epsilon=EPSILON,physical=PARAMETERS,
      features='Track A exactly P5; B/C individually on P5 linear base, one best B1+B2; C1-fix only if forensic evidence; at most3 climax windows',
      training='Train-only positive q90 scaling, q75 knots, instant Bonus q95 gate; official7 interval[7,8] loss/point evaluation; official weight.05, ridge.1/n and Arc upper slope penalty.02; no density/radar balancing/center',
      nested='3 deterministic inner song-family folds per outer training fold; inner validation community RMSE primary, community MAE tie; only best A1 or A2 family, full family grid incl P5 p1 null; conditional on exploratory family selection; all preprocessing/Bonus refit in each inner train',
      optimizer='P5 p1 warm start; SLSQP nonnegative bounds + identical nonlinear endpoint mean constraints; analytic Jacobian and independent KKT; seed0/fold0 3 starts; max1800, ftol1e-12; no automatic retries',
      bootstrap=dict(draws=3000,seed=931,unit='song/version family',pairedReferences=['P5','P2'],metrics=['communityMAE','communityRMSE','communitySpearman','highBias','extremeCount','p90','p95','officialMAE','officialRMSE']),
      selection='Community RMSE primary, MAE tie, prefer official MAE/RMSE noninferior <=.0005 and full radar/Bonus support; official delta CI must include0 or favor candidate for D',
      admission=dict(officialTolerance=.0005,communityOtherTolerance=.001,radarEffectiveZeroFolds=0,bonusConstantFolds=0),
      scope=dict(development=610,productionWrites=False,BModified=False,UIChanged=False,heldoutAccess=False),
      geometry='Show raw ck radar; Euler ck*dR/dck plus explicit epsilon nonhomogeneity correction; do not claim Euler sum equals Rp at epsilon>0',
      maximumNewBytes=450000000,concurrency=1,threads=1)
    path=OUT/'protocol.json'
    if path.exists():assert s.read(path)==spec,'Protocol changed; use a fresh run directory'
    write('protocol.json',spec)

def features_for(features, spec, variants):
    if not spec.get('changes'):return features
    result={cid:dict(row) for cid,row in features.items()}
    for name in spec['changes']:
        for cid,values in variants[name].items():result[cid].update(values)
    return result

def transformed(features, ids, train):
    ff,mapping,state=inputs(features,ids,train)
    if 'burst_climax' in features[ids[0]]:
        for row,cid in zip(ff,ids):row['burst_climax']=features[cid]['burst_climax']
        mapping['burst_climax']='burst'
    return ff,mapping,state

def summarize(rows, name, spec):
    ids=[q['id'] for q in rows];pred=np.full((3,len(rows)),np.nan);raw=np.zeros((len(rows),10));euler=raw.copy();inter=np.zeros(len(rows));correction=inter.copy();support=[];effective=[]
    for seed in range(3):
        assignment=s.folds(rows,seed)
        for fold in range(8):
            rec=s.read(OUT/'cv'/name/f'{seed}-{fold}.json');test=assignment==fold
            assert rec['testIds']==[cid for cid,t in zip(ids,test) if t]
            assert rec['trainIds']==[cid for cid,t in zip(ids,~test) if t]
            assert not ({q['group'] for q,t in zip(rows,test) if t}&{q['group'] for q,t in zip(rows,~test) if t})
            pred[seed,test]=rec['predictions'];raw[test]+=np.array(rec['contributions'])/3;euler[test]+=np.array(rec['euler'])/3
            inter[test]+=np.array(rec['intercepts'])/3;correction[test]+=np.array(rec['eulerCorrection'])/3
            support.append(rec['support']);effective.append(rec['effectiveSupport'])
    avg=pred.mean(0);assert np.max(abs(avg-euler.sum(1)-inter-correction))<1e-8
    result=dict(ids=ids,spec=spec,pred=avg.tolist(),perSeedPredictions=pred.tolist(),contributions=raw.tolist(),euler=euler.tolist(),intercepts=inter.tolist(),
      eulerCorrection=correction.tolist(),foldSupport=support,effectiveFoldSupport=effective,metrics=s.metrics(rows,avg))
    write(name+'.json',result);print('RESULT',name,result['metrics'],flush=True)
    return result

def evaluate(rows,parent,features,name,spec,variants=None):
    path=OUT/(name+'.json')
    if path.exists():return s.read(path)
    ids=[q['id'] for q in rows];values=features_for(features,spec,variants or {})
    for seed in range(3):
        assignment=s.folds(rows,seed)
        for fold in range(8):
            dest=OUT/'cv'/name/f'{seed}-{fold}.json'
            if dest.exists():continue
            guard();dest.parent.mkdir(parents=True,exist_ok=True)
            # A native-library crash was observed after many in-process fits.
            # Each new outer fit now has a fresh serial process; errors stop,
            # never auto-retry. Workers share this stage's process group.
            with dest.with_suffix('.log').open('w') as log:
                proc=subprocess.run([sys.executable,'-s','-B','-X','faulthandler',str(Path(__file__).with_name('worker.py')),
                  name,str(seed),str(fold),json.dumps(spec)],stdout=log,stderr=subprocess.STDOUT)
            if proc.returncode:raise RuntimeError(f'Isolated fold failed ({proc.returncode}): {dest.with_suffix(".log")}')
            print('CV',name,seed,fold,flush=True)
    return summarize(rows,name,spec)

def make_fold(name,seed,fold,spec):
    rows,parent=setup();features=s.read(P5/'features.json');variants=s.read(OUT/'physical-features.json') if spec.get('changes') else {}
    values=features_for(features,spec,variants);ids=[q['id'] for q in rows];train=s.folds(rows,seed)!=fold;guard();ff,mapping,state=transformed(values,ids,train)
    if not spec.get('changes'):
        old=s.read(P5/'cv/unregularized'/f'{seed}-{fold}.json')
        assert old['trainIds']==[cid for cid,t in zip(ids,train) if t];assert old['state']==state;warm=old['model']
    else:warm=linear_fit(ff,rows,train,parent,mapping)
    if spec.get('p',1.)!=1.:
        b=optimize([q for q,t in zip(ff,train) if t],[q for q,t in zip(rows,train) if t],warm,spec,seed==0 and fold==0)
    else:
        b=copy.deepcopy(warm);b['p6Specification']=dict(method='p6-systematic/1',epsilon=EPSILON,**spec)
    if spec.get('changes'):b['p6Specification']['physicalParameters']=PARAMETERS
    rec=fold_record(rows,ids,ff,train,b,state,spec);s.write(OUT/'cv'/name/f'{seed}-{fold}.json',rec)

def make_inner(seed,fold,infold,name,spec):
    rows,parent=setup();features=s.read(P5/'features.json');outer=s.folds(rows,seed)!=fold
    rr=[q for q,t in zip(rows,outer) if t];ii=[q['id'] for q in rr]
    groups=sorted({q['group'] for q in rr});rng=np.random.default_rng(617+seed*8+fold);rng.shuffle(groups)
    assignment={g:j%3 for j,g in enumerate(groups)};train=np.array([assignment[q['group']]!=infold for q in rr])
    guard();ff,mapping,state=transformed(features,ii,train)
    warm_path=OUT/'inner'/f'{seed}-{fold}-{infold}-P5.json'
    if name=='P5':b=linear_fit(ff,rr,train,parent,mapping)
    else:
        warm=s.read(warm_path)['model']
        b=optimize([q for q,t in zip(ff,train) if t],[q for q,t in zip(rr,train) if t],warm,spec) if spec['p']!=1 else warm
    record=dict(model=b,state=state,trainIds=[cid for cid,t in zip(ii,train) if t],testIds=[cid for cid,t in zip(ii,~train) if t])
    if name!='P5':record.update(predict([q for q,t in zip(ff,~train) if t],b,spec))
    s.write(OUT/'inner'/f'{seed}-{fold}-{infold}-{name}.json',record)

def inner_worker(seed,fold,infold,name,spec):
    path=OUT/'inner'/f'{seed}-{fold}-{infold}-{name}.json';path.parent.mkdir(parents=True,exist_ok=True)
    guard()
    with path.with_suffix('.log').open('w') as log:
        proc=subprocess.run([sys.executable,'-s','-B','-X','faulthandler',str(Path(__file__).with_name('worker.py')),
          'inner',str(seed),str(fold),str(infold),name,json.dumps(spec)],stdout=log,stderr=subprocess.STDOUT)
    if proc.returncode:raise RuntimeError(f'Isolated inner fold failed ({proc.returncode}): {path.with_suffix(".log")}')
    return s.read(path)

def point_metrics(rows,b):
    c=np.array([q['community'] is not None for q in rows]);y=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows]);err=np.array(b['pred'])-y
    return dict(communityMAE=float(abs(err[c]).mean()),communityRMSE=float(np.sqrt((err[c]**2).mean())),officialMAE=float(abs(err[~c]).mean()),officialRMSE=float(np.sqrt((err[~c]**2).mean())))

def healthy(b):
    return not np.any(np.array([q['zeroSpan'][2:] for q in b['foldSupport']])) and not any(q['effectiveZero'][1] for q in b['foldSupport'])

def choose(rows,names):
    base=point_metrics(rows,s.read(P5/'unregularized.json'));scores={n:point_metrics(rows,s.read(OUT/(n+'.json'))) for n in names}
    eligible=[n for n in names if healthy(s.read(OUT/(n+'.json'))) and all(scores[n][k]<=base[k]+.0005 for k in ('officialMAE','officialRMSE'))]
    pool=eligible or names
    return min(pool,key=lambda n:(scores[n]['communityRMSE'],scores[n]['communityMAE'],n))

def extract_all(rows):
    # Mandatory phase0 report must exist before any B/C prototype extraction.
    forensic=s.read(OUT/'phase0_forensic_audit.json');assert forensic['conditions']['C1climax']
    from local_physics import extract
    result={name:{} for name in BC}
    for i,q in enumerate(rows):
        path=OUT/'physical'/(q['id'].replace(':','--')+'.json')
        if path.exists():record=s.read(path)
        else:
            guard();audit,variants=extract(q['id'],candidates=True)
            record=dict(id=q['id'],variants=variants,physicalParameters=PARAMETERS)
            s.write(path,record)
        for name in BC:result[name][q['id']]=record['variants'][name]
        if i%25==0:print('PHYSICAL',i,'/610',flush=True)
    write('physical-features.json',result);return result

def nested(rows,parent,features,family):
    name='A3-innerCV' if family=='A3-A2' else 'A-joint-innerCV' if family=='joint' else 'A-innerCV';path=OUT/(name+'.json')
    if path.exists():return s.read(path)
    ids=[q['id'] for q in rows];candidates=dict((A1|A2) if family=='joint' else A1 if family=='A1' else A2)
    if family=='A3-A2':candidates={'A3I-'+n:dict(v,densityInside=True) for n,v in A2.items()}
    candidates['P5-null']=dict(p=1.,alpha=1.)
    selection=[]
    for seed in range(3):
        outer=s.folds(rows,seed)
        for fold in range(8):
            dest=OUT/'cv'/name/f'{seed}-{fold}.json'
            if dest.exists():selection.append(s.read(dest)['innerSelection']);continue
            train=outer!=fold;ix=np.flatnonzero(train);rr=[rows[i] for i in ix];ii=[ids[i] for i in ix]
            # This assignment depends only on outer training family IDs.
            groups=sorted({q['group'] for q in rr});rng=np.random.default_rng(617+seed*8+fold);rng.shuffle(groups);assignment={g:j%3 for j,g in enumerate(groups)}
            inner=np.array([assignment[q['group']] for q in rr]);scores={n:np.full(len(rr),np.nan) for n in candidates}
            for infold in range(3):
                itrain=inner!=infold;it=~itrain;ff,mapping,state=transformed(features,ii,itrain)
                warm_path=OUT/'inner'/f'{seed}-{fold}-{infold}-P5.json'
                if warm_path.exists():warm=s.read(warm_path)['model']
                else:
                    warm=inner_worker(seed,fold,infold,'P5',dict(p=1.,alpha=1.))['model']
                for n,spec in candidates.items():
                    cp=OUT/'inner'/f'{seed}-{fold}-{infold}-{n}.json'
                    if cp.exists():rec=s.read(cp)
                    else:
                        rec=inner_worker(seed,fold,infold,n,spec)
                    assert not ({q['group'] for q,t in zip(rr,itrain) if t}&{q['group'] for q,t in zip(rr,it) if t})
                    scores[n][it]=rec['predictions']
                print('INNER',seed,fold,infold,flush=True)
            metrics={n:point_metrics(rr,dict(pred=pp)) for n,pp in scores.items()}
            choice=min(candidates,key=lambda n:(metrics[n]['communityRMSE'],metrics[n]['communityMAE'],n));spec=candidates[choice]
            dest.parent.mkdir(parents=True,exist_ok=True)
            with dest.with_suffix('.log').open('w') as log:
                proc=subprocess.run([sys.executable,'-s','-B','-X','faulthandler',str(Path(__file__).with_name('worker.py')),
                  name,str(seed),str(fold),json.dumps(spec)],stdout=log,stderr=subprocess.STDOUT)
            if proc.returncode:raise RuntimeError(f'Nested outer refit failed ({proc.returncode}): {dest.with_suffix(".log")}')
            rec=s.read(dest);rec['innerSelection']=dict(seed=seed,fold=fold,family=family,choice=choice,scores=metrics,innerAssignment=assignment)
            s.write(dest,rec);selection.append(rec['innerSelection']);print('NESTED CHOICE',seed,fold,choice,flush=True)
    write('inner-selection-density.json' if family=='A3-A2' else 'inner-selection-joint.json' if family=='joint' else 'inner-selection.json',selection)
    return summarize(rows,name,dict(nested=True,family=family))

def main():
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['A','physical','BC','nested','supplement','nested-density','D','all']);args=parser.parse_args()
    process(args.action);rows,parent=setup();protocol(rows);features=s.read(P5/'features.json')
    # Saved references remain frozen and are never refitted using test rows.
    for n,source in [('P2','P2'),('P5','unregularized')]:
        if not (OUT/(n+'.json')).exists():write(n+'.json',s.read(P5/(source+'.json')))
    if args.action in ('A','all'):
        for n,spec in dict(A1,**A2).items():evaluate(rows,parent,features,n,spec)
        best=choose(rows,list(A1)+list(A2));spec=dict((A1|A2)[best],densityInside=True)
        evaluate(rows,parent,features,'A3-density-inside',spec)
        write('selection-A.json',dict(best=best,spec=(A1|A2)[best],boundary='A3-density-inside',nestedFamily=best[:2]))
    if args.action in ('nested','all'):
        selected=s.read(OUT/'selection-A.json');nested(rows,parent,features,selected['nestedFamily'])
    if args.action in ('supplement','all'):
        # Declared before any supplemental fitting; original grid/choice untouched.
        choices={n:v for n,v in (A1|A2).items() if v['p']>1}
        nontrivial=choose(rows,list(choices))
        write('supplement-protocol.json',dict(reason='p1 wins original grid, so A3 at p1 is an identity; evaluate best nontrivial point as informative boundary. Joint-family nested companion removes conditional family choice.',
          bestNontrivial=nontrivial,spec=choices[nontrivial],nestedGrid=dict(A1,**A2),innerFolds=3,selection='Same inner validation community RMSE then MAE; all preprocessing refit; no new p/alpha values'))
        evaluate(rows,parent,features,'A3-nontrivial-density-inside',dict(choices[nontrivial],densityInside=True))
        nested(rows,parent,features,'joint')
    if args.action in ('nested-density','all'):
        write('density-inner-protocol.json',dict(reason='Supplemental A3 boundary meets point admission despite community CI crossing0; audit its best A2 family before D.',
          candidates={n:dict(v,densityInside=True) for n,v in A2.items()},null='P5 p1',innerFolds=3,
          finalSelection='D must pass all panel gates; prefer simpler B2 alone unless D has a paired community MAE or RMSE delta CI below0 vs B2 and the other error delta <=.001'))
        nested(rows,parent,features,'A3-A2')
    if args.action in ('physical','all'):extract_all(rows)
    if args.action in ('BC','all'):
        variants=s.read(OUT/'physical-features.json')
        for n in BC:evaluate(rows,parent,features,n,dict(p=1.,alpha=1.,changes=[n]),variants)
        b1=choose(rows,[n for n in BC if n.startswith('B1')]);b2=choose(rows,[n for n in BC if n.startswith('B2')])
        evaluate(rows,parent,features,'B1+B2',dict(p=1.,alpha=1.,changes=[b1,b2]),variants)
        write('selection-BC.json',dict(B1=b1,B2=b2,C=choose(rows,[n for n in BC if n.startswith('C-')]),C1fix='skipped: phase0 found no calculation artifact'))
    if args.action in ('D','all'):
        from p6_report import admission
        variants=s.read(OUT/'physical-features.json');a=s.read(OUT/'selection-A.json');bc=s.read(OUT/'selection-BC.json')
        abest=choose(rows,list(A1)+list(A2)+['A3-density-inside','A3-nontrivial-density-inside'])
        aspec=s.read(OUT/(abest+'.json'))['spec'];a.update(admissionBest=abest,admissionSpec=aspec);write('selection-A.json',a)
        candidates=[abest,bc['B1'],bc['B2'],bc['C']];accepted=[];audit=[]
        for n in candidates:
            decision=admission(rows,n);audit.append(dict(variant=n,**decision))
            if decision['accepted']:accepted.append(n)
        write('admission.json',dict(candidates=audit,accepted=accepted,policy=s.read(OUT/'protocol.json')['admission']))
        changes=[];aspec=dict(p=1.,alpha=1.);order=[]
        for n in accepted:
            if n.startswith('A'):aspec=a['admissionSpec']
            else:changes.append(n)
            order.append(n)
            # Single accepted item already has its own orthogonal record.
            if len(order)>1:evaluate(rows,parent,features,'D-'+str(len(order)),dict(aspec,changes=list(changes),order=list(order)),variants)
        if abest in accepted and len(changes):
            evaluate(rows,parent,features,'D-reverse-linear',dict(p=1.,alpha=1.,changes=list(changes),order=list(changes)),variants)
            evaluate(rows,parent,features,'D-reverse-final',dict(a['admissionSpec'],changes=list(changes),order=list(changes)+[abest]),variants)
        write('selection-D.json',dict(accepted=accepted,order=order,combinations=[p.stem for p in OUT.glob('D-*.json')],status='complete' if accepted else 'no admissible component; no combination fit'))

if __name__=='__main__':main()
