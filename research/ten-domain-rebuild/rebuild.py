"""Isolated 610-chart development comparison. No deployment entry point.

Run through src/arcaea/app/python.sh; one BLAS thread, serial resumable folds.
"""
from pathlib import Path
import os, sys, time, importlib.util, copy, csv, argparse
SOURCE=Path(__file__).resolve().parent
ROOT=SOURCE.parents[1]
OUT=ROOT/'runs/p3-axis-rebuild'
sys.path.insert(0,str(OUT.parent/'p2-xray-joint'))
import study_joint as p2
s=p2.s; f=p2.f; np=p2.np; ind=p2.ind
spec=importlib.util.spec_from_file_location('new_geometry',SOURCE/'features.py')
geo=importlib.util.module_from_spec(spec);spec.loader.exec_module(geo)
from scipy.optimize import minimize, Bounds, LinearConstraint, nnls
from scipy.stats import spearmanr, rankdata

GROUPS=['density','bonus','burst','endurance','aim','technique','arc','coordination','rhythm','visual']
RADAR=GROUPS[2:]
LABELS=dict(zip(GROUPS,['综合密度','多指 Bonus','爆发','耐力','定位','技巧','Arc 控制','协调','节奏','视觉']))
TARGETS=['redandblue:beyond','magnolia:future','breachoffaith:beyond','nullapophenia:future',
         'designant:future','tasogare:eternal','aethercrest:future','viyellastears:future',
         'testify:beyond','worldender:beyond','astralquant:future']
# The grid is written before fitting; selected OOF is development evidence only.
VARIANTS={
 'balance-0':dict(balance=0.,density=0.,tech=False,bonus=False,tail=False),
 'balance-light':dict(balance=.02,density=.02,tech=False,bonus=False,tail=False),
 'balance-medium':dict(balance=.1,density=.1,tech=False,bonus=False,tail=False),
 'balance-strong':dict(balance=.4,density=.4,tech=False,bonus=False,tail=False),
 'technique':dict(balance=.1,density=.1,tech=True,bonus=False,tail=False),
 'bonus':dict(balance=.1,density=.1,tech=True,bonus=True,tail=False),
 'tail-visual':dict(balance=.1,density=.1,tech=False,bonus=False,tail=True),
 'full-unregularized':dict(balance=0.,density=0.,tech=True,bonus=True,tail=True),
 'full-light':dict(balance=.02,density=.02,tech=True,bonus=True,tail=True),
 'full-medium':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True),
 'full-strong':dict(balance=.4,density=.4,tech=True,bonus=True,tail=True),
 'full-gate85':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,gate=.85),
 'full-gate95':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,gate=.95),
 'full-high-center':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,highCenter=.2),
}

def setup():
    rows,parent=p2.setup()
    # Use P2 exact frozen order and song/version-family assignments.
    assert [r['id'] for r in rows]==s.read(p2.OUT/'protocol.json')['ids']
    return rows,parent

def protocol(rows):
    p=dict(format='ten-domain-development/1',ids=[r['id'] for r in rows],
           variants=VARIANTS,groups=GROUPS,radar=RADAR,parameters=geo.PARAMETERS,
           features=geo.DEFINITIONS,validation=dict(seeds=[0,1,2],folds=8,
           foldAssignment='Exact P2 song/version-family folds',bootstrapDraws=3000,bootstrapSeed=931,
           scale='Training-only positive p90; knot training q75; bonus score and gate training-only',
           selection='OOF Pareto exploration on reused development data; no fresh independent validation'),
           regularizer=dict(densitySpanCap=.25,radarSpanFloor=.025,
           penalty='lambdaD*[relu(density span proxy-.25 total proxy)^2 + density centered variance] + lambdaB*sum radar relu(.025 total proxy-group proxy)^2',
           spanProxy='training q95-q05 of each nonnegative basis column, summed per group; report actual grouped contribution spans separately',
           tail='sqrt raw burst, visual_scroll, visual_occlusion; complexity-aware Arc; .02 sum upper slope squared on tail axes',
           base='same P2 squared/official7 interval loss, ridge .1/n, official auxiliary .05, endpoint mean bound .1'),
           hardGate=dict(communityMAE=.212841,communityRMSE=.276875,highBias=-.111572,
                         densityRelativeSpanReduction=.2,radarEffectiveZeroFolds=0,
                         highBiasRequiredRelativeReduction=.2),
           scope=dict(developmentCharts=610,heldoutUsed=False,BModified=False,activeModified=False,
                      rawAFFOpened=0,productionEligible=False),outputBudgetBytes=200_000_000)
    path=OUT/'protocol.json'
    if path.exists() and s.read(path)!=p:raise ValueError('Protocol changed; use a new run')
    s.write(path,p)
    s.write(OUT/'formulas.json',dict(version=geo.VERSION,parameters=geo.PARAMETERS,definitions=geo.DEFINITIONS,protocol='protocol.json'))
    (OUT/'formula-catalog.mjs').write_text('// Isolated research formulas; no production import.\nexport default '+s.json.dumps(geo.DEFINITIONS,ensure_ascii=False,indent=2)+';\n')

def extract(rows,limit=0):
    base=s.read(p2.BASE/'features.json')['P2'];result={};audits={}
    for i,r in enumerate(rows[:limit or len(rows)]):
        cid=r['id'];path=OUT/'extracted'/(cid.replace(':','--')+'.json')
        if path.exists():record=s.read(path)
        else:
            s.guard_resources();plan,source=s.plan_source(cid)
            with np.load(p2.OUT/'frames'/(cid.replace(':','--')+'.npz')) as z:old={k:z[k] for k in z.files}
            m=geo.measure(plan,{o['id']:o['kind'] for o in source['objects']},old,f)
            assert np.allclose(m['seconds'],old['seconds'],atol=1e-12,rtol=0)
            errors={k:abs(f.tail(v,m['seconds'])-m['features'][k]) for k,v in m['curves'].items() if not k.startswith('bonus')}
            assert max(errors.values())<1e-9
            assert all(np.isfinite(v) and v>=0 for v in m['features'].values())
            record=dict(id=cid,features=m['features'],audit=m['audit'],frameScalarError=errors,
                        frameScalarExceptions={'aim_pure':'action-tail minimum8','tech_event':'action-tail minimum8',
                                               'bonus_event':'exact event endpoint .5s max',
                                               'bonus_dynamic':'1% tail, minimum1s'})
            s.write(path,record)
            (OUT/'frames').mkdir(exist_ok=True)
            np.savez_compressed(OUT/'frames'/(cid.replace(':','--')+'.npz'),
                                x=np.array(list(m['curves'].values())).T,
                                keys=list(m['curves']),seconds=m['seconds'],ends=m['ends'])
        result[cid]=dict(base[cid],**record['features']);audits[cid]=record['audit']
        if (i+1)%25==0: print('geometry',i+1,'/610',flush=True)
    if len(result)==610:
        s.write(OUT/'features.json',result)
        # Keep geometric diagnostics compact; repeated per-finger raw stats stay in B.
        s.write(OUT/'audits.json',audits)
        distribution={k:dict(quantiles=np.quantile([v[k] for v in result.values()],[0,.05,.25,.5,.75,.95,1]).tolist(),
                            zeroFraction=float(np.mean([v[k]==0 for v in result.values()]))) for k in next(iter(result.values()))}
        s.write(OUT/'distribution.json',distribution)

def inputs(features,ids,train,variant):
    v=VARIANTS[variant];ff=[];mapping={};state={}
    raw=np.array([[features[cid]['bonus_event'],features[cid]['bonus_dynamic']] for cid in ids])
    scales=np.maximum(.01,np.quantile(raw[train],.9,axis=0))
    score=np.max(np.log1p(raw)/np.log1p(scales),axis=1)
    gate=float(np.quantile(score[train],v.get('gate',.9)))
    bonus=np.maximum(0,score-gate)
    component_scales=np.maximum(.01,np.array([np.quantile(col[col>0],.9) if np.any(col>0) else 1. for col in raw[train].T]))
    component_gates=np.quantile(raw[train],.95,axis=0)
    components=np.maximum(0,np.log1p(raw)-np.log1p(component_gates))/np.log1p(component_scales)
    state.update(bonusScales=scales.tolist(),bonusGate=gate,bonusGateQuantile=v.get('gate',.9),
                 trainingActivation=float(np.mean(bonus[train]>1e-10)))
    if v.get('splitBonus'):
        state.update(bonusComponentScales=component_scales.tolist(),bonusComponentRawGates=component_gates.tolist(),
                     trainingActivation=float(np.mean(np.any(components[train]>1e-10,axis=1))))
    def put(row,key,value,group):row[key]=float(value);mapping[key]=group
    for i,cid in enumerate(ids):
        x=features[cid];row={}
        for key,group in [('input_rate','density'),('occupation_two','density'),('burst_same_finger','burst'),
                          ('endurance','endurance'),('rhythm','rhythm')]:
            value=x[key]
            if v['tail'] and group=='burst':value=math_sqrt(value)
            put(row,key,value,group)
        put(row,'aim_pure' if v['tech'] else 'aim_transfer',x['aim_pure' if v['tech'] else 'aim_transfer'],'aim')
        put(row,'coord_context' if v['tail'] else 'coordination',x['coord_context' if v['tail'] else 'coordination'],'coordination')
        put(row,'arc_complex' if v['tail'] else 'arc_control',x['arc_complex' if v['tail'] else 'arc_control'],'arc')
        if v['tech']:
            for key in ('tech_side','tech_crowd','tech_event'):put(row,key,x[key],'technique')
        if v.get('splitBonus'):
            put(row,'bonus_instant',components[i,0],'bonus');put(row,'bonus_dynamic_component',components[i,1],'bonus')
        elif v['bonus']:put(row,'bonus',bonus[i],'bonus')
        else:
            for key in ('multi_count','multi_geometry'):put(row,key,x[key],'bonus')
        for key in ('visual_scroll','visual_occlusion'):
            put(row,key,math_sqrt(x[key]) if v['tail'] else x[key],'visual')
        if not v['tail']:put(row,'visual_short_lead',x['visual_short_lead'],'visual')
        ff.append(row)
    return ff,mapping,state

def math_sqrt(x):return float(np.sqrt(x))

def point_details(features,model,*,frozen_aff_index=None):
    """B rhythm is not AFF rhythm despite the legacy fitter's shared key."""
    result=ind.point_details(features,model)
    result['affIndependentDemandIndex']=frozen_aff_index
    result['affIndependentAxes']=[]
    result['affIndependentIndexSource']='Separate frozen AFF coordinate; never inferred from B feature names or prediction'
    return result

def fit(ff,rows,train,parent,mapping,v):
    rr=[r for r,t in zip(rows,train) if t];xx=[x for x,t in zip(ff,train) if t]
    parent=dict(parent,anchorReferences={})
    b=s.fit_joint(xx,rr,np.ones(len(rr),bool),list(ff[0]),parent,kind='floored-spline',
                  knot_quantile=.75,interval_official=True,imputation='aff-linear',upper_slope_floor=.2)
    z=ind.design(ind.matrix(xx,b['features']),b);k=len(b['features']);n=len(rr)
    target=np.array([r['community'] if r['community'] is not None else r['official'] for r in rr])
    w=np.array([1. if r['community'] is not None else .05 for r in rr]);w/=w.sum()
    ridge=np.r_[0,np.full(2*k,.1/n)]
    proxy=np.quantile(z,.95,axis=0)-np.quantile(z,.05,axis=0)
    group_matrix=np.zeros((len(GROUPS),z.shape[1]))
    for j,key in enumerate(b['features']):
        g=GROUPS.index(mapping[key]);group_matrix[g,j+1]=proxy[j+1];group_matrix[g,k+j+1]=proxy[k+j+1]
    total=group_matrix.sum(0);dens=group_matrix[0]-.25*total
    floor=np.array([.025*total-group_matrix[GROUPS.index(g)] for g in RADAR if g in mapping.values()])
    dz=np.zeros_like(z)
    for j,key in enumerate(b['features']):
        if mapping[key]=='density':dz[:,[j+1,k+j+1]]=z[:,[j+1,k+j+1]]
    dz-=dz.mean(0)
    tail=np.zeros((0,z.shape[1]))
    if v['tail']:
        tail=np.zeros((sum(mapping[key] in ('arc','burst','visual') for key in b['features']),z.shape[1]));i=0
        for j,key in enumerate(b['features']):
            if mapping[key] in v.get('tailPenaltyGroups', ('arc','burst','visual')):tail[i,j+1]=.2;tail[i,k+j+1]=1;i+=1
    high=np.array([r['community'] is not None and r['community']>=11 for r in rr])
    hc=z[high].mean(0);hy=target[high].mean()
    def objective(beta,gradient=False):
        error=ind.target_residual(z@beta,rr,True)
        a=max(0.,dens@beta);fl=np.maximum(0,floor@beta);dc=dz@beta;tt=tail@beta
        bias=hc@beta-hy
        loss=float(w@(error**2)+ridge@(beta**2)+v['density']*(a*a+np.mean(dc**2))+
                   v['balance']*(fl@fl)+.02*(tt@tt)+v.get('highCenter',0)*bias*bias)
        grad=2*z.T@(w*error)+2*ridge*beta+2*v['density']*(a*dens+dz.T@dc/n)+2*v['balance']*floor.T@fl+ .04*tail.T@tt+2*v.get('highCenter',0)*bias*hc
        return grad if gradient else loss
    c=[];lo=[];hi=[]
    for band in b['endpointConstraints']:
        mask=np.array([(r['community'] is None and r['official']<8) if band['label']=='official-7' else
                       (r['community'] is None and 8<=r['official']<9) if band['label']=='official-8' else
                       (r['community'] is not None and r['community']>=11) for r in rr])
        c.append(z[mask].mean(0));lo.append(band['lowerPredictionBound']);hi.append(band['upperPredictionBound'])
    c=np.array(c);lo=np.array(lo);hi=np.array(hi)
    result=minimize(objective,b['parameters'],jac=lambda x:objective(x,True),method='SLSQP',
                    bounds=Bounds(np.r_[-np.inf,np.zeros(2*k)],np.full(1+2*k,np.inf)),
                    constraints=[LinearConstraint(c,lo,hi)],options=dict(maxiter=1500,ftol=1e-12))
    if not result.success:raise ValueError(result.message)
    beta=result.x;A=np.r_[-np.eye(len(beta))[1:],c,-c];limits=np.r_[np.zeros(2*k),hi,-lo]
    slack=limits-A@beta;active=slack<=1e-6;grad=objective(beta,True)
    dual,_=nnls(A[active].T,-grad,maxiter=10000) if active.any() else (np.empty(0),0)
    stationarity=float(np.max(abs(grad+(A[active].T@dual if active.any() else 0))))
    primal=float(max(0,-slack.min()));complement=float(np.max(abs(dual*slack[active]))) if active.any() else 0.
    assert stationarity<3e-5 and primal<1e-7 and complement<1e-6,(stationarity,primal,complement)
    b.update(parameters=beta.tolist(),research=geo.VERSION,groupMapping=mapping,
             regularizer=v,publicationEligible=False,fitOptimality=stationarity,fitIterations=int(result.nit),
             affIndependentIndexPolicy='Separate frozen AFF coordinate; legacy rhythm-key inference is forbidden',
             featureSpecification=dict(parameters=geo.PARAMETERS,definitions=geo.DEFINITIONS),
             regularizationSpecification=dict(densitySpanCap=.25,radarSpanFloor=.025,
                                               upperSlopePenalty=.02 if v['tail'] else 0.),
             jointSolver=dict(stationarity=stationarity,primalViolation=primal,complementarity=complement,
                              iterations=int(result.nit),objective=float(result.fun)))
    for j,band in enumerate(b['endpointConstraints']):
        use=np.array([(r['community'] is None and r['official']<8) if band['label']=='official-7' else
                      (r['community'] is None and 8<=r['official']<9) if band['label']=='official-8' else
                      (r['community'] is not None and r['community']>=11) for r in rr])
        band['trainingMeanPrediction']=float(c[j]@beta)
        band['trainingBias']=float(c[j]@beta-target[use].mean())
    # Verify slope signs and accounting separately from optimizer objective.
    assert beta[1:].min()>=-1e-9
    return b

def grouped(ff,b):
    terms=ind.design(ind.matrix(ff,b['features']),b)*b['parameters'];k=len(b['features'])
    a=terms[:,1:k+1]+terms[:,k+1:];out=np.zeros((len(ff),len(GROUPS)))
    for j,key in enumerate(b['features']):out[:,GROUPS.index(b['groupMapping'][key])]+=a[:,j]
    return out,terms[:,0]

def baseline(rows,features):
    ids=[r['id'] for r in rows];pred=s.read(p2.BASE/'P2-cv.json');acc=np.zeros((len(rows),len(GROUPS)));inter=np.zeros(len(rows));stats=[]
    mapping={key:('density' if key in ('input_rate','occupation_two') else 'bonus' if key.startswith('multi') else
                 'visual' if key.startswith('visual') else {'burst_same_finger':'burst','aim_transfer':'aim','arc_control':'arc'}.get(key,key)) for key in p2.KEYS}
    for seed in range(3):
        folds=s.folds(rows,seed)
        for fold in range(8):
            rec=s.read(p2.BASE/'cv/P2'/f'seed-{seed}-fold-{fold}.json');test=np.flatnonzero(folds==fold);train=folds!=fold
            assert rec['testIds']==[ids[i] for i in test]
            b=dict(rec['model'],groupMapping=mapping);ff=[features[cid] for cid in ids]
            a,c=grouped([ff[i] for i in test],b);acc[test]+=a/3;inter[test]+=c/3
            aa,_=grouped([x for x,t in zip(ff,train) if t],b);stats.append(support(aa))
    assert np.max(abs(acc.sum(1)+inter-pred['pred']))<1e-8
    result=dict(pred,contributions=acc.tolist(),intercepts=inter.tolist(),foldSupport=stats)
    s.write(OUT/'P2.json',result);return result

def support(a):
    spans=np.quantile(a,.95,axis=0)-np.quantile(a,.05,axis=0)
    return dict(mean=a.mean(0).tolist(),span=spans.tolist(),variance=np.var(a,axis=0).tolist(),
                effectiveZero=(np.ptp(a,axis=0)<1e-7).tolist(),
                zeroSpan=(spans<1e-7).tolist())

def evaluate(rows,parent,features,names):
    ids=[r['id'] for r in rows]
    for name in names:
        pred=np.full((3,len(rows)),np.nan);contrib=np.zeros((len(rows),len(GROUPS)));inter=np.zeros(len(rows));stats=[];gates=[]
        for seed in range(3):
            assignment=s.folds(rows,seed)
            for fold in range(8):
                s.guard_resources();train=assignment!=fold;test=np.flatnonzero(~train)
                path=OUT/'cv'/name/f'{seed}-{fold}.json'
                if path.exists():rec=s.read(path)
                else:
                    ff,mapping,state=inputs(features,ids,train,name)
                    b=fit(ff,rows,train,parent,mapping,VARIANTS[name]);a,c=grouped([ff[i] for i in test],b)
                    aa,_=grouped([x for x,t in zip(ff,train) if t],b)
                    points=[point_details(ff[i],b) for i in test]
                    pp=np.array([q['estimate'] for q in points])
                    assert np.max(abs(a.sum(1)+c-pp))<1e-8
                    rec=dict(model=b,state=state,trainIds=[cid for cid,t in zip(ids,train) if t],testIds=[ids[i] for i in test],
                             predictions=pp.tolist(),contributions=a.tolist(),intercepts=c.tolist(),support=support(aa),
                             bonusTestActivation=float(np.mean([any(value>1e-10 for key,value in ff[i].items() if mapping[key]=='bonus') for i in test])))
                    s.write(path,rec)
                assert rec['testIds']==[ids[i] for i in test]
                assert not ({rows[i]['group'] for i in test}&{r['group'] for r,t in zip(rows,train) if t})
                pred[seed,test]=rec['predictions'];contrib[test]+=np.array(rec['contributions'])/3;inter[test]+=np.array(rec['intercepts'])/3
                stats.append(rec['support']);gates.append(dict(seed=seed,fold=fold,**rec['state'],testActivation=rec['bonusTestActivation']))
                print('CV',name,seed,fold,flush=True)
        avg=pred.mean(0);assert np.max(abs(avg-contrib.sum(1)-inter))<1e-8
        result=dict(ids=ids,pred=avg.tolist(),perSeedPredictions=pred.tolist(),metrics=s.metrics(rows,avg),
                    contributions=contrib.tolist(),intercepts=inter.tolist(),foldSupport=stats,bonusGates=gates)
        s.write(OUT/(name+'.json'),result)
        print('RESULT',name,result['metrics'],flush=True)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['extract','fit','prepare']);parser.add_argument('--limit',type=int,default=0);parser.add_argument('--variants',nargs='*')
    args=parser.parse_args();rows,parent=setup();protocol(rows)
    s.write(OUT/'process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),started=time.time(),command=sys.argv))
    if args.action=='extract':extract(rows,args.limit)
    if args.action=='fit':
        features=s.read(OUT/'features.json');baseline(rows,features)
        evaluate(rows,parent,features,args.variants or list(VARIANTS))
if __name__=='__main__':main()
