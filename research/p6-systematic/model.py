"""Smooth nonnegative radar aggregation; frozen P5 spline and loss conventions."""
from common import *
from scipy.optimize import minimize, Bounds, nnls

EPSILON=.001

def aggregate(c, p=1., alpha=1.):
    if p==1.:return c.sum(1),np.ones_like(c)
    u=c+EPSILON;sums=(u**p).sum(1);root=sums**(1/p)
    rp=root-c.shape[1]**(1/p)*EPSILON
    derivative=u**(p-1)*sums[:,None]**(1/p-1)
    return (1-alpha)*c.sum(1)+alpha*rp,(1-alpha)+alpha*derivative

def design(ff,b):
    z=ind.design(ind.matrix(ff,b['features']),b)
    indices=[GROUPS.index(b['groupMapping'][key]) for key in b['features']]
    group=np.array([-1]+indices+indices)
    mapping=np.eye(len(GROUPS))[np.maximum(group,0)];mapping[0]=0
    return z,group,mapping

def forward(z,beta,group,mapping,spec):
    c=(z*beta)@mapping
    inside=([0] if spec.get('densityInside') else [])+list(range(2,10))
    value,derivative=aggregate(c[:,inside],spec.get('p',1.),spec.get('alpha',1.))
    if derivative.shape!=c[:,inside].shape:raise ValueError('Aggregation Jacobian shape mismatch')
    jacfactor=np.ones_like(c);jacfactor[:,inside]=derivative
    jac=z*jacfactor[:,np.maximum(group,0)];jac[:,0]=1
    outside=[i for i in range(10) if i not in inside]
    pred=beta[0]+c[:,outside].sum(1)+value
    euler=c*jacfactor
    correction=value-euler[:,inside].sum(1)
    return pred,jac,c,euler,correction

def objective_state(ff, rows, b, spec):
    z,group,mapping=design(ff,b);n=len(rows);k=len(b['features'])
    weights=np.array([1. if q['community'] is not None else .05 for q in rows]);weights/=weights.sum()
    ridge=np.r_[0,np.full(2*k,.1/n)]
    tail=np.zeros((1,len(ridge)))
    for j,key in enumerate(b['features']):
        if b['groupMapping'][key]=='arc':tail[0,j+1]=.2;tail[0,j+k+1]=1
    masks=[];lower=[];upper=[]
    for band in b['endpointConstraints']:
        mask=np.array([(q['community'] is None and q['official']<8) if band['label']=='official-7' else
              (q['community'] is None and 8<=q['official']<9) if band['label']=='official-8' else
              (q['community'] is not None and q['community']>=11) for q in rows])
        assert mask.sum()>=3
        masks.append(mask);lower.append(band['lowerPredictionBound']);upper.append(band['upperPredictionBound'])
    lower=np.array(lower);upper=np.array(upper)
    cache={}
    def state(beta):
        if 'beta' not in cache or not np.array_equal(beta,cache['beta']):
            pp,jj,*_=forward(z,beta,group,mapping,spec)
            cache.update(beta=beta.copy(),pred=pp,jac=jj)
        return cache['pred'],cache['jac']
    def loss(beta):
        pp,jj=state(beta);err=ind.target_residual(pp,rows,True);tt=tail@beta
        val=weights@(err**2)+ridge@(beta**2)+.02*(tt@tt)
        grad=2*jj.T@(weights*err)+2*ridge*beta+.04*tail.T@tt
        return float(val),grad
    def constraint(beta):
        pp,jj=state(beta);means=np.array([pp[m].mean() for m in masks])
        return np.r_[means-lower,upper-means]
    def cjac(beta):
        pp,jj=state(beta);mean=np.array([jj[m].mean(0) for m in masks]);return np.r_[mean,-mean]
    return loss,constraint,cjac

def optimize(ff, rows, warm, spec, multistart=False):
    b=copy.deepcopy(warm);beta=np.maximum(0,np.array(b['parameters']));beta[0]=b['parameters'][0]
    loss,con,cjac=objective_state(ff,rows,b,spec);starts=[beta]
    if multistart:
        for factor in (.85,1.15):
            start=beta.copy();start[1:]*=factor;starts.append(start)
    trials=[];solutions=[]
    for start in starts:
        result=minimize(loss,start,jac=True,method='SLSQP',bounds=Bounds(np.r_[-np.inf,np.zeros(len(beta)-1)],np.full(len(beta),np.inf)),
          constraints=[dict(type='ineq',fun=con,jac=cjac)],options=dict(ftol=1e-12,maxiter=1800))
        slack=np.r_[result.x[1:],con(result.x)];J=np.r_[np.eye(len(beta))[1:],cjac(result.x)];active=slack<=1e-6;grad=loss(result.x)[1]
        dual,_=nnls(J[active].T,grad,maxiter=10000) if active.any() else (np.empty(0),0.)
        stationarity=float(np.max(abs(grad-(J[active].T@dual if active.any() else 0.))))
        primal=float(max(0,-slack.min()));comp=float(np.max(abs(dual*slack[active]))) if active.any() else 0.
        trials.append(dict(success=bool(result.success),message=str(result.message),objective=float(result.fun),iterations=int(result.nit),stationarity=stationarity,primalViolation=primal,complementarity=comp))
        if result.success and primal<1e-7 and stationarity<3e-5 and comp<1e-6:solutions.append((result.fun,result.x,trials[-1]))
    if not solutions:raise ValueError('P6 nonlinear optimizer failed independent KKT audit: '+str(trials))
    value,final,certificate=min(solutions,key=lambda q:q[0]);b['parameters']=final.tolist()
    z,groups,mapping=design(ff,b);pp=forward(z,final,groups,mapping,spec)[0]
    for band in b['endpointConstraints']:
        use=np.array([(q['community'] is None and q['official']<8) if band['label']=='official-7' else
          (q['community'] is None and 8<=q['official']<9) if band['label']=='official-8' else
          (q['community'] is not None and q['community']>=11) for q in rows])
        target=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows])
        band['trainingMeanPrediction']=float(pp[use].mean());band['trainingBias']=float((pp-target)[use].mean())
    b['p6Specification']=dict(method='p6-systematic/1',epsilon=EPSILON,**spec)
    b['p6Optimizer']=dict(certificate=certificate,trials=trials,warmStart='P5 p=1 training-fold solution',objectiveSpread=float(max(t['objective'] for t in trials)-min(t['objective'] for t in trials)))
    b['publicationEligible']=False
    if multistart:
        z,g,m=design(ff,b);preds=[forward(z,x,g,m,spec)[0] for _,x,_ in solutions]
        b['p6Optimizer']['multistartMaxPredictionDifference']=float(np.max(np.ptp(preds,axis=0)))
        b['p6Optimizer']['multistartConsistent']=bool(np.ptp([v for v,_,_ in solutions])<1e-7)
        if not b['p6Optimizer']['multistartConsistent']:raise ValueError('Fold0 initializations disagree; cannot accept candidate')
    return b

def predict(ff, b, spec):
    z,g,m=design(ff,b);pp,_,raw,euler,correction=forward(z,np.array(b['parameters']),g,m,spec)
    return dict(predictions=pp.tolist(),contributions=raw.tolist(),euler=euler.tolist(),eulerCorrection=correction.tolist(),intercepts=[b['parameters'][0]]*len(ff))

def point_details(features,b,*,frozen_aff_index=None):
    """Explicit offline adapter; do not route through the linear product evaluator."""
    spec=b['p6Specification'];result=predict([features],b,spec)
    z,g,m=design([features],b);pp,jj,c,euler,correction=forward(z,np.array(b['parameters']),g,m,spec)
    inside=([0] if spec.get('densityInside') else [])+list(range(2,10))
    _,der=aggregate(c[:,inside],spec.get('p',1.),spec.get('alpha',1.))
    derivative=np.ones(10);derivative[inside]=der[0]
    norm=ind.normalized(ind.matrix([features],b['features']),b)[0];k=len(b['features']);beta=np.array(b['parameters'])
    slopes=np.where(norm>=np.array(b['knots']),.2*beta[1:1+k]+beta[1+k:],beta[1:1+k])
    slopes*=np.array([derivative[GROUPS.index(b['groupMapping'][key])] for key in b['features']])
    total=float(slopes.sum())
    return dict(estimate=float(pp[0]),radarRaw=dict(zip(RADAR,c[0,2:].tolist())),densityRaw=float(c[0,0]),
      aggregatedDomains=[GROUPS[i] for i in inside],externalRaw={GROUPS[i]:float(c[0,i]) for i in range(10) if i not in inside},
      euler=dict(zip(GROUPS,euler[0].tolist())),epsilonCorrection=float(correction[0]),intercept=float(beta[0]),
      localSensitivity=dict(zip(b['features'],slopes.tolist())),marginalShares=dict(zip(b['features'],(slopes/total).tolist() if total>0 else [None]*k)),
      affIndependentDemandIndex=frozen_aff_index,affIndependentAxes=[],publicationEligible=False)

def linear_fit(ff,rows,train,parent,mapping):
    return p5.fit(ff,rows,train,parent,mapping,p5.VARIANTS['unregularized'])

def fold_record(rows,ids,ff,train,b,state,spec):
    test=~train
    result=predict([q for q,t in zip(ff,test) if t],b,spec)
    z,g,m=design([q for q,t in zip(ff,train) if t],b)
    _,_,raw,euler,_=forward(z,np.array(b['parameters']),g,m,spec)
    return dict(model=b,state=state,trainIds=[cid for cid,t in zip(ids,train) if t],testIds=[cid for cid,t in zip(ids,test) if t],
      **result,support=r.support(raw),effectiveSupport=r.support(euler))
