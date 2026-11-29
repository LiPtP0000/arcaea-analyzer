"""Fold-local P9 additive/PWL fits and independently reconstructed audits.

This file performs no data access or fitting on import. fit() refuses to read
specifications or initialize a model until Phase 1 is recorded complete.
"""
from common import *
import math
from scipy.optimize import minimize,Bounds,nnls


def require(condition,message):
    if not condition:raise AssertionError(message)


def _phase_ready():
    state=read(OUT/'state.json')
    require(str(state.get('phase1','')).startswith('complete'),
            'Model A fitting must wait for completed Phase 1')
    require((OUT/'phase1_solver_b/B1_FROZEN.json').is_file(),'B1 must be frozen before A fitting')


def _softplus(value):
    return value+math.log1p(math.exp(-value)) if value>0 else math.log1p(math.exp(value))


def _scalar_curve(energy,y0,hi_gamma,lo_gamma,anchors):
    if anchors is None:return y0+energy
    return (y0+energy+hi_gamma*_softplus((energy-anchors['hi'])/anchors['tau'])
            -lo_gamma*_softplus((anchors['lo']-energy)/anchors['tau']))


def _state_error(a,b,path='state'):
    """Compare complete fitted state, including nonnumeric configuration."""
    if isinstance(a,dict):
        require(isinstance(b,dict) and set(a)==set(b),'State keys differ: '+path)
        return max((_state_error(a[k],b[k],path+'.'+k) for k in a),default=0.)
    if isinstance(a,(list,tuple)):
        require(isinstance(b,(list,tuple)) and len(a)==len(b),'State length differs: '+path)
        return max((_state_error(x,y,path+f'[{i}]') for i,(x,y) in enumerate(zip(a,b))),default=0.)
    if isinstance(a,(int,float,np.number)) and not isinstance(a,(bool,np.bool_)):
        require(isinstance(b,(int,float,np.number)),'State type differs: '+path)
        require(math.isfinite(float(a)) and math.isfinite(float(b)),'Nonfinite state: '+path)
        return abs(float(a)-float(b))/(1.+abs(float(a))+abs(float(b)))
    require(a==b,'State value differs: '+path)
    return 0.


def _bands(rows,spec):
    target=np.asarray([r['community'] if r['community'] is not None else r['official'] for r in rows],float)
    definitions=[('official-7',np.asarray([r['community'] is None and r['official']<8 for r in rows],bool)),
                 ('official-8',np.asarray([r['community'] is None and 8<=r['official']<9 for r in rows],bool)),
                 ('community-high',np.asarray([r['community'] is not None and r['community']>=11 for r in rows],bool))]
    result=[]
    for label,mask in definitions:
        if int(mask.sum())<3:continue
        center=float(target[mask].mean());low,high=center-.1,center+.1
        if label=='official-7':
            if spec['official7']=='interval':low,high=6.9,8.1
            elif spec['official7']=='narrow':low,high=center-.2,center+.2
        result.append(dict(label=label,mask=mask,n=int(mask.sum()),targetMean=center,lower=low,upper=high))
    return result


def _problem(X,rows,spec,keys,anchors,runtime):
    """Analytic optimization path plus independent scalar/constraint path."""
    count=X.shape[1];outer=anchors is not None;dimension=1+count+(2 if outer else 0)
    target=np.asarray([r['community'] if r['community'] is not None else r['official'] for r in rows],float)
    community=np.asarray([r['community'] is not None for r in rows],bool)
    official=np.asarray([r['official'] for r in rows],float)
    require(np.isfinite(target).all() and np.isfinite(official).all(),'Nonfinite training targets')
    coarse=(~community)&(official>=7)&(official<8)
    balance_power=float(spec.get('balancePower',0.))
    require(balance_power in (0.,.25,.5),'Only the two predeclared balance powers are allowed')
    band_index=np.searchsorted(np.asarray([9.,10.,10.7,11.]),target,side='right')
    balance_counts=np.bincount(band_index,minlength=5)
    multipliers=np.ones(5)
    if balance_power:
        for i,n in enumerate(balance_counts):
            if n:multipliers[i]=float(np.clip((len(rows)/(5*int(n)))**balance_power,.5,2.))
    weights=np.where(community,1.,.05)*multipliers[band_index];weights=weights/weights.sum()
    # The scalar audit reconstructs bins/counts/multipliers independently with
    # ordinary Python comparisons, not the vectorized optimization path.
    scalar_bins=[]
    for row in rows:
        y=row['community'] if row['community'] is not None else row['official']
        scalar_bins.append(0 if y<9 else 1 if y<10 else 2 if y<10.7 else 3 if y<11 else 4)
    scalar_counts=[scalar_bins.count(i) for i in range(5)]
    scalar_multipliers=[min(2.,max(.5,(len(rows)/(5*n))**balance_power)) if n and balance_power else 1. for n in scalar_counts]
    scalar_weights=[(1. if row['community'] is not None else .05)*scalar_multipliers[b] for row,b in zip(rows,scalar_bins)]
    scalar_total=math.fsum(scalar_weights);scalar_weights=[weight/scalar_total for weight in scalar_weights]
    require(np.array_equal(balance_counts,np.asarray(scalar_counts)) and float(abs(weights-scalar_weights).max())<1e-12,'Training balance reconstruction differs')
    weighting=dict(balancePower=balance_power,counts=balance_counts.tolist(),multipliers=multipliers.tolist(),
                   bins=['<9','9–9.9','10–10.6','10.7–10.9','≥11'],communityBaseWeight=1.,officialBaseWeight=.05,
                   policy='Training-only counts; clip((n_train/(5*n_band))**power,.5,2); no KDE',independentlyRebuilt=True)
    delta=float(spec.get('delta',.4));gamma_ridge=float(spec.get('gammaRidge',.005));ridge=.1/len(rows)
    require(math.isfinite(delta) and delta>0 and math.isfinite(gamma_ridge) and gamma_ridge>=0,'Invalid loss/shape regularization')
    arc=np.zeros(dimension);j=keys.index('arc_fixed');k=len(keys);segments=int(spec['segments'])
    for segment in range(segments):arc[1+segment*k+j]=1. if segment==segments-1 else .2
    bands=_bands(rows,spec)
    lower=np.asarray([b['lower'] for b in bands]);upper=np.asarray([b['upper'] for b in bands])

    def predict_jacobian(p):
        energy=X@p[1:1+count]
        if not outer:return p[0]+energy,np.c_[np.ones(len(X)),X]
        curved=runtime.curve(energy,float(p[0]),float(p[-2]),float(p[-1]),anchors)
        jac=np.c_[np.ones(len(X)),np.asarray(curved['dU'])[:,None]*X,curved['dGammaHi'],curved['dGammaLo']]
        return np.asarray(curved['prediction'],float),jac

    def residuals(prediction):
        residual=prediction-target
        if spec['official7']=='interval':residual=np.where(coarse,prediction-np.clip(prediction,7.,8.),residual)
        elif spec['official7']=='narrow':
            half=float(spec.get('narrowHalfWidth',.1))
            residual=np.where(coarse,prediction-np.clip(prediction,official-half,official+half),residual)
        return residual

    def objective(p):
        prediction,jac=predict_jacobian(p);residual=residuals(prediction)
        value=residual*residual;derivative=2*residual
        if spec['loss']=='comm':
            robust=community|(coarse&(spec['official7']=='point-huber'))
            root=np.hypot(1.,residual/delta)
            value=np.where(robust,2*residual*residual/(root+1.),value)
            derivative=np.where(robust,2*residual/root,derivative)
        internal=p[1:1+count]
        result=float(weights@value+ridge*(internal@internal)+.02*float(arc@p)**2)
        gradient=jac.T@(weights*derivative)
        gradient[1:1+count]=gradient[1:1+count]+2*ridge*internal
        gradient=gradient+.04*float(arc@p)*arc
        if outer:
            result+=gamma_ridge*float(p[-2:]@p[-2:]);gradient[-2:]=gradient[-2:]+2*gamma_ridge*p[-2:]
        return result,gradient

    def constraint(p):
        prediction,_=predict_jacobian(p)
        means=np.asarray([prediction[b['mask']].mean() for b in bands])
        return np.r_[means-lower,upper-means]

    def constraint_jacobian(p):
        _,jac=predict_jacobian(p)
        means=np.asarray([jac[b['mask']].mean(0) for b in bands]).reshape(len(bands),dimension)
        return np.r_[means,-means]

    def independent_predictions(p):
        hi_gamma=float(p[-2]) if outer else 0.;lo_gamma=float(p[-1]) if outer else 0.
        energies=X@p[1:1+count]
        return np.asarray([_scalar_curve(float(u),float(p[0]),hi_gamma,lo_gamma,anchors) for u in energies])

    def scalar(p):
        predicted=independent_predictions(p);parts=[]
        for value,row,weight in zip(predicted,rows,scalar_weights):
            is_coarse=row['community'] is None and 7<=row['official']<8
            if is_coarse and spec['official7']=='interval':r=float(value)-min(8.,max(7.,float(value)))
            elif is_coarse and spec['official7']=='narrow':
                half=float(spec.get('narrowHalfWidth',.1));r=float(value)-min(row['official']+half,max(row['official']-half,float(value)))
            else:r=float(value)-(row['community'] if row['community'] is not None else row['official'])
            robust=spec['loss']=='comm' and (row['community'] is not None or is_coarse and spec['official7']=='point-huber')
            rho=2*delta*delta*(math.hypot(1.,r/delta)-1.) if robust else r*r
            parts.append(float(weight)*rho)
        penalty=ridge*math.fsum(float(v)*float(v) for v in p[1:1+count])+.02*float(arc@p)**2
        if outer:penalty+=gamma_ridge*(float(p[-2])**2+float(p[-1])**2)
        return math.fsum(parts)+penalty

    def independent_constraints(p):
        prediction=independent_predictions(p)
        means=np.asarray([math.fsum(float(v) for v in prediction[b['mask']])/b['n'] for b in bands])
        return np.r_[means-lower,upper-means]

    def certificate(p):
        value,analytic=objective(p);require(abs(value-scalar(p))<1e-10,'Independent scalar objective differs')
        require(np.max(abs(constraint(p)-independent_constraints(p)),initial=0.)<1e-10,'Independent endpoint values differ')
        numeric=[];numeric_constraints=[]
        for j in range(dimension):
            h=1e-6*(1+abs(p[j]));plus=p.copy();minus=p.copy();plus[j]+=h;minus[j]-=h
            numeric.append((scalar(plus)-scalar(minus))/(2*h))
            numeric_constraints.append((independent_constraints(plus)-independent_constraints(minus))/(2*h))
        numeric=np.asarray(numeric);numeric_constraints=np.asarray(numeric_constraints).T.reshape(2*len(bands),dimension)
        gradient_error=float(abs(numeric-analytic).max())
        constraint_error=float(np.max(abs(numeric_constraints-constraint_jacobian(p)),initial=0.))
        require(gradient_error<1e-6 and constraint_error<1e-6,'Numerical objective/constraint gradient audit failed')
        bounded=list(range(1,1+count))+([dimension-2,dimension-1] if outer else [])
        slack=np.r_[p[bounded],independent_constraints(p)]
        jac=np.r_[np.eye(dimension)[bounded],constraint_jacobian(p)]
        if outer:
            upper_row=np.zeros(dimension);upper_row[-1]=-1.
            slack=np.r_[slack,.85-p[-1]];jac=np.r_[jac,upper_row[None,:]]
        active=slack<1e-6
        dual=nnls(jac[active].T,numeric,maxiter=10000)[0] if active.any() else np.empty(0)
        stationarity=float(abs(numeric-(jac[active].T@dual if active.any() else 0.)).max())
        primal=float(max(0.,-slack.min()));complement=float(max(abs(dual*slack[active]),default=0.))
        return dict(objective=float(value),stationarity=stationarity,primalViolation=primal,complementarity=complement,
                    finiteDifferenceMaxError=gradient_error,constraintFiniteDifferenceMaxError=constraint_error,
                    independentScalarObjective=True,independentEndpointBounds=True,KKTGradient='Independent scalar finite differences',
                    KKTScope='Local stationarity for outer models; convex fixed-basis problem for non-outer models')

    lower_bounds=np.r_[-np.inf,np.zeros(count),np.zeros(2) if outer else np.empty(0)]
    upper_bounds=np.full(dimension,np.inf)
    if outer:upper_bounds[-1]=.85
    return dict(objective=objective,constraint=constraint,constraintJacobian=constraint_jacobian,
                certificate=certificate,bands=bands,bounds=Bounds(lower_bounds,upper_bounds),weights=weights,
                weighting=weighting,predictJacobian=predict_jacobian,internalCount=count)


def _solve(problem,starts):
    accepted=[];attempts=[]
    for number,start in enumerate(starts):
        constraints=[dict(type='ineq',fun=problem['constraint'],jac=problem['constraintJacobian'])] if problem['bands'] else []
        try:
            result=minimize(problem['objective'],np.asarray(start,float),jac=True,method='SLSQP',bounds=problem['bounds'],
                            constraints=constraints,options=dict(ftol=1e-12,maxiter=1800))
        except (FloatingPointError,RuntimeError,ValueError) as error:
            attempts.append(dict(start=number,accepted=False,optimizerSuccess=False,optimizerFailure=str(error)))
            continue
        attempt=dict(start=number,iterations=int(result.nit),message=str(result.message),optimizerSuccess=bool(result.success))
        try:
            p=np.asarray(result.x,float).copy();projected=np.minimum(problem['bounds'].ub,np.maximum(problem['bounds'].lb,p))
            projection=float(abs(projected-p).max());require(projection<1e-8,'Large optimizer bound violation');p=projected
            cert=problem['certificate'](p);attempt.update(cert,boundProjectionMaxError=projection)
            valid=bool(result.success) and cert['stationarity']<3e-5 and cert['primalViolation']<1e-7 and cert['complementarity']<1e-6
            attempt['accepted']=valid
            if valid:accepted.append((cert['objective'],p,dict(cert,iterations=int(result.nit),message=str(result.message),boundProjectionMaxError=projection)))
        except (AssertionError,RuntimeError,ValueError) as error:attempt.update(accepted=False,auditFailure=str(error))
        attempts.append(attempt)
    if not accepted:raise RuntimeError('All fixed optimization starts failed: '+json.dumps(attempts,allow_nan=False))
    _,parameters,certificate=min(accepted,key=lambda item:item[0]);certificate['attempts']=attempts
    return parameters,certificate


def _anchor_derivatives(runtime,anchors,y0):
    """Probe nonzero interior gammas even when the fitted solution has zeros."""
    hi_gamma=.13;lo_gamma=.21
    points=np.asarray([0.,anchors['lo']-anchors['tau'],anchors['lo'],(anchors['hi']+anchors['lo'])/2,anchors['hi'],anchors['hi']+anchors['tau']])
    result=runtime.curve(points,float(y0),hi_gamma,lo_gamma,anchors);errors={}
    for name,key in (('hi','dHi'),('lo','dLo'),('tau','dTau')):
        h=1e-6*(1+abs(anchors[name]))
        if name=='tau':h=min(h,anchors['tau']*.1)
        plus=dict(anchors);minus=dict(anchors);plus[name]+=h;minus[name]-=h
        numerical=(np.asarray(runtime.curve(points,float(y0),hi_gamma,lo_gamma,plus)['prediction'])-np.asarray(runtime.curve(points,float(y0),hi_gamma,lo_gamma,minus)['prediction']))/(2*h)
        errors[name]=float(abs(numerical-np.asarray(result[key])).max())
    for name,key in (('hiGamma','dGammaHi'),('loGamma','dGammaLo'),('U','dU')):
        h=1e-6
        if name=='hiGamma':plus=runtime.curve(points,float(y0),hi_gamma+h,lo_gamma,anchors);minus=runtime.curve(points,float(y0),hi_gamma-h,lo_gamma,anchors)
        elif name=='loGamma':plus=runtime.curve(points,float(y0),hi_gamma,lo_gamma+h,anchors);minus=runtime.curve(points,float(y0),hi_gamma,lo_gamma-h,anchors)
        else:plus=runtime.curve(points+h,float(y0),hi_gamma,lo_gamma,anchors);minus=runtime.curve(points-h,float(y0),hi_gamma,lo_gamma,anchors)
        errors[name]=float(abs((np.asarray(plus['prediction'])-np.asarray(minus['prediction']))/(2*h)-np.asarray(result[key])).max())
    h=1e-6
    plus=runtime.curve(points,float(y0)+h,hi_gamma,lo_gamma,anchors);minus=runtime.curve(points,float(y0)-h,hi_gamma,lo_gamma,anchors)
    errors['y0']=float(abs((np.asarray(plus['prediction'])-np.asarray(minus['prediction']))/(2*h)-1.).max())
    require(max(errors.values())<1e-6,'Fixed outer anchor/shape derivative audit failed')
    return dict(errors=errors,probeGammaHi=hi_gamma,probeGammaLo=lo_gamma,nonzeroInteriorProbe=True)


def fit(raw,rows,train,variantName):
    _phase_ready();guard()
    import model_runtime as runtime
    from evaluate import baseline
    spec=dict(read(OUT/'phase2_model_a/specifications.json')[variantName])
    spec.setdefault('coordinate','legacy');spec.setdefault('segments',2);spec.setdefault('outer',False)
    spec.setdefault('official7','interval');spec.setdefault('loss','comm')
    require(spec['coordinate'] in ('legacy','log1','pow'),'Unknown coordinate')
    require(spec['official7'] in ('interval','narrow','point-huber') and spec['loss'] in ('comm','l2'),'Unknown loss specification')
    require(int(spec['segments']) in (2,3),'Only two/three PWL segments are allowed')
    require(spec['coordinate']!='legacy' or int(spec['segments'])==2,'Three-segment experiments require a dimensionless coordinate')
    if spec['official7']=='narrow':
        require(abs(float(spec.get('narrowHalfWidth',.1))-.1)<1e-15,'Only the predeclared narrow half-width .1 is supported')
    require(spec['coordinate']=='log1' and spec['segments']==2 and not spec['outer'] and spec['official7']=='interval' and spec['loss']=='comm' and not spec.get('balancePower',0),'P95 only fixed baseline M1-log1 specification is authorized')
    train=np.asarray(train,bool);ids=[r['id'] for r in rows]
    require(len(train)==len(rows) and train.any() and len(ids)==len(set(ids)),'Invalid training mask/IDs')
    train_ids=[cid for cid,t in zip(ids,train) if t];rr=[r for r,t in zip(rows,train) if t]
    require(not ({r['group'] for r,t in zip(rows,train) if t}&{r['group'] for r,t in zip(rows,train) if not t}),'Family leakage')
    # This reference is freshly refitted on exactly the same training fold.
    legacy,_,_,_,_,_,legacy_audit=baseline(raw,rows,train,'comm')
    keys=[key for key in legacy['features'] if not (spec.get('dropOccupation') and key=='occupation_two')]
    state=runtime.fit_state(raw,ids,train,keys,spec,legacy_model=legacy)
    require(list(state['features'])==keys,'Runtime feature order differs from the fitted specification')
    Z,norm,ff=runtime.basis(raw,ids,state);Z=np.asarray(Z,float);norm=np.asarray(norm,float)
    k=len(keys);segments=int(spec['segments']);count=segments*k
    require(Z.shape==(len(rows),1+count) and norm.shape==(len(rows),k),'Unexpected PWL basis shape')
    require(np.isfinite(Z).all() and np.isfinite(norm).all(),'Nonfinite PWL basis')
    X=Z[train,1:];old=np.asarray(legacy['parameters'],float);oldk=len(legacy['features'])
    first=np.asarray([old[1+legacy['features'].index(key)] for key in keys]);last=np.asarray([old[1+oldk+legacy['features'].index(key)] for key in keys])
    internal=np.r_[first,last] if segments==2 else np.r_[first,.8*first,np.maximum(0.,last-.16*first)]
    target=np.asarray([row['community'] if row['community'] is not None else row['official'] for row in rr],float)
    inner_spec=dict(spec,outer=False);inner_problem=_problem(X,rr,inner_spec,keys,None,runtime)
    weights=inner_problem['weights'];start=np.r_[float(weights@(target-X@internal)),internal]
    reference,reference_cert=_solve(inner_problem,[start])
    anchors=None;outer_reference=None
    if spec['outer']:
        reference_u=X@reference[1:]
        quantiles=spec.get('anchorQuantiles',[.2,.85])
        qlo=float(quantiles['lo']) if isinstance(quantiles,dict) else float(quantiles[0])
        qhi=float(quantiles['hi']) if isinstance(quantiles,dict) else float(quantiles[1])
        require(0<qlo<qhi<1,'Invalid outer anchor quantiles')
        lo,hi=np.quantile(reference_u,[qlo,qhi]);q25,q75=np.quantile(reference_u,[.25,.75]);iqr=float(q75-q25)
        require(iqr>0 and float(hi)>float(lo),'Degenerate reference potential distribution')
        anchors=dict(lo=float(lo),hi=float(hi),tau=float(spec.get('tauIqrFraction',.25))*iqr)
        require(anchors['tau']>0,'Nonpositive outer tau')
        problem=_problem(X,rr,spec,keys,anchors,runtime)
        second=np.r_[reference,.1,.1]
        curved=runtime.curve(reference_u,float(reference[0]),.1,.1,anchors)['prediction']
        second[0]=second[0]-float(weights@(np.asarray(curved)-(reference[0]+reference_u)))
        parameters,certificate=_solve(problem,[np.r_[reference,0.,0.],second])
        outer_reference=dict(parameters=reference.tolist(),trainingIds=train_ids,trainingU=reference_u.tolist(),
                             anchorQuantiles=[qlo,qhi],tauIqrFraction=float(spec.get('tauIqrFraction',.25)),IQR=iqr,certificate=reference_cert,
                             policy='Anchors fixed from same-spec non-outer training-fold fit before joint outer optimization')
    else:problem=inner_problem;parameters=reference;certificate=reference_cert
    model=dict(format='p9-potential-model/1',features=keys,parameters=parameters.tolist(),preprocessing=state,
               p9Specification=spec,outerAnchors=anchors,outerReference=outer_reference,groupMapping={key:group_for(key) for key in keys},
               publicationEligible=False,featureVersion='p9-dimensionless-potential/1',trainingRows=int(train.sum()),
               trainingScope='P10: original 610 development charts only, current training fold or full-610 refit; original 118 test excluded from every parameter and preprocessing fit; not blind confirmation',
               ridge=.1,auxiliaryWeight=.05,trainingWeighting=problem['weighting'],jointSolver=certificate)
    result=runtime.forward(raw,ids,model)
    pred=np.asarray(result['predictions'],float);channels=np.asarray(result['channels'],float);terms=np.asarray(result['featureContributions'],float)
    inner_channels=np.asarray(result['innerChannels'],float);energy=np.asarray(result['U'],float);intercept=float(result['intercept'])
    require(pred.shape==(len(rows),) and channels.shape==(len(rows),10) and terms.shape==(len(rows),k),'Unexpected forward shapes')
    require(np.isfinite(pred).all() and np.isfinite(channels).all() and np.isfinite(terms).all(),'Nonfinite forward values')
    account=float(abs(pred-intercept-channels.sum(1)).max());require(account<1e-8,'Ten-channel accounting failed')
    require(float(abs(inner_channels.sum(1)-energy).max())<1e-8,'Internal energy accounting failed')
    require(float(channels.min())>=-1e-10 and float(inner_channels.min())>=-1e-10,'Negative channel contribution')
    reconstructed=problem['predictJacobian'](parameters)[0]
    require(float(abs(pred[train]-reconstructed).max())<1e-9,'Training/runtime forward mismatch')
    spans=np.ptp(inner_channels[train],axis=0);model['trainingInnerSpan']=spans.tolist()
    model['trainingInnerSpanByChannel']=dict(zip(GROUPS,spans.tolist()))
    model['attributionIntercept']=intercept
    # Refit statistics on a training-only container: validation data cannot
    # participate even accidentally through a whole-batch statistic.
    train_raw={cid:raw[cid] for cid in train_ids}
    rebuilt=runtime.fit_state(train_raw,train_ids,np.ones(len(train_ids),bool),keys,spec,legacy_model=legacy)
    state_error=_state_error(state,rebuilt);require(state_error<1e-12,'Training-only state reconstruction differs')
    zero_input={key:0. for key in keys if key!='bonus_instant'};zero_input['bonus_event']=0.
    zero=runtime.forward({'zero-energy-probe':zero_input},['zero-energy-probe'],model)
    zero_error=max(abs(float(zero['U'][0])),abs(float(zero['predictions'][0])-float(zero['intercept'])),float(abs(np.asarray(zero['channels'])).max()))
    require(zero_error<1e-10,'Zero-energy continuous attribution limit failed')
    selected=list(np.flatnonzero(~train)[:3]) or list(range(min(3,len(rows))))
    batch_error=0.;monotonic_min=0.
    for i in selected:
        cid=ids[int(i)];single=runtime.forward({cid:raw[cid]},[cid],model)
        batch_error=max(batch_error,abs(float(single['predictions'][0])-float(pred[i])))
        for key in keys:
            physical_key='bonus_event' if key=='bonus_instant' else key
            value=raw[cid].get(physical_key)
            if value is None or not isinstance(value,(int,float,np.number)) or not math.isfinite(float(value)):continue
            changed=dict(raw[cid]);changed[physical_key]=float(value)+1e-5*max(1.,abs(float(value)))
            new=float(runtime.forward({cid:changed},[cid],model)['predictions'][0])
            monotonic_min=min(monotonic_min,new-float(pred[i]))
    require(batch_error<1e-10 and monotonic_min>=-1e-9,'Batch independence/monotonicity failed')
    subset_ids=[ids[int(i)] for i in selected]
    subset=runtime.forward({cid:raw[cid] for cid in subset_ids},subset_ids,model)
    require(float(abs(np.asarray(subset['predictions'])-pred[selected]).max())<1e-10,'Small-batch invariance failed')
    unit_audit=dict(applicable=spec['coordinate']!='legacy')
    if spec['coordinate']!='legacy':
        factors={('bonus_event' if key=='bonus_instant' else key):[1e-4,.1,10.,1e4][j%4] for j,key in enumerate(keys)}
        scaled={}
        for cid in ids:
            q=dict(raw[cid])
            for key,factor in factors.items():
                if q.get(key) is not None:q[key]=float(q[key])*factor
            scaled[cid]=q
        scaled_state=runtime.fit_state(scaled,ids,train,keys,spec,legacy_model=legacy)
        scaled_z,scaled_norm,_=runtime.basis(scaled,ids,scaled_state)
        unit_z_error=float(abs(np.asarray(scaled_z)-Z).max());unit_norm_error=float(abs(np.asarray(scaled_norm)-norm).max())
        changed_model=dict(model,preprocessing=scaled_state)
        unit_prediction_error=float(abs(np.asarray(runtime.forward(scaled,ids,changed_model)['predictions'])-pred).max())
        require(unit_z_error<1e-10 and unit_norm_error<1e-10 and unit_prediction_error<1e-9,'Dimensionless unit invariance failed')
        unit_audit.update(passed=True,basisError=unit_z_error,normalizedError=unit_norm_error,predictionError=unit_prediction_error,factors=factors)
    anchor_audit=None
    if anchors is not None:
        train_z,_,_=runtime.basis(train_raw,train_ids,rebuilt)
        rebuilt_u=np.asarray(train_z)[:,1:]@reference[1:]
        require(float(abs(rebuilt_u-np.asarray(outer_reference['trainingU'])).max())<1e-12,'Reference energy reconstruction failed')
        rebuilt_lo,rebuilt_hi=np.quantile(rebuilt_u,outer_reference['anchorQuantiles'])
        rebuilt_q25,rebuilt_q75=np.quantile(rebuilt_u,[.25,.75]);rebuilt_tau=outer_reference['tauIqrFraction']*float(rebuilt_q75-rebuilt_q25)
        anchor_state_error=max(abs(float(rebuilt_lo)-anchors['lo']),abs(float(rebuilt_hi)-anchors['hi']),abs(rebuilt_tau-anchors['tau']))
        require(anchor_state_error<1e-12,'Training-only outer anchors differ')
        anchor_audit=_anchor_derivatives(runtime,anchors,float(parameters[0]))
        anchor_audit['trainingReconstructionMaxError']=anchor_state_error
        require(float(np.asarray(runtime.curve(energy,float(parameters[0]),float(parameters[-2]),float(parameters[-1]),anchors)['dU']).min())>=1.-1e-12,'Global outer monotonicity bound violated')
    radar_order_error=0.
    for a in range(2,10):
        for b in range(a+1,10):
            product=(inner_channels[:,a]-inner_channels[:,b])*(channels[:,a]-channels[:,b])
            radar_order_error=min(radar_order_error,float(product.min()))
    require(radar_order_error>=-1e-9,'Within-chart radar order changed')
    endpoint=[];training_prediction=pred[train]
    for band in problem['bands']:
        mean=float(training_prediction[band['mask']].mean())
        endpoint.append({key:value for key,value in band.items() if key!='mask'}|dict(trainingMeanPrediction=mean,trainingBias=mean-band['targetMean']))
    model['endpointConstraints']=endpoint
    audit=dict(certificate,accountingError=account,zeroLeakage=True,foldTrainingOnly=True,preprocessingTrainingOnly=True,
               trainingStateReconstructionError=state_error,batchError=batch_error,smallBatchInvariant=True,monotonicMinimumDelta=monotonic_min,
               unitInvariance=unit_audit,outerFixedParameterGradient=anchor_audit,outerDerivativeGlobalLowerBound=1. if anchors is not None else None,
               withinChartRadarOrderingError=radar_order_error,trainingInnerSpan=model['trainingInnerSpanByChannel'],zeroEnergyAccountingError=zero_error,
               trainingWeighting=problem['weighting'],
               legacyWarmStartAudit=legacy_audit,threadEnvironment={key:os.environ[key] for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS')},jsonBackend=json.BACKEND)
    model['jointSolver']=audit
    return model,pred,channels,terms,np.asarray(result['normalized'],float),result['inputs'],audit
