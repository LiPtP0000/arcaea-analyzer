"""Small convex calibration with frozen other-axis ratios and KKT checks."""
import copy
from itertools import combinations
import numpy as np
from arcaea.model.independent import matrix,design,predict


def quadratic(hessian,linear,inequalities,limits,tolerance=1e-8):
    """Minimise .5*x'H*x - b'x subject to A*x<=d, H positive definite.

    At most six variables and eleven inequalities are used by this study.
    Enumerating independent active sets avoids treating a failed iterative
    solver as proof that its already feasible linear constraints conflict.
    Every returned solution has a primal/dual/stationarity certificate.
    """
    h=np.asarray(hessian,float);b=np.asarray(linear,float);a=np.asarray(inequalities,float);d=np.asarray(limits,float);n=len(b)
    if n>6 or len(d)>11:raise ValueError('Small-QP dimension budget exceeded')
    np.linalg.cholesky(h);attempts=0;scale=1+np.max(abs(b))
    for count in range(min(n,len(d))+1):
        for subset in combinations(range(len(d)),count):
            attempts+=1;indices=list(subset);active=a[indices]
            try:
                if count:
                    kkt=np.block([[h,active.T],[active,np.zeros((count,count))]]);rhs=np.r_[b,d[indices]];solution=np.linalg.solve(kkt,rhs);x=solution[:n];multipliers=solution[n:]
                else:x=np.linalg.solve(h,b);multipliers=np.empty(0)
            except np.linalg.LinAlgError:continue
            if not np.isfinite(x).all() or (a@x-d>tolerance).any() or (multipliers < -tolerance).any():continue
            dual=np.zeros(len(d));dual[indices]=multipliers;residual=float(np.max(abs(h@x-b+a.T@dual))/scale)
            if residual>tolerance:continue
            return x,dict(method='enumerated-positive-definite-QP/1',attemptedActiveSets=attempts,activeConstraints=indices,
                maximumPrimalViolation=float(max(0.,np.max(a@x-d))),minimumDualMultiplier=float(min(0.,dual.min())),relativeStationarity=residual,tolerance=tolerance,dualMultipliers=dual.tolist())
    raise ValueError('No numerically verified KKT solution found; feasibility is not disproved')


def fit(features,rows,train,base,axes,references):
    axes=list(axes)
    if base['method']!='spline' or any(a in base['features'] for a in axes):raise ValueError('Reconstructed axes must be absent from the explicit spline base')
    raw=matrix(features,axes);training=raw[train];medians=[];scales=[];observed=[]
    for i,axis in enumerate(axes):
        values=training[:,i];values=values[np.isfinite(values)];median=float(np.median(values)) if len(values) else 1.
        if median==0:median=float(np.mean(values)) if len(values) and (values>0).any() else 1.
        positive=values[values>0];scale=references.get(axis) or (max(.01,float(np.quantile(positive,.9))) if len(positive) else 1.)
        medians.append(median);scales.append(scale);observed.append(bool(len(values)>1 and np.ptp(values)>1e-12))
    normal=dict(method='spline',median=medians,scale=scales,observed=observed);part=design(raw,normal)[:,1:] if axes else np.empty((len(rows),0));bp=predict(features,base);z=np.c_[np.ones(len(rows)),bp,part]
    target=np.asarray([r['community'] if r['community'] is not None else r['official'] for r in rows]);weights=np.asarray([1. if r['community'] is not None else base['auxiliaryWeight'] for r in rows])*train
    if base['qualityWeighted']:weights*=np.asarray([r['quality']['executionWeight'] for r in rows])
    weights/=weights.sum();ridge=base['ridge']/train.sum();prior=np.r_[0.,1.,np.zeros(part.shape[1])];penalty=np.r_[0.,np.full(z.shape[1]-1,ridge)]
    h=2*z.T@(weights[:,None]*z)+2*np.diag(penalty);linear=2*z.T@(weights*target)+2*penalty*prior
    inequalities=[-np.eye(len(prior))[i] for i in range(1,len(prior))];limits=[0.]*(len(prior)-1);bands=[];bound=base['endpointBound']
    for label,mask in [('official-7',[r['community'] is None and r['official']<8 for r in rows]),('official-8',[r['community'] is None and 8<=r['official']<9 for r in rows]),('community-high',[r['community'] is not None and r['community']>=11 for r in rows])]:
        use=train&np.asarray(mask)
        if use.sum()<3 or bound is None:continue
        c=z[use].mean(0);y=float(target[use].mean());inequalities.extend([c,-c]);limits.extend([y+bound,-y+bound]);bands.append(dict(label=label,n=int(use.sum()),tolerance=bound,meanDesign=c.tolist(),meanTarget=y))
    a=np.asarray(inequalities);d=np.asarray(limits);initial_violation=float(max(0.,np.max(a@prior-d)))
    parameters,certificate=quadratic(h,linear,a,d);original=parameters.copy();parameters[1:]=np.maximum(0.,parameters[1:])
    for i,enabled in enumerate(observed):
        if not enabled:parameters[2+i]=0.;parameters[2+len(axes)+i]=0.
    if np.max(a@parameters-d)>1e-7:raise ValueError('Coefficient normalisation violates the verified QP constraints')
    certificate['coefficientClampMaximumChange']=float(np.max(abs(parameters-original)))
    certificate['relativeStationarity']=float(np.max(abs(h@parameters-linear+a.T@np.asarray(certificate['dualMultipliers'])))/(1+np.max(abs(linear))))
    if certificate['relativeStationarity']>1e-7:raise ValueError('Clamped coefficient KKT residual is too large')
    certificate['feasibleBaseInitialViolation']=initial_violation
    for band in bands:band['trainingBias']=float(np.dot(band.pop('meanDesign'),parameters)-band.pop('meanTarget'))
    offset,gain=parameters[:2];k=len(base['features']);m=len(axes);p=np.asarray(base['parameters']);bundle=copy.deepcopy(base)
    bundle.update(features=base['features']+axes,median=base['median']+medians,scale=base['scale']+scales,observed=base['observed']+observed,
        parameters=np.r_[offset+gain*p[0],gain*p[1:1+k],parameters[2:2+m],gain*p[1+k:],parameters[2+m:]].tolist(),
        disabledAxes=base['disabledAxes']+[a for a,o in zip(axes,observed) if not o],anchorReferences=dict(base['anchorReferences'],**references),
        stageParameters=parameters.tolist(),stageAxes=axes,frozenBase=base,endpointConstraints=bands,stageSolver=certificate,
        stageTraining='Other-axis coefficients/scales frozen across formula variants; common nonnegative gain, offset and nonnegative reconstructed-axis splines fitted with a verified small convex QP on training rows only')
    return bundle
