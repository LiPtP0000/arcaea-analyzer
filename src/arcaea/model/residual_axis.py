"""Positive residual demands without recalibrating the other axes.

This is a deliberate alternative to free common offset/gain calibration. It
does not establish the validity of an input demand or use validation scaling.
"""
import copy
import numpy as np
from arcaea.model.independent import matrix,design,predict
from arcaea.model.constrained_axis import quadratic


def fit(features,rows,train,base,axes,references,*,linear=False):
    axes=list(axes)
    if len(axes)>2 or base['method']!='spline' or any(a in base['features'] for a in axes):raise ValueError('Residual axes must be new to an explicit spline base, at most two')
    raw=matrix(features,axes);medians=[];scales=[];observed=[]
    for i,axis in enumerate(axes):
        values=raw[train,i];values=values[np.isfinite(values)];median=float(np.median(values)) if len(values) else 1.
        if median==0:median=float(np.mean(values)) if len(values) and (values>0).any() else 1.
        positive=values[values>0];scale=references.get(axis) or (max(.01,float(np.quantile(positive,.9))) if len(positive) else 1.)
        medians.append(median);scales.append(scale);observed.append(bool(len(values)>1 and np.ptp(values)>1e-12))
    normal=dict(method='spline',median=medians,scale=scales,observed=observed);parts=design(raw,normal)[:,1:] if axes else np.empty((len(rows),0));count=len(axes)
    x=parts[:,:count]+parts[:,count:] if linear else parts
    bp=predict(features,base);target=np.asarray([r['community'] if r['community'] is not None else r['official'] for r in rows]);weights=np.asarray([1. if r['community'] is not None else base['auxiliaryWeight'] for r in rows])*train
    if base['qualityWeighted']:weights*=np.asarray([r['quality']['executionWeight'] for r in rows])
    weights/=weights.sum();bands=[];bound=base['endpointBound'];inequalities=list(-np.eye(x.shape[1]));limits=[0.]*x.shape[1]
    for label,mask in [('official-7',[r['community'] is None and r['official']<8 for r in rows]),('official-8',[r['community'] is None and 8<=r['official']<9 for r in rows]),('community-high',[r['community'] is not None and r['community']>=11 for r in rows])]:
        use=train&np.asarray(mask)
        if use.sum()<3 or bound is None:continue
        col=x[use].mean(0);residual=float((target[use]-bp[use]).mean());inequalities.extend([col,-col]);limits.extend([residual+bound,-residual+bound]);bands.append(dict(label=label,n=int(use.sum()),tolerance=bound,meanDesign=col.tolist(),meanResidual=residual))
    if x.shape[1]:
        ridge=base['ridge']/train.sum();h=2*x.T@(weights[:,None]*x)+2*ridge*np.eye(x.shape[1]);linear_term=2*x.T@(weights*(target-bp));a=np.asarray(inequalities);d=np.asarray(limits)
        theta,certificate=quadratic(h,linear_term,a,d);theta=np.maximum(theta,0.)
        certificate['relativeStationarity']=float(np.max(abs(h@theta-linear_term+a.T@np.asarray(certificate['dualMultipliers'])))/(1+np.max(abs(linear_term))))
        certificate['maximumPrimalViolation']=float(max(0.,np.max(a@theta-d)))
        if certificate['relativeStationarity']>1e-7 or certificate['maximumPrimalViolation']>1e-7:raise ValueError('Clamped residual coefficients fail their numerical certificate')
    else:
        theta=np.empty(0);certificate=dict(method='fixed-base-no-free-parameters/1',relativeStationarity=0.,maximumPrimalViolation=max(0.,-min(limits)) if limits else 0.)
        if certificate['maximumPrimalViolation']>1e-7:raise ValueError('Fixed control base violates the common training endpoint bounds')
    for band in bands:band['trainingBias']=float(np.dot(band.pop('meanDesign'),theta)-band.pop('meanResidual'))
    terms=np.r_[theta,theta] if linear else theta;k=len(base['features']);p=np.asarray(base['parameters']);bundle=copy.deepcopy(base)
    bundle.update(features=base['features']+axes,median=base['median']+medians,scale=base['scale']+scales,observed=base['observed']+observed,
        parameters=np.r_[p[0],p[1:1+k],terms[:count],p[1+k:],terms[count:]].tolist(),disabledAxes=base['disabledAxes']+[a for a,o in zip(axes,observed) if not o],anchorReferences=dict(base['anchorReferences'],**references),
        stageParameters=np.r_[0.,1.,terms].tolist(),stageAxes=axes,frozenBase=base,endpointConstraints=bands,stageSolver=certificate,
        residualStage=dict(method='fixed-base-positive-residual/1',linear=linear,offset=0.,gain=1.,freeParameters=len(theta)),
        stageTraining='All other-axis coefficients and normalization are unchanged; fixed offset 0 and gain 1, nonnegative residual demand coefficients fitted on training families only. '+('Lower/upper spline slopes are tied, yielding one log-linear coefficient per new axis.' if linear else 'Two-piece residual splines retain separate nonnegative slopes.'))
    return bundle
