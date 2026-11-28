"""Global nonnegative refit of a frozen native component basis; no neural heads."""
from __future__ import annotations
import numpy as np
from scipy.optimize import lsq_linear, minimize
from arcaea.common.runtime import guard_resources

RIDGES=(0.,.0001,.001,.01,.1,1.)


def basis(records, low):
    columns=[np.ones(len(records))]
    for definition in low['definition']:
        name=definition['feature'];reference=float(low['reference'][name])
        if not np.isfinite(reference) or reference<=0:raise ValueError('Invalid frozen reference')
        raw=np.asarray([r['components'][f"endurance.tau{low['enduranceTauSeconds']}"] if name=='endurance' and 'enduranceTauSeconds' in low else r['features'][name] if name in r['features'] else r['components'][name] for r in records],dtype=float)
        if not np.isfinite(raw).all() or (raw<0).any():raise ValueError('Invalid component measurement')
        z=np.maximum(0.,np.log1p(raw)/np.log1p(reference)-definition['start'])
        if definition['end'] is not None:z=np.minimum(z,definition['end']-definition['start'])
        columns.append(z)
    return np.column_stack(columns)


def label_bounds(labels):
    labels=np.asarray(labels,dtype=float)
    if not np.isfinite(labels).all() or (labels<7).any():raise ValueError('Labels outside supported native range')
    coarse=(labels>=7)&(labels<8)
    return np.where(coarse,7.,labels),np.where(coarse,8.,labels)


def fit(x, labels, ridge):
    guard_resources()
    x=np.asarray(x,dtype=float);lower,upper=label_bounds(labels)
    if x.ndim!=2 or not len(x) or not np.isfinite(x).all() or ridge<0 or not np.isfinite(ridge):raise ValueError('Invalid fit inputs')
    if len(lower)!=len(x):raise ValueError('Label count mismatch')
    n,p=x.shape
    penalty=np.c_[np.zeros(p-1),np.sqrt(n*ridge)*np.eye(p-1)]
    initial=lsq_linear(np.r_[x,penalty],np.r_[upper,np.zeros(p-1)],bounds=(np.r_[-np.inf,np.zeros(p-1)],np.full(p,np.inf)),method='bvls',tol=1e-11,max_iter=1000)
    if not initial.success:raise RuntimeError('Initial nonnegative fit failed')
    def objective(parameters):
        raw=x@parameters;residual=raw-np.clip(raw,lower,upper)
        value=float(np.mean(residual**2)+ridge*np.dot(parameters[1:],parameters[1:]))
        gradient=2*x.T@residual/n;gradient[1:]+=2*ridge*parameters[1:]
        return value,gradient
    result=minimize(objective,initial.x,jac=True,method='L-BFGS-B',bounds=[(None,None)]+[(0,None)]*(p-1),
                    options=dict(maxiter=5000,ftol=1e-14,gtol=1e-8,maxls=50))
    value,gradient=objective(result.x);projected=gradient.copy();projected[1:]=np.where(result.x[1:]>1e-9,gradient[1:],np.minimum(gradient[1:],0))
    violation=float(np.max(abs(projected)))
    if not np.isfinite(result.x).all() or (result.x[1:]<0).any() or not result.success and violation>1e-6:raise RuntimeError(f'Constrained fit failed: {result.message}; KKT residual {violation}')
    return dict(parameters=result.x.tolist(),ridge=ridge,objective=value,iterations=int(result.nit),
                success=bool(result.success),projectedGradient=violation,termination=str(result.message))


def predict(x, parameters):return np.maximum(7.,np.asarray(x)@np.asarray(parameters))


def metrics(labels, estimates):
    labels=np.asarray(labels,dtype=float);estimates=np.asarray(estimates,dtype=float);lower,upper=label_bounds(labels)
    residual=estimates-np.clip(estimates,lower,upper);point=estimates-labels
    if not np.isfinite(estimates).all():raise ValueError('Nonfinite predictions')
    return dict(n=len(labels),intervalMAE=float(np.mean(abs(residual))),intervalRMSE=float(np.sqrt(np.mean(residual**2))),
                recordedPointMAE=float(np.mean(abs(point))),reference8PlusMAE=float(np.mean(abs(point[labels>=8]))) if (labels>=8).any() else None,
                coarse7IntervalMAE=float(np.mean(abs(residual[labels<8]))) if (labels<8).any() else None,
                over06=int(np.sum(residual>.6)),under06=int(np.sum(residual<-.6)))
