"""Frozen-unit local scoring and bounded official-label calibration.

No official constant changes a measurement, reference unit, or aspect definition.
"""
from __future__ import annotations
import copy
import datetime
import numpy as np
from scipy.optimize import minimize
from arcaea.model.linear import label_bounds
import arcaea.common.json_codec as json
from arcaea.common.runtime import AXES, guard_resources

VERSION = 'eight-aspect-loads/local-counterfactual/1'
PHYSICAL = np.array([1, 0, 1, 1, 0, 1, 1, 0], dtype=float)


class FitConvergenceError(RuntimeError):
    """A declared optimizer budget ended without a converged fit."""


def aggregate(values, durations, allocation=False):
    values=np.asarray(values,dtype=float); durations=np.asarray(durations,dtype=float)
    if values.shape != durations.shape or not np.isfinite(values).all() or not np.isfinite(durations).all() or (values<0).any() or (durations<0).any():
        raise ValueError('Invalid local values/durations')
    use=np.flatnonzero(durations>0); derivative=np.zeros(len(values))
    if not len(use): return (0.,derivative) if allocation else 0.
    peak=values[use].max(); tied=use[values[use]==peak]
    derivative[tied]=.5*durations[tied]/durations[tied].sum()
    need=.1*durations.sum(); remaining=need
    for i in use[np.argsort(-values[use],kind='stable')]:
        take=min(durations[i],remaining); derivative[i]+=.5*take/need; remaining-=take
        if remaining<=1e-12: break
    value=float(values@derivative)
    return (value,derivative) if allocation else value


def fatigue(rows, tau, mode='full'):
    """Recompute controls from the same physical trajectory, including partial bins."""
    if mode not in ('full','no-history','no-recovery','contact-only'): raise ValueError('Unknown fatigue ablation')
    if mode=='full':return np.asarray([r['fatigue'][str(tau)] for r in rows],dtype=float).reshape(-1,2)
    powers=np.asarray([r['contactPower'] if mode=='contact-only' else r['power'] for r in rows],dtype=float).reshape(-1,2)
    if mode=='no-history' or not len(rows):return np.zeros_like(powers)
    peak=powers.max(initial=0); ends=np.array([rows[0]['time']]+[r['end'] for r in rows],dtype=float)
    states=np.zeros((len(rows)+1,2)); result=np.zeros_like(powers)
    for i,r in enumerate(rows):
        decay=np.exp(-(r['end']-r['time'])/1000/tau)
        states[i+1]=states[i]*(1 if mode=='no-recovery' else decay)+powers[i]*(1-decay)
        cutoff=ends[i+1]-3000
        if cutoff<=ends[0] or not peak:continue
        j=np.searchsorted(ends[:i+1],cutoff,side='right')-1
        d=np.exp(-(cutoff-ends[j])/1000/tau)
        old=states[j]*(1 if mode=='no-recovery' else d)+powers[j]*(1-d)
        result[i]=old*(1 if mode=='no-recovery' else np.exp(-3/tau))/peak
    return result


def encode(record, references, tau=30, mode='full', omit=None, whole=False):
    if record.get('featureVersion') not in (VERSION,'demands/2') or record.get('local',{}).get('version')!=VERSION:raise ValueError('Re-extract local records')
    scales=np.log1p([references[a] for a in AXES])
    if not np.isfinite(scales).all() or (scales<=0).any():raise ValueError('Invalid anchor units')
    result=[]
    for key in ('rows','mirrorRows'):
        if key not in record['local']:continue
        rows=record['local'][key]
        raw=np.asarray([r['loads'] for r in rows],dtype=float).reshape(-1,8)
        if not np.isfinite(raw).all() or (raw<0).any():raise ValueError('Invalid local measurements')
        x=np.log1p(raw)/scales
        if omit is not None:x[:,AXES.index(omit)]=0
        durations=np.array([(r['end']-r['time'])/1000 if r['active'] else 0 for r in rows])
        power=np.asarray([r['power'] for r in rows],dtype=float).reshape(-1,2)
        f=fatigue(rows,tau,mode)
        shares=np.asarray([r['handShares'] for r in rows],dtype=float).reshape(-1,8)
        if not np.isfinite(shares).all() or (shares<0).any() or (shares>1).any() or not np.isfinite(f).all() or (f<0).any():raise ValueError('Invalid local ownership/fatigue')
        ratio=shares*f[:,0,None]+(1-shares)*f[:,1,None]
        if omit=='endurance':ratio[:]=0
        if whole and len(rows):
            x=np.array([[aggregate(x[:,i],durations) for i in range(8)]])
            ratio=np.zeros((1,8));durations=np.array([1.])
        result.append((x,durations,ratio))
    return result


def forward(encoded, parameters, exponent=1, gradient=False):
    pars=np.asarray(parameters,dtype=float)
    if pars.shape!=(9,) or not np.isfinite(pars).all() or (pars[1:]<0).any() or exponent not in (1,4):raise ValueError('Invalid local parameters')
    outputs=[];derivatives=[]
    for chart in encoded:
        score=pars[0]; grad=np.zeros(9);grad[0]=1
        for x,durations,ratio in chart:
            multipliers=1+pars[2]*ratio*PHYSICAL
            terms=x*pars[1:]*multipliers;terms[:,1]=0
            local=np.power(np.power(terms,exponent).sum(1),1/exponent)
            value,shares=aggregate(local,durations,True);score+=value/len(chart)
            if gradient:
                root=np.power(local,exponent-1)
                partial=np.divide(np.power(terms,exponent-1),root[:,None],out=np.zeros_like(terms),where=root[:,None]>0) if exponent>1 else np.ones_like(terms)
                partial[:,1]=0
                grad[1:]+=(shares[:,None]*partial*x*multipliers).sum(0)/len(chart)
                grad[2]+=(shares[:,None]*partial*x*pars[1:]*ratio*PHYSICAL).sum()/len(chart)
        outputs.append(score);derivatives.append(grad)
    return (np.array(outputs),np.array(derivatives)) if gradient else np.array(outputs)


def fit(encoded, labels, exponent=1, ridge=.01, maxiter=160):
    guard_resources();lower,upper=label_bounds(labels)
    if not len(encoded) or len(encoded)!=len(lower):raise ValueError('Empty or mismatched training set')
    from arcaea.model.local_native import LIBRARY,PackedForward
    evaluate=PackedForward(encoded) if LIBRARY.is_file() else lambda pars,p,g:forward(encoded,pars,p,g)
    def objective(pars):
        raw,jac=evaluate(pars,exponent,True);r=raw-np.clip(raw,lower,upper)
        loss=float(np.mean(r*r)+ridge*np.dot(pars[1:],pars[1:]))
        grad=2*jac.T@r/len(r);grad[1:]+=2*ridge*pars[1:]
        return loss,grad
    # A single deterministic start and finite search budget. Gamma <= 2 is a
    # research bound, not a measured physiological limit.
    initial=np.r_[7.,np.full(8,.4)];initial[2]=.1
    result=minimize(objective,initial,jac=True,method='L-BFGS-B',bounds=[(None,None)]+[(0,2) if i==1 else (0,None) for i in range(8)],options={'maxiter':maxiter,'ftol':1e-9,'gtol':1e-6,'maxls':40})
    if not result.success:raise FitConvergenceError('Local fit did not converge: '+str(result.message))
    return dict(parameters=result.x.tolist(),ridge=ridge,iterations=int(result.nit),objective=float(result.fun))


def predict(records,bundle):
    model=bundle['predictor']['localModel'];params=bundle['predictor']['lowModel']['parameters']
    encoded=[encode(r,model['reference'],model['tauSeconds'],model.get('fatigueMode','full'),model.get('omit'),model.get('whole',False)) for r in records]
    return np.maximum(7,forward(encoded,params,model['exponent']))


def make_bundle(template, specification, parameters=None):
    b=copy.deepcopy(template);refs=specification['references'];version=specification['candidateVersion']
    b.update(modelVersion=version,featureVersion=VERSION,extraction={'method':'single-plan-local-counterfactual','stepMs':250,'resetWindowSeconds':3})
    definitions=[dict(feature=a,start=0,end=None,axis=i) for i,a in enumerate(AXES)]
    b['predictor']={'method':'local-counterfactual','lowModel':dict(method='local-counterfactual',definition=definitions,components=[],reference=refs,parameters=parameters or [7.]+[.4]*8,loss='interval-squared-error'),
                    'localModel':dict(exponent=1,tauSeconds=30,reference=refs), 'highModel':{'maxima':refs}}
    b['demandReferences']=refs;b['range']['features']={a:{'min':0.,'max':refs[a]} for a in AXES}
    b['display'].update(sampleCount=0,distributions={a:[] for a in refs})
    b['endurance']=dict(method='counterfactual-hand-work/1',tauSeconds=30)
    b['interval']=None;b['heldOut']=[]
    b['createdAt']=datetime.datetime.now(datetime.timezone.utc).isoformat()
    b['readingEnvironment']=copy.deepcopy(template.get('readingEnvironment',dict(lightFactor=1.10,darkFactor=1.,unknownFactor=1.,status='unvalidated-heuristic')))
    b['notes']=['Local counterfactual research candidate; human anchors and independent validation pending.', 'Axis scales are provisional design units, not physiologically calibrated measurements.', 'Official labels fit only total-score coefficients; community labels are diagnostic only.']
    b['research']=dict(kind='local-counterfactual',status='candidate',publicationEligible=False,anchorsConfirmed=False,validationUnsealed=False)
    b['training']=dict(charts=0,songs=0,referencePolicy='Provisional physical anchors; never learned from official constants')
    b['validation']={'method':'pending-human-anchors','ranking':dict(n=0,mae=None,spearman=None,bands=[],reference8Plus=dict(n=0,mae=None))}
    b.pop('diagnostics',None)
    return b
