"""Bounded conversion fitting; formula heads and human units are frozen inputs."""
from __future__ import annotations
from datetime import datetime,timezone
import time,os
from concurrent.futures import ThreadPoolExecutor,as_completed
import numpy as np
from scipy.optimize import minimize,nnls
from scipy.stats import spearmanr
from arcaea.model.linear import label_bounds,metrics
from arcaea.model.formulas import initial_parameters
from arcaea.common.runtime import guard_resources

_deadline_text=os.environ.get('ARCAEA_RISK_DEADLINE_UTC')
DEADLINE=datetime.fromisoformat(_deadline_text) if _deadline_text else None
if DEADLINE is not None and DEADLINE.tzinfo is None:raise ValueError('Risk task deadline must include a UTC offset')

def check_deadline():
    if DEADLINE is not None and datetime.now(timezone.utc)>=DEADLINE:raise TimeoutError('User-specified stopping time reached')

def remaining_timeout():
    check_deadline()
    return max(1,int((DEADLINE-datetime.now(timezone.utc)).total_seconds())) if DEADLINE is not None else None

CALIBRATION_RISK_REFERENCE=1000.

def ordinal_pair_loss(delta,answer,settings):
    if answer=='tie':return min(1.,(max(0.,abs(delta)-settings['tieTolerance'])/settings['tieScale'])**2)
    signed=delta*(1 if answer=='left' else -1)
    if settings.get('pairLoss','bounded-ordinal') in ('squared-hinge','bounded-hinge'):
        value=float((max(0.,settings.get('rankingMargin',.02)-signed)/settings['rankingTemperature'])**2)
        return min(1.,value) if settings['pairLoss']=='bounded-hinge' else value
    if settings.get('pairLoss','bounded-ordinal')!='bounded-ordinal':raise ValueError('Unknown formula pair loss')
    return float(.5*(1-np.tanh(signed/settings['rankingTemperature'])))

def calibration_coordinates(parameters):
    x=np.asarray(parameters,dtype=float).copy();a,b=x[10:12]
    x[10]=np.log(a);x[11]=a*np.log1p(CALIBRATION_RISK_REFERENCE/b)
    x[12]=np.log(x[12])
    return x

def decode_coordinates(x):
    pars=np.asarray(x,dtype=float).copy();a=np.exp(pars[10]);level=pars[11]
    pars[10]=a;pars[11]=CALIBRATION_RISK_REFERENCE/np.expm1(level/a)
    pars[12]=np.exp(pars[12])
    return pars

def coordinate_jacobian(jac,pars,x):
    result=jac.copy();a,b=pars[10:12];t=x[11]/a;denominator=-np.expm1(-t)
    result[:,10]=jac[:,10]*a+jac[:,11]*(b*t/denominator)
    result[:,11]=jac[:,11]*(-b/a/denominator)
    result[:,12]=jac[:,12]*pars[12]
    return result

def fit_loss_options(total):
    """Training-only balance controls; inference never reads a chart's label."""
    return dict(band_edges=total.get('trainingBandLowerBounds'),
        band_bias_penalty=total.get('bandBiasPenalty',0.),
        band_weight_power=total.get('bandWeightPower',0.),
        band_bias_tolerance=total.get('trainingBandBiasTolerance'))

def conversion_bounds(total):
    return dict(axes=total['axisWeightBounds'],endurance=total['enduranceWeightBounds'],compound=total['compoundBounds'],
        riskExponent=total['riskExponentBounds'],continuous=total['continuousRiskExposureBounds'],
        mechanismExponent=total.get('mechanismResponseBounds',total.get('mechanismExponentBounds',[.5,2.])),
        axisCurvatures=total.get('curvatureMode')=='per-axis',splineShapes=total.get('mechanismResponse')=='anchor-spline',multiPresenceSeverity=total.get('multiResponse')=='presence-severity',densityIndependent=total.get('densityCurvature')=='independent',densityExponent=total.get('densityExponentBounds',[.25,4]),
        axisExponentBounds=total.get('mechanismExponentBoundsByAxis',{}))

class IntervalObjective:
    """Interval loss with train-cohort-only weights and mean-bias penalties."""
    def __init__(self,labels,training,loss='squared',delta=.2,band_edges=None,band_bias_penalty=0.,band_weight_power=0.):
        self.lower,self.upper=label_bounds(labels)
        self.training=np.asarray(training,dtype=bool)
        if self.training.shape!=self.lower.shape or not self.training.any():raise ValueError('Invalid training cohort')
        if loss not in ('squared','huber') or delta<=0:raise ValueError('Invalid interval loss')
        if not np.isfinite([band_bias_penalty,band_weight_power]).all() or band_bias_penalty<0 or not 0<=band_weight_power<=1:raise ValueError('Invalid training balance')
        self.loss=loss;self.delta=delta;self.penalty=float(band_bias_penalty)
        self.count=int(self.training.sum());self.weights=self.training.astype(float);self.groups=[]
        if band_edges is not None:
            edges=np.asarray(band_edges,dtype=float)
            if edges.ndim!=1 or not len(edges) or not np.isfinite(edges).all() or (np.diff(edges)<=0).any() or np.min(np.asarray(labels)[self.training])<edges[0]:raise ValueError('Invalid training band lower bounds')
            indices=np.searchsorted(edges,labels,side='right')-1
            self.groups=[(float(edge),self.training&(indices==i)) for i,edge in enumerate(edges) if np.any(self.training&(indices==i))]
            for _,mask in self.groups:self.weights[mask]=float(mask.sum())**(-band_weight_power)
            self.weights*=self.count/self.weights.sum()
        elif band_bias_penalty or band_weight_power:raise ValueError('Training bands are required for balancing')
        # A coarse interval has no known point mean. Keep its ordinary interval
        # loss, without coupling its boundary to other charts' signed errors.
        self.bias_groups=[(edge,mask&(self.lower==self.upper)) for edge,mask in self.groups if np.any(mask&(self.lower==self.upper))]
        self.description=dict(loss=loss,bandBiasPenalty=self.penalty,bandWeightPower=float(band_weight_power),
            bandBiasPolicy='point-labels-only',
            bands=[dict(lower=edge,n=int(mask.sum()),sampleWeight=float(self.weights[mask][0])) for edge,mask in self.groups],
            calibratedBands=[dict(lower=edge,n=int(mask.sum())) for edge,mask in self.bias_groups])

    def __call__(self,prediction):
        prediction=np.asarray(prediction,dtype=float)
        if prediction.shape!=self.lower.shape or not np.isfinite(prediction).all():raise ValueError('Invalid objective predictions')
        residual=prediction-np.clip(prediction,self.lower,self.upper)
        residual[~self.training]=0
        if self.loss=='squared':cost=residual**2;slope=2*residual
        else:
            cost=np.where(abs(residual)<=self.delta,residual**2,2*self.delta*abs(residual)-self.delta**2)
            slope=2*np.clip(residual,-self.delta,self.delta)
        value=float(np.sum(self.weights*cost)/self.count);slope=slope*self.weights/self.count
        if self.penalty and self.bias_groups:
            for _,mask in self.bias_groups:
                bias=float(residual[mask].mean());value+=self.penalty*bias*bias/len(self.bias_groups)
                slope[mask]+=2*self.penalty*bias/(len(self.bias_groups)*int(mask.sum()))
        return value,slope

class BandBiasConstraint:
    """Point-label training bands; coarse intervals never acquire point means."""
    def __init__(self,labels,training,edges,tolerance):
        if not np.isfinite(tolerance) or tolerance<0:raise ValueError('Invalid training band tolerance')
        groups=IntervalObjective(labels,training,band_edges=edges).bias_groups
        if not groups:raise ValueError('Point-label training bands are required')
        self.labels=np.asarray(labels);self.groups=groups;self.tolerance=float(tolerance)

    def __call__(self,prediction,jacobian):
        bias=np.array([(prediction[mask]-self.labels[mask]).mean() for _,mask in self.groups])
        jac=np.array([jacobian[mask].mean(axis=0) for _,mask in self.groups])
        return np.r_[self.tolerance-bias,self.tolerance+bias],np.r_[-jac,jac]

    def describe(self,prediction):
        return dict(tolerance=self.tolerance,policy='point-labels-only-training-songs',
            bands=[dict(lower=edge,n=int(mask.sum()),bias=float((prediction[mask]-self.labels[mask]).mean())) for edge,mask in self.groups])

def constrained_stationarity(point,gradient,bounds,values,jacobian):
    """KKT residual with nonnegative multipliers for active inequalities."""
    free=np.array([lo!=hi for lo,hi in bounds]);columns=[row[free] for value,row in zip(values,jacobian) if value<=1e-6]
    indices=np.flatnonzero(free)
    for position,index in enumerate(indices):
        lo,hi=bounds[index];unit=np.zeros(len(indices));unit[position]=1
        if point[index]<=lo+1e-7:columns.append(unit)
        if point[index]>=hi-1e-7:columns.append(-unit)
    target=gradient[free]
    if not len(target):return 0.,float(np.maximum(0,-values).max(initial=0))
    if columns:
        matrix=np.asarray(columns).T;multipliers,_=nnls(matrix,target,maxiter=2000)
        residual=target-matrix@multipliers
    else:residual=target
    return float(abs(residual).max(initial=0)),float(np.maximum(0,-values).max(initial=0))

def fit(converter,labels,training,ridge,initial=None,maxiter=500,loss='squared',delta=.2,parameter_bounds=None,
        band_edges=None,band_bias_penalty=0.,band_weight_power=0.,band_bias_tolerance=None):
    guard_resources();check_deadline();started=time.monotonic()
    labels=np.asarray(labels);training=np.asarray(training,dtype=bool)
    low,high=label_bounds(labels);count=int(training.sum())
    if not count:raise ValueError('Empty conversion training set')
    data_objective=IntervalObjective(labels,training,loss,delta,band_edges,band_bias_penalty,band_weight_power)
    calibration=BandBiasConstraint(labels,training,band_edges,band_bias_tolerance) if band_bias_tolerance is not None else None
    chosen=parameter_bounds or dict(axes=(.5,2),compound=(0,.5),riskExponent=(1,4),continuous=(.25,16))
    start=np.asarray(initial if initial is not None else initial_parameters(),dtype=float)
    spline=chosen.get('splineShapes',False)
    shapes=21 if spline else 7 if chosen.get('axisCurvatures') else 1
    if len(start)==14:start=np.r_[start,np.ones(shapes-1)]
    if chosen.get('densityIndependent') and len(start)==20:start=np.r_[start,1.]
    shape_end=13+shapes
    initial=calibration_coordinates(start)
    if spline:initial[13:]=np.log(initial[13:])
    evaluations=0
    cached=None
    def evaluate(x):
        nonlocal cached
        if cached is None or not np.array_equal(cached[0],x):
            pars=decode_coordinates(x)
            if spline:pars[13:]=np.exp(x[13:])
            pred,jac=converter(pars,True);jac=coordinate_jacobian(jac,pars,x)
            if spline:jac[:,13:]*=pars[13:]
            cached=(x.copy(),pars,pred,jac)
        return cached[1:]
    def objective(x):
        nonlocal evaluations
        check_deadline();evaluations+=1
        pars,pred,jac=evaluate(x)
        weight_penalty=pars[:8]-1
        if spline:
            curves=x[13:shape_end].reshape((7,3));mean_curve=curves.mean(axis=0);curve_penalty=curves-mean_curve
            shape_penalty=np.sum(curve_penalty**2)+np.sum(mean_curve**2)
            shape_gradient=(curve_penalty+mean_curve/7).reshape(-1)
        elif chosen.get('multiPresenceSeverity'):
            curves=pars[13:shape_end];indices=np.array([0,1,2,3,4,6]);mean_curve=float(curves[indices].mean());curve_penalty=curves[indices]-mean_curve
            shape_penalty=np.sum(curve_penalty**2)+(mean_curve-1)**2+(curves[5]-1)**2
            shape_gradient=np.zeros(7);shape_gradient[indices]=curve_penalty+(mean_curve-1)/6;shape_gradient[5]=curves[5]-1
        else:
            curves=pars[13:shape_end];mean_curve=float(curves.mean());curve_penalty=curves-mean_curve
            shape_penalty=np.sum(curve_penalty**2)+(mean_curve-1)**2
            shape_gradient=curve_penalty+(mean_curve-1)/len(curves)
        data_value,slope=data_objective(pred)
        density_penalty=(pars[20]-1)**2 if chosen.get('densityIndependent') else 0.
        value=float(data_value+ridge*(np.sum(weight_penalty**2)+shape_penalty+density_penalty)/8)
        gradient=jac.T@slope;gradient[:8]+=2*ridge*weight_penalty/8
        gradient[13:shape_end]+=2*ridge*shape_gradient/8
        if chosen.get('densityIndependent'):gradient[20]+=2*ridge*(pars[20]-1)/8
        return value,gradient
    bounds=[tuple(chosen['axes'])]*8+[tuple(chosen['compound']),tuple(chosen['riskExponent']),
            (np.log(.05),np.log(30)),(.05,20),tuple(np.log(chosen['continuous']))]
    bounds[1]=tuple(chosen.get('endurance',(.5,1)))
    shape_bounds=tuple(chosen.get('mechanismExponent',(.5,2)))
    if spline:shape_bounds=tuple(np.log(shape_bounds))
    bounds.extend([shape_bounds]*shapes)
    overrides=chosen.get('axisExponentBounds',{})
    if overrides:
        axes=('burst','aim','arc','rhythm','coordination','multi','reading')
        if shapes!=7 or any(axis not in axes for axis in overrides):raise ValueError('Per-axis bounds require seven mechanism shapes')
        for axis,limits in overrides.items():
            if len(limits)!=2 or not np.isfinite(limits).all() or limits[0]<=0 or limits[1]<limits[0]:raise ValueError('Invalid per-axis response bounds')
            bounds[13+axes.index(axis)]=tuple(limits)
    if chosen.get('densityIndependent'):bounds.append(tuple(chosen.get('densityExponent',(.25,4))))
    initial=np.clip(initial,[b[0] for b in bounds],[b[1] for b in bounds])
    constraints=[]
    if calibration:
        def constraint(x):
            _,pred,jac=evaluate(x);return calibration(pred,jac)
        constraints=[dict(type='ineq',fun=lambda x:constraint(x)[0],jac=lambda x:constraint(x)[1])]
    def optimize(start,restart=False):
        if calibration:return minimize(objective,start,jac=True,method='SLSQP',bounds=bounds,constraints=constraints,
            options=dict(maxiter=maxiter,ftol=1e-12 if restart else 1e-10))
        return minimize(objective,start,jac=True,method='L-BFGS-B',bounds=bounds,
            options=dict(maxiter=maxiter,ftol=1e-13 if restart else 1e-11,gtol=2e-6,maxls=60 if restart else 40))
    result=optimize(initial)
    def projected_gradient(point,gradient):
        projected=gradient.copy()
        for i,(lo,hi) in enumerate(bounds):
            if lo==hi:
                projected[i]=0
                continue
            if point[i]<=lo+1e-8:projected[i]=min(0,gradient[i])
            if point[i]>=hi-1e-8:projected[i]=max(0,gradient[i])
        return projected
    restarts=[]
    def stationarity(x):
        _,gradient=objective(x)
        if calibration:
            values,jac=constraint(x);return constrained_stationarity(x,gradient,bounds,values,jac)
        return float(abs(projected_gradient(x,gradient)).max()),0.
    for attempt in range(2):
        value,gradient=objective(result.x);residual,violation=stationarity(result.x)
        if residual<=1e-4 and violation<=1e-6:break
        resumed=optimize(result.x,True)
        restarts.append(dict(reason='Stationarity or training-band feasibility remained unsatisfied',previousProjectedGradient=residual,previousConstraintViolation=violation,iterations=int(resumed.nit)))
        if resumed.fun>value+1e-12 and (not calibration or stationarity(resumed.x)[1]>=violation-1e-8):break
        resumed.nit+=result.nit;result=resumed
    value,gradient=objective(result.x)
    residual,violation=stationarity(result.x)
    if not np.isfinite(value):raise RuntimeError('Nonfinite risk fit')
    pars=decode_coordinates(result.x)
    if spline:pars[13:]=np.exp(result.x[13:])
    return dict(parameters=pars.tolist(),ridge=float(ridge),loss=loss,huberDelta=delta,trainingBalance=data_objective.description,objective=value,
                freeParameterCount=int(sum(lo!=hi for lo,hi in bounds)),storedParameterCount=len(bounds),fixedParameterIndices=[i for i,(lo,hi) in enumerate(bounds) if lo==hi],
                success=(bool(result.success) or calibration is not None) and residual<=1e-4 and violation<=1e-6,optimizerSuccess=bool(result.success),termination=str(result.message),iterations=int(result.nit),numericalRestarts=restarts,
                trainingBandCalibration=calibration.describe(evaluate(result.x)[1]) if calibration else None,
                stationarityKind='inequality-kkt' if calibration else 'projected-gradient',constraintViolation=violation,
                evaluations=evaluations,projectedGradient=residual,elapsedSeconds=time.monotonic()-started)

def ranking(labels,predictions):
    labels=np.asarray(labels);predictions=np.asarray(predictions);valid=labels>=8
    def group(mask):
        a=labels[mask];b=predictions[mask]
        return dict(n=len(a),mae=float(abs(a-b).mean()) if len(a) else None,
                    rmse=float(np.sqrt(np.mean((a-b)**2))) if len(a) else None,
                    spearman=float(spearmanr(a,b).statistic) if len(a)>1 else None)
    result=group(np.ones(len(labels),dtype=bool));result['reference8Plus']=group(valid)
    result['recordedPointMAE']=result['mae'];result['recordedPointRMSE']=result['rmse']
    interval=metrics(labels,predictions);result['mae']=interval['intervalMAE'];result['rmse']=interval['intervalRMSE']
    bands=[]
    for lo in range(7,13):
        use=(labels>=lo)&(labels<lo+1)
        if use.any():bands.append(dict(band=lo,n=int(use.sum()),actual=float(labels[use].mean()),predicted=float(predictions[use].mean())))
    result['bands']=bands
    return result

def cross_validate(converter,charts,ridges,outer,inner,progress=None,nested=True,fit_options=None,fixed_ridges=None,fit_jobs=1,selection_progress=None,fold_initials=None,completed_folds=None):
    labels=np.asarray([c['official'] for c in charts]);outer=np.asarray(outer);inner=np.asarray(inner)
    predictions=np.full(len(charts),np.nan);folds=[];selected=[]
    retained={row['fold']:row for row in (completed_folds or [])}
    if retained and nested:raise ValueError('Checkpoint reuse requires fixed development regularization')
    def previous(fold):
        row=retained.get(int(fold))
        if row is None:return None
        expected=float(fixed_ridges[int(fold)]) if fixed_ridges is not None else ridges[0]
        if row['fit']['ridge']!=expected or not row['fit']['success'] or row['fit']['projectedGradient']>1e-4:raise ValueError('Checkpoint fit is not reusable')
        testing=outer==fold;values=converter(row['fit']['parameters'])
        actual=metrics(labels[testing],values[testing])
        if abs(actual['intervalMAE']-row['metrics']['intervalMAE'])>1e-10:raise ValueError('Checkpoint predictions differ')
        return testing,values,row,expected
    def outer_options(fold):
        options=dict(fit_options or {})
        if fold_initials is not None:options['initial']=fold_initials[int(fold)]
        return options
    if not nested and fit_jobs>1:
        def outer_fit(fold):
            cached_fold=previous(fold)
            if cached_fold is not None:return cached_fold
            training=outer!=fold;testing=~training
            chosen=float(fixed_ridges[int(fold)]) if fixed_ridges is not None else ridges[0]
            fitted=fit(converter,labels,training,chosen,**outer_options(fold))
            estimates=converter(fitted['parameters'])
            row=dict(fold=int(fold),train=int(training.sum()),test=int(testing.sum()),selection=[],fit=fitted,
                metrics=metrics(labels[testing],estimates[testing]))
            return testing,estimates,row,chosen
        with ThreadPoolExecutor(max_workers=fit_jobs) as pool:
            for testing,estimates,row,chosen in pool.map(outer_fit,sorted(set(outer))):
                predictions[testing]=estimates[testing];folds.append(row);selected.append(chosen)
                if progress:progress(row)
        return dict(predictions=predictions.tolist(),folds=folds,metrics=metrics(labels,predictions),ranking=ranking(labels,predictions),selectedRidges=selected)
    for fold in sorted(set(outer)):
        check_deadline();training=outer!=fold;testing=~training;scores=[]
        cached_fold=previous(fold)
        if cached_fold is not None:
            testing,values,row,chosen=cached_fold;predictions[testing]=values[testing];folds.append(row);selected.append(chosen)
            if progress:progress(row)
            continue
        if fixed_ridges is not None:chosen=float(fixed_ridges[int(fold)])
        elif nested:
            jobs=[(ridge,part) for ridge in ridges for part in sorted(set(inner[training]))]
            def inner_fit(job):
                ridge,part=job;mask=training&(inner!=part)
                fitted=fit(converter,labels,mask,ridge,**(fit_options or {}))
                return ridge,part,fitted,converter(fitted['parameters'])
            if fit_jobs>1:
                # RiskForward reads frozen input buffers and writes call-local
                # outputs. ctypes releases the GIL; numerical inputs stay shared.
                with ThreadPoolExecutor(max_workers=fit_jobs) as pool:
                    completed=[]
                    for future in as_completed([pool.submit(inner_fit,job) for job in jobs]):
                        row=future.result();completed.append(row)
                        if selection_progress:selection_progress(int(fold),row[0],int(row[1]),row[2])
            else:
                completed=[]
                for job in jobs:
                    row=inner_fit(job);completed.append(row)
                    if selection_progress:selection_progress(int(fold),row[0],int(row[1]),row[2])
            completed.sort(key=lambda row:(ridges.index(row[0]),row[1]))
            for ridge in ridges:
                estimates=np.full(len(charts),np.nan);fits=[]
                for candidate,part,fitted,all_predictions in completed:
                    if candidate!=ridge:continue
                    validation=training&(inner==part);estimates[validation]=all_predictions[validation];fits.append(fitted)
                score=metrics(labels[training],estimates[training])['intervalMAE']
                scores.append(dict(ridge=ridge,intervalMAE=score,fits=fits,eligible=all(f['success'] and f['projectedGradient']<=1e-4 for f in fits)))
            # Prefer greater shrinkage when inner errors are indistinguishable.
            eligible=[row for row in scores if row['eligible']]
            if not eligible:raise RuntimeError(f'No numerically verified inner regularization candidate in outer fold {fold}')
            chosen=min(eligible,key=lambda v:(round(v['intervalMAE'],6),-v['ridge']))['ridge']
        else:chosen=ridges[0]
        fitted=fit(converter,labels,training,chosen,**outer_options(fold));predictions[testing]=converter(fitted['parameters'])[testing]
        row=dict(fold=int(fold),train=int(training.sum()),test=int(testing.sum()),selection=scores,fit=fitted,
                 metrics=metrics(labels[testing],predictions[testing]))
        folds.append(row);selected.append(chosen)
        if progress:progress(row)
    return dict(predictions=predictions.tolist(),folds=folds,metrics=metrics(labels,predictions),ranking=ranking(labels,predictions),selectedRidges=selected)
