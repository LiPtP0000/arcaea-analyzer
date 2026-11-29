"""One common 3,000-draw paired connected-family bootstrap for all contrasts.

This module does not read any input until main() is explicitly invoked in
Phase 3. The resampling unit is the original family, including all its charts.
"""
from common import *

def bootstrap(rows,variants,contrasts,draws=3000,seed=931):
    assert draws==3000
    families=sorted({r['group'] for r in rows});index={g:i for i,g in enumerate(families)};gi=np.array([index[r['group']] for r in rows]);n=len(families)
    rng=np.random.default_rng(seed);multiplicity=np.empty((draws,n),int)
    for j in range(draws):multiplicity[j]=np.bincount(rng.integers(0,n,n),minlength=n)
    y=np.array([r['community'] if r['community'] is not None else r['official'] for r in rows]);cm=np.array([r['community'] is not None for r in rows])
    cohorts={'all':np.ones(len(rows),bool),'community':cm,'officialOnly':~cm,'<9':y<9,'≥11':y>=11};estimates={};point={}
    for name,prediction in variants.items():
        e=np.array(prediction)-y;estimates[name]={};point[name]={}
        for cohort,mask in cohorts.items():
            count=np.bincount(gi,weights=mask.astype(float),minlength=n);denominator=multiplicity@count
            mass=np.array([np.bincount(gi,weights=mask*v,minlength=n) for v in (abs(e),e*e,e)]).T
            sums=multiplicity@mass;valid=denominator>0;values=sums[valid]/denominator[valid,None];values[:,1]=np.sqrt(values[:,1])
            estimates[name][cohort]=(valid,values)
            a=e[mask];point[name][cohort]=[float(abs(a).mean()),float(np.sqrt((a*a).mean())),float(a.mean())]
    results={}
    for candidate,reference in contrasts:
        key=candidate+' - '+reference;results[key]={}
        for cohort,mask in cohorts.items():
            va,aa=estimates[candidate][cohort];vb,bb=estimates[reference][cohort];assert np.array_equal(va,vb)
            delta=aa-bb;results[key][cohort]=dict(n=int(mask.sum()),families=int(np.count_nonzero(np.bincount(gi[mask],minlength=n))),metrics={metric:dict(delta=point[candidate][cohort][j]-point[reference][cohort][j],ci95=np.quantile(delta[:,j],[.025,.975]).tolist(),validDraws=int(va.sum())) for j,metric in enumerate(('mae','rmse','bias'))})
    absolute={name:{cohort:{metric:dict(estimate=point[name][cohort][j],ci95=np.quantile(values[:,j],[.025,.975]).tolist()) for j,metric in enumerate(('mae','rmse','bias'))} for cohort,(_,values) in cohorts_data.items()} for name,cohorts_data in estimates.items()}
    return dict(draws=draws,seed=seed,unit='paired connected song/version family; global family draws shared by all variants/cohorts',OOF='Average of 3 held-family predictions for each development chart',method='Percentile 95% CI; conditional on chosen candidates; no correction for model search; not independent blind confirmation',familyCount=n,contrasts=results,absolute=absolute)
