"""Independently recompute final training constraints/KKT for every P6 fit.

Refresh only endpoint diagnostic metadata inherited from a P5 warm start;
never change any coefficient, scale, knot, prediction or baseline artifact.
"""
from common import *
from model import design,forward,objective_state
from run import transformed,features_for
from scipy.optimize import nnls

def main():
    process('fit-audit');rows,_=setup();features=s.read(P5/'features.json');variants=s.read(OUT/'physical-features.json');ids=[q['id'] for q in rows];records=[];changed=0
    paths=sorted((OUT/'cv').glob('*/*.json'))+sorted((OUT/'inner').glob('*.json'))
    for i,path in enumerate(paths):
        if i%100==0:guard();print('INDEPENDENT KKT',i,'/',len(paths),flush=True)
        rec=s.read(path);b=rec['model'];spec=b.get('p6Specification',dict(p=1.,alpha=1.))
        trainset=set(rec['trainIds']);train=np.array([cid in trainset for cid in ids]);values=features_for(features,spec,variants)
        ff,_,state=transformed(values,ids,train);assert state==rec['state']
        xx=[q for q,t in zip(ff,train) if t];rr=[q for q,t in zip(rows,train) if t];beta=np.array(b['parameters'])
        loss,con,cjac=objective_state(xx,rr,b,spec);slack=np.r_[beta[1:],con(beta)];jac=np.r_[np.eye(len(beta))[1:],cjac(beta)];active=slack<=1e-6;value,grad=loss(beta)
        dual,_=nnls(jac[active].T,grad,maxiter=10000) if active.any() else (np.empty(0),0)
        stationarity=float(np.max(abs(grad-(jac[active].T@dual if active.any() else 0))))
        primal=float(max(0.,-slack.min()));comp=float(np.max(abs(dual*slack[active]))) if active.any() else 0.
        assert stationarity<3e-5 and primal<1e-7 and comp<1e-6,(str(path),stationarity,primal,comp)
        z,g,m=design(xx,b);pp=forward(z,beta,g,m,spec)[0];target=np.array([q['community'] if q['community'] is not None else q['official'] for q in rr]);means=[];dirty=False
        for band in b['endpointConstraints']:
            mask=np.array([(q['community'] is None and q['official']<8) if band['label']=='official-7' else
                (q['community'] is None and 8<=q['official']<9) if band['label']=='official-8' else
                (q['community'] is not None and q['community']>=11) for q in rr])
            mean=float(pp[mask].mean());bias=float((pp-target)[mask].mean())
            assert band['lowerPredictionBound']-1e-7<=mean<=band['upperPredictionBound']+1e-7
            if abs(band['trainingMeanPrediction']-mean)>1e-12 or abs(band['trainingBias']-bias)>1e-12:dirty=True
            band.update(trainingMeanPrediction=mean,trainingBias=bias)
            means.append(dict(label=band['label'],mean=mean,bias=bias,lower=band['lowerPredictionBound'],upper=band['upperPredictionBound']))
        if dirty:s.write(path,rec);changed+=1
        records.append(dict(file=str(path.relative_to(OUT)),objective=value,stationarity=stationarity,primalViolation=primal,complementarity=comp,endpointMeans=means))
    write('independent-fit-audit.json',dict(passed=True,fits=len(records),endpointMetadataRefreshed=changed,scope='Only P6 fit diagnostics refreshed; no coefficients/predictions/baseline modified',records=records))
    print('INDEPENDENT FIT AUDIT PASS',len(records),'metadata refreshed',changed,flush=True)

if __name__=='__main__':main()
