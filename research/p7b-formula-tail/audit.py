"""Independent finite-difference optimality and exact frozen-family/OOF audits."""
from engine import *
from scipy.optimize._numdiff import approx_derivative

def main():
 rows,_=setup();ids=[q['id'] for q in rows];records=[];maxpred=0.;maxgrad=0.;passed=True
 paths=sorted((OUT/'cv').glob('*/*.json'))
 for i,path in enumerate(paths):
  if i%24==0:guard();print('AUDIT',i,len(paths),flush=True)
  q=s.read(path);seed,fold=map(int,path.stem.split('-'));spec=q['spec'];train,old,b,med,state=load_fold(rows,seed,fold,spec)
  assert q['trainIds']==[cid for cid,t in zip(ids,train) if t] and q['testIds']==[cid for cid,t in zip(ids,train) if not t]
  assert not ({x['group'] for x,t in zip(rows,train) if t}&{x['group'] for x,t in zip(rows,train) if not t})
  assert med==q['median'] and state==q['state']
  loss,con,cj,lds=objective(rows,train,old,b,spec);assert lds==q['lds'];p=np.array(q['parameters']);pred,jac,c,extra=forward(p,b,spec)
  difference=float(np.max(abs(pred[~train]-q['predictions'])));maxpred=max(maxpred,difference);assert difference<1e-9
  assert np.max(abs(pred-(p[0]+c.sum(1)+extra)))<1e-8
  # Numerical objective and constraint derivatives independent of analytic Jacobians.
  ng=approx_derivative(lambda v:np.array([loss(v)[0]]),p,method='3-point').ravel();nc=approx_derivative(con,p,method='3-point');ag=loss(p)[1];cg=cj(p)
  gd=float(max(np.max(abs(ng-ag)),np.max(abs(nc-cg))));maxgrad=max(maxgrad,gd)
  cert=certificate(p,b,lambda v:(loss(v)[0],ng),con,lambda v:nc)
  okay=gd<1e-4 and cert['stationarity']<4e-5 and cert['primalViolation']<1e-7;passed=passed and okay
  free=(p>b['lo']+1e-7)&(p<b['hi']-1e-7);from scipy.linalg import null_space;active=con(p)<1e-7;null=null_space(cj(p)[active][:,free]) if active.any() else np.eye(int(free.sum()));dof=int(np.linalg.matrix_rank(jac[train][:,free]@null,tol=1e-7)) if null.shape[1] else 0
  records.append(dict(effectiveDegreesOfFreedom=dof,candidate=path.parent.name,fold=path.stem,passed=bool(okay),gradientDifference=gd,**cert,objectiveSpread=q['objectiveSpread'],multistartTrials=len(q['trials'])))
 # Mathematical invariance controls on synthetic inputs, no labels.
 for fam in ('box','power','shared'):
  spec=dict(family=fam);k=14;ns=2 if fam=='shared' else k;shapeidx=np.arange(k)%2 if ns==2 else np.arange(k);b=dict(u=np.zeros((2,k)),nshape=ns,shapeidx=shapeidx,groups=[0]*k)
  for beta in ([.25,1.,1.6] if fam!='box' else [-.2,0.,1.,1.8]):
   p=np.r_[0.,np.ones(k),np.full(ns,beta)];assert np.max(abs(forward(p,b,spec)[0]))<1e-10
   b['u']=np.ones((2,k));v=forward(p,b,spec)[0];b['u']=2*np.ones((2,k));assert np.all(forward(p,b,spec)[0]>=v);b['u']=np.zeros((2,k))
 write(OUT/'audit.json',dict(passed=bool(passed),folds=len(paths),maxPredictionDifference=maxpred,maxNumericalGradientDifference=maxgrad,checks=['exact frozen IDs','family disjointness','train-only preprocessing recomputation','LDS train-only KDE recomputation','OOF prediction replay','contribution accounting','independent finite-difference KKT','origin and monotonicity controls'],records=records));print('AUDIT DONE',passed,flush=True)
if __name__=='__main__':main()
