"""P7B isolated serial experiments. Read-only imports of frozen P6 dependencies."""
import os
for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'): os.environ[k]='1'
import sys,json,copy,time,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'research/p6-systematic'))
from common import setup,s,ind,r,f,guard,GROUPS,RADAR
import model as p6
import numpy as np
from scipy.optimize import minimize,Bounds,nnls
OUT=ROOT/'runs/p7b-formula-tail'; OLD=ROOT/'runs/p6-systematic'
KEYS=['input_rate','occupation_two','burst_same_finger','endurance','aim_pure','tech_side','tech_crowd','tech_event','bonus_instant','visual_scroll','visual_occlusion','arc_fixed','coord_async_switch','rhythm_entropy']
REF=np.array([8.,2.,.5,.5,8.,.5,.5,.5,1.,1.,.5,1.,.5,.5])
UNITS=['actions/s','fingers','same-finger burst load','sustained duty load','normalized playfield/s','squared overreach','contact proximity','action geometry','extra-finger downs/.5s','scroll reading load','occluded fraction','tracking complexity','phase deviation','normalized entropy']
SPECS={'F1':dict(family='box'),'F2a':dict(family='power'),'F2b':dict(family='shared'),'F3-B2':dict(family='pwl',tail=True),'F3-F1':dict(family='box',tail=True),'M1a':dict(family='pwl',multi='power'),'M1b':dict(family='pwl',multi='both')}
for base,fam in [('B2','pwl'),('F1','box'),('F2b','shared')]:
 for h in (.35,.5):
  for label,eta,cap in [('mild',.25,3.),('mod',.4,4.)]: SPECS[f'T1-{base}-{label}-h{h:.2f}']=dict(family=fam,lds=[h,eta,cap])
 for q in (1.5,2.,2.25): SPECS[f'T2a-{base}-q{q}']=dict(family=fam,q=q)
 SPECS[f'T2b-{base}']=dict(family=fam,capped=True)
def write(path,v):
 path.parent.mkdir(parents=True,exist_ok=True);tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(v,ensure_ascii=False,allow_nan=False));tmp.replace(path)
def features(rows):
 ff=s.read(ROOT/'runs/p5-pruned-candidate/features.json');v=s.read(OLD/'physical-features.json')['B2-rate']
 for cid in ff: ff[cid].update(v[cid])
 return ff
def extract(rows):
 for i,row in enumerate(rows):
  path=OUT/'physical'/(row['id'].replace(':','--')+'.json')
  if path.exists():continue
  guard();plan,source=s.plan_source(row['id']);d=f.canonical(plan,{o['id']:o['kind'] for o in source['objects']})
  # Union per-finger intervals, then integrate exact concurrency over event boundaries.
  events={}
  for finger in sorted({c['finger'] for c in d['contacts']}):
   intervals=sorted((c['start'],max(c['end'],c['start']+2000)) for c in d['contacts'] if c['finger']==finger)
   merged=[]
   for a,b in intervals:
    if merged and a<=merged[-1][1]:merged[-1][1]=max(merged[-1][1],b)
    else:merged.append([a,b])
   for a,b in merged:events[a]=events.get(a,0)+1;events[b]=events.get(b,0)-1
  tt=sorted(events);ats=np.array([t for _,t in d['actions']]);count=0;mass=[];dt=[];exposure=0.;maximum=0
  for a,b in zip(tt,tt[1:]):
   count+=events[a];maximum=max(maximum,count);ex=max(0,count-2);mid=(a+b)/2
   rate=(np.searchsorted(ats,mid+250000,'right')-np.searchsorted(ats,mid-250000,'right'))/.5
   mass.append(ex*rate);dt.append((b-a)/1e6);exposure+=ex*(b-a)/1e6
  # upper time tail, minimum 1 second, includes zero time; deterministic per chart.
  order=np.argsort(mass)[::-1];remaining=max(1.,sum(dt)*.01);total=remaining;pooled=0.
  for j in order:
   take=min(remaining,dt[j]);pooled+=take*mass[j];remaining-=take
   if remaining<=1e-12:break
  write(path,dict(id=row['id'],power=pooled/total,maxFingers=int(maximum),excessFingerSeconds=exposure,instant=ff_global[row['id']]['bonus_event'] if maximum>2 else 0.))
  if i%25==0:print('EXTRACT',i,flush=True)
def load_fold(rows,seed,fold,spec):
 ids=[q['id'] for q in rows];train=s.folds(rows,seed)!=fold;rec=s.read(OLD/'cv/B2-rate'/f'{seed}-{fold}.json');assert rec['trainIds']==[x for x,t in zip(ids,train) if t]
 values=features(rows);ff,mapping,state=p6.inputs(values,ids,train);b=rec['model'];raw=np.array([[values[cid].get(k,np.nan) if k!='bonus_instant' else values[cid]['bonus_event'] for k in KEYS] for cid in ids])
 # Missingness fallback is trained only, independent of test values.
 med=np.nanmedian(raw[train],axis=0);raw=np.where(np.isfinite(raw),raw,med)
 if spec['family']=='pwl':
  z,gg,mm=p6.design(ff,b);arc=np.zeros(z.shape[1]);arc[1+KEYS.index('arc_fixed')]=.2;arc[1+len(KEYS)+KEYS.index('arc_fixed')]=1;groups=gg[1:].tolist();start=np.array(b['parameters']);lower=np.r_[-np.inf,np.zeros(len(start)-1)];upper=np.full(len(start),np.inf)
  if spec.get('multi'):
   # Remove both existing gated instant spline columns; all new loads have exact physical activation.
   k=len(KEYS);keep=[i for i in range(z.shape[1]) if i not in (9,9+k)];z=z[:,keep];arc=arc[keep];groups=[gg[i] for i in keep[1:]];start=start[keep]
   phy=[s.read(OUT/'physical'/(cid.replace(':','--')+'.json')) for cid in ids]
   loads=[np.array([p['power']/8 for p in phy])]
   if spec['multi']=='both':loads.append(np.array([p['instant'] for p in phy]))
   for load in loads:z=np.c_[z,np.log1p(load)];groups.append(1);start=np.r_[start,0.];arc=np.r_[arc,0.]
   lower=np.r_[-np.inf,np.zeros(len(start)-1)];upper=np.full(len(start),np.inf)
  basis=dict(z=z,groups=groups,start=start,lo=lower,hi=upper,nshape=0,arc=arc)
 else:
  k=len(KEYS);nshape=2 if spec['family']=='shared' else k
  shapeidx=np.array([0 if k in ('input_rate','occupation_two','burst_same_finger','endurance','aim_pure') else 1 for k in KEYS]) if nshape==2 else np.arange(k)
  basis=dict(u=raw/REF,groups=[GROUPS.index(mapping[k]) for k in KEYS],start=np.r_[3.,np.full(k,.4),np.full(nshape,.5)],lo=np.r_[-np.inf,np.zeros(k),np.full(nshape,.25 if spec['family'] in ('power','shared') else -.2)],hi=np.r_[np.full(k+1,np.inf),np.full(nshape,1.6 if spec['family'] in ('power','shared') else 1.8)],nshape=nshape,shapeidx=shapeidx)
 if spec.get('tail'):
  basis['start']=np.r_[basis['start'],0.];basis['lo']=np.r_[basis['lo'],0.];basis['hi']=np.r_[basis['hi'],1.]
 return train,rec,basis,med.tolist(),state

def forward(p,b,spec):
 nshape=b['nshape'];tail=spec.get('tail',False);base=p[:-1] if tail else p
 if not nshape:
  z=b['z'];pred=z@base;jac=z;contrib=(z[:,1:]*base[1:])@np.eye(10)[b['groups']]
 else:
  u=b['u'];k=u.shape[1];w=base[1:k+1];beta=base[k+1:][b['shapeidx']]
  if spec['family']=='box':
   log=np.log1p(u);v=log*beta;small=abs(beta)<1e-4;safe=np.where(small,1.,beta)
   psi=np.where(small,log+beta*log**2/2+beta**2*log**3/6,np.expm1(v)/safe)
   dp=np.where(small,log**2/2+beta*log**3/3,(np.exp(v)*(v-1)+1)/safe**2)
  else:
   log=np.log(u+1e-4);v=np.exp(log*beta);eps=1e-4**beta;psi=v-eps;dp=v*log-eps*np.log(1e-4)
  sj=np.zeros((len(u),nshape))
  for j,g in enumerate(b['shapeidx']):sj[:,g]+=w[j]*dp[:,j]
  pred=base[0]+psi@w;jac=np.c_[np.ones(len(u)),psi,sj];contrib=(psi*w)@np.eye(10)[b['groups']]
 if tail:
  t=pred-10.5;sp=np.logaddexp(0,t);sig=1/(1+np.exp(-t));jac=np.c_[jac*(1+2*p[-1]*sp*sig)[:,None],sp**2];extra=p[-1]*sp**2;pred=pred+extra
  # Calibration is explicitly external, never assigned to the radar.
 else:extra=np.zeros(len(pred))
 return pred,jac,contrib,extra

def objective(rows,train,rec,b,spec):
 ix=np.flatnonzero(train);rr=[rows[i] for i in ix];weights=np.array([1. if q['community'] is not None else .05 for q in rr]);cm=np.array([q['community'] is not None for q in rr])
 lds=None
 if spec.get('lds'):
  h,eta,cap=spec['lds'];y=np.array([q['community'] for q in rr if q['community'] is not None]);density=np.exp(-.5*((y[:,None]-y)/h)**2).mean(1)/(h*np.sqrt(2*np.pi));lw=np.minimum((np.median(density)/density)**eta,cap);lw=lw/lw.mean();weights=np.where(cm,np.r_[np.zeros(len(rr))],weights) if False else weights
  weights[cm]=lw;lds=dict(labels=y.tolist(),density=density.tolist(),weights=lw.tolist())
 weights/=weights.sum();ridge=np.full(len(b['start']),.1/len(rr));ridge[0]=0
 if b['nshape']:ridge[-b['nshape']-int(spec.get('tail',False)):len(ridge)-int(spec.get('tail',False)) if spec.get('tail') else len(ridge)]=1e-5
 if spec.get('tail'):ridge[-1]=1e-5
 bands=rec['model']['endpointConstraints'];masks=[]
 for band in bands:
  masks.append(np.array([(q['community'] is None and q['official']<8) if band['label']=='official-7' else (q['community'] is None and 8<=q['official']<9) if band['label']=='official-8' else (q['community'] is not None and q['community']>=11) for q in rr]))
 lower=np.array([q['lowerPredictionBound'] for q in bands]);upper=np.array([q['upperPredictionBound'] for q in bands]);cache={}
 def state(p):
  if 'p' not in cache or not np.array_equal(p,cache['p']):
   pred,jac,_,_=forward(p,b,spec);cache.update(p=p.copy(),pred=pred[ix],jac=jac[ix])
  return cache['pred'],cache['jac']
 def loss(p):
  pred,jac=state(p);err=ind.target_residual(pred,rr,True);a=abs(err)
  if spec.get('capped'):
   # continuous bounded derivative: quadratic to .25, slope multiplier 1.5 until .85, flat gradient beyond .9.
   t=np.maximum(a-.25,0);v=a*a+.5*t*t-.5*np.maximum(a-.85,0)**2;g=2*a+t-np.maximum(a-.85,0)
   at=.9;v_at=at*at+.5*(at-.25)**2-.5*(at-.85)**2;g_at=2*at+.6
   v=np.where(a>.9,v_at+g_at*(a-.9),v);g=np.where(a>.9,g_at,g)*np.sign(err)
  elif 'q' in spec:
   q=spec['q'];delta=.05;factor=1/(q*.3**(q-2)/2);v=((err**2+delta**2)**(q/2)-delta**q)*factor;g=q*err*(err**2+delta**2)**(q/2-1)*factor
  else:v=err**2;g=2*err
  val=weights@v+ridge@(p*p);grad=jac.T@(weights*g)+2*ridge*p
  if not b['nshape']:
   # identical P6 arc upper-slope penalty for unchanged PWL columns.
   t=b['arc'];t=np.r_[t,0.] if spec.get('tail') else t;val+=.02*(t@p)**2;grad+=.04*(t@p)*t
  return float(val),grad
 def con(p):
  pred,jac=state(p);means=np.array([pred[m].mean() for m in masks]);return np.r_[means-lower,upper-means]
 def cj(p):
  pred,jac=state(p);j=np.array([jac[m].mean(0) for m in masks]);return np.r_[j,-j]
 return loss,con,cj,lds

def certificate(p,b,loss,con,cj):
 finite=np.isfinite(b['lo']);high=np.isfinite(b['hi']);eye=np.eye(len(p));slack=np.r_[p[finite]-b['lo'][finite],b['hi'][high]-p[high],con(p)];j=np.r_[eye[finite],-eye[high],cj(p)];active=slack<1e-6;g=loss(p)[1];dual=nnls(j[active].T,g,maxiter=10000)[0] if active.any() else np.array([])
 return dict(stationarity=float(np.max(abs(g-(j[active].T@dual if active.any() else 0)))),primalViolation=float(max(0.,-slack.min())),complementarity=float(max(abs(dual*slack[active]),default=0.)))
def worker(name,seed,fold,spec):
 rows,_=setup();train,rec,b,median,state=load_fold(rows,seed,fold,spec);loss,con,cj,lds=objective(rows,train,rec,b,spec);trials=[];solutions=[]
 for factor in (1.,.7,1.3) if b['nshape'] else (1.,):
  start=b['start'].copy();start[1:1+(len(KEYS) if b['nshape'] else 0)]*=factor
  res=minimize(loss,start,jac=True,method='SLSQP',bounds=Bounds(b['lo'],b['hi']),constraints=[dict(type='ineq',fun=con,jac=cj)],options=dict(ftol=1e-11,maxiter=1600));cert=certificate(res.x,b,loss,con,cj);trials.append(dict(success=bool(res.success),message=res.message,objective=float(res.fun),iterations=int(res.nit),**cert))
  if cert['stationarity']<3e-5 and cert['primalViolation']<1e-7 and cert['complementarity']<1e-6:solutions.append((res.fun,res.x))
 if not solutions:raise RuntimeError(str(trials))
 _,p=min(solutions,key=lambda q:q[0]);pred,jac,contr,extra=forward(p,b,spec);test=~train
 write(OUT/'cv'/name/f'{seed}-{fold}.json',dict(spec=spec,trainIds=rec['trainIds'],testIds=rec['testIds'],parameters=p.tolist(),median=median,state=state,lds=lds,trials=trials,objectiveSpread=float(np.ptp([q[0] for q in solutions])),predictions=pred[test].tolist(),contributions=contr[test].tolist(),extra=extra[test].tolist(),intercept=float(p[0]),support=r.support(contr[train]),effectiveParameters=int(1+np.sum(p[1:]>1e-7)),nominalParameters=len(p)))
def evaluate(name,spec):
 rows,_=setup()
 for seed in range(3):
  for fold in range(8):
   dest=OUT/'cv'/name/f'{seed}-{fold}.json'
   if dest.exists():continue
   guard();dest.parent.mkdir(parents=True,exist_ok=True)
   with dest.with_suffix('.log').open('w') as log:
    proc=subprocess.run([sys.executable,'-s','-B','-X','faulthandler',str(Path(__file__).resolve()),'worker',name,str(seed),str(fold),json.dumps(spec)],stdout=log,stderr=subprocess.STDOUT)
   if proc.returncode:raise RuntimeError(f'worker {name} {seed}-{fold} exit {proc.returncode}; no retry')
   print('FOLD',name,seed,fold,flush=True)
 pred=np.zeros((3,len(rows)));contr=np.zeros((len(rows),10));extra=np.zeros(len(rows));inter=np.zeros(len(rows));records=[]
 for seed in range(3):
  for fold in range(8):
   q=s.read(OUT/'cv'/name/f'{seed}-{fold}.json');test=s.folds(rows,seed)==fold;pred[seed,test]=q['predictions'];contr[test]+=np.array(q['contributions'])/3;extra[test]+=np.array(q['extra'])/3;inter[test]+=q['intercept']/3;records.append(q)
 assert np.max(abs(pred.mean(0)-contr.sum(1)-extra-inter))<1e-8
 result=dict(ids=[q['id'] for q in rows],pred=pred.mean(0).tolist(),perSeedPredictions=pred.tolist(),contributions=contr.tolist(),extra=extra.tolist(),intercepts=inter.tolist(),foldSupport=[q['support'] for q in records],spec=spec,nominalParameters=records[0]['nominalParameters'],effectiveParameters=float(np.mean([q['effectiveParameters'] for q in records])))
 write(OUT/(name+'.json'),result);print('RESULT',name,s.metrics(rows,pred.mean(0)),flush=True)
if __name__=='__main__':
 action=sys.argv[1];OUT.mkdir(exist_ok=True)
 if action=='worker':worker(sys.argv[2],int(sys.argv[3]),int(sys.argv[4]),json.loads(sys.argv[5]))
 else:
  write(OUT/'process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),started=time.time(),command=sys.argv));rows,_=setup()
  if action=='extract':
   ff_global=features(rows);extract(rows)
  elif action=='run':
   write(OUT/'protocol.json',dict(ids=[q['id'] for q in rows],specs=SPECS,referenceConstants=dict(zip(KEYS,REF.tolist())),units=dict(zip(KEYS,UNITS)),threads=1,concurrency=1,bootstrap=3000,seeds=3,folds=8,selection='Exploratory frozen development; no multiplicity correction; strict admission before combinations',maximumNewBytes=209715200))
   for name in sys.argv[2:] or SPECS:
    if not (OUT/(name+'.json')).exists():evaluate(name,SPECS[name])
