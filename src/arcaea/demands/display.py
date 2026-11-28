"""Label-free display census and fixed, exploratory song-group diagnostics."""
from __future__ import annotations
import math
import numpy as np

FAMILIES=('scenecontrol','camera','timinggroup','timing','noinput','unmodeled')
FEATURES=tuple(f'{family}.{stat}' for family in FAMILIES for stat in ('count','perSecond','subtypes','secondCoverage'))
TREE=dict(max_iter=200,learning_rate=.03,max_leaf_nodes=7,l2_regularization=1.,early_stopping=False,random_state=17)

def census(parsed):
    events=parsed['events']; groups=parsed.get('groups',[])
    times=[float(e['time']) for e in events if 'time' in e]
    start=min([0.]+times); end=max([start+1.]+[float(e.get('end',e['time'])) for e in events if 'time' in e])
    seconds=max(.001,(end-start)/1000); bins=max(1,math.ceil(seconds))
    rows={f:[] for f in FAMILIES}; positions=[]; unresolved=0
    def add(f,e,index,subtype):
        nonlocal unresolved
        time=e.get('time')
        if time is None:
            # Native unknown statements retain their original arguments, but no
            # guaranteed time semantics. Never invent an onset from those args.
            unresolved+=1
        rows[f].append((time,str(subtype)))
        positions.append(dict(family=f,eventIndex=index,group=e.get('group'),timeMs=time,subtype=str(subtype)))
    for i,e in enumerate(events):
        kind=e['kind']
        if kind=='scenecontrol':add(kind,e,i,e.get('command','unknown'))
        elif kind=='camera':
            args=e.get('args',[]);add(kind,e,i,args[6] if len(args)>6 else 'unknown')
        elif kind=='timing':add(kind,e,i,format(float(e['bpm']),'.12g'))
        elif kind=='unmodeled':add(kind,e,i,e.get('name','unknown'))
        if e.get('noinput'):add('noinput',e,i,kind+':'+str(e.get('command','')))
    for g in groups:
        if g['id']==0:continue
        indices=[i for i,e in enumerate(events) if e.get('group')==g['id']]
        timed=[i for i in indices if 'time' in events[i]]
        i=min(timed,key=lambda i:events[i]['time']) if timed else None
        anchor=dict(group=g['id']) if i is None else events[i]
        # Group declarations are counted once, anchored at their first event.
        add('timinggroup',anchor,i,'_'.join(sorted(str(g.get('flags','')).split('_'))))
    values=[]; detail={}
    for f in FAMILIES:
        items=rows[f]; covered={min(bins-1,max(0,math.floor((float(t)-start)/1000))) for t,_ in items if t is not None}
        value=[len(items),len(items)/seconds,len({s for _,s in items}),len(covered)/bins]
        values.extend(value);detail[f]=dict(zip(('count','perSecond','subtypes','secondCoverage'),value))
    active=[e for e in events if not e.get('noinput')]
    onsets=sum(e['kind'] in ('tap','hold') for e in active)+sum(len(e.get('taps',[])) for e in active if e['kind']=='arc')
    return dict(values=values,features=detail,positions=positions,unresolvedPositions=unresolved,
                durationSeconds=seconds,onsets=onsets,warnings=parsed.get('warnings',[]))

def interval_errors(y,p):
    y=np.asarray(y);p=np.maximum(7.,np.asarray(p));lo=np.where(y<8,7.,y);hi=np.where(y<8,8.,y)
    return abs(p-np.clip(p,lo,hi))

def fit_tree(x,y,guard=lambda:None):
    from sklearn.ensemble import HistGradientBoostingRegressor
    y=np.asarray(y);lo=np.where(y<8,7.,y);hi=np.where(y<8,8.,y);target=hi.copy()
    for _ in range(3):
        guard();model=HistGradientBoostingRegressor(**TREE).fit(x,target);target=np.clip(model.predict(x),lo,hi)
    return model

def bootstrap_difference(y,a,b,groups,iterations=2000):
    delta=interval_errors(y,b)-interval_errors(y,a);unique=sorted(set(groups));indices=[np.flatnonzero(np.asarray(groups)==g) for g in unique]
    sums=np.array([delta[i].sum() for i in indices]);sizes=np.array([len(i) for i in indices]);rng=np.random.default_rng(1703);draws=[]
    for _ in range(iterations):
        ids=rng.integers(len(unique),size=len(unique));draws.append(sums[ids].sum()/sizes[ids].sum())
    return dict(mean=float(delta.mean()),ci95=np.quantile(draws,[.025,.975]).tolist(),iterations=iterations,unit='canonical-song-group')

def associations(rows):
    """Descriptive partial rank correlations, not causal or confirmatory tests."""
    from scipy.stats import rankdata
    valid=[r for r in rows if r['label']>=8];groups=np.array([r['group'] for r in valid]);unique=sorted(set(groups));indices=[np.flatnonzero(groups==g) for g in unique]
    y=np.array([r['sharedResidual'] for r in valid]);x=np.array([r['display']['values'] for r in valid]);controls=np.array([[r['label'],r['display']['durationSeconds'],r['display']['onsets']] for r in valid])
    z=np.column_stack([np.ones(len(y)),*[rankdata(c) for c in controls.T]])
    def residual(a):return a-z@np.linalg.lstsq(z,a,rcond=None)[0]
    output=[]
    for target in (y,abs(y)):
        b=residual(rankdata(target));target_name='signedResidual' if target is y else 'absoluteResidual'
        for j,name in enumerate(FEATURES):
            if len(set(x[:,j]))<2:
                output.append(dict(feature=name,target=target_name,partialSpearman=None,ci95=None,reason='constant'));continue
            a=residual(rankdata(x[:,j]));rng=np.random.default_rng(1703);draws=[]
            def corr(aa,bb):
                den=np.linalg.norm(aa-aa.mean())*np.linalg.norm(bb-bb.mean())
                return float(np.dot(aa-aa.mean(),bb-bb.mean())/den) if den>1e-12 else 0.
            for _ in range(500):
                ids=np.concatenate([indices[k] for k in rng.integers(len(unique),size=len(unique))]);draws.append(corr(a[ids],b[ids]))
            output.append(dict(feature=name,target=target_name,partialSpearman=corr(a,b),ci95=np.quantile(draws,[.025,.975]).tolist()))
    return dict(charts=len(valid),controls=['recorded_constant','duration','onsets'],results=output,
                caveat='Exploratory; intervals are marginal, not adjusted for 48 comparisons. Covariate adjustment is fit once on the development sample. No causal attribution.')
