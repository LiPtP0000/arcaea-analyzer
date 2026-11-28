"""Development-only AFF simultaneous pair load, computed before tail pooling."""
from pathlib import Path
from collections import Counter
import argparse
import numpy as np
from scipy.stats import spearmanr
from arcaea.model.independent import read,tail,predict,point_details
from arcaea.model.structural_development import diagnostics
from arcaea.model.joint_combination_study import fit_joint
from arcaea.common.runtime import guard_resources,atomic_json
AXES=('density','occupation','trajectory','rhythm','reading')


def simultaneous(evidence,scales,spec):
    raw=np.asarray([[e['values'][k] if e['values'][k] is not None else np.nan for k in AXES] for e in evidence],float)
    if not np.isfinite(raw).all():return None
    z=np.log1p(raw)/np.log1p([scales[k] for k in AXES])
    pairs=[np.sqrt(z[:,i]*z[:,j]) for i in range(len(AXES)) for j in range(i)]
    value=np.mean(pairs,axis=0)
    return tail(value,[(e['endMs']-e['startMs'])/1000 for e in evidence],spec['tailFraction'],spec['minimumSupportSeconds'])


def run(parent,base_file,out,replicates=24):
    guard_resources();out.mkdir(parents=True,exist_ok=True);c=read(parent/'contract.json');rows=c['rows']
    if Counter(r['split'] for r in rows)!=dict(train=510,validation=100):raise ValueError('Development partitions only')
    data=read(parent/'frozen-effective-inputs.json.gz');primary=read(parent/'protocol.json')['primary'];features=data['values'][primary];base=read(base_file)
    scale=dict(zip(base['features'],base['scale']));aug=[]
    for r,f in zip(rows,features):
        record=read(parent/r['featureArtifact']);aug.append(dict(f,cooccurrence=simultaneous(record['evidence'],scale,base['formulas'])))
    if any(f['cooccurrence'] is None for f in aug):raise ValueError('AFF-only cooccurrence must have zero missingness')
    train=np.array([r['split']=='train' for r in rows]);val=~train;result={};rng=np.random.default_rng(20261128);groups=sorted({r['group'] for r,u in zip(rows,train) if u})
    samples=[Counter(rng.choice(groups,len(groups),replace=True)) for _ in range(replicates)]
    for name,ff,keys in [('baseline',features,base['features']),('cooccurrence',aug,base['features']+['cooccurrence'])]:
        def fit(f,r,t):return fit_joint(f,r,t,keys,base,knot_quantile=.75,interval_official=True,imputation='aff-linear',upper_slope_floor=.2)
        b=base if name=='baseline' else fit(ff,rows,train);p=predict(ff,b);ranks=[];weights=[]
        for counts in samples:
            ix=[i for i,u in enumerate(train) if u for _ in range(counts[rows[i]['group']])]
            bb=fit([ff[i] for i in ix],[rows[i] for i in ix],np.ones(len(ix),bool));ranks.append(float(spearmanr(p[val],predict(ff,bb)[val]).statistic));weights.append(bb['parameters'])
        result[name]=dict(validation=diagnostics(ff,rows,b,val,data['meta']),training=diagnostics(ff,rows,b,train,data['meta']),bootstrap=dict(completed=len(ranks),rankQuantiles=np.quantile(ranks,[.05,.5,.95]).tolist(),parameterQuantiles=np.quantile(weights,[.05,.5,.95],axis=0).tolist()))
        atomic_json(out/(name+'-model.json'),b)
    a=result['baseline']['validation']['metrics'];b=result['cooccurrence']['validation']['metrics'];axis=result['cooccurrence']['validation']['axes']['cooccurrence']
    result['promoted']=bool(axis['lowSlope']>1e-6 and b['community']['overall']['mae']<=a['community']['overall']['mae'] and b['community']['macroMAE']<=a['community']['macroMAE'] and b['community']['worstBandMAE']<=a['community']['worstBandMAE'] and b['official']['low']['mae']<=a['official']['low']['mae'])
    result.update(finalHeldoutUsed=False,definition='Tail pooling of mean pairwise geometric means of AFF-only frame log-normalized loads; positive, coordinatewise monotone; same training anchor units; no B inputs or missingness.',scales=scale,replicates=replicates)
    atomic_json(out/'cooccurrence.json',result);print({k:v['validation']['metrics']['community']['overall']['mae'] for k,v in result.items() if k in ('baseline','cooccurrence')},'promoted',result['promoted'])

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--parent',type=Path,required=True);p.add_argument('--base-model',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();run(a.parent,a.base_model,a.out)
