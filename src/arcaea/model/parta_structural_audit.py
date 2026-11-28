"""Predeclared training-only Part A structural grid, development audit and export.

No label source other than the frozen 610-row development contract is opened.
Chart identifiers below are reporting requests only, never inputs to fitting.
"""
import argparse,copy,csv,json,os,sys,time
from pathlib import Path
import numpy as np
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.recompute_728 import read,provenance,export_rows
from arcaea.model.joint_combination_study import fit_joint
from arcaea.model.independent import point_details,metric


def metrics(rows,points):
    result={}
    for split in ('train','validation'):
        result[split]={}
        for target in ('community','official','combined'):
            use=[i for i,r in enumerate(rows) if r['split']==split and (target=='combined' or r.get(target) is not None)]
            y=np.asarray([(rows[i]['community'] if rows[i].get('community') is not None else rows[i]['official']) if target=='combined' else rows[i][target] for i in use]);p=np.asarray([points[i] for i in use]);m=metric(y,p)
            m['r2']=float(1-np.sum((p-y)**2)/np.sum((y-y.mean())**2)) if len(y)>1 else None
            bands=[metric(y[(y>=k)&(y<k+1)],p[(y>=k)&(y<k+1)]) for k in range(7,13)]
            m['macroMAE']=float(np.mean([b['mae'] for b in bands if b['n']]))
            m['worstBandMAE']=max(b['mae'] for b in bands if b['n']);m['bands']=bands
            result[split][target]=m
    return result

def main(args):
    OUT=args.out.resolve()
    atomic_json(OUT/'fit-process.json',dict(pid=os.getpid(),pgid=os.getpgid(0),command=sys.argv,startedEpoch=time.time()))
    guard_resources();items=read(args.manifest);contract=read(args.contract);meta=provenance(items,contract)
    old=read(args.baseline);base=read(OUT/'base-model.json')
    new={r['chartId']:r for r in map(json.loads,(OUT/'features.jsonl').open())}
    prior={r['chartId']:r for r in map(json.loads,(Path(old['sourceARun'])/'features.jsonl').open())}
    rows=contract['rows'];ids=[r['id'] for r in rows];training=[r for r in rows if r['split']=='train']
    report=dict(protocol=read(OUT/'selection-protocol.json'),heldoutLabelsRead=False,manualFitting=False,BModified=False,experiments=[])
    def evaluate(model,values):
        points=[point_details({k:values[c]['features'].get(k) for k in model['features']},model)['estimate'] for c in ids]
        return metrics(rows,points)
    def fit(values,keys,floor,knot,kind='floored-spline'):
        ff=[values[r['id']]['features'] for r in training];rr=[dict(r,quality=values[r['id']]['quality']) for r in training]
        b=fit_joint(ff,rr,np.ones(510,bool),keys,base,kind=kind,upper_slope_floor=floor,knot_quantile=knot,interval_official=True,imputation='aff-linear')
        for k in ('featureVersion','inputScopes','multiScope'):b[k]=base[k]
        b['formulas']=copy.deepcopy(base['formulas']);b.update(trainingChartIds=[r['id'] for r in training],trainingOnly=True,finalHeldoutLabelsUsed=False,manualFitting=False)
        return b
    report['baseline']=evaluate(old,prior)
    # Each structural ablation refits identical preprocessing and objective.
    all_candidates=[]
    for endurance in (False,True):
        keys=base['features']+(['endurance'] if endurance else [])
        for floor in (.2,.35,.5):
            for knot in (.75,.8):
                guard_resources();b=fit(new,keys,floor,knot);m=evaluate(b,new)
                name=f"{'13' if endurance else '12'}-floor{floor}-q{knot}"
                atomic_json(OUT/'candidates'/(name+'.json'),b)
                report['experiments'].append(dict(name=name,endurance=endurance,floor=floor,knot=knot,metrics=m,solver=b['jointSolver']))
                all_candidates.append((b,m,name));print(name,m['validation']['community']['mae'],flush=True)
    def rank(x):
        b,m,name=x;v=m['validation']['community'];return (v['mae'],-(v['spearman'] or 0),b['upperSlopeFloor'],b['knotQuantile'])
    a=min(all_candidates[:6],key=rank);e=min(all_candidates[6:],key=rank)
    va=a[1]['validation']['community'];ve=e[1]['validation']['community']
    def stability(candidate):
        model=candidate[0];groups=sorted({r['group'] for r in training});rng=np.random.default_rng(20261128)
        central=np.asarray([point_details({k:new[c]['features'].get(k) for k in model['features']},model)['estimate'] for c in ids])
        from scipy.stats import spearmanr
        ranks=[];changes=[];failures=[]
        for replicate in range(20):
            guard_resources()
            sampled=rng.choice(groups,len(groups),replace=True);rr=[r for g in sampled for r in training if r['group']==g]
            ff=[new[r['id']]['features'] for r in rr];rr=[dict(r,quality=new[r['id']]['quality']) for r in rr]
            try:
                b=fit_joint(ff,rr,np.ones(len(rr),bool),model['features'],base,kind='floored-spline',upper_slope_floor=model['upperSlopeFloor'],knot_quantile=model['knotQuantile'],interval_official=True,imputation='aff-linear')
                pred=np.asarray([point_details({k:new[c]['features'].get(k) for k in b['features']},b)['estimate'] for c in ids])
                ranks.append(float(spearmanr(central,pred).statistic));changes.append(float(np.mean(abs(central-pred))))
            except ValueError as error:failures.append(str(error))
        return dict(replicates=20,failed=failures,minimumRankSpearman=min(ranks,default=0.),meanAbsolutePredictionChange=float(np.mean(changes)) if changes else None,scope='Training-song-family bootstrap; rank comparison on development inputs without labels')
    sa=stability(a);se=stability(e)
    report['stability']=dict(candidateA=sa,candidateB=se)
    stable=not se['failed'] and se['minimumRankSpearman']>=sa['minimumRankSpearman'] and se['meanAbsolutePredictionChange']<=sa['meanAbsolutePredictionChange']
    keep=stable and ve['mae']<=va['mae']+1e-12 and ve['spearman']>=va['spearman']-1e-12
    chosen,chosen_metrics,name=e if keep else a
    report.update(selected=name,enduranceRetained=keep,enduranceComparison=dict(candidateA=a[1],candidateB=e[1]),improved=chosen_metrics)
    stamina=sorted(ids,key=lambda cid:new[cid]['features'].get('endurance') or 0.,reverse=True)[:10]
    stamina+= [cid for cid in ids if 'gengaozo' in cid and cid not in stamina]
    report['enduranceChartComparison']=[dict(chartId=cid,endurance=new[cid]['features'].get('endurance'),candidateA=point_details({k:new[cid]['features'].get(k) for k in a[0]['features']},a[0]),candidateB=point_details({k:new[cid]['features'].get(k) for k in e[0]['features']},e[0]),community=meta[cid].get('community')) for cid in stamina]
    for label,reading,multi,kind in [('direction1',False,False,'floored-spline'),('direction2',True,False,'spline'),('direction3',False,True,'spline'),('direction1+2',True,False,'floored-spline'),('direction1+3',False,True,'floored-spline')]:
        values=copy.deepcopy(prior)
        for cid in values:
            if reading:values[cid]['features']['reading']=new[cid]['features']['reading']
            if multi:values[cid]['features']['multi']=new[cid]['features']['multi']
        b=fit(values,base['features'],chosen['upperSlopeFloor'],chosen['knotQuantile'],kind=kind)
        report['experiments'].append(dict(name=label,metrics=evaluate(b,values),solver=b['jointSolver']))
    chosen.update(modelVersion=args.model_version,sourceBRun=str(args.b_run.resolve()),sourceARun=str(OUT),selectedBy='Predeclared development grid; community validation MAE then Spearman',freshIndependentEvaluation=False)
    atomic_json(OUT/'model.json',chosen)
    exported=export_rows(items,new,meta,chosen);atomic_json(OUT/'all-728-ratings.json',exported)
    with (OUT/'all-728-ratings.csv').open('w') as stream:
        w=csv.DictWriter(stream,fieldnames=list(exported[0]));w.writeheader()
        for r in exported:w.writerow({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(dict,list)) else v for k,v in r.items()})
    def slopes(b):
        n=len(b['features']);alpha=b.get('upperSlopeFloor',0.)
        return {k:dict(b_low=b['parameters'][1+i],b_hinge=b['parameters'][1+n+i],eff_hi=alpha*b['parameters'][1+i]+b['parameters'][1+n+i]) for i,k in enumerate(b['features'])}
    report['slopes']=dict(before=slopes(old),after=slopes(chosen))
    report['multiWeightInterpretation']='The nonnegative joint fit may assign zero coefficients to an observed axis when it adds no conditional predictive reduction under the fixed ridge, endpoint constraints and correlated axes. Finite multi measurements do not force a positive coefficient; KKT certificates record the constrained optimum. This is not a validity verdict on the physical construct.'
    report['availability']={label:dict(nullHandCharts=sum(any(r['features'].get(k) is None for k in ('aim','arc','burst','coordination')) for r in values.values()),nullMultiCharts=sum(r['features'].get('multi') is None for r in values.values())) for label,values in [('before',prior),('after',new)]}
    comparisons=[]
    for r in rows:
        cid=r['id'];f=new[cid]['features'];before=point_details({k:prior[cid]['features'][k] for k in old['features']},old);after=point_details({k:f.get(k) for k in chosen['features']},chosen)
        comparisons.append(dict(chartId=cid,title=r.get('title',cid),split=r['split'],community=r.get('community'),before=before,after=after,rawBefore=prior[cid]['features'],rawAfter=f,deltaBefore=before['estimate']-r['community'] if r.get('community') is not None else None,deltaAfter=after['estimate']-r['community'] if r.get('community') is not None else None))
    for entry in comparisons:
        entry['predictionChangeByAxis']={k:entry['after']['axisContributions'].get(k,0.)-entry['before']['axisContributions'].get(k,0.) for k in set(entry['before']['axisContributions'])|set(entry['after']['axisContributions'])}
        entry['interceptChange']=entry['after']['intercept']-entry['before']['intercept']
    labeled=[r for r in comparisons if r['community'] is not None]
    report['previousTop10']=sorted(labeled,key=lambda r:abs(r['deltaBefore']),reverse=True)[:10]
    report['newTop10']=sorted(labeled,key=lambda r:abs(r['deltaAfter']),reverse=True)[:10]
    report['requestedCharts']=[r for r in comparisons if r['chartId'] in ('arcanaeden:future','astralquant:future') or 'gengaozo' in r['chartId']]
    for cid in ('arcanaeden:future','astralquant:future'):
        if any(r['chartId']==cid for r in report['requestedCharts']):continue
        if cid in new:
            before=point_details({k:prior[cid]['features'].get(k) for k in old['features']},old)
            after=point_details({k:new[cid]['features'].get(k) for k in chosen['features']},chosen)
            report['requestedCharts'].append(dict(chartId=cid,community=None,official=None,labelStatus='sealed-not-read',before=before,after=after,rawBefore=prior[cid]['features'],rawAfter=new[cid]['features']))
    report['invarianceReason']='C uses max(blue x) and min(red x); mirror and color swap exchange the two single-color terms and preserve blue-red difference. Physical-time grid ignores BPM and shifts with playable origin. RMS of dimensionless SV errors preserves uniform notation scaling. No estimate enters S or shares.'
    report['limitations']=['Development validation was reused for grid selection; this is not independent heldout evidence.','Protection-budget family retains frozen Source necessity premise; saved hits and physical ownership are independently reconciled, not a new proof of global necessity.','No learned coefficient proves a causal skill contribution.']
    report['validationAccuracyImproved']=chosen_metrics['validation']['community']['mae']<=report['baseline']['validation']['community']['mae'] and chosen_metrics['validation']['community']['spearman']>=report['baseline']['validation']['community']['spearman']
    report['deploymentPolicy']='Requested structural rollout; no aggregate accuracy improvement claimed when validation metrics regress.'
    atomic_json(ROOT/'docs/benchmarks/parta-v2-audit.json',report)
    atomic_json(OUT/'summary.json',dict(completed=len(new),total=728,complete=len(new)==728,heldoutLabelsRead=False,partitions=dict(train=510,validation=100,heldout=118),selected=name,enduranceRetained=keep,metrics=chosen_metrics,**report['availability']['after']))
    print(json.dumps(dict(selected=name,endurance=keep,availability=report['availability'],before=report['baseline']['validation']['community'],after=chosen_metrics['validation']['community']),indent=2))
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('out','baseline','contract','b-run'):parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--manifest',type=Path,default=ROOT/'data/corpus.json')
    parser.add_argument('--model-version',required=True)
    main(parser.parse_args())
