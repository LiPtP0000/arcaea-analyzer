"""Complete diagnostics for a frozen, one-axis, controlled A reconstruction."""
from pathlib import Path
from collections import Counter
import csv,json
import numpy as np
from arcaea.model.independent import read,predict,report_metrics,populations
from arcaea.common.runtime import atomic_json


def render(directory,dataset,primary,axis,audit_file,title,description,matched_control=None):
    c,values,alternate,meta=dataset(directory);rows=c['rows'];d=read(directory/'development.json');audit=read(directory/audit_file);model=read(directory/'candidate.json');train=np.asarray([r['split']=='train' for r in rows]);p=predict(values[primary],model);legacy_name=matched_control or d.get('matchedControl',d['experiments'][0]['name']);baseline=predict(values[legacy_name],read(directory/'models'/(legacy_name+'.json')));prior=predict(values[legacy_name],read(directory/'parent-model.json'));alt=predict(alternate[primary],model)
    metrics={name:report_metrics(rows,q,use,meta) for name,q,use in [('train',p,train),('validation',p,~train),('alternateValidation',alt,~train)]}
    for name,q,use in [('train',p,train),('validation',p,~train),('alternateValidation',alt,~train)]:
        common=use&np.asarray([r['community'] is not None and r['community']!=r['official'] for r in rows]);truth=np.asarray([r['community']-r['official'] for r,u in zip(rows,common) if u]);estimated=q[common]-np.asarray([r['official'] for r,u in zip(rows,common) if u]);metrics[name]['communityVsOfficial'].update(nonzeroCount=int(common.sum()),nonzeroOnlyDirectionAgreement=float(np.mean(np.sign(truth)==np.sign(estimated))) if common.any() else None)
    groups=sorted({r['group'] for r,u in zip(rows,~train) if u});index={g:i for i,g in enumerate(groups)};counts=np.zeros(len(groups));delta=counts.copy()
    for r,x,y,u in zip(rows,p,baseline,~train):
        if u and r['community'] is not None:i=index[r['group']];counts[i]+=1;delta[i]+=abs(x-r['community'])-abs(y-r['community'])
    draw=np.random.default_rng(20261205).multinomial(len(groups),np.full(len(groups),1/len(groups)),size=5000);den=draw@counts;diff=(draw@delta)[den>0]/den[den>0]
    metrics['comparisonUncertainty']=dict(meanAbsoluteErrorDelta=float(delta.sum()/counts.sum()),pairedValidationFamily95Interval=np.quantile(diff,[.025,.975]).tolist(),numericallyEquivalent=bool(np.max(abs(p-baseline))<1e-9),scope='Fixed candidate versus matched control on reused validation families; not independent validation or another selection rule')
    pop=populations(rows,meta)
    for name,selected in [('demand-observed',[i for i,f in enumerate(values[primary]) if f[axis] is not None]),('demand-positive',[i for i,f in enumerate(values[primary]) if f[axis] is not None and f[axis]>0]),('demand-missing',[i for i,f in enumerate(values[primary]) if f[axis] is None])]:
        pop[name]=dict(n=len(selected),officialBands=dict(Counter(str(int(rows[i]['official'])) for i in selected)),communityBands=dict(Counter(str(int(rows[i]['community'])) for i in selected if rows[i]['community'] is not None)),quality=dict(Counter(rows[i]['quality']['tier'] for i in selected)),splits=dict(Counter(rows[i]['split'] for i in selected)),difficulties=dict(Counter(rows[i]['id'].split(':')[1] for i in selected)),techniques={k:sum(bool(meta[i][k]) for i in selected) for k in ('necessaryMulti','sparseMulti','arcMotion','longControl','fastHand','crossing')})
    atomic_json(directory/'metrics.json',metrics);atomic_json(directory/'populations.json',pop);f=lambda x:'—' if x is None else f'{x:.4f}'
    lines=['# '+title,'',description,'', '## Decision and scope','',f'Primary `{primary}`. Predeclared matched prediction criterion: **{d["developmentCriteriaPassed"]}**. Publication eligible: **false**. Separate software, formula and prediction decisions are in acceptance.json.',
        '', 'Only the original 510 training and 100 validation charts are used. The original 728-chart baseline remains in r1. The consumed final holdout is not reopened. Manual answers are developer calibration; no new annotation or independent-validation claim is made.',
        '', '## Attributable factors','', '| Variant | Parent | Change |','|---|---|---|']
    protocol=read(directory/'protocol.json')
    for factor in protocol['factors']:lines.append(f'| {factor["name"]} | {factor.get("parent","—")} | {factor["change"]} |')
    lines+=['', protocol.get('comparisonPolicy','Every variant shares a frozen other-axis base. Only common gain/offset and nonnegative reconstructed-axis slopes change.')+' Training-only preprocessing, original community-primary loss, official auxiliary loss and endpoint constraints are preserved. No B quality flag or missingness indicator is an inference feature. Demand-specific nulls use declared train-only population expectations, never observed zero.',
        '', ('Primary stage (offset, shared gain, lower slope, upper slope): `'+json.dumps(model['stageParameters'])+'`.' if 'stageParameters' in model else 'All nonnegative spline coefficients are jointly fitted; there is no frozen-ratio common-gain stage. Coefficients and their numerical optimality certificate are in candidate.json.')+' An all-zero axis slope means no central predictive support, regardless of measurement recovery. Other unresolved definitions do not become valid through this fit.',
        '', '| Variant | Community n | MAE | Macro | Worst grade | Official low MAE |','|---|---:|---:|---:|---:|---:|']
    for e in d['experiments']:
        z=e['validation'];lines.append(f'| {e["name"]} | {z["community"]["overall"]["n"]} | {f(z["community"]["overall"]["mae"])} | {f(z["community"]["macroMAE"])} | {f(z["community"]["worstBandMAE"])} | {f(z["official"]["low"]["mae"])} |')
    z=d['precedingCandidate'];lines+=['',f'Untouched preceding candidate community MAE {f(z["community"]["overall"]["mae"])}, macro {f(z["community"]["macroMAE"])}. The matched base is a fresh controlled refit, so differences against the preceding model cannot all be credited to this reconstructed demand.',
        '', 'Paired validation diagnostic: `'+json.dumps(metrics['comparisonUncertainty'])+'`.',
        '', '## Complete overall, grade and endpoint errors','', '| Split | Target | n | MAE | Bias | Macro | Worst | Low MAE / bias | High MAE / bias |','|---|---|---:|---:|---:|---:|---:|---|---|']
    for split in ('train','validation'):
        for target in ('community','official'):
            z=metrics[split][target];o=z['overall'];lines.append(f'| {split} | {target} | {o["n"]} | {f(o["mae"])} | {f(o["bias"])} | {f(z["macroMAE"])} | {f(z["worstBandMAE"])} | {f(z["low"]["mae"])} / {f(z["low"]["bias"])} | {f(z["high"]["mae"])} / {f(z["high"]["bias"])} |')
    lines+=['', '| Split | Target | Grade | n | MAE | Bias |','|---|---|---:|---:|---:|---:|']
    for split in ('train','validation'):
        for target in ('community','official'):
            for band,z in metrics[split][target]['bands'].items():lines.append(f'| {split} | {target} | {band} | {z["n"]} | {f(z["mae"])} | {f(z["bias"])} |')
    lines+=['', 'Low is below 9; high is at least 11. Signed endpoint biases expose shrinkage. Empty community low-end and tiny extreme-grade samples cannot establish endpoint validity.',
        '', 'Community-minus-official direction and rank: `'+json.dumps(metrics['validation']['communityVsOfficial'])+'`. The inherited direction field includes zero deltas; nonzeroOnlyDirectionAgreement excludes them. A negative delta Spearman correlation fails the requested relative ordering trend.',
        '', '## Quality, techniques and specialist subsets','', '| Validation subset | Community n / MAE / bias | Official n / MAE / bias |','|---|---|---|']
    for name,targets in metrics['validation']['subsets'].items():lines.append('| '+name+' | '+' | '.join(' / '.join([str(targets[t]['n']),f(targets[t]['mae']),f(targets[t]['bias'])]) for t in ('community','official'))+' |')
    lines+=['', 'Specialists and technique subsets retain their original physical definitions and training-only scale estimates. They are declared proxies, not new labels. Full distributions for every B quality tier and demand-observation cohort are in populations.json.',
        '', '## Demand coverage','', '| Official grade | All n | Observed | Positive | Missing |','|---|---:|---:|---:|---:|']
    for band in sorted({int(r['official']) for r in rows}):
        ii=[i for i,r in enumerate(rows) if int(r['official'])==band];known=sum(values[primary][i][axis] is not None for i in ii);positive=sum(values[primary][i][axis] is not None and values[primary][i][axis]>0 for i in ii);lines.append(f'| {band} | {len(ii)} | {known} | {positive} | {len(ii)-known} |')
    conditional=d['conditionalHandStudy'];lines+=['', '## Demand-specific subset diagnostics','', conditional.get('methodNote','Both stages and preprocessing are retrained on one fixed demand-observed cohort. Other hand demands may still be missing. Absence of positive demand in validation means its intensity cannot be validated by these subset metrics.'),
        '', '`'+json.dumps({k:v for k,v in conditional.items() if k!='experiments'})+'`.',
        '', '| Conditional variant | Community n | MAE | Official n | MAE |','|---|---:|---:|---:|---:|']
    for e in conditional.get('experiments',[]):
        z=e['validation'];lines.append(f'| {e["name"]} | {z["community"]["overall"]["n"]} | {f(z["community"]["overall"]["mae"])} | {z["official"]["overall"]["n"]} | {f(z["official"]["overall"]["mae"])} |')
    lines+=['', 'All conditional grade, bias, endpoint and subset metrics remain in development.json. Numerical scores on zero-demand charts are not positive-demand validation.',
        '', '## Existing developer calibration','', '| Variant | Measured / total | Agreement |','|---|---:|---:|']
    for v,z in audit['summary'].items():lines.append(f'| {v} | {z["measured"]} / {z["total"]} | {z["agreement"]} |')
    lines+=['', '| Task | Expected | Left | Right | Agreement |','|---|---|---:|---:|---|']
    for q in audit['pairs']:
        z=q['measurements'][primary];lines.append(f'| {q["task"]} | {q["answer"]} | {f(z["left"]["value"])} | {f(z["right"]["value"])} | {z["agreement"]} |')
    lines+=['', 'Unavailable comparisons, original answers, anchor suitability and reasons are retained in '+audit_file+'. Suitability is not severity. When no accepted training anchor is measurable, training positive p90 supplies the public scale; this is not human calibration.',
        '', '## Retrained omissions','', 'Every omission retrains the full declared model and preprocessing under the identical frozen split/loss. All declared stages are rebuilt where present. The zero-endurance control is also retrained. No inference-only zero ablation is used.',
        '', '| Omitted | Status | Community MAE | ΔMAE |','|---|---|---:|---:|']
    for z in d['refittedAblations']:lines.append(f'| {z["omitted"]} | {z["status"]} | {f(z.get("validation",{}).get("community",{}).get("overall",{}).get("mae"))} | {f(z.get("deltaCommunityMAE"))} |')
    s=d['stability'];lines+=['', '## Weight, contribution and ranking stability','',f'Training-family refits: {s["completed"]}/{s["requested"]} successful. Scope: {s.get("scope", "all declared stages and preprocessing")}. Failures and numerical certificates remain in development.json. Weight units use each refitted training scale; contribution and ranking quantiles are the more directly comparable readout. No causal importance is claimed.',
        '', '| Quantity | 5% | Median | 95% |','|---|---:|---:|---:|']
    for label,key in [('Prediction rank','predictionRankSpearmanQuantiles'),('Contribution rank','contributionRankSpearmanQuantiles')]:
        if key in s:lines.append('| '+label+' | '+' | '.join(f(v) for v in s[key])+' |')
    lines+=['', '| Axis | Lower weight 5/50/95% | Upper weight 5/50/95% | Mean contribution 5/50/95% |','|---|---|---|---|'];n=len(model['features'])
    if 'parameterQuantiles' in s:
        for i,k in enumerate(model['features']):
            cols=[[s['parameterQuantiles'][j][i+1] for j in range(3)],[s['parameterQuantiles'][j][n+i+1] for j in range(3)],[s['meanAxisContributionQuantiles'][j][i] for j in range(3)]];lines.append('| '+k+' | '+' | '.join(' / '.join(f(v) for v in col) for col in cols)+' |')
    sensitivity=d['snapshotSensitivity'];lines+=['', '## Frozen alternate B sensitivity','',f'Mean absolute prediction change {f(sensitivity["meanAbsoluteChange"])}, p95 {f(sensitivity["p95AbsoluteChange"])}, maximum {f(sensitivity["maximumAbsoluteChange"])}. Same A parameters, AFF and labels; no B reselection by A error.',
        '', '| Primary B quality | n | Mean absolute change |','|---|---:|---:|']
    for tier,z in sensitivity['byQuality'].items():lines.append(f'| {tier} | {z["n"]} | {f(z["meanAbsoluteChange"])} |')
    lines+=['', '| Alternate validation target | n | MAE | Bias |','|---|---:|---:|---:|']
    for target in ('community','official'):
        z=metrics['alternateValidation'][target]['overall'];lines.append(f'| {target} | {z["n"]} | {f(z["mae"])} | {f(z["bias"])} |')
    lines+=['', 'Every alternate grade, subset, endpoint and relative-direction metric is in metrics.json. All row errors, including absent community labels, are preserved in errors.csv. No model selector, service, database, B search, game rule or execution cost is changed.']
    (directory/'report.md').write_text('\n'.join(lines)+'\n')
    with (directory/'errors.csv').open('w',newline='') as out:
        w=csv.writer(out);w.writerow(['chart_id','split','B_quality','official','community','preceding_prediction','matched_control_prediction','candidate_prediction','alternate_prediction','official_error','community_error',axis+'_observed'])
        for r,x,y,z,t,v in zip(rows,prior,baseline,p,alt,values[primary]):w.writerow([r['id'],r['split'],r['quality']['tier'],r['official'],r['community'],x,y,z,t,z-r['official'],z-r['community'] if r['community'] is not None else '',v[axis] is not None])
    print('Complete controlled-demand report, populations and row errors written')
