#!/usr/bin/env python3
"""Read a sealed expert batch; never change labels, answers, or training state."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from pathlib import Path
import argparse, sqlite3, sys
from arcaea.common import json_codec as json
ROOT=PROJECT_ROOT;sys.path.insert(0,str(ROOT/'src'))
from arcaea.common.runtime import atomic_json,digest
import numpy as np

def report(database,batch_id):
    db=sqlite3.connect(Path(database).resolve().as_uri()+'?mode=ro',uri=True);db.row_factory=sqlite3.Row
    batch=db.execute('SELECT * FROM review_batches WHERE id=?',(batch_id,)).fetchone()
    if not batch or not batch['sealed']:raise ValueError('Whole batch must be sealed before revealing cohorts or official values')
    rows=db.execute('SELECT t.id,t.private_payload,t.public_payload,a.revision,a.payload FROM review_tasks t JOIN review_answers a ON a.task_id=t.id WHERE t.batch_id=? AND a.revision=(SELECT MAX(b.revision) FROM review_answers b WHERE b.task_id=t.id) ORDER BY t.position',(batch_id,)).fetchall()
    if len(rows)!=batch['total']:raise ValueError('Sealed batch is incomplete')
    records=[]
    for row in rows:
        p=json.loads(row['private_payload']);a=json.loads(row['payload']);public=json.loads(row['public_payload'])
        records.append(dict(taskId=row['id'],chartId=p['chartId'],affSha=public['chartSha'],cohort=p['cohort'],pairIndex=p['pairIndex'],songGroup=p['group'],official=p['official'],
                            modelMeanEstimate=float(np.mean(list(p['predictions'].values()))),
                            expertEstimate=a['estimate'],remembersOfficial=a['remembersOfficial'],familiarity=a['familiarity'],confidence=a['confidence'],basis=a['basis'],source=a['source'],tags=a['tags'],notes=a['notes'],window=a['window'],answerRevision=row['revision'],
                            estimateIndependentOfOfficial=a['remembersOfficial']=='no',sourceType='single-domain-expert',predictionHiddenByInterface=True,selection='residual-selected cases / matched controls',delta=None,trainingEligible=False))
    summaries={};tags=('display','reading','pattern','extraction','other','unsure');pairs=sorted({r['pairIndex'] for r in records})
    for cohort in ('case','control'):
        subset=[r for r in records if r['cohort']==cohort];eligible=[r for r in subset if r['estimateIndependentOfOfficial'] and r['expertEstimate'] is not None]
        summaries[cohort]=dict(n=len(subset),unrememberedEstimates=len(eligible),remembered=sum(r['remembersOfficial']=='yes' for r in subset),memoryUncertain=sum(r['remembersOfficial']=='unsure' for r in subset),
                              expertOfficialMAE=float(np.mean([abs(r['expertEstimate']-r['official']) for r in eligible])) if eligible else None,
                              meanExpertMinusOfficial=float(np.mean([r['expertEstimate']-r['official'] for r in eligible])) if eligible else None,
                              expertVsModelMeanMAE=float(np.mean([abs(r['expertEstimate']-r['modelMeanEstimate']) for r in eligible])) if eligible else None,
                              familiarity={f:sum(r['familiarity']==f for r in subset) for f in ('played','seen','unfamiliar')},tagRates={tag:sum(tag in r['tags'] for r in subset)/len(subset) for tag in tags})
    comparisons={}
    for tag in tags:
        differences=[]
        for pair in pairs:
            pair_rows={r['cohort']:r for r in records if r['pairIndex']==pair}
            if set(pair_rows)!=set(('case','control')):raise ValueError('Broken matched pair')
            differences.append(int(tag in pair_rows['case']['tags'])-int(tag in pair_rows['control']['tags']))
        values=np.array(differences);rng=np.random.default_rng(1703);draws=[float(values[rng.integers(len(values),size=len(values))].mean()) for _ in range(2000)]
        comparisons[tag]=dict(caseMinusControl=float(values.mean()),ci95=np.quantile(draws,[.025,.975]).tolist(),resamplingUnit='matched pair of distinct canonical songs',iterations=2000)
    estimate_differences=[]
    for pair in pairs:
        pair_rows={r['cohort']:r for r in records if r['pairIndex']==pair}
        if all(r['estimateIndependentOfOfficial'] and r['expertEstimate'] is not None for r in pair_rows.values()):
            estimate_differences.append(abs(pair_rows['case']['expertEstimate']-pair_rows['case']['official'])-abs(pair_rows['control']['expertEstimate']-pair_rows['control']['official']))
    if estimate_differences:
        values=np.array(estimate_differences);rng=np.random.default_rng(1703)
        draws=[float(values[rng.integers(len(values),size=len(values))].mean()) for _ in range(2000)] if len(values)>=5 else []
        expert_difference=dict(eligiblePairs=len(values),caseMinusControl=float(values.mean()),ci95=np.quantile(draws,[.025,.975]).tolist() if draws else None,minimumPairsForInterval=5)
    else:expert_difference=dict(eligiblePairs=0,caseMinusControl=None,ci95=None)
    db.close()
    return dict(format='arcaea-expert-evidence/1',batchId=batch_id,manifestSha=batch['manifest_sha'],definition=batch['definition'],records=records,summaries=summaries,pairedTagDifferences=comparisons,pairedExpertOfficialMAEDifference=expert_difference,
                limitations=['One domain expert, not independent consensus','No identified irreducible MAE or label-noise floor','Cases selected from known model errors; controls are not necessarily correctly predicted','Self-reported memory is not proof of perfect blinding','Marginal intervals across six tag comparisons, exploratory only','Estimates do not replace official constants or change loss tolerances / weights'])

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--database',type=Path,default=ROOT/'runtime/analyzer.sqlite3');parser.add_argument('--batch',default='display-review-001');parser.add_argument('--output',type=Path,default=ROOT/'runtime/studies/total-003/label-quality-evidence.json');args=parser.parse_args()
    value=report(args.database,args.batch);atomic_json(args.output,value);print(json.dumps(dict(output=str(args.output),sha256=digest(args.output),summaries=value['summaries']),ensure_ascii=False,indent=2))
