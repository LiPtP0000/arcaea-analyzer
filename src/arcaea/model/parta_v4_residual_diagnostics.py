"""Export existing development OOF results; no refit, B search or sealed reads."""
import csv
from collections import Counter
from pathlib import Path
import numpy as np
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read
from arcaea.model.coordination_retrain import development_rows

OUT=ROOT/'runs/parta-v4-studies/residual-diagnostics'
STRUCT=ROOT/'runs/parta-v4-studies/structure'


def stats(values):
    a=np.array(list(values),float)
    return dict(n=len(a),minimum=float(a.min()),median=float(np.median(a)),maximum=float(a.max()),mean=float(a.mean())) if len(a) else dict(n=0)


def write_csv(path,rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)


def main():
    guard_resources();OUT.mkdir(parents=True,exist_ok=True)
    frozen=read(STRUCT/'reference-inputs/inputs.json');meta=development_rows(dict(rows=frozen['rows']))
    cv=read(STRUCT/'parent-cv.json');model=frozen['parentModel'];features=frozen['parentFeatures'];keys=model['features']
    ids=[r['id'] for r in meta]
    if cv['ids']!=ids or set(features)!=set(ids) or not cv['complete'] or cv['failedFolds']:
        raise ValueError('Frozen feature and complete OOF identities must agree')
    if read(ROOT/'models/active.json')['modelVersion']!=model['modelVersion']:
        raise ValueError('Saved reference is no longer the selected model family')
    per_seed=[]
    for seed in cv['seeds']:
        p=np.full(610,np.nan);seen=set()
        for fold in range(cv['folds']):
            r=read(STRUCT/'cv/parent'/f'seed-{seed}-fold-{fold}.json')
            if 'error' in r or seen&set(r['indices']):raise ValueError('Incomplete or repeated fold')
            seen.update(r['indices']);p[r['indices']]=r['predictions']
        if len(seen)!=610 or not np.isfinite(p).all():raise ValueError('OOF coverage incomplete')
        per_seed.append(p)
    per_seed=np.array(per_seed);pred=per_seed.mean(0)
    if np.max(abs(pred-np.array(cv['pred'])))>1e-12:raise ValueError('OOF mean differs from report')
    corpus=read(ROOT/'data/corpus.json');songlist=Path(corpus[0]['path']).parents[2]/'songlist/songlist'
    titles={};diffs={0:'past',1:'present',2:'future',3:'beyond',4:'eternal',5:'inscribed'}
    for song in read(songlist)['songs']:
        for d in song.get('difficulties',[]):
            suffix=diffs.get(d.get('ratingClass'))
            if suffix:titles[song['id']+':'+suffix]=d.get('title_localized',song.get('title_localized',{})).get('en',song['id'])
    arrays={k:np.array([features[c][k] for c in ids if features[c].get(k) is not None]) for k in keys}
    rows=[];flat=[]
    for i,r in enumerate(meta):
        f={k:features[r['id']].get(k) for k in keys}
        pct={k:float(100*np.mean(arrays[k]<=v)) if v is not None else None for k,v in f.items()}
        com=r['community'];res=pred[i]-com if com is not None else None
        row=dict(chartId=r['id'],title=titles.get(r['id'],r['id']),difficulty=r['id'].split(':')[-1],
                 group=r['group'],originalSplit=r['split'],official=r['official'],community=com,
                 oofPrediction=float(pred[i]),communityResidual=float(res) if res is not None else None,
                 officialResidual=float(pred[i]-r['official']),oofSeedPredictions=per_seed[:,i].tolist(),
                 oofSeedPredictionStd=float(per_seed[:,i].std()),rawFeatures=f,developmentPercentiles=pct,
                 communityProvenance=r.get('communityProvenance'))
        rows.append(row)
        flat.append(dict({k:v for k,v in row.items() if k not in ('oofSeedPredictions','rawFeatures','developmentPercentiles','communityProvenance')},
                         **{f'raw_{k}':v for k,v in f.items()},**{f'pct_{k}':v for k,v in pct.items()},
                         **{f'oof_seed_{s}':float(per_seed[j,i]) for j,s in enumerate(cv['seeds'])}))
    labeled=[r for r in rows if r['community'] is not None];official_only=[r for r in rows if r['community'] is None]
    mae=lambda rr,key:float(np.mean([abs(r[key]) for r in rr]))
    if abs(mae(labeled,'communityResidual')-cv['metrics']['community']['mae'])>1e-12 or abs(mae(official_only,'officialResidual')-cv['metrics']['officialOnly']['mae'])>1e-12:
        raise ValueError('Exported residuals do not reproduce published OOF metrics')
    toplists=dict(communityOverestimated=sorted([r for r in labeled if r['communityResidual']>0],key=lambda r:-r['communityResidual'])[:25],
                  communityUnderestimated=sorted([r for r in labeled if r['communityResidual']<0],key=lambda r:r['communityResidual'])[:25],
                  communityAbsolute=sorted(labeled,key=lambda r:-abs(r['communityResidual']))[:40],
                  officialOnlyOverestimated=sorted([r for r in official_only if r['officialResidual']>0],key=lambda r:-r['officialResidual'])[:25],
                  officialOnlyUnderestimated=sorted([r for r in official_only if r['officialResidual']<0],key=lambda r:r['officialResidual'])[:25])
    bins=[('<8',-np.inf,8),('8–9',8,9),('9–10',9,10),('10–10.5',10,10.5),('10.5–11',10.5,11),('≥11',11,np.inf)]
    distribution=[dict(officialBand=n,communityLabeled=sum(lo<=r['official']<hi for r in labeled),officialOnly=sum(lo<=r['official']<hi for r in official_only)) for n,lo,hi in bins]
    provenance=dict(sourceType='Published aggregate results transcribed from three user-supplied voting screenshots',
                    sourceImages=dict(Counter(r['communityProvenance']['source_image'] for r in labeled)),
                    aggregation='Published result retained; per-voter data and weighting formula unavailable',
                    scoreCriterion='Unknown: EX/EX+/PM target is not reliably documented',
                    population='Unknown whether the three screenshots share survey round, voters or weighting',
                    votes=stats(float(r['communityProvenance']['reported_vote_count']) for r in labeled),
                    incompleteHistogram='Only weighted bins from -0.5 to +0.5 are visible; weights are not counts and some mass is unaccounted for',
                    noiseFloorEstimable=False,reason='No independent repeated consensus or identifiable voter-level observations; individual disagreement is not aggregate-label error')
    summary=dict(format='parta-oof-diagnostics/1',modelVersion=model['modelVersion'],status='exported-no-refit',
                 scope='610 development IDs only; no heldout artifacts or full 177-label table opened',
                 predictionMeaning='Mean of three grouped eight-fold OOF predictions, not deployed-model in-sample predictions',
                 residualConvention='prediction minus target; positive=overestimate',
                 percentileMeaning='Descriptive empirical CDF among observed development feature values; ties inclusive, nulls excluded; never used to fit these OOF models',
                 featureContributions='OOF per-axis contributions are not available in the saved folds; no full-fit contribution is mislabeled as OOF',
                 metrics=cv['metrics'],communityOfficialSameChartsMAE=mae(labeled,'officialResidual'),
                 communityVsOfficialMAE=float(np.mean([abs(r['community']-r['official']) for r in labeled])),
                 officialDistributions=dict(communityLabeled=stats(r['official'] for r in labeled),officialOnly=stats(r['official'] for r in official_only)),
                 communityDistribution=stats(r['community'] for r in labeled),distributionByOfficialBand=distribution,
                 provenance=provenance,rankings=toplists,
                 methodologicalNotes=['Residual patterns generate hypotheses, not causal attribution to B or A.',
                    'High feature percentile is not evidence of measurement accuracy.',
                    'A single alternative fitter cannot establish a mapping expressivity ceiling.',
                    'Selected high-residual charts are for development diagnosis, not independent validation.',
                    'Conditional thresholds and hyperparameters must be learned inside training folds.',
                    'B alternatives must keep the checker and finger admission distinct; diagnostic extra-finger plans are not automatically accepted.'],
                 productionChanged=False,BChanged=False,publishedExternally=False)
    atomic_json(OUT/'oof-residuals.json',dict(metadata={k:v for k,v in summary.items() if k!='rankings'},rows=rows))
    write_csv(OUT/'oof-residuals.csv',flat)
    for name,ranked in toplists.items():
        lookup={r['chartId']:r for r in flat};write_csv(OUT/(name+'.csv'),[lookup[r['chartId']] for r in ranked])
    atomic_json(OUT/'diagnostics.json',summary)
    print('Exported 610 OOF rows, signed top25s, top40, provenance and matched-range distributions')


if __name__=='__main__':main()
