#!/usr/bin/env python3
"""Descriptive axis audit. Correlation is not a target to optimize away."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import argparse
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
from scipy.stats import rankdata
from arcaea.common.runtime import AXES,atomic_json,DEFINITION_VERSION

ROOT=PROJECT_ROOT

def assess(directory,output):
    rows=[json.loads(path.read_text()) for path in directory.glob('*.json')]
    if len(rows)<3:raise ValueError('Need at least three native measurements for descriptive correlations')
    values=np.asarray([[r['features'][k] for k in AXES] for r in rows])
    rank=np.stack([rankdata(values[:,i]) for i in range(8)],axis=1)
    correlation=np.corrcoef(rank,rowvar=False)
    # Descriptive residuals after a common rank tendency, not a new definition,
    # learned feature or training target. Preserve the original loads as well.
    residual=[]
    for i in range(8):
        others=np.delete(rank,i,axis=1).mean(1)
        design=np.c_[np.ones(len(rows)),others]
        residual.append(rank[:,i]-design@np.linalg.lstsq(design,rank[:,i],rcond=None)[0])
    residual_correlation=np.corrcoef(residual)
    for i in range(8):
        if np.ptp(values[:,i])==0:
            correlation[i,:]=correlation[:,i]=np.nan
            residual_correlation[i,:]=residual_correlation[:,i]=np.nan
    def clean(matrix):return [[float(x) if np.isfinite(x) else None for x in row] for row in matrix]
    pairs=[]
    for i in range(8):
        for j in range(i+1,8):
            pairs.append(dict(axes=[AXES[i],AXES[j]],spearman=float(correlation[i,j]) if np.isfinite(correlation[i,j]) else None,residualCorrelation=float(residual_correlation[i,j]) if np.isfinite(residual_correlation[i,j]) else None))
    report=dict(format='arcaea-axis-assessment/1',definitionVersion=DEFINITION_VERSION,charts=len(rows),axes=list(AXES),
                spearman=clean(correlation),rankResidualCorrelation=clean(residual_correlation),
                zeroShare={k:float(np.mean(values[:,i]==0)) for i,k in enumerate(AXES)},
                largestAssociations=sorted(pairs,key=lambda p:abs(p['spearman'] or 0),reverse=True)[:10],
                validityEstablished=False,publicationEligible=False,
                interpretation='Overall chart demand makes several axes correlated. Residualization is a descriptive comparison only; it does not establish construct validity or authorize redefining the axes.',
                requiredEvidence=['Human within-axis comparisons','Fixed scale anchors','Controlled chart transformations','Contact-state legality review','Held-out song validation and uncertainty'])
    atomic_json(output,report)
    print(json.dumps(report,ensure_ascii=False,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--records',type=Path,default=ROOT/'runtime/verification/native-records');p.add_argument('--output',type=Path,default=ROOT/'runtime/verification/axis-assessment.json');args=p.parse_args();assess(args.records,args.output)
