"""Frozen numerical study inputs, shared by refitted omission branches."""
from pathlib import Path
import numpy as np
import arcaea.common.json_codec as json
from arcaea.common.runtime import atomic_json

def coordinates(total):
    result={k:total.get(k,'linear' if k=='normalization' else None)
            for k in ('normalization','densityRateReference','densityOccupationWeight')}
    result['fatigueNormalization']=total.get('fatigueNormalization','raw')
    result['basicTaskCost']=total.get('basicTaskCost',0.)
    result['taskExposureMode']=total.get('taskExposureMode','unified')
    return result

def save(path,ids,encoded,summaries,measurements,formulas,reference,total):
    path=Path(path);temporary=path.with_suffix('.partial')
    arrays={f'c{i}b{b}v{k}':a for i,chart in enumerate(encoded)
            for b,branch in enumerate(chart) for k,a in enumerate(branch)}
    with temporary.open('wb') as stream:np.savez_compressed(stream,**arrays)
    temporary.replace(path)
    atomic_json(path.with_suffix('.json'),dict(ids=ids,branches=[len(c) for c in encoded],
        values=[[len(b) for b in c] for c in encoded],summaries=summaries,measurements=measurements,
        formulas=formulas,reference=reference,coordinates=coordinates(total),
        purpose='Frozen AFF-derived inputs for one study and its refitted controls; no labels'))

def load(path,ids,formulas,reference,total):
    path=Path(path);meta=json.loads(path.with_suffix('.json').read_bytes())
    meta['coordinates'].setdefault('fatigueNormalization','raw')
    meta['coordinates'].setdefault('basicTaskCost',0.)
    meta['coordinates'].setdefault('taskExposureMode','unified')
    if any(a!=b for a,b in ((meta['ids'],ids),(meta['formulas'],formulas),
            (meta['reference'],reference),(meta['coordinates'],coordinates(total)))):return None
    with np.load(path,allow_pickle=False) as archive:
        encoded=[[tuple(archive[f'c{i}b{b}v{k}'] for k in range(meta['values'][i][b]))
                  for b in range(count)] for i,count in enumerate(meta['branches'])]
    return encoded,meta['summaries'],meta['measurements']
