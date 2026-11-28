"""Integrate available study caches without mutating production.

Run with package path configured: python -m arcaea.model.parta_v4_integrate --features reading,hand
Explicit overrides: --swap coordination=coordination_rate_R3 (repeatable).
"""
import argparse,copy
from pathlib import Path
import numpy as np
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json
from arcaea.model.independent import read,point_details
from arcaea.model.parta_v4_cv import OUT,data,fit_predict,evaluate,paired
from arcaea.model.parta_v4_explain import explain,LOADS,BASE

def merge_caches(features,studies,swaps=None):
    features=copy.deepcopy(features);used={};missing=[];definitions={}
    found=set()
    for name in studies:
        path=ROOT/'runs/parta-v4-studies'/name/'features.json'
        if not path.exists():missing.append(dict(study=name,reason='feature-cache-absent'));continue
        cache=read(path)
        if swaps is None and (cache.get('status')!='complete' or 'recommendedReplacements' not in cache):
            missing.append(dict(study=name,reason='evaluation-incomplete-or-recommendations-undeclared',status=cache.get('status')));continue
        choices=swaps if swaps is not None else cache['recommendedReplacements']
        choices={axis:key for axis,key in choices.items() if key in cache.get('definitions',{})}
        if not choices and not (swaps is None and cache.get('selectedAdditions')):continue
        if cache['format']!='parta-v4-features/1' or set(cache['features'])!=set(features):raise ValueError('Cache must cover precisely the 610 development IDs')
        for axis,key in choices.items():
            if key not in cache['definitions']:continue
            if axis not in features[next(iter(features))]:raise ValueError('Unknown replacement axis: '+axis)
            if axis in used:raise ValueError('Ambiguous replacement supplied by multiple caches: '+axis)
            found.add(axis)
            if not all(key in cache['features'][cid] for cid in features):raise ValueError('Cache feature coverage incomplete: '+key)
            for cid in features:features[cid][axis]=cache['features'][cid][key]
            used[axis]=dict(study=name,feature=key);definitions[axis]=cache['definitions'][key]
        additions=cache.get('selectedAdditions',[]) if swaps is None else []
        if swaps is not None and cache.get('requiresSelectedAdditions') and all(used.get(axis,{}).get('feature')==key for axis,key in cache.get('recommendedReplacements',{}).items()):
            additions=cache.get('selectedAdditions',[])
        for key in additions:
            role=cache.get('additionRoles',{}).get(key)
            if role not in LOADS:raise ValueError('Missing or invalid addition role: '+key)
            if key in features[next(iter(features))] or key in BASE:raise ValueError('Addition collides with an existing model feature: '+key)
            if key not in cache['definitions'] or not all(key in cache['features'][cid] for cid in features):raise ValueError('Incomplete additional feature: '+key)
            for cid in features:features[cid][key]=cache['features'][cid][key]
            used[key]=dict(study=name,feature=key,kind='addition',role=role);definitions[key]=cache['definitions'][key]
    if swaps is not None and set(swaps)!=found:raise ValueError('Requested cache fields not found: '+str({k:v for k,v in swaps.items() if k not in found}))
    return features,used,missing,definitions

def freeze_inputs(directory, inputs):
    """Ordinary equality makes a research result directory immutable; no hashes."""
    path=directory/'inputs.json'
    if path.exists():
        if read(path)!=inputs:raise ValueError('Research input values changed; choose a new --output directory: '+str(directory))
    else:
        if (directory/'cv').exists() and any((directory/'cv').glob('*.json')):raise ValueError('Cached folds have no frozen inputs; choose a new --output directory')
        atomic_json(path,inputs)


def integrate(studies,swaps=None,output=None,drop_replacement_anchors=False):
    rows,features,parent,old,oldmodel=data()
    data_parent=copy.deepcopy(parent)
    base_features=copy.deepcopy(features)
    features,used,missing,definitions=merge_caches(features,studies,swaps)
    role_map={k:v['role'] for k,v in used.items() if v.get('kind')=='addition'}
    parent=copy.deepcopy(parent);parent['features']+=list(role_map)
    removed_anchors={}
    if drop_replacement_anchors:
        for axis in used:
            if axis in parent['anchorReferences']:removed_anchors[axis]=parent['anchorReferences'].pop(axis)
    # Content equality keys, not hashes; never reuse stale results from another substitution.
    directory=Path(output).resolve() if output is not None else OUT/'integration'/('-'.join(studies) or 'baseline')
    protocol=dict(studies=studies,replacements=used,definitions=definitions,explicitOverrides=swaps or {},anchorPolicy=dict(removed=removed_anchors,retained=parent['anchorReferences'],replacedAxesRetainingLegacyAnchors=[k for k in used if k in parent['anchorReferences']],interpretation='Retained anchors are inherited fixed human-reference units, not new human calibration. Dimensionless hand multipliers retain original aim/burst units; new reading recognition-event conversion remains a declared unit hypothesis. Removed-anchor control uses training-fold positive p90 only.'),selectionBias='Feature aliases can have been selected on this same development set; this CV is exploratory, not nested selection or fresh validation')
    if (directory/'protocol.json').exists() and read(directory/'protocol.json')!=protocol:raise ValueError('Integration selection changed; choose a new --output directory')
    freeze_inputs(directory,dict(features=features,parentModel=parent,rows=rows))
    freeze_inputs(OUT/'reference-inputs',dict(parentModel=oldmodel,parentFeatures=old,retrainModel=data()[2],retrainFeatures=base_features,rows=rows))
    atomic_json(directory/'protocol.json',protocol)
    if not (OUT/'parent-cv.json').exists():atomic_json(OUT/'parent-cv.json',evaluate(rows,old,oldmodel,directory=OUT/'cv'/'parent'))
    if not (OUT/'retrain-cv.json').exists():atomic_json(OUT/'retrain-cv.json',evaluate(rows,data()[1],data()[2],directory=OUT/'cv'/'retrain'))
    reference=read(OUT/'retrain-cv.json');baseline=read(OUT/'parent-cv.json')
    result=evaluate(rows,features,parent,directory=directory/'cv') if used else reference
    atomic_json(directory/'cv-result.json',result)
    fit,points=fit_predict(rows,features,parent,np.array([r['split']=='train' for r in rows]))
    fit.update(featureVersion='parta-v4-integrated-study/1',formulas=copy.deepcopy(parent['formulas']),inputScopes=copy.deepcopy(parent.get('inputScopes',{})),researchOnly=True,publicationEligible=False,roleMap=role_map)
    fit['formulas']['partaV4Replacements']=dict(definitions=definitions,replacements=used,productionFormulaRendererSupported=False,precedence='Replacement definitions are authoritative for changed axes; inherited descriptors apply only to unmodified measurements')
    for axis,definition in definitions.items():fit['inputScopes'][axis]=definition
    # Changed formula keys are removed so consumers cannot mistake inherited descriptors for selected measurements.
    overrides={'coordination':('coordinationIrregular','coordinationMemory','coordinationDependency'),'reading':('readingStructural',),'rhythm':('musicalRhythm',)}
    for axis in used:
        for key in overrides.get(axis,()):fit['formulas'].pop(key,None)
    atomic_json(directory/'model.json',fit)
    records=[]
    for r,point in zip(rows,points):
        original_parent=data_parent
        original=point_details({k:base_features[r['id']].get(k) for k in original_parent['features']},original_parent)
        records.append(dict(chartId=r['id'],title=r['title'],split=r['split'],difficulty=r['id'].split(':')[-1],community=r['community'],predicted=point['estimate'],residual=point['estimate']-r['community'] if r['community'] is not None else None,explanation=explain(point,original,role_map)))
    # The named audits are resolved using non-label song metadata; ids below are their literal catalog identities.
    songlist=ROOT/'../arcaea-b50/build/aff-research/current/songlist/songlist'
    songs=read(songlist)['songs'];targets=('redandblue','gimmedablood','kissinglucifer','felis','gengaozo','temptation','worldender','hiirogekka')
    catalog={s['id'] for s in songs};auditids=[s+':'+d for s,d in [(s,'future') for s in targets if s!='worldender']+[('worldender','beyond'),('redandblue','beyond')] if s in catalog]
    audit=[r for r in records if r['chartId'] in auditids]
    top=sorted((r for r in records if r['community'] is not None),key=lambda r:(-abs(r['residual']),r['chartId']))[:10]
    ranked=[dict(name='parent',metrics=baseline['metrics']),dict(name='retrain',metrics=reference['metrics']),dict(name='integrated',metrics=result['metrics'])]
    ranked.sort(key=lambda r:r['metrics']['community'].get('mae',float('inf')))
    report=dict(protocol=protocol,skippedMissingCaches=missing,rankedCV=ranked,pairedVsParent=paired(rows,baseline,result),pairedVsRetrain=paired(rows,reference,result),failedFolds=result['failedFolds'],top10=top,audit=audit,top10Scope='Original 510/100 fixed-split fit predictions, includes training; no heldout labels',namingCorrection='Red and Blue FTR and Red and Blue and Green BYD share song id redandblue; requested Red and Blue BYD is not an additional chart',productionChanged=False)
    atomic_json(directory/'report.json',report);atomic_json(directory/'predictions.json',records)
    study_report=OUT/'report.json'
    if study_report.exists():
        overview=read(study_report);overview.setdefault('integrationRuns',{})[str(directory.relative_to(OUT)) if directory.is_relative_to(OUT) else str(directory)]=dict(report=str(directory/'report.json'),protocol=protocol,rankedCV=ranked,pairedVsParent=report['pairedVsParent'],pairedVsRetrain=report['pairedVsRetrain'],failedFolds=result['failedFolds'])
        atomic_json(study_report,overview);atomic_json(ROOT/'docs/benchmarks/parta-v4-structure.json',overview)
    print('Integration complete: '+str(directory/'report.json'),flush=True)
    return report

def main():
    p=argparse.ArgumentParser();p.add_argument('--features',default='reading,hand');p.add_argument('--swap',action='append',default=[]);p.add_argument('--drop-replacement-anchors',action='store_true',help='Predeclared sensitivity: use training-only p90 instead of inherited anchors on changed axes');p.add_argument('--output',type=Path,help='Immutable integration result directory; use a new path when input values or selection change');a=p.parse_args()
    swaps=dict(s.split('=',1) for s in a.swap)
    integrate([s for s in a.features.split(',') if s],swaps or None,a.output,a.drop_replacement_anchors)
if __name__=='__main__':main()
