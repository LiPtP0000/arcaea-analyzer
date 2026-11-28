"""Materialize a frozen study without repeating its optimization."""
import numpy as np
from arcaea.common.runtime import AXES
from arcaea.model.formulas import forward_encoded

def build(result,calibration,charts,summaries,encoded,spec,model_version):
    if [c['id'] for c in charts]!=result['charts']:raise ValueError('Bundle and study cohorts differ')
    if calibration['formulas']!=result['effectiveFormulas']:raise ValueError('Bundle and study formulas differ')
    full=result['fullFit'];total=result['effectiveTotal'];labels=np.array([c['official'] for c in charts])
    fixed={}
    for name,key in (('fatigueResponse','enduranceWeightBounds'),('compoundWeight','compoundBounds')):
        bounds=total.get(key)
        if bounds and bounds[0]==bounds[1]:fixed[name]=bounds[0]
    for axis,bounds in total.get('mechanismExponentBoundsByAxis',{}).items():
        if bounds[0]==bounds[1]:fixed['responseExponent.'+axis]=bounds[0]
    bundle=dict(format='arcaea-analyzer-model/1',modelVersion=model_version,featureVersion=spec['factsVersion'],extraction='invariant',releaseStatus='candidate',
        predictor=dict(method='calibrated-risk',riskModel=dict(formulas=calibration['formulas'],reference=calibration['reference'],total=total,parameters=full['parameters'])),
        demandReferences=calibration['reference'],readingEnvironment=dict(lightFactor=1),
        research=dict(kind='calibrated-risk',status='development',publicationEligible=False,anchorsConfirmed=True,annotationUse='Formula training',communityUsedForSelection=False),
        training=dict(charts=len(charts),songs=len({c['song_id'] for c in charts}),formulaParameterSource=result.get('formulaSource','Saved mechanism annotations'),
            fixedFormulaParameters=calibration.get('fixedFormulaParameters',{}),formulaLearningProtocol=calibration.get('headLossDefinitions',calibration.get('lossDefinition',{})),
            evidenceTimePolicy=calibration.get('evidenceTimePolicy'),learningObservation=calibration.get('learningObservation'),
            stateParameterTrainingSource=calibration.get('stateParameterTrainingSource'),totalProtocolSource=result.get('totalProtocolSource'),regularizationSource=result.get('regularizationSource'),
            formulaParameterCount=sum(len(v['optimization']['parameters']) for v in calibration['diagnostics'].values()),
            formulaParametersPerAxis={axis:len(v['optimization']['parameters']) for axis,v in calibration['diagnostics'].items()},totalParameterCount=full.get('freeParameterCount',len(full['parameters'])-len(fixed)),
            storedTotalParameterCount=len(full['parameters']),fixedTotalParameters=fixed),
        validation=dict(method='song-held-five-fold'+('-fixed-ridge-development' if result['quick'] else '-nested-three-fold'),ranking=result['ranking'],official=result['metrics'],community={k:v for k,v in result['community'].items() if k!='rows'}),
        heldOut=[dict(id=c['id'],constant=c['official'],heldOutEstimate=p) for c,p in zip(charts,result['predictions'])])
    if full.get('trainingBandCalibration') is not None:
        bundle['training']['bandCalibration']=full['trainingBandCalibration']
        bundle['training']['optimizerVerification']={k:full[k] for k in ('stationarityKind','projectedGradient','constraintViolation')}
    distributions={a:[s['intensity'][a] for s in summaries] for a in AXES};burdens={a:[s['burden'][a] for s in summaries] for a in AXES}
    details=[forward_encoded(e,full['parameters'],details=True,aggregation=total.get('riskAggregation','sum'),coupling=total.get('fatigueCoupling','risk-mixture'),density_curvature=total.get('densityCurvature','linear'),combination=total.get('riskCombination','local-compound'),cognitive_curvature=total.get('cognitiveCurvature','shared'),curvature_mode=total.get('curvatureMode','shared'),mechanism_response=total.get('mechanismResponse','power'),exposure_normalization_power=total.get('exposureNormalizationPower',0.),multi_response=total.get('multiResponse','power'),finite_slope_axes=total.get('finiteSlopeAxes',())) for e in encoded]
    if max((abs(d['estimate']-p) for d,p in zip(details,result['fullPredictions'])),default=0)>1e-8:raise ValueError('Materialized prediction differs from the fitted study')
    equivalents={a:[d['singleAxisEquivalent'][a] for d in details] for a in AXES}
    bundle['range']=dict(features={a:dict(min=min(distributions[a]),max=max(distributions[a])) for a in AXES},score=dict(min=float(labels.min()),max=float(labels.max())))
    def units(values):return {a:max(1e-9,float(np.quantile([v for v in values[a] if v>0],.95))) if any(v>0 for v in values[a]) else 1 for a in AXES}
    common=max(1.,float(np.quantile([v for values in equivalents.values() for v in values if v>0],.99)))
    bundle['display']=dict(sampleCount=len(charts),distributions=distributions,burdenDistributions=burdens,burdenReferences=units(burdens),equivalentDistributions=equivalents,equivalentReferences={a:common for a in AXES})
    return bundle
