"""Explicit downstream fitting; execution never imports this module."""
import copy
import gzip
from pathlib import Path

from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.common.paths import ROOT


def load(path):
    path = Path(path)
    if path.suffix == '.gz':
        with gzip.open(path, 'rb') as stream: return json.loads(stream.read())
    return json.loads(path.read_bytes())


def records(directory):
    from arcaea.app.pipeline import Registry
    manifest = load(Path(directory)/'manifest.json'); registry = Registry(manifest.get('dataDirectory'))
    try:
        result = []
        for row in manifest['rows']:
            key = row.get('artifacts', {}).get('demands')
            if row['status']!='valid' or not key: continue
            found = registry.db.execute('SELECT path FROM artifacts WHERE key=?', (key,)).fetchone()
            if not found: raise ValueError('A referenced demand artifact is missing from the index.')
            result.append((row['id'], load(found[0])))
        if not result: raise ValueError('The run contains no valid demand artifacts.')
        return manifest, result
    finally: registry.close()


def main(args):
    guard_resources()
    preliminary=load(Path(args.run)/'manifest.json')
    if not preliminary.get('bAcceptance',{}).get('accepted',False):
        raise ValueError('B acceptance is required before difficulty-model fitting or evaluation. See the run acceptance report.')
    manifest, rows = records(args.run)
    semantics = {k: rows[0][1][k] for k in ('judgmentSemantics','executionSemantics')}
    if any(any(record.get(k)!=v for k,v in semantics.items()) for _,record in rows):
        raise ValueError('Mixed input semantics in model data.')
    if args.action=='evaluate':
        if not args.model: raise ValueError('Evaluation requires --model.')
        bundle = load(args.model)
        if any(bundle.get(k)!=v for k,v in semantics.items()):
            raise ValueError('Model input semantics differ; recalibrate on the new execution plans before evaluation.')
        from arcaea.model.formulas import encode, packed, forward_encoded
        model = bundle['predictor']['riskModel']; total = model['total']
        options = forward_options(total)
        predictions = [dict(id=key, estimate=forward_encoded(packed(encode(record),model['formulas'],model['reference'],total),model['parameters'],**options)) for key,record in rows]
        atomic_json(args.output, dict(format='model-evaluation/2', semantics=semantics, sourceRun=manifest['id'], predictions=predictions))
        print(f'Model evaluation: {args.output}'); return 0
    if not args.labels or not args.calibration:
        raise ValueError('Fitting requires explicit --labels and --calibration; no execution labels are inferred.')
    calibration = load(args.calibration)
    if any(calibration.get(k)!=v for k,v in semantics.items()):
        raise ValueError('Calibration input semantics differ; calibrate mechanism units on the new plans first.')
    from arcaea.model.formulas import encode, packed
    from arcaea.model.fit_native import RiskForward
    from arcaea.model.training import fit,conversion_bounds,fit_loss_options
    import numpy as np
    labels = load(args.labels)
    if isinstance(labels,list): labels = {r['id']:r['official'] for r in labels}
    if any(key not in labels for key,_ in rows): raise ValueError('Official labels are missing for selected model rows.')
    total = calibration['total']; options = forward_options(total)
    encoded = [packed(encode(record),calibration['formulas'],calibration['reference'],total) for _,record in rows]
    converter = RiskForward(encoded, **options)
    result = fit(converter,np.array([labels[key] for key,_ in rows]),np.ones(len(rows),dtype=bool),args.ridge,parameter_bounds=conversion_bounds(total),maxiter=total.get('fitMaxIterations',500),loss=total.get('fitLoss','squared'),delta=total.get('huberDelta',.2),**fit_loss_options(total))
    bundle = dict(format='arcaea-analyzer-model/1',modelVersion='candidate-'+manifest['id'],featureVersion=rows[0][1]['risk']['version'],
                  extraction='selected-joint-plan',releaseStatus='candidate',**semantics,
                  predictor=dict(method='calibrated-risk',riskModel=dict(formulas=calibration['formulas'],reference=calibration['reference'],total=total,parameters=result['parameters'])),
                  demandReferences=calibration['reference'],training=dict(sourceRun=manifest['id'],charts=len(rows),fit=result),
                  validation=dict(status='not-evaluated',method='explicit-in-sample-fit-only'))
    atomic_json(args.output,bundle)
    print(f'Candidate model: {args.output}; active selection was not changed.'); return 0


def forward_options(total):
    return dict(aggregation=total.get('riskAggregation','sum'),coupling=total.get('fatigueCoupling','risk-mixture'),
                density_curvature=total.get('densityCurvature','linear'),combination=total.get('riskCombination','local-compound'),
                cognitive_curvature=total.get('cognitiveCurvature','shared'),curvature_mode=total.get('curvatureMode','shared'),
                mechanism_response=total.get('mechanismResponse','power'),exposure_normalization_power=total.get('exposureNormalizationPower',0.),
                multi_response=total.get('multiResponse','power'),finite_slope_axes=total.get('finiteSlopeAxes',()))
