"""Prepare the selected completed P8D specification without activating it.

Requires the local frozen research inputs. Refits the fixed specification on the
610 development charts; never reads the 118 excluded charts or reruns B.
"""
import argparse
import gzip
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src'))
from arcaea.app.independent_frontend import Snapshot, read


def prepare(version):
    sys.path.insert(0, str(ROOT / 'research/p6-systematic'))
    import run as study
    study.guard()
    rows, parent = study.setup()
    ids = [r['id'] for r in rows]
    out = ROOT / 'runs/p8d-synthesis'
    chosen = study.s.read(out / 'selection-final.json')['best']
    spec = study.s.read(out / 'variants.json')[chosen]
    if spec['family'] != 'pwl' or spec['loss'] != 'all':
        raise ValueError('This deployment adapter supports the selected P8D PWL/all robust family')
    raw = study.s.read(study.P5 / 'features.json')
    for cid, delta in study.s.read(study.OUT / 'physical-features.json')['B2-rate'].items():
        raw[cid].update(delta)
    feature = spec['feature']
    if feature == 'Mbest-dual': feature = study.s.read(out / 'selection-feat.json')['dualFeature']
    for cid, delta in study.s.read(out / 'features.json')[feature].items():
        raw[cid].update(delta)
    train = study.np.ones(len(rows), bool)
    features, mapping, state = study.transformed(raw, ids, train)
    model = study.linear_fit(features, rows, train, parent, mapping)
    from arcaea.model.p8d_fit import optimize, calibrate
    z, _, _ = study.design(features, model)
    cm = study.np.array([row['community'] is not None for row in rows])
    masks = [study.np.array([row['community'] is None and row['official'] < 8 for row in rows]),
             study.np.array([row['community'] is None and 8 <= row['official'] < 9 for row in rows]),
             study.np.array([row['community'] is not None and row['community'] >= 11 for row in rows])]
    arc = study.np.zeros(z.shape[1]); j = model['features'].index('arc_fixed')
    arc[1+j] = .2; arc[1+len(model['features'])+j] = 1.
    basis = dict(z=z, train=train, rows=rows, cm=cm, start=study.np.array(model['parameters']), arc=arc,
                 cmat=study.np.array([z[mask].mean(0) for mask in masks]),
                 lower=study.np.array([b['lowerPredictionBound'] for b in model['endpointConstraints']]),
                 upper=study.np.array([b['upperPredictionBound'] for b in model['endpointConstraints']]))
    # Calibrate from the same-feature L2 full-development refit, never OOF residuals.
    calibration = calibrate(basis, basis['start'], spec['delta'])
    parameters, certificate = optimize(basis, spec, calibration, basis['start'])
    model['parameters'] = parameters.tolist()
    model['p8dSpecification'] = dict(method='p8d-synthesis/1', selected=chosen,
                                    **dict(spec, feature=feature), calibrationGamma=calibration['gamma'], certificate=certificate,
                                    airTauSeconds=.18, airCutoffSeconds=.75, arcTurnImpulse=.1, arcDualWeight=.25)
    model['auxiliaryWeight'] = .05 * calibration['gamma']
    model['featureVersion'] = model['p8dSpecification']['method']
    model['fitOptimality'] = certificate['stationarity']
    model['fitIterations'] = certificate['iterations']
    model['jointSolver'] = dict(certificate)
    predicted = z @ parameters
    targets = study.np.array([r['community'] if r['community'] is not None else r['official'] for r in rows])
    for band, mask in zip(model['endpointConstraints'], masks):
        band['trainingMeanPrediction'] = float(predicted[mask].mean())
        band['trainingBias'] = float((predicted-targets)[mask].mean())

    spec = dict(p=1., alpha=1., changes=['P8D'])
    model.update(modelVersion=version, p6Specification=dict(method='p6-systematic/1', physicalParameters=study.PARAMETERS, **spec),
                 baseMeasurement=dict(parameters=study.f.PARAMETERS, definitions=study.f.DEFINITIONS),
                 presentation=dict(method='eight-loads-plus-bonus/1', axes=study.RADAR,
                                   labels=study.LABELS, quantiles={}, percentileKnots=[0,10,20,30,40,50,60,70,80,90,95,98,100]),
                 preprocessing=state, publicationEligible=False,
                 trainingScope='Fixed P8D refit on all 610 development charts; 118 excluded charts remain unopened',
                 evaluation=dict(kind='development group OOF, 3 seeds x 8 folds; not full-refit training accuracy',
                                 metrics=study.s.read(out / (chosen + '.json'))['metrics'],
                                 limitations='Repeated development selection; no independent confirmation; bootstrap unadjusted for model search'))
    selected = ROOT / 'models' / read(ROOT / 'models/active.json')['modelVersion']
    previous = Snapshot(ROOT / read(selected / 'deployment.json')['snapshot'], read(selected / 'model.json'), index_aff=False)
    if not set(ids) <= previous.rows.keys():
        raise ValueError('The deployment and development chart contracts differ')
    destination = ROOT / 'models' / version
    snapshot = ROOT / 'runs' / ('deployment-' + version)
    if destination.exists() or snapshot.exists():
        raise ValueError('Use a new candidate ID; existing candidates are immutable')
    frozen = []
    for cid, ff in zip(ids, features):
        frozen.append(dict(id=cid, features=ff, affIndependentDemandIndex=previous.point(cid)['affIndependentDemandIndex']))
    grouped, intercept = study.r.grouped(features, model)
    expected = study.ind.predict(features, model)
    assert float(abs(grouped.sum(1) + intercept - expected).max()) < 1e-8
    assert len(model['presentation']['axes']) == 8
    for j, axis in enumerate(study.RADAR, 2):
        values = grouped[:, j]; positive = values[values > 1e-12]
        model['presentation']['quantiles'][axis] = study.np.quantile(positive, study.np.array(model['presentation']['percentileKnots']) / 100).tolist() if len(positive) else None
    # Check monotonicity, batching independence, accounting and analytic slopes.
    for ff in features[:8]:
        detail = study.ind.point_details(ff, model)
        assert abs(detail['estimate'] - detail['intercept'] - sum(detail['axisContributions'].values())) < 1e-8
        assert abs(study.ind.predict([ff], model)[0] - detail['estimate']) < 1e-8
        for key in model['features']:
            changed = dict(ff); changed[key] += 1e-5
            assert study.ind.predict([changed], model)[0] >= detail['estimate'] - 1e-9
    contract = dict(format='frozen-eight-load-deployment/1', rows=[])
    for cid in ids:
        row = dict(previous.contract[cid])
        row['featureArtifact'] = str(previous.directory / row['featureArtifact'])
        contract['rows'].append(row)
    destination.mkdir(); snapshot.mkdir()
    def write(path, value):
        path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2) + '\n')
    write(destination / 'model.json', model)
    write(destination / 'deployment.json', dict(format='independent-a-frontend-selection/1', snapshot=str(snapshot.relative_to(ROOT))))
    write(snapshot / 'model.json', model); write(snapshot / 'contract.json', contract)
    with gzip.open(snapshot / 'frozen-features.json.gz', 'wt') as stream:
        json.dump(dict(rows=frozen), stream, ensure_ascii=False, allow_nan=False)
    write(snapshot / 'preparation.json', dict(modelVersion=version, charts=len(ids), specification=spec,
          solver=model['jointSolver'], accountingPassed=True, monotonicityPassed=True,
          BChanged=False, heldoutOpened=False, activeChanged=False,
          segmentPolicy='Preserve Source/contact witnesses; new model segment contributions are unallocated, never borrowed from the previous model'))
    print(json.dumps(dict(modelVersion=version, snapshot=str(snapshot), charts=len(ids), solver=certificate)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--version', required=True)
    args = parser.parse_args()
    if not args.version or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-._' for c in args.version):
        parser.error('Invalid model ID')
    prepare(args.version)
