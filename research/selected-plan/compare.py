"""Nested song-group validation and deployment fit for saved execution plans."""
import argparse
import itertools
import math
import pickle
from pathlib import Path

import numpy as np
from scipy.optimize import lsq_linear

from audit import read
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.model.commands import forward_options
from arcaea.model.fit_native import RiskForward
from arcaea.model.folds import song_group
from arcaea.model.formulas import AXES
from arcaea.model.selected_plan import SETTINGS, basis, predict
from arcaea.model.training import conversion_bounds, fit, fit_loss_options

BANDS = (('<9.0', 0, 9), ('9.0–9.6', 9, 9.7), ('9.7–9.9', 9.7, 10),
         ('10.0–10.6', 10, 10.7), ('10.7–10.9', 10.7, 11), ('11.0+', 11, np.inf))
BLOCKS = dict(burst=('burstSustained', 'burstMiddle', 'burstCapped', 'burstPeak'),
              perception=('slow', 'sv', 'late', 'layout', 'visualSwitch',
                          'tempo', 'spacing', 'mixedAim', 'aimTail', 'aimSpeed'),
              multi=('dualSeconds', 'dualMotion', 'extraControl'))
COMMON = (*AXES, 'actionCount', 'arcSeconds', 'arcSpeedTail', 'arcPeak',
          'density', 'densePeak', 'denseMean')


def groups(rows):
    """Close both supplied songGroup and actual song-ID equivalences."""
    parent = {}

    def root(key):
        parent.setdefault(key, key)
        while parent[key] != key:
            key = parent[key]
        return key

    for row in rows:
        a, b = sorted((root('song:' + row['id'].split(':')[0]), root('group:' + row['songGroup'])))
        parent[b] = a
    return np.array([root('song:' + row['id'].split(':')[0]) for row in rows])


def positive_reference(x):
    return np.asarray([max(.01, np.quantile(v[v > 0], .9)) if (v > 0).any() else 1.
                       for v in x.T])


def fit_additive(x, y, mask, keys, powers, ridge, top_weight, low_weight, delta):
    reference = positive_reference(x[mask])
    transformed = basis(x, reference, powers)
    design = np.column_stack((np.ones(len(x)), transformed))
    target = y[mask]
    penalty = np.column_stack((np.zeros(len(keys)), np.sqrt(ridge) * np.eye(len(keys))))
    sample_weight = 1 + top_weight * (target >= 11.) + low_weight * (target < 9.)
    training = design[mask]
    weight = np.sqrt(sample_weight)
    for iteration in range(1 if delta == 0 else 5):
        result = lsq_linear(np.vstack((training * weight[:, None], penalty)),
                            np.r_[target * weight, np.zeros(len(keys))],
                            bounds=(np.r_[-np.inf, np.zeros(len(keys))], np.inf), tol=1e-10)
        if not result.success:
            raise RuntimeError(result.message)
        if delta:
            weight = np.sqrt(sample_weight / np.hypot(1., (training @ result.x - target) / delta))
    model = dict(features=list(keys), reference=reference.tolist(), powers=list(powers),
                 intercept=float(result.x[0]), coefficients=result.x[1:].tolist(), ridge=ridge,
                 topWeight=top_weight, lowWeight=low_weight, pseudoHuberDelta=delta)
    return design @ result.x, model


def specifications(blocks):
    extra = tuple(key for block in blocks if block != 'peak-only' for key in BLOCKS[block])
    if 'peak-only' in blocks:
        extra += ('burstPeak',)
    keys = COMMON + extra
    for form, ridge, (high, low), delta in itertools.product(
            (.5, 1., 2.), (.03, .3), ((0., 0.), (3., .75), (7., .75), (12., .75)), (0., .3)):
        powers = tuple(.5 if ('burst' in blocks or 'peak-only' in blocks) and key in ('burst', 'burstPeak')
                       else form for key in keys)
        yield keys, powers, ridge, high, low, delta


def objective(y, pred):
    residual = pred - y
    absolute = np.abs(residual)
    top = y >= 11.
    ceiling = y >= 11.6
    return float(absolute.mean() + .15 * absolute[top].mean() + .20 * absolute[ceiling].mean()
                 + .10 * abs(residual[top].mean()))


def production_score(labels, predictions, baseline):
    """Prefer the lowest OOF MAE within the two high-end validation targets."""
    residual = predictions - labels
    top = labels >= 11.
    ceiling = labels >= 11.6
    top_bias = abs(residual[top].mean())
    ceiling_mae = np.abs(residual[ceiling]).mean()
    violation = (max(0., top_bias - abs(baseline['11.0+']['bias']) / 2)
                 + max(0., ceiling_mae - baseline['ceiling']['mae']))
    return float(violation), float(np.abs(residual).mean())


def select(features, labels, eligible, inner, blocks, *, score_prediction=objective):
    best = None
    for params in specifications(blocks):
        x = np.array([[f[k] for k in params[0]] for f in features])
        predictions = np.full(len(labels), np.nan)
        for fold in np.unique(inner[eligible]):
            train = eligible & (inner != fold)
            test = eligible & (inner == fold)
            estimates, _ = fit_additive(x, labels, train, *params)
            predictions[test] = estimates[test]
        score = score_prediction(labels[eligible], predictions[eligible])
        if best is None or score < best[0]:
            best = score, params, x
    return best


def reference_baseline(features, packs, rows, y, train, test, baseline, seed):
    model = baseline['predictor']['riskModel']
    if model['total']['normalization'] != 'log-unit' or model['total']['fatigueNormalization'] != 'raw':
        raise ValueError('Baseline normalization differs from the frozen audit representation')
    refs = positive_reference(np.asarray([[f[k] for k in AXES] for f, use in zip(features, train) if use]))
    options = forward_options(model['total'])

    def converter(mask):
        return RiskForward([[(np.log1p(q / refs) / np.log(2), b, h, e, c)
                             for q, b, h, e, c in packs[row['id']]]
                            for row, use in zip(rows, mask) if use], **options)

    total = model['total']
    result = fit(converter(train), y[train], np.ones(train.sum(), dtype=bool), .01,
                 initial=seed['predictor']['riskModel']['parameters'],
                 parameter_bounds=conversion_bounds(total), maxiter=total['fitMaxIterations'],
                 loss=total['fitLoss'], delta=total['huberDelta'], **fit_loss_options(total))
    if not result['success']:
        raise RuntimeError(f'Baseline failed to converge: {result["projectedGradient"]}')
    return converter(test)(result['parameters'])


def stats(errors):
    return dict(n=len(errors), mae=float(np.abs(errors).mean()), rmse=float(np.sqrt(np.mean(errors ** 2))),
                bias=float(np.mean(errors)), ge05=int(np.sum(np.abs(errors) >= .5)))


def metrics(y, values):
    return {'整体': stats((values-y)[np.isfinite(y)]),
            **{name: stats((values-y)[(lo <= y) & (y < hi)]) for name, lo, hi in BANDS}}


def paired_bootstrap(groups, before, after):
    _, indices = np.unique(groups, return_inverse=True)
    counts = np.bincount(indices)
    rng = np.random.default_rng(931)
    draws = rng.integers(len(counts), size=(4000, len(counts)))
    count = counts[draws].sum(1)

    def average(values):
        return np.bincount(indices, weights=values)[draws].sum(1) / count

    mae = average(np.abs(after) - np.abs(before))
    rmse = np.sqrt(average(after ** 2)) - np.sqrt(average(before ** 2))
    return dict(mae=np.quantile(mae, [.025, .975]).tolist(),
                rmse=np.quantile(rmse, [.025, .975]).tolist())


def run(args):
    guard_resources()
    with args.audit.open('rb') as stream:
        measures, packs = pickle.load(stream)
    old = read(args.predictions)['rows']
    baseline = read(args.baseline)
    seed = read(ROOT / 'models' / baseline['validation']['seedModel'] / 'model.json')
    features = [measures[r['id']] for r in old]
    y = np.array([np.nan if r['official'] is None else r['official'] for r in old])
    eligible = np.isfinite(y)
    group = groups(old)
    outer = np.array([song_group(g, salt='selected-plan-outer') for g in group])
    inner = np.array([song_group(g, 4, salt='selected-plan-inner') for g in group])
    variants = [(), ('burst',), ('perception',), ('multi',), ('burst', 'perception'),
                ('burst', 'multi'), ('perception', 'multi'), tuple(BLOCKS),
                ('peak-only', 'perception', 'multi')]
    candidates = {blocks: np.full(len(y), np.nan) for blocks in variants}
    base_oof = np.full(len(y), np.nan)
    nested_oof = np.full(len(y), np.nan)
    choices = []
    for fold in np.unique(outer):
        train = eligible & (outer != fold)
        test = eligible & (outer == fold)
        assert not set(group[train]) & set(group[test])
        ranked = {}
        for blocks in variants:
            score, params, x = select(features, y, train, inner, blocks)
            pred, _ = fit_additive(x, y, train, *params)
            candidates[blocks][test] = pred[test]
            ranked[blocks] = score
        chosen = min(ranked, key=ranked.get)
        choices.append(chosen)
        nested_oof[test] = candidates[chosen][test]
        print(f'Fold {fold} additive variants: {[(b, round(s, 4)) for b,s in ranked.items()]}', flush=True)
    winner = min(variants, key=lambda b: np.abs((candidates[b] - y)[eligible]).mean())
    if args.baseline_oof:
        saved = {r['id']: r for r in read(args.baseline_oof)['rows']}
        for i, row in enumerate(old):
            data = saved[row['id']]
            if data['fold'] != outer[i] or data['group'] != group[i] or data['official'] != row['official']:
                raise ValueError('Baseline OOF split differs from current grouped validation')
            if eligible[i]:
                base_oof[i] = data['baselineOOF']
    else:
        for fold in np.unique(outer):
            test = eligible & (outer == fold)
            base_oof[test] = reference_baseline(features, packs, old, y, eligible & ~test, test, baseline, seed)
            print(f'Baseline fold {fold} done', flush=True)
    if not np.isfinite(base_oof[eligible]).all():
        raise ValueError('Incomplete baseline OOF coverage')
    baseline_metrics = metrics(y, base_oof) | {'ceiling': stats((base_oof-y)[y>=11.6])}

    def deployment_score(labels, predictions):
        return production_score(labels, predictions, baseline_metrics)

    _, params, x = select(features, y, eligible, outer, winner, score_prediction=deployment_score)
    values, model = fit_additive(x, y, eligible, *params)
    fixed_oof = np.full(len(y), np.nan)
    for fold in np.unique(outer):
        test = eligible & (outer == fold)
        fitted, _ = fit_additive(x, y, eligible & ~test, *params)
        fixed_oof[test] = fitted[test]
    print(f'Winner {winner}, parameters {params[1:]}, full {metrics(y, values)}, OOF {metrics(y, candidates[winner])}', flush=True)
    for block, pred in candidates.items():
        print(block, metrics(y, pred)['整体'], flush=True)

    old_values = np.array([r['estimate'] for r in old])
    version = args.model_id or args.output.name
    rows = [r | predict(f, model) | dict(modelVersion=version,
            split='full-fit' if r['official'] is not None else 'unlabelled') for r, f in zip(old, features)]
    np.testing.assert_allclose(values, [r['estimate'] for r in rows], atol=1e-12, rtol=0)
    for key in model['features']:
        raised = [predict(dict(f, **{key: f[key] * 1.05 + 1e-6}), model)['estimate'] for f in features]
        if np.any(np.asarray(raised) < values - 1e-12):
            raise ValueError(f'Monotonicity failure for {key}')
    scalar_errors = []
    for row, f in zip(rows, features):
        scalar = model['intercept'] + sum(
            weight * math.log2(1 + (f[key] / scale) ** power)
            for key, weight, scale, power in zip(model['features'], model['coefficients'],
                                                  model['reference'], model['powers']))
        scalar_errors.append(abs(scalar - row['estimate']))
    if max(scalar_errors) > 1e-12:
        raise ValueError('Selected-plan scalar inference differs from the contribution ledger')
    paired_control = np.array([f['dualSeconds'] >= 1. for f in features]) & eligible
    report = dict(baselineOOF=metrics(y, base_oof), candidateOOF=metrics(y, candidates[winner]),
                  nestedSelectionOOF=metrics(y, nested_oof), baselineFull=metrics(y, old_values),
                  candidateFull=metrics(y, values), nestedSelections=choices, selection=winner,
                  fixedHyperparameterOOF=metrics(y, fixed_oof),
                  verification=dict(measuredPlans=len(y), labelledCharts=int(eligible.sum()),
                                    independentScalarMaxError=max(scalar_errors),
                                    monotoneChartTerms=len(y) * len(model['features'])),
                  ablations={'+'.join(b) or 'summary-only': metrics(y, p) for b, p in candidates.items()},
                  groupCount=len(set(group[eligible])),
                  observedDualArc={k: stats((p-y)[paired_control]) for k,p in
                                   [('baselineOOF', base_oof), ('candidateOOF', candidates[winner]),
                                    ('baselineFull', old_values), ('candidateFull', values)]},
                  ceiling={k: stats((p-y)[y>=11.6]) for k,p in
                           [('baselineOOF', base_oof), ('candidateOOF', candidates[winner]),
                            ('baselineFull', old_values), ('candidateFull', values),
                            ('fixedHyperparameterOOF', fixed_oof)]},
                  pairedNestedDifference95CI=paired_bootstrap(group[eligible], (base_oof-y)[eligible],
                                                              (nested_oof-y)[eligible]),
                  pairedDifference95CI=paired_bootstrap(group[eligible], (base_oof-y)[eligible],
                                                        (candidates[winner]-y)[eligible]))
    args.output.mkdir(parents=True, exist_ok=True)
    source = Path(baseline['training']['sourceRun'])
    source = source.relative_to(ROOT) if source.is_relative_to(ROOT) else source
    bundle = dict(format='arcaea-selected-plan-model/1', modelVersion=version,
                  sourceRun=str(source), predictor=model, settings=SETTINGS,
                  baseFormulas=baseline['predictor']['riskModel']['formulas'],
                  training=dict(charts=int(eligible.sum()), folds=5, innerFolds=4,
                                selection='lowest grouped OOF MAE subject to head MAE and half-baseline top bias targets',
                                objectiveWeights=dict(mae=1., topMAE=.15, ceilingMAE=.20, topBias=.10)),
                  validation=report)
    atomic_json(args.output / 'model.json', bundle)
    atomic_json(args.output / 'predictions.json', dict(rows=rows, report=report))
    atomic_json(args.output / 'audit.json', dict(report=report, rows=[
        dict(id=r['id'], official=r['official'], group=g, fold=int(fold), features=f,
             baselineFull=float(before), candidateFull=float(after),
             baselineOOF=float(o) if np.isfinite(o) else None, candidateOOF=float(n) if np.isfinite(n) else None,
             selectedHyperparametersOOF=float(fix) if np.isfinite(fix) else None,
             nestedSelectionOOF=float(ns) if np.isfinite(ns) else None)
        for r, g, fold, f, before, after, o, n, fix, ns in zip(old, group, outer, features, old_values, values,
                                                              base_oof, candidates[winner], fixed_oof, nested_oof)]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('audit', 'baseline', 'predictions', 'output'):
        parser.add_argument(name, type=Path)
    parser.add_argument('--baseline-oof', type=Path)
    parser.add_argument('--model-id', help='Artifact identity written into the bundle and prediction rows')
    run(parser.parse_args())
