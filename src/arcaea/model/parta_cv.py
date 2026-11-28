"""Shared development-only cross-validation harness for Part A feature studies.

Reads only the frozen 510 train / 100 validation development rows; the sealed
heldout rows are never listed by the contract and never opened. Hashes are not
used. This is a *comparison* harness (log1p + standardised ridge, group folds),
not the production fitter: use it to decide whether a new measurement carries
information, not to publish constants.

Usage:
    from arcaea.model.parta_cv import base_features, evaluate, paired
    base = base_features()                       # {chart_id: {feature: value}}
    new = {cid: dict(f, my_axis=...) for cid, f in base.items()}
    r0 = evaluate(base); r1 = evaluate(new)      # dict of MAEs + per-chart predictions
    paired(r0, r1)                               # paired bootstrap on community MAE
"""
from __future__ import annotations
import numpy as np
from arcaea.common.paths import ROOT
from arcaea.model.independent import read

CONTRACT = ROOT / 'runs/a-development-20261126-r13/contract.json'
BASE_RUN = ROOT / 'runs/a-coordination-irregular-retrain/features'
BASE_KEYS = ('density', 'occupation', 'rhythm', 'reading', 'multi_required', 'burst', 'aim', 'arc',
             'multi', 'multi_geometry', 'coordination', 'trajectory', 'endurance')


def rows():
    r = read(CONTRACT)['rows']
    if len(r) != 610 or any(x['split'] not in ('train', 'validation') for x in r):
        raise ValueError('Development contract must contain exactly the 610 non-sealed rows')
    return r


def base_features():
    """Chart-level raw features of the current development candidate (None -> 0.0)."""
    out = {}
    for r in rows():
        f = read(BASE_RUN / (r['id'].replace(':', '--') + '.json.gz'))['features']
        out[r['id']] = {k: (0.0 if f.get(k) is None else float(f[k])) for k in BASE_KEYS}
    return out


def _ridge(a, y, lam):
    a = np.c_[np.ones(len(a)), a]
    reg = np.eye(a.shape[1]) * lam
    reg[0, 0] = 0
    return np.linalg.solve(a.T @ a + reg, a.T @ y)


def evaluate(features, keys=None, seeds=range(5), lam=3.0, folds=8, log=True):
    """Grouped K-fold CV over the 610 development charts, averaged over fold seeds."""
    rs = rows()
    ids = [r['id'] for r in rs]
    keys = list(keys or next(iter(features.values())).keys())
    x = np.array([[features[i][k] for k in keys] for i in ids], float)
    if np.any(x < 0) and log:
        raise ValueError('log1p needs nonnegative features')
    if log:
        x = np.log1p(x)
    y = np.array([r['community'] if r['community'] is not None else r['official'] for r in rs], float)
    com = np.array([r['community'] is not None for r in rs])
    groups = np.array([r['group'] for r in rs])
    ug = np.unique(groups)
    preds = []
    for seed in seeds:
        perm = np.random.default_rng(seed).permutation(len(ug))
        fold = {u: i % folds for i, u in zip(range(len(ug)), ug[perm])}
        f = np.array([fold[g] for g in groups])
        p = np.zeros(len(y))
        for k in range(folds):
            tr = f != k
            mu, sd = x[tr].mean(0), x[tr].std(0) + 1e-9
            b = _ridge((x[tr] - mu) / sd, y[tr], lam)
            p[~tr] = np.c_[np.ones((~tr).sum()), (x[~tr] - mu) / sd] @ b
        preds.append(p)
    p = np.mean(preds, 0)
    err = np.abs(p - y)
    return dict(ids=ids, keys=keys, pred=p, target=y, community=com,
                communityMAE=float(err[com].mean()), officialOnlyMAE=float(err[~com].mean()),
                allMAE=float(err.mean()), perSeedCommunityMAE=[float(np.abs(q - y)[com].mean()) for q in preds])


def paired(a, b, samples=5000, seed=1):
    """Paired bootstrap of (MAE_b - MAE_a) on community and on official-only charts."""
    rng = np.random.default_rng(seed)
    out = {}
    for name, mask in (('community', a['community']), ('officialOnly', ~a['community'])):
        d = (np.abs(b['pred'] - b['target']) - np.abs(a['pred'] - a['target']))[mask]
        m = [d[rng.integers(0, len(d), len(d))].mean() for _ in range(samples)]
        out[name] = dict(n=int(mask.sum()), meanDiff=float(d.mean()), ci95=[float(v) for v in np.percentile(m, [2.5, 97.5])])
    return out
