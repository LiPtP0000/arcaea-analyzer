"""Chart-level monotone estimate from saved execution and AFF measurements."""
from collections import defaultdict

import numpy as np

from arcaea.demands.multi_evidence import same_hand_arc_control
from arcaea.model.formulas import AXES, raw_axes, summarize


SETTINGS = dict(windowSeconds=2., burstQuantile=.95, minimumArcOverlapMs=140.,
                arcSampleMs=20., arcSpeedReference=.5, leadMs=500.,
                burstCappedWindowReference=128.,
                slowVisibleMs=1800., aimDeadlineSeconds=.2, aimMinimumSeconds=.02,
                middleQuantile=.8, demandQuantile=.9, arcFrameQuantile=.98,
                rhythmMinimumGapMs=10., rhythmMaximumGapMs=2000.)
EXTRA_AXES = dict(burstSustained='burst', burstPeak='burst', density='burst',
                  slow='reading', sv='reading', late='reading', layout='reading',
                  tempo='rhythm', spacing='rhythm', mixedAim='aim',
                  aimSpeed='aim', dualSeconds='multi', dualMotion='multi',
                  extraControl='multi', actionCount='endurance', arcSeconds='arc',
                  visualSwitch='reading', aimTail='aim', arcSpeedTail='arc',
                  densePeak='burst', denseMean='burst', burstCapped='burst',
                  burstMiddle='burst', arcPeak='arc')


def mean(values):
    return float(np.mean(values)) if len(values) else 0.


def measure(branches, formulas, source, plan, settings):
    if not branches or any(not len(branch['time']) for branch in branches):
        raise ValueError('Selected-plan measurement requires observed risk windows')
    loads = summarize(branches, formulas)['intensity']
    branch_features = []
    for branch in branches:
        ledger = branch['ledger']
        q, _ = raw_axes(branch, formulas)
        # Sampling fixed, nonoverlapping windows avoids counting one run in
        # many overlapping windows. Intervening quiet windows carry zero.
        width = settings['windowSeconds'] * 1000
        bins = ((branch['time'] - branch['time'][0]) / width).astype(int)
        mass = np.bincount(bins, weights=np.sum(q[:, :, 0] * branch['presses'], axis=1))
        press = np.bincount(bins, weights=branch['presses'].sum(1))
        rate = mass / settings['windowSeconds']
        capped = -np.expm1(-rate / settings['burstCappedWindowReference'])
        reading = ledger['reading']
        spatial = ledger['readingSpatial']
        aim = ledger['aimAcquisitions']
        gaps = np.diff(ledger['onsets'])
        gaps = gaps[(gaps > settings['rhythmMinimumGapMs']) & (gaps < settings['rhythmMaximumGapMs'])]
        tempo = ledger['tempo'][:, 1]
        changes = np.abs(np.diff(np.log2(tempo))) if len(tempo) else np.array([])
        aim_bits = np.log2(1 + aim[:, 7] / aim[:, 4])
        branch_features.append(dict(
            burstSustained=float(np.quantile(rate, settings['burstQuantile'])),
            burstMiddle=float(np.quantile(rate, settings['middleQuantile'])),
            burstCapped=float(capped.mean()),
            densePeak=float(press.max() / settings['windowSeconds']),
            denseMean=float(press.mean() / settings['windowSeconds']),
            arcPeak=float(np.quantile(q[:, :, 3].max(1), settings['arcFrameQuantile'])),
            burstPeak=float(mass.max() / settings['windowSeconds']),
            density=float(np.quantile(press / settings['windowSeconds'], settings['demandQuantile'])),
            actionCount=float(press.sum()),
            arcSeconds=float(branch['arcControlMoments'][1].sum()),
            arcSpeedTail=float(np.quantile(ledger['motion'][:, 3], settings['demandQuantile'])) if len(ledger['motion']) else 0.,
            slow=mean(np.maximum(0, reading[:, 5] / settings['slowVisibleMs'] - 1)),
            sv=mean(reading[:, 3]),
            late=mean(np.maximum(0, 1 - reading[:, 2] / settings['leadMs'])),
            layout=mean(np.linalg.norm(np.diff(spatial[:, 1:3], axis=0), axis=1)),
            tempo=float(changes.sum()),
            spacing=mean(np.abs(np.diff(np.log2(gaps)))),
            visualSwitch=mean((np.diff(spatial[:, 3]) != 0) * np.linalg.norm(np.diff(spatial[:, 1:3], axis=0), axis=1)),
            aimTail=float(np.quantile(aim_bits, settings['demandQuantile'])) if len(aim_bits) else 0.,
            mixedAim=mean(aim_bits * (aim[:, 6] != 0)),
            aimSpeed=mean(aim_bits * np.sqrt(settings['aimDeadlineSeconds'] / np.maximum(aim[:, 3], settings['aimMinimumSeconds']))),
            extraControl=float(ledger['multiSamples'][:, 1] @ ledger['multiSamples'][:, 2]),
        ))
    loads.update({key: mean([b[key] for b in branch_features]) for key in branch_features[0]})
    loads['dualSeconds'], loads['dualMotion'] = same_hand_arc_control(
        source, plan, settings['minimumArcOverlapMs'], settings['arcSampleMs'],
        settings['arcSpeedReference'])
    return loads


def basis(values, references, powers):
    return np.log1p((np.asarray(values) / references) ** powers) / np.log(2.)


def predict(features, model):
    transformed = basis([features[key] for key in model['features']], model['reference'], model['powers'])
    grouped = defaultdict(float)
    for key, value in zip(model['features'], transformed * model['coefficients']):
        grouped[EXTRA_AXES.get(key, key)] += float(value)
    contributions = {axis: grouped[axis] for axis in AXES}
    base = model['intercept']
    return dict(estimate=base + sum(contributions.values()), base=base, contributions=contributions,
                contributionMethod='sum of nonnegative monotone terms by mechanism',
                reconciliationError=0.)
