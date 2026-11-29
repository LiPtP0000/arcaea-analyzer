"""Pure numerical P9 preprocessing, potentials and exact channel attribution.

No file, label, optimizer or active-model lookup occurs in this module. Fold
state is supplied explicitly; prediction never fits a statistic from a batch.
This module is intentionally separate from the legacy production runtime.
"""
from copy import deepcopy
import math

import numpy as np
from scipy.special import expit


GROUPS = (
    'density', 'bonus', 'burst', 'endurance', 'aim', 'technique', 'arc',
    'coordination', 'rhythm', 'visual',
)
FLOOR = .2


def _group_for(key):
    if key in ('input_rate', 'occupation_two'):
        return 'density'
    for prefix, group in (
        ('bonus', 'bonus'), ('multi', 'bonus'), ('tech', 'technique'),
        ('visual', 'visual'), ('arc', 'arc'), ('coord', 'coordination'),
        ('rhythm', 'rhythm'), ('aim', 'aim'),
    ):
        if key.startswith(prefix):
            return group
    return {'burst_same_finger': 'burst'}.get(key, key)


def _value(value):
    if value is None:
        return None
    value = float(value)
    if not math.isfinite(value):
        return None
    if value < 0:
        raise ValueError('Physical feature must be nonnegative or null')
    return value


def _training_mask(train, size):
    result = np.asarray(train, dtype=bool)
    if result.shape != (size,) or not result.any():
        raise ValueError('An explicit nonempty training mask is required')
    return result


def _positive_q90(values):
    values = np.asarray(values, dtype=float)
    selected = values[np.isfinite(values) & (values > 0)]
    return float(np.quantile(selected, .9)) if selected.size else None


def _coordinate(u, state):
    coordinate = state['coordinate']
    if coordinate == 'log1':
        return np.log1p(u) / np.log(2.)
    if coordinate == 'pow':
        power = float(state['power'])
        if power == 1.:
            return u.copy()
        return np.expm1(power * np.log1p(u)) / np.expm1(power * np.log(2.))
    raise ValueError('Dimensionless coordinate must be log1 or pow')


def _inputs(raw, ids, state):
    result = []
    for cid in ids:
        source = raw[cid]
        row = {}
        for key in state['features']:
            if key == 'bonus_instant':
                value = _value(source['bonus_event'])
                if value is not None:
                    gate = state['bonusGate']
                    if state['coordinate'] == 'legacy':
                        value = max(0., np.log1p(value) - np.log1p(gate)) / np.log1p(state['bonusScale'])
                    else:
                        value = max(0., value - gate)
                    value = float(value)
            else:
                value = _value(source.get(key))
                if value is not None and key == 'burst_same_finger':
                    value = math.sqrt(value)
            row[key] = value
        result.append(row)
    return result


def _matrix(inputs, keys):
    if not inputs:
        return np.empty((0, len(keys)), dtype=float)
    return np.asarray([
        [np.nan if row[key] is None else row[key] for key in keys]
        for row in inputs
    ], dtype=float)


def _legacy_normalized(matrix, state):
    # Preserve the old normalization and AFF-conditioned imputation operations.
    # The supplied legacy bundle has already been fitted on this training fold.
    bundle = state['legacyBundle']
    median = np.asarray(bundle['median'], dtype=float)
    scale = np.asarray(bundle['scale'], dtype=float)
    observed = np.asarray(bundle['observed'], dtype=bool)
    x = np.where(np.isfinite(matrix), matrix, median)
    expectation = bundle.get('affExpectation')
    if expectation:
        keys = state['features']
        indices = [keys.index(key) if key in keys else None for key in expectation['inputs']]
        if all(index is not None for index in indices):
            aff = matrix[:, indices]
            good = np.isfinite(aff).all(1)
            a = np.c_[
                np.ones(len(matrix)),
                np.log1p(np.nan_to_num(aff)) / np.log1p(expectation['scale']),
            ]
            for key, item in expectation['axes'].items():
                index = keys.index(key)
                missing = ~np.isfinite(matrix[:, index]) & good
                prediction = a @ np.asarray(item['coefficients'], dtype=float)
                x[missing, index] = prediction[missing]
    z = np.log1p(x) / np.log1p(scale)
    z[:, ~observed] = 0.
    return z


def _normalized(matrix, state):
    if state['coordinate'] == 'legacy':
        return _legacy_normalized(matrix, state)
    x = np.where(np.isfinite(matrix), matrix, np.asarray(state['median'], dtype=float))
    z = _coordinate(x / np.asarray(state['scale'], dtype=float), state)
    z[:, ~np.asarray(state['observed'], dtype=bool)] = 0.
    return z


def fit_state(raw, ids, train, keys, spec, legacy_model=None):
    """Fit only physical preprocessing statistics on the explicit train mask.

    ``knots`` is always a list of ``segments-1`` rows, each of length K.
    In a legacy state, the copied legacyBundle contains only requested feature
    array entries and target expectation axes; legacy conditioning-input
    availability follows the old runtime's all-inputs-present rule exactly.
    """
    train = _training_mask(train, len(ids))
    features = [key for key in keys if not (spec.get('dropOccupation') and key == 'occupation_two')]
    if not features or len(set(features)) != len(features):
        raise ValueError('A nonempty, unique feature list is required')
    coordinate = spec.get('coordinate', 'legacy')
    segments = int(spec.get('segments', 2))
    if coordinate not in ('legacy', 'log1', 'pow') or segments not in (2, 3):
        raise ValueError('Unsupported coordinate or segment count')
    power = float(spec.get('power', 1.))
    if coordinate == 'pow' and power not in (.5, .75, 1.):
        raise ValueError('Only the predeclared global powers are supported')
    state = dict(
        format='p9-preprocessing/1', features=features, coordinate=coordinate,
        power=power, segments=segments, floor=FLOOR,
        trainingCount=int(train.sum()), spec=deepcopy(spec),
    )
    if coordinate == 'legacy':
        if legacy_model is None:
            raise ValueError('Legacy normalization requires an explicit fold-fitted legacy_model')
        if segments != 2:
            raise ValueError('Legacy A0 has two segments; three-segment experiments require an explicit dimensionless coordinate')
        original_keys = legacy_model['features']
        indices = [original_keys.index(key) for key in features]
        bundle = dict(features=features)
        for name in ('median', 'scale', 'observed', 'knots'):
            bundle[name] = [deepcopy(legacy_model[name][index]) for index in indices]
        if legacy_model.get('affExpectation'):
            expectation = deepcopy(legacy_model['affExpectation'])
            expectation['axes'] = {key: value for key, value in expectation['axes'].items() if key in features}
            bundle['affExpectation'] = expectation
        preprocessing = legacy_model['inputPreprocess']['state']
        state.update(
            median=deepcopy(bundle['median']), scale=deepcopy(bundle['scale']),
            observed=deepcopy(bundle['observed']), knots=[deepcopy(bundle['knots'])],
            legacyBundle=bundle,
            bonusGate=float(preprocessing['bonusComponentRawGates'][0]),
            bonusScale=float(preprocessing['bonusComponentScales'][0]),
            scalePolicy='Exact supplied legacy fold state; original-unit floors retained only in A0 controls',
            knotPolicy='Exact supplied legacy fold knots',
            missingPolicy='Exact legacy AFF-conditioned expectation and median fallback',
        )
        return state

    event_values = np.asarray([
        np.nan if raw[cid].get('bonus_event') is None else float(raw[cid]['bonus_event'])
        for cid in ids
    ], dtype=float)
    event_training = event_values[train]
    event_training = event_training[np.isfinite(event_training)]
    if event_training.size and (event_training < 0).any():
        raise ValueError('bonus_event must be nonnegative')
    bonus_scale = _positive_q90(event_training)
    state.update(
        bonusGate=float(np.quantile(event_training, .95)) if event_training.size else 0.,
        bonusScale=float(bonus_scale) if bonus_scale is not None else 1.,
        bonusScaleAvailable=bonus_scale is not None,
        bonusScalePolicy='Training q90 of positive unthresholded bonus_event; excess receives F only once',
    )
    inputs = _inputs(raw, ids, state)
    matrix = _matrix(inputs, features)
    training = matrix[train]
    scales, medians, available = [], [], []
    for index, key in enumerate(features):
        values = training[:, index]
        values = values[np.isfinite(values)]
        scale = bonus_scale if key == 'bonus_instant' else _positive_q90(values)
        available.append(scale is not None)
        scales.append(float(scale) if scale is not None else 1.)
        medians.append(float(np.median(values)) if values.size else 0.)
    state.update(scale=scales, median=medians)
    observed = []
    for index in range(len(features)):
        values = training[:, index]
        values = values[np.isfinite(values)]
        z = _coordinate(values / scales[index], state) if values.size else np.empty(0)
        observed.append(bool(available[index] and values.size > 1 and np.ptp(z) > 1e-12))
    state['observed'] = observed
    norm = _normalized(matrix, state)
    if not np.isfinite(norm).all():
        raise ValueError('Nonfinite dimensionless coordinate')
    quantiles = [.75] if segments == 2 else [.25, .75]
    state.update(
        knots=np.quantile(norm[train], quantiles, axis=0).tolist(),
        scalePolicy='Training positive-value q90; no original-unit lower bound; unavailable scales are unused disabled-axis sentinels',
        activityPolicy='At least two finite measured training values and dimensionless F-coordinate range > 1e-12',
        knotPolicy='Linear empirical quantiles of training transformed coordinates, including zeros',
        missingPolicy='Training finite-value median; raw null remains null in inputs',
    )
    return state


def _segment_basis(norm, state):
    knot = np.asarray(state['knots'], dtype=float)
    if state['segments'] == 2:
        hinge = np.maximum(0., norm - knot[0])
        return [np.minimum(norm, knot[0]) + state['floor'] * hinge, hinge]
    h1 = np.minimum(norm, knot[0])
    h2 = np.minimum(np.maximum(0., norm - knot[0]), knot[1] - knot[0])
    h3 = np.maximum(0., norm - knot[1])
    floor = state['floor']
    return [h1 + floor * h2 + floor * h3, h2 + floor * h3, h3]


def basis(raw, ids, state):
    """Return intercept-first, segment-major design, coordinates and raw-null inputs."""
    inputs = _inputs(raw, ids, state)
    norm = _normalized(_matrix(inputs, state['features']), state)
    design = np.column_stack([np.ones(len(ids)), *_segment_basis(norm, state)])
    if not np.isfinite(design).all():
        raise ValueError('Nonfinite model basis')
    return design, norm, inputs


def curve(U, y0, gamma_hi, gamma_lo, anchors):
    """Original user mapping and all direct partials, with shape matching U.

    Anchor partials are provided even though anchors are fixed fold state.
    Parameter bounds are the optimizer's responsibility so finite differences
    may evaluate small perturbations beyond an active parameter boundary.
    """
    U = np.asarray(U, dtype=float)
    lo, hi, tau = (float(anchors[key]) for key in ('lo', 'hi', 'tau'))
    if not all(math.isfinite(value) for value in (lo, hi, tau)) or tau <= 0:
        raise ValueError('Finite anchors with tau > 0 are required')
    y0, gamma_hi, gamma_lo = float(y0), float(gamma_hi), float(gamma_lo)
    a, b = (U - hi) / tau, (lo - U) / tau
    high, low = np.logaddexp(0., a), np.logaddexp(0., b)
    sa, sb = expit(a), expit(b)
    prediction = y0 + U + gamma_hi * high - gamma_lo * low
    intercept = y0 + gamma_hi * np.logaddexp(0., -hi / tau) - gamma_lo * np.logaddexp(0., lo / tau)
    return dict(
        prediction=np.asarray(prediction),
        dY0=np.ones_like(U),
        dU=np.asarray(1. + gamma_hi / tau * sa + gamma_lo / tau * sb),
        dGammaHi=np.asarray(high), dGammaLo=np.asarray(-low),
        dHi=np.asarray(-gamma_hi / tau * sa),
        dLo=np.asarray(-gamma_lo / tau * sb),
        dTau=np.asarray((-gamma_hi * a * sa + gamma_lo * b * sb) / tau),
        intercept=float(intercept),
    )


def _potential_multiplier(U, gamma_hi, gamma_lo, anchors):
    """Stable (g(U)-g(0))/U, including its continuous zero limit."""
    U = np.asarray(U, dtype=float)
    shape = U.shape
    values = U.reshape(-1)
    lo, hi, tau = (float(anchors[key]) for key in ('lo', 'hi', 'tau'))
    a0, b0 = -hi / tau, lo / tau
    d = values / tau
    zero_limit = 1. + gamma_hi / tau * expit(a0) + gamma_lo / tau * expit(b0)
    result = np.full(values.shape, zero_limit, dtype=float)
    small = (d != 0.) & (np.abs(d) < 1e-4)
    ds = d[small]
    high_difference = np.log1p(expit(a0) * np.expm1(ds))
    low_difference = np.log1p(expit(b0) * np.expm1(-ds))
    result[small] = 1. + gamma_hi / tau * (high_difference / ds) - gamma_lo / tau * (low_difference / ds)
    large = (d != 0.) & ~small
    ul = values[large]
    high_difference = np.logaddexp(0., (ul - hi) / tau) - np.logaddexp(0., a0)
    low_difference = np.logaddexp(0., (lo - ul) / tau) - np.logaddexp(0., b0)
    result[large] = 1. + gamma_hi * (high_difference / ul) - gamma_lo * (low_difference / ul)
    return result.reshape(shape)


def _inner_sensitivity(norm, coefficients, state):
    count = len(state['features'])
    knots = np.asarray(state['knots'], dtype=float)
    floor = state['floor']
    if state['segments'] == 2:
        upper = norm >= knots[0]
        slope = np.where(upper, floor, 1.) * coefficients[:count] + upper * coefficients[count:]
    else:
        low = norm < knots[0]
        middle = (norm >= knots[0]) & (norm < knots[1])
        high = norm >= knots[1]
        slope = (
            (low + floor * middle + floor * high) * coefficients[:count]
            + (middle + floor * high) * coefficients[count:2 * count]
            + high * coefficients[2 * count:]
        )
    slope[:, ~np.asarray(state['observed'], dtype=bool)] = 0.
    return slope


def forward(raw, ids, model):
    """Predict with fixed state and return both inner and outer attributions."""
    state = model['preprocessing']
    features = model['features']
    if list(features) != list(state['features']):
        raise ValueError('Model and preprocessing feature order differ')
    design, norm, inputs = basis(raw, ids, state)
    parameters = np.asarray(model['parameters'], dtype=float)
    spec = model.get('p9Specification', {})
    anchors = model.get('outerAnchors')
    outer = bool(spec.get('outer', anchors is not None))
    count = len(features)
    inner_count = state['segments'] * count
    if parameters.shape != (1 + inner_count + (2 if outer else 0),):
        raise ValueError('Model parameter shape does not match its fixed basis')
    y0 = float(parameters[0])
    coefficients = parameters[1:1 + inner_count]
    U = design[:, 1:] @ coefficients
    inner = np.zeros((len(ids), count), dtype=float)
    for segment in range(state['segments']):
        start = segment * count
        inner = inner + design[:, 1 + start:1 + start + count] * coefficients[start:start + count]
    mapping = model.get('groupMapping') or {key: _group_for(key) for key in features}
    incidence = np.eye(len(GROUPS))[[GROUPS.index(mapping[key]) for key in features]]
    inner_channels = inner @ incidence
    sensitivity = _inner_sensitivity(norm, coefficients, state)
    if outer:
        if anchors is None:
            raise ValueError('Outer deformation requires fixed fold anchors')
        gamma_hi, gamma_lo = parameters[-2:]
        shaped = curve(U, y0, gamma_hi, gamma_lo, anchors)
        prediction, intercept = shaped['prediction'], shaped['intercept']
        multiplier = _potential_multiplier(U, gamma_hi, gamma_lo, anchors)
        outer_sensitivity = sensitivity * shaped['dU'][:, None]
    else:
        prediction = y0 + U
        intercept = y0
        multiplier = np.ones(len(ids), dtype=float)
        outer_sensitivity = sensitivity.copy()
    public_features = inner * multiplier[:, None]
    public_channels = inner_channels * multiplier[:, None]
    totals = outer_sensitivity.sum(1)
    shares = [
        (row / total).tolist() if total > 0 else [None] * count
        for row, total in zip(outer_sensitivity, totals)
    ]
    if not all(np.isfinite(values).all() for values in (prediction, public_features, public_channels, norm, U)):
        raise ValueError('Nonfinite model prediction or attribution')
    return dict(
        predictions=prediction, channels=public_channels,
        featureContributions=public_features,
        innerChannels=inner_channels, innerFeatureContributions=inner,
        normalized=norm, inputs=inputs, intercept=float(intercept), U=U,
        Z=design, attributionMultiplier=multiplier,
        localSensitivity=outer_sensitivity, innerLocalSensitivity=sensitivity,
        marginalShares=shares, marginalShareDefined=(totals > 0),
        localSensitivityCoordinate='Normalized demand z; right derivative at PWL knots',
    )
