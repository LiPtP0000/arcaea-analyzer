"""Validate every public chart against selected weights and scalar equations."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from arcaea.app.independent_frontend import read, selected_snapshot
from arcaea.app.pages_data import (chart_file, preview_file, public_value, EXECUTION_STATUSES,
                                   EXECUTION_FIELDS, execution_status, execution_fields, load_execution_provenance)
from arcaea.common.paths import ROOT

SAMPLES = ('testify:beyond', 'designant:future', 'tempestissimo:beyond',
           'extradimensional:eternal', 'sayonarahatsukoi:future',
           'seclusion:future', 'blacklotus:future', 'lamentrain:future', 'lamentrain:beyond')


def finite_tree(value):
    if isinstance(value, float):
        assert math.isfinite(value), 'Nonfinite JSON number'
    elif isinstance(value, dict):
        for item in value.values():
            finite_tree(item)
    elif isinstance(value, list):
        for item in value:
            finite_tree(item)


def scalar(features, model):
    """Independent scalar implementation; no matrix/design/point helper."""
    result = model['parameters'][0]
    count = len(model['features'])
    for i, key in enumerate(model['features']):
        value = features[key]
        if value is None:
            value = model['median'][i]
        assert value is not None and math.isfinite(value) and value >= 0, key
        z = (math.log1p(value / model['scale'][i]) / math.log(2.) if model.get('normalization') == 'log1-ratio' else math.log1p(value) / math.log1p(model['scale'][i])) if model['observed'][i] else 0.
        knot = model['knots'][i]
        hinge = max(0., z - knot)
        assert model['method'] == 'floored-spline'
        result += (min(z, knot) + model['upperSlopeFloor'] * hinge) * model['parameters'][i + 1]
        result += hinge * model['parameters'][count + i + 1]
    if model.get('outerCalibration'):
        calibration = model['outerCalibration']
        u1, u2, ref = calibration['anchors']
        tau = calibration['tau']
        def soft(value):
            x = value / tau
            return tau * (max(x, 0.) + math.log1p(math.exp(-abs(x))))
        energy = result - model['parameters'][0]
        result += calibration['gammaLo'] * (soft(u1-energy)-soft(u1-ref))
        result += calibration['gammaHi'] * (soft(energy-u2)-soft(ref-u2))
    return result


def validate_execution(item):
    """Optional additions: old published snapshots remain valid as-is."""
    if 'executionStatus' in item:
        assert item['executionStatus'] in EXECUTION_STATUSES, 'Unknown executionStatus'
    if 'executionProvenance' in item:
        provenance = item['executionProvenance']
        assert isinstance(provenance, dict), 'Invalid executionProvenance'
        assert set(provenance) == {'status', 'source', 'softwareAccepted', 'yellowLineClear'}
        assert provenance['status'] == item.get('executionStatus')
        assert provenance['source'] is None or isinstance(provenance['source'], str)
        assert all(provenance[key] is None or type(provenance[key]) is bool
                   for key in ('softwareAccepted', 'yellowLineClear'))
        record = dict(provenance, executionSource=provenance['source'])
        assert provenance['status'] == execution_status(record), 'Execution status contradicts provenance'
    if analysis := item.get('executionAnalysis'):
        assert item['executionStatus'] == 'accepted'
        contributions = analysis['contributions']
        assert len(contributions) == 8
        assert all(value >= -1e-8 for value in contributions.values())
        assert abs(analysis['base'] + sum(contributions.values()) - analysis['estimate']) < 1e-8


def validate(directory=ROOT / 'public/pages-data', expected_count=None):
    snapshot = selected_snapshot(index_aff=False)
    provenance = load_execution_provenance(snapshot)
    model = snapshot.model
    if expected_count is None: expected_count = len(snapshot.rows)
    assert read(directory / 'model.json') == public_value(model), 'Public model changed'
    assert read(directory / 'formulas.json') == public_value(snapshot.formulas)
    catalog = read(directory / 'charts.json')
    ids = [row['id'] for row in catalog['charts']]
    manifest = read(directory / 'manifest.json')
    assert len(ids) == len(set(ids)) == expected_count
    assert set(ids) == set(manifest['chartIds']) == snapshot.rows.keys()
    assert len(manifest['chartIds']) == expected_count
    if 'chartPreviewModes' in manifest:
        modes_by_chart = {cid: list(snapshot.preview_inputs.get(cid, {'normal': None})) for cid in ids}
        assert manifest['chartPreviewModes'] == modes_by_chart
        paths = {preview_file(cid, mode) for cid, modes in modes_by_chart.items() for mode in modes}
        assert paths == {p.relative_to(directory).as_posix() for p in (directory/'chart-preview').rglob('*.gz')}
        for cid, modes in modes_by_chart.items():
            for mode in modes:
                chart = read(directory / preview_file(cid, mode))
                assert (chart['format'],chart['chartId'],chart['mode']) == ('arcaea-chart-preview/1',cid,mode)
                assert chart['endMs'] > chart['startMs']
                assert chart['replayAvailable'] and chart['notes']
                assert all(row['contact'] in chart['contacts'] for note in chart['notes']
                           for row in note.get('presses',note.get('runs',[])))
                assert all(sum(run['count'] for run in note['runs']) == note['hits']
                           for note in chart['notes'] if 'runs' in note)
    assert catalog['total'] == catalog['supported'] == expected_count
    assert catalog['modelVersion'] == manifest['modelVersion'] == model['modelVersion']
    assert {p.name for p in (directory / 'predict').iterdir()} == {chart_file(cid) for cid in ids}
    assert {p.name for p in (directory / 'explain').iterdir()} == {chart_file(cid) + '.gz' for cid in ids}
    max_error = 0.
    execution_estimates = 0
    for row in catalog['charts']:
        cid = row['id']
        assert all(row[k] not in (None, '') for k in ('id', 'title', 'difficulty', 'level', 'official', 'qualityTier'))
        assert row['available']
        point = read(directory / 'predict' / chart_file(cid))
        trace = read(directory / 'explain' / (chart_file(cid) + '.gz'))
        finite_tree(point)
        finite_tree(trace)
        validate_execution(row)
        validate_execution(point)
        assert {key: row[key] for key in EXECUTION_FIELDS if key in row} == {
            key: point[key] for key in EXECUTION_FIELDS if key in point}, cid
        if 'executionProvenance' in point and cid in provenance:
            assert {key: point[key] for key in EXECUTION_FIELDS} == execution_fields(provenance[cid]), cid
        legacy_point = {key: value for key, value in point.items() if key not in EXECUTION_FIELDS}
        selected_point = public_value(snapshot.point(cid))
        assert legacy_point == {key: value for key, value in selected_point.items()
                                if key not in EXECUTION_FIELDS}, cid
        assert all(trace.get(key) == value for key, value in legacy_point.items() if key != 'previews'), cid
        for mode, prediction in point.get('previews', {'normal': point}).items():
            if analysis := prediction.get('executionAnalysis'):
                expected_id = cid + '__anomaly' if mode == 'anomaly' else cid
                assert analysis['id'] == expected_id, (cid, mode)
                assert analysis['official'] == (row['official'] if mode == 'normal' else None), (cid, mode)
                execution_estimates += 1
        for mode, preview in point.get('previews', {}).items():
            witness = trace['previews'][mode]
            validate_execution(preview)
            assert all(witness.get(key) == value for key, value in preview.items()), (cid, mode)
            if preview.get('previewOnly'):
                assert mode == 'anomaly' and not preview['officialComparable']
                assert 'estimate' not in preview
                continue
            assert abs(scalar(preview['features'], model) - preview['estimate']) < 1e-6
            assert preview['quality']['usable'] and witness['allSegments']
            assert preview['officialComparable'] == (mode == 'normal')
        assert point['chartId'] == trace['chartId'] == cid
        assert trace['allSegments'] and trace['segments'], cid
        assert point['quality']['usable'] and not point['quality']['missingPlan'], cid
        # Preserve undefined AFF coordinates and zero-slope marginal shares;
        # neither is a missing prediction or permission to invent a number.
        if point['affIndependentDemandIndex'] is not None:
            assert math.isfinite(point['affIndependentDemandIndex']), cid
        channels = point['groupedContributions']
        assert len(channels) == 10, cid
        error = abs(point['intercept'] + sum(channels.values()) - point['estimate'])
        max_error = max(max_error, error)
        assert error < 1e-6, cid
        assert abs(scalar(point['features'], model) - point['estimate']) < 1e-6, cid
        assert abs(trace['estimate'] - point['estimate']) < 1e-6, cid
        assert abs(trace['accountedEstimate'] - point['estimate']) < 1e-6, cid
        if cid in SAMPLES:
            print(cid, f"{point['estimate']:.9f}", point['quality']['fingerStatus'], channels)
    for file in directory.glob('*.json'):
        finite_tree(read(file))
    assert execution_estimates == len(getattr(snapshot, 'execution_analysis', {}))
    print(f"PASS: {model['modelVersion']}; {len(ids)} unique charts; no broken prediction/trace links; "
          f"{execution_estimates} execution estimates; "
          f"scalar inference and ten-channel ledger agree; max ledger error={max_error:.3g}")


if __name__ == '__main__':
    validate(Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / 'public/pages-data')
