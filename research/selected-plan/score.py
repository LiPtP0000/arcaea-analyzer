"""Score fresh signed-off contacts with the configured, fixed monotone converter."""
import argparse
import math
import sqlite3
from pathlib import Path

from audit import read
from arcaea.app.pipeline import configuration
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.model.formulas import encode
from arcaea.model.selected_plan import measure, predict


def score(inputs_path, model, output):
    guard_resources()
    dataset = read(inputs_path)
    catalog = read(Path(configuration()['catalog']))
    official = {f"{row['song_id']}:{row['difficulty']}": float(row['constant'])
                for row in catalog if row.get('constant') is not None}
    rows = dataset['rows']
    if len(rows) != len({row['id'] for row in rows}) or len(rows) != dataset['coverage']:
        raise ValueError('Missing or duplicate execution inputs')
    converter = model['predictor']
    terms = list(zip(converter['features'], converter['reference'], converter['powers'],
                     converter['coefficients'], strict=True))
    if any(scale <= 0 or power <= 0 or weight < 0 for _, scale, power, weight in terms):
        raise ValueError('Expected a nonnegative, monotone converter')
    predictions = []
    database = Path(dataset['dataDirectory']) / 'index.sqlite3'
    with sqlite3.connect(database.as_uri() + '?mode=ro', uri=True) as db:
        for row in rows:
            chart_id = row['id']
            if (not row['softwareAccepted'] or not row['yellowLineClear']
                    or row['executionSource'] != 'fresh-native-dual-view' or row['reusedDemandFacts']):
                raise ValueError(f'Expected fresh accepted demand facts for {chart_id}')
            artifact, = db.execute("SELECT path FROM artifacts WHERE stage='demands' AND key=?",
                                   (row['artifacts']['demands'],)).fetchone()
            directory = Path(row['input'])
            features = measure(encode(read(artifact)), model['baseFormulas'],
                               read(directory / 'source.json.gz'), read(directory / 'execution.json.gz'),
                               model['settings'])
            estimate = predict(features, converter)
            if not math.isfinite(estimate['estimate']) or any(
                    not math.isfinite(value) or value < 0 for value in estimate['contributions'].values()):
                raise ValueError(f'Invalid prediction for {chart_id}')
            scalar = converter['intercept'] + math.fsum(
                weight * math.log2(1 + (features[key] / scale) ** power)
                for key, scale, power, weight in terms)
            error = abs(estimate['estimate'] - scalar)
            if error > 1e-10:
                raise ValueError(f'Contribution ledger differs from scalar inference for {chart_id}')
            estimate['reconciliationError'] = error
            predictions.append(dict(id=chart_id, official=official.get(chart_id),
                                    modelVersion=model['modelVersion'], **estimate))
    source = Path(dataset['sourceRun'])
    report = dict(sourceRun=str(source.relative_to(ROOT) if source.is_relative_to(ROOT) else source),
                  charts=len(predictions), method='fixed-converter-rescore',
                  maxReconciliationError=max(row['reconciliationError'] for row in predictions))
    atomic_json(output, dict(report=report, rows=predictions))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('inputs', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    config = read(ROOT / 'config/frontend-a.json')
    score(args.inputs, read(ROOT / config['executionAnalysis']['model']), args.output)
