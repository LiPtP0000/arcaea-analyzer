"""Audit the frozen selected-plan corpus and cache its label-free measurements."""
import argparse
import gzip
import pickle
import sqlite3
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))

from arcaea.common import json_codec as json
from arcaea.common.runtime import guard_resources
from arcaea.model.formulas import encode, packed
from arcaea.model.selected_plan import SETTINGS, measure


def read(path):
    path = Path(path)
    return json.loads(gzip.decompress(path.read_bytes()) if path.suffix == '.gz' else path.read_bytes())


def extract(dataset, baseline, output):
    guard_resources()
    model = baseline['predictor']['riskModel']
    formulas, total = model['formulas'], model['total']
    reference = dict.fromkeys(model['reference'], 1.)
    features, packs = {}, {}
    with sqlite3.connect((Path(dataset['dataDirectory']) / 'index.sqlite3').as_uri() + '?mode=ro', uri=True) as db:
        for i, row in enumerate(dataset['rows'], 1):
            if not (row['softwareAccepted'] and row['yellowLineClear']):
                raise ValueError(f'Unapproved plan {row["id"]}')
            artifact, = db.execute("SELECT path FROM artifacts WHERE stage='demands' AND key=?",
                                   (row['artifacts']['demands'],)).fetchone()
            branches = encode(read(artifact))
            directory = Path(row['input'])
            features[row['id']] = measure(branches, formulas, read(directory / 'source.json.gz'),
                                          read(directory / 'execution.json.gz'), SETTINGS)
            raw = packed(branches, formulas, reference, dict(total, normalization='linear'))
            packs[row['id']] = [
                (q[keep, None, :], b[keep, None], h[keep, None], e[keep, None], c[keep, None])
                for q, b, h, e, c in raw for keep in [e > 0]]
            if i % 100 == 0:
                print(f'Measured {i}/{len(dataset["rows"])}', flush=True)
    if len(features) != dataset['coverage']:
        raise ValueError('Incomplete chart coverage')
    with output.open('xb') as stream:
        pickle.dump((features, packs), stream)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('baseline', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    extract(read(args.dataset), read(args.baseline), args.output)
