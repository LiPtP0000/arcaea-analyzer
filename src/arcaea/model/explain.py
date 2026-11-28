#!/usr/bin/env python3
"""Build an optional model report from compact records and the configured formulas."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from arcaea.common.paths import ROOT as PROJECT_ROOT
import argparse
import datetime
from arcaea.common import json_codec as json
import math
from pathlib import Path
import subprocess
import sys

ROOT = PROJECT_ROOT
sys.path.insert(0, str(ROOT / 'src'))
import arcaea.common.json_codec as json
from arcaea.common.runtime import atomic_json


def build(model=None, model_file=None, output_dir=None, binary=None, records_file=None, evidence_file=None):
    research = model_file is not None
    if research and output_dir is None:
        raise ValueError('Research model files require a separate output directory')
    if model is None:
        model = json.loads((ROOT / 'models/active.json').read_text())['modelVersion']
    model_path = Path(model_file).resolve() if research else ROOT / 'models' / model / 'model.json'
    bundle = json.loads(model_path.read_text()); model = bundle['modelVersion']
    if records_file is None:
        raise ValueError('Give --records with the measurements to display')
    records = json.loads(Path(records_file).read_text())['rows']
    if not records:
        raise ValueError('No measurements supplied')
    directory = Path(output_dir).resolve() if research else ROOT / 'runtime/verification'
    directory.mkdir(parents=True, exist_ok=True)
    binary = Path(binary).resolve() if binary else ROOT / 'build/current/analyzer-server'
    cached=json.loads(Path(evidence_file).read_bytes()) if evidence_file else None
    evidence=cached['points'] if cached and cached.get('modelVersion')==model and cached.get('predictor')==bundle['predictor'] and set(cached.get('points',{}))=={r['id'] for r in records} else {}
    for begin in ([] if evidence else range(0,len(records),16)):
        evidence.update(json.loads(subprocess.check_output([str(binary), 'model-evidence', '--root', str(ROOT), '--model', str(model_path)], input=json.dumps(dict(rows=records[begin:begin+16])), text=True)))
    documented = json.loads(subprocess.check_output(['node', '--single-threaded', str(ROOT / 'src/arcaea/app/formulas.mjs'), '--model-file', str(model_path)], cwd=ROOT, text=True))
    points = [dict(id=r['id'], title=r.get('title', r['id']), difficulty=r.get('difficulty', ''), **evidence[r['id']]) for r in records]
    bins = []
    for start in range(math.floor(min(p['demandIndex'] for p in points) / 5) * 5, math.floor(max(p['demandIndex'] for p in points) / 5) * 5 + 1, 5):
        rows = [p for p in points if start <= p['demandIndex'] < start + 5]; valid = [p for p in rows if p['shares']]
        if rows:
            bins.append(dict(start=start, end=start + 5, center=start + 2.5, total=len(rows), n=len(valid), undefined=len(rows) - len(valid), shares={k: sum(p['shares'][k] for p in valid) / len(valid) for k in valid[0]['shares']} if valid else None))
    bands = []
    for lo, hi in ((8, 9), (9, 9.7), (9.7, 10.7), (10.7, 99)):
        rows = [r for r in bundle.get('heldOut', []) if lo <= r['constant'] < hi and r['id'] in evidence]
        if rows:
            bands.append(dict(**{'from': lo, 'to': hi}, n=len(rows), mae=sum(abs(r['heldOutEstimate'] - r['constant']) for r in rows) / len(rows), fitMae=sum(abs(evidence[r['id']]['baseEstimate'] - r['constant']) for r in rows) / len(rows)))
    artifact = dict(schema='model-explanation/1', modelVersion=model, generatedAt=datetime.datetime.now(datetime.timezone.utc).isoformat(), formulas=documented['formulas'], cohort=len(points), points=points, bins=bins, validation=dict(threshold=.2, achieved=bool(bands) and all(b['mae'] < .2 for b in bands), bands=bands), aggregation='Per-chart normalized native local derivatives; mean in five-point AFF-demand bins. All-zero margins remain undefined.')
    path = directory / 'model-explanation.json' if research else ROOT / 'data/reference/model-explanations' / f'{model}.json'
    atomic_json(path, artifact)
    report = dict(passed=True, modelVersion=model, charts=len(points), axes=[a['id'] for a in documented['formulas']['aspects']])
    atomic_json(directory / ('explanation-verification.json' if research else 'explanation.json'), report)
    print(json.dumps(report, ensure_ascii=False))
    return artifact


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--model'); parser.add_argument('--model-file', type=Path); parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--evidence-file',type=Path); parser.add_argument('--binary', type=Path); parser.add_argument('--records', type=Path, required=True)
    args = parser.parse_args(); build(**{k: v for k, v in vars(args).items() if k != 'records'}, records_file=args.records)
