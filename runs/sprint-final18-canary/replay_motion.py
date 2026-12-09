"""Run Motion ECO and dual nominal signoff on a saved Canary contact plan."""
import argparse
import gzip
import json
import os
import subprocess
import tempfile
import time
from pathlib import Path


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PLAN_FIELDS = ('format', 'contacts', 'inputProfile', 'timeOriginMs', 'supplement',
               'techniqueInvocations')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('chart')
    parser.add_argument('--run', type=Path, default=HERE / 'release')
    parser.add_argument('--engine', type=Path, default=ROOT / 'build/current/analyzer-engine')
    args = parser.parse_args()
    manifest = json.loads((args.run / 'manifest.json').read_text())
    chart = next((row for row in manifest if row['id'] == args.chart), None)
    if chart is None:
        parser.error('chart is absent from the run manifest')
    config = json.loads((args.run / 'engine-config.json').read_text())
    env = dict(os.environ, ARCAEA_RULES_DIR=str(ROOT / config['rules']))
    path = args.run / 'plans' / (args.chart.replace(':', '--') + '.json.gz')
    engine = args.engine.resolve()
    started = time.monotonic()
    with gzip.open(path, 'rt') as stream:
        plan = json.load(stream)
    original_yellow = plan['executionQualityMeasurements']['motionReview']['yellowRegionCount']
    with tempfile.TemporaryDirectory(prefix='motion-replay-') as directory:
        request = Path(directory) / 'request.json'
        durations = {}
        for command in ('refine', 'signoff'):
            payload = {key: plan[key] for key in PLAN_FIELDS if key in plan}
            if command == 'refine':
                payload['refinementOptions'] = {'strength': 'deep'}
            request.write_text(json.dumps(payload))
            del plan
            begin = time.monotonic()
            plan = json.loads(subprocess.check_output(
                [engine, command, chart['path'], request], env=env))
            durations[command] = round(time.monotonic() - begin, 3)
    views = [{'view': v['view'], 'passed': v['passed'],
              'issues': len(v['native']['issues']), 'scope': v['scope']['fingerScopeSupported'],
              'yellow': v['motion']['yellowRegionCount']} for v in plan['signoff']['scenarios']]
    print(json.dumps({'mode': 'saved-plan-motion-replay', 'chart': args.chart,
                      'input': str(path), 'engine': str(engine), 'inputYellow': original_yellow,
                      'views': views, 'seconds': durations, 'totalSeconds': round(time.monotonic()-started, 3)}))
    return 0 if plan['softwareAccepted'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
