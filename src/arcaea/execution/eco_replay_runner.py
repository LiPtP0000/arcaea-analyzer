"""Development-only ECO replay over fixed physical seeds."""

import argparse
import gzip
import time
from pathlib import Path

from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json
from arcaea.execution.corpus_runner import (
    add_parallel_arguments, atomic_gzip, native, replay_input, run_charts,
)


def seed_path(directory, chart_id):
    return directory / 'plans' / (chart_id.replace(':', '--') + '.json.gz')


def process_seed(item, out, *, seed_directory, saved_layout, capture, threads_per_job):
    chart_id = item['id']
    work = out / 'processes' / chart_id.replace(':', '--')
    started = time.monotonic()
    supplement = {'supplement': item['supplement']} if 'supplement' in item else {}
    if capture:
        plan = native('solve', item['path'], work=work, settings=dict(
            nativeDraftOnly=True, captureInitialLayout=True, congestion=True, **supplement))
        seed = plan['nativeInitialDraft']['physicalLayout']
        atomic_gzip(seed_path(out, chart_id), {'nativeInitialDraft': {'physicalLayout': seed}})
        return dict(id=chart_id, captured=True, seconds=time.monotonic()-started)

    with gzip.open(seed_path(seed_directory, chart_id), 'rt') as stream:
        saved = json.load(stream)
    seed = saved if saved_layout else saved.get('nativeInitialDraft', {}).get('physicalLayout')
    if not isinstance(seed, dict) or not isinstance(seed.get('contacts'), list):
        raise ValueError('Missing physical draft. Use --capture to save one or --saved-layout for a post-ECO seed.')
    plan = native('repair', item['path'], work=work, plan=replay_input(
        seed, repairOptions={'maximumSeconds': 120}, **supplement))
    repair_seconds = time.monotonic()-started
    legality = plan['legalityEco']
    refinement_started = time.monotonic()
    if legality['redLineClear'] and not plan['executionQualityMeasurements']['motionReview']['yellowLineClear']:
        plan = native('refine', item['path'], work=work, plan=replay_input(
            plan, refinementOptions={'strength': 'deep'}))
    refinement_seconds = time.monotonic()-refinement_started
    signoff_started = time.monotonic()
    plan = native('signoff', item['path'], work=work, plan=replay_input(plan))
    plan['legalityEco'] = legality
    atomic_gzip(seed_path(out, chart_id), plan)
    return dict(id=chart_id, softwareAccepted=plan['softwareAccepted'],
                issueTotal=len(plan['report']['issues']), legalityTargets=legality['remainingDefectCount'],
                fingerScopeSupported=plan['fingerPolicy']['fingerScopeSupported'],
                yellowRegions=plan['executionQualityMeasurements']['motionReview']['yellowRegionCount'],
                stageSeconds=dict(repair=repair_seconds, refine=refinement_seconds,
                                  signoff=time.monotonic()-signoff_started),
                seconds=time.monotonic()-started)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', required=True, type=Path)
    parser.add_argument('--seeds', type=Path)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--max-issues', type=int, default=5)
    parser.add_argument('--chart-id', action='append', default=[])
    stage = parser.add_mutually_exclusive_group()
    stage.add_argument('--capture', action='store_true')
    stage.add_argument('--saved-layout', action='store_true')
    add_parallel_arguments(parser)
    args = parser.parse_args()
    if args.max_issues < 0:
        parser.error('--max-issues must be nonnegative')
    protocol = json.loads((args.baseline / 'protocol.json').read_text())
    records = {row['id']: row for row in map(json.loads, (args.baseline / 'records.jsonl').read_text().splitlines())}
    inputs = {item['id']: item for item in protocol['inputs']}
    if set(args.chart_id) - inputs.keys():
        parser.error('--chart-id must reference the baseline manifest')
    ids = args.chart_id or [chart_id for chart_id, row in records.items()
                           if not chart_id.endswith('__anomaly') and not row['softwareAccepted']
                           and not row.get('error') and row['issueTotal'] <= args.max_issues]
    if not ids:
        parser.error('The selected cohort is empty')
    args.out.mkdir(parents=True, exist_ok=True)
    metadata = dict(format='eco-development-replay/1', formalAcceptance=False, inputs=ids,
                    baseline=str(args.baseline.resolve()), seeds=str((args.seeds or args.baseline).resolve()),
                    sourceStage='capture' if args.capture else 'saved-post-eco' if args.saved_layout else 'initial-draft',
                    jobs=args.jobs, threadsPerJob=args.threads_per_job)
    with (args.out / 'protocol.json').open('x') as stream:
        stream.write(json.dumps(metadata) + '\n')
    started = time.monotonic()
    rows = []
    with (args.out / 'records.jsonl').open('x', buffering=1) as log:
        for _, row in run_charts([inputs[chart_id] for chart_id in ids], args.out,
                                 jobs=args.jobs, threads_per_job=args.threads_per_job,
                                 function=process_seed, capture=args.capture, saved_layout=args.saved_layout,
                                 seed_directory=args.seeds or args.baseline):
            rows.append(row)
            log.write(json.dumps(row) + '\n')
            atomic_json(args.out / 'summary.json', dict(total=len(ids), visited=len(rows),
                captured=sum(r.get('captured', False) for r in rows),
                softwareAccepted=sum(r.get('softwareAccepted', False) for r in rows),
                errors=sum(bool(r.get('error')) for r in rows), seconds=time.monotonic()-started))
    return int(any(row.get('error') for row in rows))


if __name__ == '__main__':
    raise SystemExit(main())
