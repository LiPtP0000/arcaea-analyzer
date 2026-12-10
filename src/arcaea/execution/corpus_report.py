"""Read-only regression report for current records and legacy compressed plans."""
import argparse
from collections import Counter
import gzip
import json
from pathlib import Path

from arcaea.execution.corpus_runner import (
    aggregate_records, chart_record, plan_telemetry, runtime_diagnostics, summarize,
)


def load_run(directory):
    directory = Path(directory)
    summary = json.loads((directory / 'summary.json').read_text())
    rows = {r['id']: r for r in summary.get('rows', [])}
    records = {}
    path = directory / 'records.jsonl'
    if path.exists():
        with path.open() as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                    records[row['id']] = chart_record(row)
                except (ValueError, KeyError, TypeError):
                    continue
    # Some older summaries omitted rows. Recover chart IDs from the plan slugs.
    for plan_path in sorted((directory / 'plans').glob('*.json.gz')):
        cid = ':'.join(plan_path.name[:-8].rsplit('--', 1))
        rows.setdefault(cid, dict(id=cid))
    # Load one plan at a time; keep memory bounded to one decompressed plan.
    for cid, row in sorted(rows.items()):
        if cid in records:
            continue
        enriched = dict(row)
        plan_path = directory / 'plans' / (cid.replace(':', '--') + '.json.gz')
        try:
            with gzip.open(plan_path, 'rt') as stream:
                plan = json.load(stream)
            enriched = dict(summarize(cid, plan, row.get('seconds') or 0), **plan_telemetry(plan))
            enriched.update(runtime_diagnostics(plan, row.get('seconds') or 0, row.get('cpuSeconds') or 0))
            # Recorded verdicts and timing are authoritative for the original run.
            enriched.update(row)
            if 'seconds' not in row:
                enriched['seconds'] = None
            if 'cpuSeconds' not in row:
                enriched['cpuSeconds'] = None
            del plan
        except (OSError, ValueError, EOFError, TypeError):
            pass
        records[cid] = chart_record(enriched)
    return summary, dict(sorted(records.items()))


def cell(value):
    if value is None:
        return '—'
    if isinstance(value, float):
        return f'{value:.3f}'
    return str(value).replace('|', '\\|').replace('\n', ' ')


def table(headers, rows):
    return '\n'.join(['| ' + ' | '.join(map(cell, headers)) + ' |',
                      '| ' + ' | '.join('---' for _ in headers) + ' |'] +
                     ['| ' + ' | '.join(map(cell, row)) + ' |' for row in rows])


def metrics(summary, records):
    aggregate = aggregate_records(list(records.values()))
    wall = summary.get('seconds')
    values = dict(total=summary.get('total'), visited=summary.get('visited', len(records)),
                  redLineClean=summary.get('redLineClean', sum(r['redLineClear'] for r in records.values())),
                  yellowLineClear=summary.get('yellowLineClear', sum(r['yellowLineClear'] for r in records.values())),
                  softwareAccepted=summary.get('softwareAccepted', sum(r['softwareAccepted'] for r in records.values())),
                  errors=summary.get('errors', sum(bool(r['error']) for r in records.values())),
                  wallSeconds=wall,
                  chartsPerMinute=summary.get('visited', len(records)) * 60 / wall if wall else None)
    values.update({k+'Seconds': aggregate['latencyStats'][k] for k in ('p50', 'p90', 'p99', 'max')})
    values.update({(k+'Timeouts' if k != 'chartHardTimeout' else 'chartHardTimeouts'): v for k, v in aggregate['timeoutCounts'].items()})
    return values, aggregate


def witness(row):
    rules = row['issues']
    return (f"{row['id']} (E001/E006/E007={rules.get('E001',0)}/{rules.get('E006',0)}/{rules.get('E007',0)}, "
            f"amb={row['ambiguities']}, yReg={cell(row['yellowRegions'])}, s={cell(row['seconds'])})")


def manifest_ids(path):
    value = json.loads(Path(path).read_text())
    if isinstance(value, dict):
        for key in ('charts', 'items', 'inputs', 'groups'):
            if key in value:
                value = value[key]
                break
        else:
            raise ValueError(f'Unsupported manifest structure: {path}')
    if not isinstance(value, list):
        raise ValueError(f'Manifest must contain a chart list: {path}')
    ids = set()
    for item in value:
        if isinstance(item, str):
            ids.add(item)
        elif isinstance(item, dict) and 'id' in item:
            ids.add(item['id'])
        else:
            raise ValueError(f'Manifest item has no chart ID: {item!r}')
    return ids


def transitions(baseline, final, ids, field):
    wins = sorted(cid for cid in ids if cid in baseline and cid in final
                  and not baseline[cid][field] and final[cid][field])
    # A previously passing chart absent from final is also a regression.
    regressions = sorted(cid for cid in ids if cid in baseline and baseline[cid][field]
                         and (cid not in final or not final[cid][field]))
    return wins, regressions


def render_report(run, compare=None, manifest27=None, manifest42=None):
    summary, records = load_run(run)
    values, aggregate = metrics(summary, records)
    lines = ['# Execution corpus regression report', '', f'Run: `{run}`', '',
             table(['Metric', 'Value'], values.items()), '',
             'Latency percentiles use linear interpolation over measured chart wall times; timeout counters may overlap.', '',
             '## Root-cause failure buckets', '']
    failures = [r for r in records.values() if not r['softwareAccepted']]
    counts = Counter(r['rootCauseBucket'] for r in failures)
    bucket_rows = []
    for bucket, count in sorted(counts.items(), key=lambda x: (-x[1], x[0])):
        witnesses = [witness(r) for r in failures if r['rootCauseBucket'] == bucket][:5]
        bucket_rows.append([bucket, count, f'{100*count/len(failures):.1f}%', '; '.join(witnesses)])
    lines += [table(['Bucket', 'Count', 'Share of failures', 'Witness charts'], bucket_rows), '',
              'Buckets are deterministic engineering triage, not a causal proof.', '',
              '## Top-20 slowest charts', '',
              table(['Chart', 'Seconds', 'Stage seconds', 'Red', 'Yellow', 'Accepted', 'Bucket'],
                    [[r['id'], r['seconds'], '; '.join(f'{k}={cell(v)}' for k,v in sorted(r['stageSeconds'].items()) if v is not None),
                      r['redLineClear'], r['yellowLineClear'], r['softwareAccepted'], r['rootCauseBucket']]
                     for r in aggregate['latencyStats']['top20Slowest']]), '']
    baseline = None
    if compare:
        baseline_summary, baseline = load_run(compare)
        before, _ = metrics(baseline_summary, baseline)
        lines += ['## Baseline -> final comparison', '', f'Baseline: `{compare}`', '',
                  table(['Metric', 'Baseline', 'Final', 'Delta (final - baseline)'],
                        [[k, before.get(k), v, v-before[k] if isinstance(v,(int,float)) and isinstance(before.get(k),(int,float)) else None]
                         for k,v in values.items()]), '']
        transition_rows = []; any_regression = False
        ids = set(baseline) | set(records)
        for field in ('redLineClear', 'yellowLineClear', 'softwareAccepted'):
            wins, regressions = transitions(baseline, records, ids, field)
            any_regression |= bool(regressions)
            transition_rows.append([field, len(wins), ', '.join(wins) or '—', len(regressions), ', '.join(regressions) or '—'])
        lines += [table(['Check', 'New wins', 'Win IDs', 'Regressions', 'Regression IDs'], transition_rows), '',
                  '**REGRESSION DETECTED**' if any_regression else 'No pass regressions on baseline chart IDs.', '',
                  table(['Coverage', 'Count', 'Chart IDs'], [
                      ['Missing from final', len(set(baseline)-set(records)), ', '.join(sorted(set(baseline)-set(records))) or '—'],
                      ['New in final', len(set(records)-set(baseline)), ', '.join(sorted(set(records)-set(baseline))) or '—']]), '']
        old_counts = Counter(r['rootCauseBucket'] for r in baseline.values() if not r['softwareAccepted'])
        lines += [table(['Failure bucket', 'Baseline', 'Final', 'Reduction (baseline - final)'],
                        [[b, old_counts[b], counts[b], old_counts[b]-counts[b]] for b in sorted(set(old_counts)|set(counts))]), '']
    for label, path in (('27-group', manifest27), ('42-chart', manifest42)):
        if not path:
            continue
        ids = manifest_ids(path)
        missing = sorted(ids-set(records))
        subset_rows = []
        for field in ('redLineClear', 'yellowLineClear', 'softwareAccepted'):
            passing = sorted(cid for cid in ids if cid in records and records[cid][field])
            failing = sorted(ids-set(passing))
            wins, regressions = transitions(baseline, records, ids, field) if baseline is not None else ([], [])
            subset_rows.append([field, f'{len(passing)}/{len(ids)}', ', '.join(failing) or '—',
                                ', '.join(wins) or '—', ', '.join(regressions) or '—'])
        lines += [f'## {label} subset', '', f'Manifest: `{path}`; unique chart IDs: {len(ids)}.', '',
                  table(['Check', 'Pass', 'Fail or missing IDs', 'New win IDs', 'Regression IDs'], subset_rows), '',
                  'Missing final chart IDs: '+(', '.join(missing) or 'none')+'.', '']
        if baseline is not None:
            uncovered = sorted(ids-set(baseline))
            lines += ['Missing baseline chart IDs (comparison unavailable): '+(', '.join(uncovered) or 'none')+'.', '']
            if any(transitions(baseline, records, ids, field)[1] for field in ('redLineClear','yellowLineClear','softwareAccepted')):
                lines += ['**REGRESSION DETECTED in subset**', '']
    lines += ['historicalContacts: false; frozenOutputFallback: false; humanFeasibilityCertified: false.', '']
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--compare', type=Path)
    parser.add_argument('--manifest27', type=Path)
    parser.add_argument('--manifest42', type=Path)
    parser.add_argument('--out-md', type=Path)
    args = parser.parse_args(argv)
    report = render_report(args.run, args.compare, args.manifest27, args.manifest42)
    if args.out_md:
        args.out_md.write_text(report)
    print(report, end='')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
