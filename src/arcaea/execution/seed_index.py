"""Recover chart-to-plan references without copying or trusting old reports.

Saved quality only orders candidates. Every consumer must independently check
contacts against the current AFF and engine before accepting a historical plan.
"""
import argparse
import gzip
import json
import os
import re
import sqlite3
from collections import defaultdict, deque
from datetime import datetime, timezone
from pathlib import Path

INDEX_PATH = Path('data/execution-seeds.json')


def read_plan(path):
    with (gzip.open(path, 'rt') if path.suffix == '.gz' else path.open()) as stream:
        return json.load(stream)


def saved_quality(plan):
    report = plan.get('report') or {}
    policy = plan.get('fingerPolicy') or {}
    issues = len(report.get('issues') or [])
    ambiguities = len((report.get('timelineAudit') or {}).get('ambiguities') or [])
    clean = (report.get('status') == 'valid' and issues == ambiguities == 0
             and policy.get('accepted') is True and policy.get('fingerScopeSupported') is True)
    return dict(savedClean=clean, statusHint=report.get('status'), issuesHint=issues,
                ambiguitiesHint=ambiguities)


def priority(candidate):
    tier = 0 if candidate.get('savedClean') else 1 if candidate.get('statusHint') == 'valid' else 2
    errors = candidate.get('issuesHint')
    ambs = candidate.get('ambiguitiesHint')
    errors = errors if isinstance(errors, int) else 100000
    ambs = ambs if isinstance(ambs, int) else 100000
    match = re.search(r'goal-b-react(\d+)', candidate['path'])
    return (tier, errors + ambs, errors, -int(match.group(1)) if match else 0, candidate['path'])


def rebuild(root, progress=None):
    root = Path(root).resolve()
    corpus = json.loads((root / 'data/corpus.json').read_text())
    ids = {row['id'] for row in corpus}
    slugs = {cid.replace(':', '--'): cid for cid in ids}
    candidates = {cid: {} for cid in ids}
    owners_by_key = defaultdict(set)
    historical = defaultdict(list)
    blueprints = defaultdict(list)
    errors, missing = [], set()
    cache_dependencies = []
    artifact_paths = defaultdict(set)
    relocated = {}
    notify = progress or (lambda message: None)

    def relative(path):
        try:
            return str(path.relative_to(root))
        except ValueError:
            return str(path)

    def add(cid, path, source, hints=None):
        if cid not in ids:
            return
        path = Path(path).resolve()
        if not path.is_file():
            missing.add(str(path))
            return
        key = relative(path)
        entry = candidates[cid].setdefault(key, dict(path=key, sources=[]))
        if source not in entry['sources']:
            entry['sources'].append(source)
        if hints:
            # An actual saved report takes precedence over manifest hints.
            if 'savedClean' in hints or 'savedClean' not in entry:
                entry.update(hints)

    def item(row, source, data_dir):
        cid = row.get('id')
        if cid not in ids:
            return
        keys = row.get('artifacts') or {}
        if keys.get('judgment'):
            owners_by_key[keys['judgment']].add(cid)
        key = keys.get('execution')
        if key:
            owners_by_key[key].add(cid)
            hints = dict(statusHint=row.get('status'),
                         issuesHint=(row.get('counts') or {}).get('error'),
                         ambiguitiesHint=row.get('dyeAmbiguities'))
            declared = data_dir / 'cache/execution' / f'{key}.json.gz'
            targets = [p for p in artifact_paths[key] if p.is_file()]
            if declared.is_file():
                targets.append(declared)
            if targets:
                if not declared.is_file():
                    relocated[str(declared)] = sorted(str(p) for p in targets)
                for target in set(targets):
                    add(cid, target, source, hints)
            else:
                add(cid, declared, source, hints)

    db_paths = [p for p in [root / 'data/index.sqlite3', *sorted((root / 'runs').rglob('index.sqlite3'))]
                if p.exists()]
    for db_path in db_paths:
        with sqlite3.connect(db_path.as_uri() + '?mode=ro', uri=True) as db:
            tables = {row[0] for row in db.execute("SELECT name FROM sqlite_master WHERE type='table'")}
            if not {'artifacts', 'run_items'} <= tables:
                continue
            records = list(db.execute("SELECT key,path,dependencies FROM artifacts WHERE stage='execution'"))
            cache_dependencies.extend(records)
            for key, path, _ in records:
                artifact_paths[key].add(Path(path))
    for db_path in db_paths:
        with sqlite3.connect(db_path.as_uri() + '?mode=ro', uri=True) as db:
            tables = {row[0] for row in db.execute("SELECT name FROM sqlite_master WHERE type='table'")}
            if not {'artifacts', 'run_items'} <= tables:
                continue
            for run, result in db.execute('SELECT run_id,result FROM run_items'):
                item(json.loads(result), relative(db_path) + ':' + run, db_path.parent)
    cache_dependencies = sorted(set(cache_dependencies))
    notify(f'SQLite read: {len(cache_dependencies)} execution records from {len(db_paths)} registries')

    for path in sorted((root / 'runs').rglob('manifest.json')):
        try:
            data = json.loads(path.read_text())
            data_dir = Path(data.get('dataDirectory', root / 'data'))
            if not data_dir.is_absolute():
                data_dir = root / data_dir
            for row in data.get('rows', []):
                item(row, relative(path), data_dir)
        except (OSError, ValueError, TypeError) as exc:
            errors.append(dict(path=relative(path), error=str(exc)[:200]))
    notify('Manifest references restored')

    # Repairs may depend on earlier execution artifacts rather than directly on
    # judgments. Follow the registered graph through every generation.
    anchored = set(owners_by_key)
    children = defaultdict(set)
    for key, _, dependencies in cache_dependencies:
        for parent in json.loads(dependencies):
            children[parent].add(key)
    pending = deque(owners_by_key)
    while pending:
        parent = pending.popleft()
        for child in children.get(parent, ()):
            if child in anchored:
                continue
            gained = owners_by_key[parent] - owners_by_key[child]
            if gained:
                owners_by_key[child].update(gained)
                pending.append(child)

    unattributed = set()
    for key, path, dependencies in cache_dependencies:
        owners = owners_by_key.get(key, ())
        for cid in owners:
            add(cid, path, 'sqlite-dependency:' + key)
        if not owners:
            unattributed.add(key)
    notify(f'Cache dependencies restored; unattributed={len(unattributed)}')

    # Scan names first, then parse only chart-addressed files. Hashed cache
    # payloads are linked above, avoiding a multi-GiB decompression pass.
    parsed_plans = 0
    for path in sorted((root / 'runs').rglob('*.json.gz')):
        if path.parent.name in {'features', 'judgment', 'entry-control', 'multi-evidence',
                                'local', 'dependency', 'burst', 'memory', 'multi-geometry',
                                'role-context', 'endurance', 'density', 'reading', 'rhythm'}:
            continue
        cid = slugs.get(path.name.split('.')[0])
        if cid is None and path.name == 'execution.json.gz':
            cid = next((slugs[p.name] for p in path.parents if p.name in slugs), None)
        if cid is None:
            continue
        try:
            plan = read_plan(path)
            if isinstance(plan, dict) and plan.get('contacts'):
                add(cid, path, 'named-plan', saved_quality(plan))
                parsed_plans += 1
                if parsed_plans % 250 == 0:
                    notify(f'Named execution plans read: {parsed_plans}')
        except (OSError, ValueError, TypeError) as exc:
            errors.append(dict(path=relative(path), error=str(exc)[:200]))
    notify(f'Named execution plans restored: {parsed_plans}')

    for path in sorted((root / 'runs').glob('goal-b-react*/sweep*.json')):
        data = json.loads(path.read_text())
        for row in data.get('rows', []):
            if row.get('id') in ids and row.get('legal') is True:
                historical[row['id']].append(relative(path))
    for path in sorted((root / 'runs').glob('goal-b-react*/*blueprint.md')):
        text = path.read_text()
        for cid in ids:
            if cid in text or cid.replace(':', '--') in text:
                blueprints[cid].append(relative(path))

    rows = []
    for cid in sorted(ids):
        entries = sorted(candidates[cid].values(), key=priority)
        rows.append(dict(id=cid, candidates=entries,
                         historicalLegalRecords=historical[cid], blueprintReferences=blueprints[cid]))
    return dict(format='execution-seed-index/1', createdUTC=datetime.now(timezone.utc).isoformat(),
                reportPolicy='Saved reports order candidates only; current independent check is required.',
                counts=dict(charts=len(ids), indexedCharts=sum(bool(r['candidates']) for r in rows),
                            candidates=sum(len(r['candidates']) for r in rows),
                            savedCleanCharts=sum(any(c.get('savedClean') for c in r['candidates']) for r in rows),
                            missingPaths=len(missing), relocatedReferences=len(relocated),
                            readErrors=len(errors), unattributedArtifacts=len(unattributed)),
                rows=rows, missingPaths=sorted(missing), readErrors=errors,
                relocatedReferences=relocated, unattributedArtifacts=sorted(unattributed))


def write_index(root, data):
    path = Path(root) / INDEX_PATH
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + f'.{os.getpid()}.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, separators=(',', ':')) + '\n')
    temporary.replace(path)
    return path


def load_index(root):
    root = Path(root).resolve()
    path = root / INDEX_PATH
    if not path.exists():
        write_index(root, rebuild(root))
    data = json.loads(path.read_text())
    if data.get('format') != 'execution-seed-index/1':
        raise ValueError('Unsupported execution seed index format')
    return {row['id']: [(c['path'], root / c['path']) for c in row['candidates']
                        if (root / c['path']).is_file()] for row in data['rows']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[3])
    args = parser.parse_args()
    data = rebuild(args.root, progress=lambda message: print(message, flush=True))
    path = write_index(args.root, data)
    print(json.dumps(dict(index=str(path), **data['counts']), ensure_ascii=False))


if __name__ == '__main__':
    main()
