"""Export public presentation JSON from the selected frozen model, serially."""
from arcaea.common import json_codec as json
import gzip
import re
import shutil
import sqlite3
from datetime import datetime, timezone
from pathlib import Path

from arcaea.common.paths import ROOT
from arcaea.app.sharing import sanitize


EXECUTION_STATUSES = ('accepted', 'red-only', 'p13-fallback')
EXECUTION_FIELDS = ('executionStatus', 'executionProvenance')


def execution_status(record):
    if record.get('executionSource') == 'p13-legacy-legal-fallback':
        return 'p13-fallback'
    return 'accepted' if record.get('softwareAccepted') is True and record.get('yellowLineClear') is True else 'red-only'


def load_execution_provenance(snapshot, provenance_path=None):
    """Follow the active deployment, never guess a release/run by name.

    Explicit paths and deployment provenance/provenancePath entries are relative
    to ROOT, like the deployment's snapshot path. Otherwise look beside the
    selected model, the snapshot, then its enclosing run. Missing files and
    missing chart records leave legacy exports unchanged.
    """
    from arcaea.app.independent_frontend import read
    if provenance_path is None and getattr(snapshot, 'execution_provenance', {}):
        return {cid: row for (cid, mode), row in snapshot.execution_provenance.items() if mode == 'normal'}
    active = read(ROOT / 'models/active.json')
    selected = ROOT / 'models' / active['modelVersion']
    deployment = read(selected / 'deployment.json')
    candidates = []
    if provenance_path is not None:
        candidates.append(ROOT / Path(provenance_path))
    else:
        for metadata in (deployment, active, snapshot.model):
            reference = metadata.get('provenancePath') or metadata.get('provenance')
            if isinstance(reference, str):
                candidates.append(ROOT / reference)
        candidates.extend((selected / 'provenance.json', snapshot.directory / 'provenance.json',
                           snapshot.directory.parent / 'provenance.json'))
    for candidate in candidates:
        if candidate.is_file():
            by_chart = read(candidate).get('byChart', {})
            if not isinstance(by_chart, dict):
                raise ValueError('Provenance byChart must be an object: ' + str(candidate))
            return by_chart
    return {}


def execution_fields(record):
    if record is None:
        return {}
    status = execution_status(record)
    return dict(executionStatus=status, executionProvenance=dict(
        status=status, source=record.get('executionSource'),
        softwareAccepted=record.get('softwareAccepted'), yellowLineClear=record.get('yellowLineClear')))


def chart_file(chart_id):
    if not re.fullmatch(r'[A-Za-z0-9_-]+:[A-Za-z0-9_-]+', chart_id):
        raise ValueError('Unsupported public chart ID: ' + chart_id)
    return chart_id.replace(':', '--') + '.json'


def preview_file(chart_id, mode):
    if mode not in ('normal', 'anomaly'):
        raise ValueError('Unsupported chart preview mode')
    return 'chart-preview/' + mode + '/' + chart_file(chart_id) + '.gz'


def public_value(value):
    value = sanitize(value, '')
    if isinstance(value, dict):
        return {k: public_value(v) for k, v in value.items() if k not in ('sourceARun', 'sourceBRun')}
    if isinstance(value, list):
        return [public_value(v) for v in value]
    if isinstance(value, str) and re.match(r'^(?:/(?:home|mnt|tmp|Users)/|[A-Za-z]:[\\/])', value):
        return '[local path omitted]'
    return value


def export_data(directory=ROOT / 'public/pages-data', provenance_path=None):
    from arcaea.app.chart_preview import build_preview, preview_row
    from arcaea.app.independent_frontend import selected_snapshot, read
    version = read(ROOT / 'models/active.json')['modelVersion']
    snapshot = selected_snapshot(index_aff=False)
    provenance = load_execution_provenance(snapshot, provenance_path)
    command = read(ROOT / 'config/frontend-a.json')['legacyCommand']
    database = ROOT / command[command.index('--state') + 1] / 'analyzer.sqlite3'
    with sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True) as db:
        db.row_factory = sqlite3.Row
        charts = []
        for row in db.execute('SELECT id, song_id, difficulty, title, official, metadata FROM charts WHERE deleted=0 ORDER BY id'):
            if row['id'] not in snapshot.rows:
                continue
            meta = json.loads(row['metadata'])
            available = row['id'] in snapshot.rows
            charts.append(dict(id=row['id'], key=row['id'], title=row['title'],
                               artist=meta.get('artist', ''), difficulty=row['difficulty'],
                               level=meta.get('level', row['official']), official=row['official'],
                               available=available,
                               qualityTier=snapshot.contract[row['id']]['quality']['tier'] if available else None))
    existing = {c['id'] for c in charts}
    charts.extend(dict(c, available=True, qualityTier=snapshot.contract[c['id']]['quality']['tier'])
                  for c in getattr(snapshot, 'preview_catalog', []) if c['id'] not in existing)
    if {c['id'] for c in charts if c['available']} != snapshot.rows.keys():
        raise ValueError('Local chart catalog is missing snapshot charts')
    for chart in charts:
        chart.update(execution_fields(provenance.get(chart['id'])))
    output = Path(directory)
    staging = output.parent / ('.' + output.name + '-staging')
    if staging.exists():
        raise ValueError('An unfinished export exists: ' + str(staging))
    staging.mkdir(parents=True)
    written = 0

    def write_bytes(name, payload):
        nonlocal written
        file = staging / name
        file.parent.mkdir(parents=True, exist_ok=True)
        if name.endswith('.gz'):
            payload = gzip.compress(payload, mtime=0)
        written += len(payload)
        if written > 500 * 1024 * 1024:
            raise ValueError('Public JSON exceeds the 500 MiB export budget')
        file.write_bytes(payload)

    def write(name, value):
        body = json.dumps(public_value(value), ensure_ascii=False, allow_nan=False, separators=(',', ':'))
        write_bytes(name, (body + '\n').encode())

    write('model.json', snapshot.model)
    write('formulas.json', snapshot.formulas)
    write('charts.json', dict(modelVersion=version, charts=charts, supported=len(snapshot.rows), total=len(charts)))
    write('trends.json', snapshot.trends())
    preview_modes = {}
    for i, chart_id in enumerate(sorted(snapshot.rows), 1):
        name = chart_file(chart_id)
        write('predict/' + name, dict(snapshot.point(chart_id), **execution_fields(provenance.get(chart_id))))
        write('explain/' + name + '.gz', snapshot.explain(chart_id))
        snapshot.explain.cache_clear()
        modes = list(snapshot.preview_inputs.get(chart_id, {'normal': None}))
        for mode in modes:
            write_bytes(preview_file(chart_id, mode), build_preview(chart_id, mode, preview_row(snapshot, chart_id, mode)))
        preview_modes[chart_id] = modes
        if i == 1 or i % 50 == 0:
            print(f'Exported {i}/{len(snapshot.rows)} charts, {written / 1024**2:.1f} MiB', flush=True)
    write('manifest.json', dict(format='arcaea-pages-data/1', modelVersion=version,
                                exportedAt=datetime.now(timezone.utc).isoformat(),
                                chartIds=sorted(snapshot.rows), chartPreviewModes=preview_modes))
    if output.exists():
        shutil.rmtree(output)
    staging.rename(output)
    print(f'Public analysis JSON: {output} ({written / 1024**2:.1f} MiB)', flush=True)
