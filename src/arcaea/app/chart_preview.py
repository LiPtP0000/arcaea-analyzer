"""Project a frozen AFF and its replay into the public 2-D drawing format."""
from collections import defaultdict
from functools import lru_cache
import gzip
from pathlib import Path
import subprocess
from threading import Lock

from arcaea.app.pipeline import configuration
from arcaea.common import json_codec as json
from arcaea.common.paths import ROOT


def preview_row(snapshot, chart_id, mode):
    if chart_id in snapshot.preview_inputs:
        row = snapshot.preview_inputs[chart_id].get(mode)
    else:
        row = snapshot.contract.get(chart_id) if mode == 'normal' else None
    latest = getattr(snapshot, 'execution_inputs', {}).get((chart_id, mode))
    return dict(row, input=latest) if row is not None and latest is not None else row


def read_artifact(path):
    with gzip.open(path, 'rb') as stream:
        return json.loads(stream.read())


def curve_fields(event):
    return {k: event[k] for k in ('x0', 'x1', 'y0', 'y1', 'curve', 'color')}


def display_only(events):
    for index, event in enumerate(events):
        kind = event['kind']
        if kind not in ('tap', 'hold', 'arc'):
            continue
        start, end = event['time'], event['end']
        noinput = event['noinput']
        base = dict(id=f'display-{index}', t0=start, t1=end, group=event['group'],
                    displayOnly=True)
        if noinput and kind in ('tap', 'hold'):
            yield dict(base, kind=kind, x=.5 * event['lane'] - .75, h=0)
        if kind != 'arc':
            continue
        if event['type'] != 'false' and start != end:
            yield dict(base, kind='trace', t0=min(start, end), t1=max(start, end),
                       reverse=start > end, arc=curve_fields(event))
        if noinput:
            # Draw optional sky notes at the position on their original carrier.
            for i, time in enumerate(event['taps']):
                yield dict(base, id=f'display-{index}-{i}', kind='sky', t0=time, t1=time,
                           carrier=[start, end], arc=curve_fields(event))
            if event['type'] == 'false' and start == end and event['color'] == 3:
                yield dict(base, kind='sky', x=(event['x0'] + event['x1']) / 2,
                           h=(1 + 4.5 * event['y0']) / 8.5,
                           width=max(1., abs(event['x1'] - event['x0']) / (3.8 / 8.5)))


def project(chart_id, mode, parsed, source, plan, quality):
    origin = source.get('timeOriginMs', 0)
    report = plan.get('report', {})
    if plan and plan.get('timeOriginMs', 0) != origin:
        raise ValueError('Frozen source and execution use different time origins')

    def absolute(time):
        return round(time + origin, 6)

    known_fingers = {f'{hand}.{finger}' for hand in ('L', 'R')
                     for finger in ('index', 'thumb', 'middle', 'ring')}
    contacts = {c['id']: dict(finger=c['finger'] if c['finger'] in known_fingers else None,
                            startMs=absolute(c['startMs']), endMs=absolute(c['endMs']))
                for c in plan.get('contacts', [])}
    hits, presses, warnings = defaultdict(list), defaultdict(list), defaultdict(set)
    judgments = {j['id']: j['source'] for j in source['judgments']}
    object_ids = {o['id'] for o in source['objects']}
    for hit in report.get('judgmentHits', []):
        if judgments.get(hit['judgment']) != hit['source'] or hit['contact'] not in contacts:
            raise ValueError('Frozen replay hit refers to a different source or missing contact')
        hits[hit['source']].append(hit)
    audit = report.get('timelineAudit', {})
    ambiguous = set()
    for item in audit.get('ambiguities', []):
        ambiguous.update(item.get('sources', []))
        if item.get('source'):
            ambiguous.add(item['source'])
    for press in audit.get('physicalInputConsumptions', []):
        if press['source'] not in object_ids or press['contact'] not in contacts:
            raise ValueError('Frozen input consumption refers to a missing object or contact')
        presses[press['source']].append(dict(contact=press['contact'], timeMs=absolute(press['timeMs']),
                                           scored=press.get('targetJudgmentHit')))
    for item in report.get('warnings', []):
        source_id = item.get('source') or judgments.get(item.get('judgment'))
        if source_id in object_ids:
            warnings[source_id].add(item['rule'])
    for item in report.get('issues', []):
        for ref in item.get('sources', []):
            source_id = judgments.get(ref, ref)
            if source_id in object_ids:
                warnings[source_id].add(item['rule'])

    notes, referenced = [], set()
    for obj in source['objects']:
        key = obj['id']
        kind = obj['kind']
        note = dict(id=key, kind='trace' if obj['auxiliary'] else kind,
                    t0=absolute(obj['timeMs']), t1=absolute(obj['endMs']), group=obj['group'],
                    x=obj['point'][0], h=obj['point'][1])
        if 'geometry' in obj:
            note['arc'] = curve_fields(obj['geometry'])
        if obj['width'] != 1:
            note['width'] = obj['width']
        if obj['auxiliary']:
            notes.append(dict(note, displayOnly=True))
            continue

        matched = sorted(hits.get(key, []), key=lambda h: (h['timeMs'], h['judgment']))
        note.update(expected=obj['judgmentCount'], hits=len(matched))
        if kind in ('tap', 'sky'):
            actual = sorted(presses.get(key, []), key=lambda p: (p['timeMs'], p['contact']))
            if actual:
                note['presses'] = actual
                referenced.update(p['contact'] for p in actual)
        else:
            runs = []
            for hit in matched:
                contact, time = hit['contact'], absolute(hit['timeMs'])
                if runs and runs[-1]['contact'] == contact:
                    runs[-1]['lastMs'] = time
                    runs[-1]['count'] += 1
                else:
                    runs.append(dict(contact=contact, firstMs=time, lastMs=time, count=1))
                referenced.add(contact)
            if runs:
                note['runs'] = runs
        if warnings.get(key):
            note['rules'] = sorted(warnings[key])
        if key in ambiguous:
            note['ambiguous'] = True
        notes.append(note)

    # Show controller changes at unambiguous source links as well as within
    # one source. A geometric link at a branch cannot establish a handoff.
    notes_by_id = {note['id']: note for note in notes if note.get('runs')}
    incoming, outgoing = defaultdict(list), defaultdict(list)
    for edge in source.get('connections', []):
        incoming[edge['to']].append(edge['from'])
        outgoing[edge['from']].append(edge['to'])
    for key, note in notes_by_id.items():
        if len(incoming[key]) != 1:
            continue
        prior = incoming[key][0]
        if len(outgoing[prior]) != 1 or prior not in notes_by_id:
            continue
        before, after = notes_by_id[prior]['runs'][-1], note['runs'][0]
        if before['contact'] != after['contact'] and before['lastMs'] <= after['firstMs']:
            note['incomingControl'] = dict(contact=before['contact'], lastMs=before['lastMs'])

    events = parsed['events']
    notes.extend(display_only(events))
    notes.sort(key=lambda o: (o['t0'], o['t1'], o['id']))
    timing = [dict(timeMs=e['time'], bpm=e['bpm'], beats=e['beats'], group=e['group'])
              for e in events if e['kind'] == 'timing']
    timing.sort(key=lambda t: t['timeMs'])
    return dict(format='arcaea-chart-preview/1', chartId=chart_id, mode=mode,
                startMs=min(0, *(o['t0'] for o in notes)), endMs=max(1, *(o['t1'] for o in notes)),
                timeOriginMs=origin, replayAvailable=bool(report), qualityTier=quality.get('tier'),
                notes=notes, contacts={key: contacts[key] for key in sorted(referenced)}, timing=timing)


def build_preview(chart_id, mode, row):
    folder = Path(row['input'])
    binary = ROOT / configuration()['server']
    if not binary.is_file():
        raise ValueError('谱面预览需要原生 AFF 解析器，请先运行 ./analyzer build')
    parsed = subprocess.run([str(binary), 'parse', '--root', str(ROOT),
                             '--file', str((folder / 'chart.aff').resolve())],
                            cwd=ROOT, capture_output=True, check=True, timeout=10)
    source = read_artifact(folder / 'source.json.gz')
    plan_file = folder / 'execution.json.gz'
    plan = read_artifact(plan_file) if plan_file.is_file() else {}
    preview = project(chart_id, mode, json.loads(parsed.stdout), source, plan, row['quality'])
    return (json.dumps(preview, ensure_ascii=False, allow_nan=False, separators=(',', ':')) + '\n').encode()


class PreviewCache:
    def __init__(self, snapshot):
        self.snapshot = snapshot
        self.lock = Lock()
        self.read = lru_cache(maxsize=8)(self._read)

    def _read(self, chart_id, mode):
        row = preview_row(self.snapshot, chart_id, mode)
        return build_preview(chart_id, mode, row) if row is not None else None

    def get(self, chart_id, mode):
        with self.lock:
            return self.read(chart_id, mode)
