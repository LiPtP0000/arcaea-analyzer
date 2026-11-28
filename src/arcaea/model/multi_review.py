"""Source-checked review questions, without calling the disputed multi scorer."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import hashlib
from arcaea.common import json_codec as json
from pathlib import Path

from arcaea.model.annotations import payloads
from arcaea.model.folds import song_group
from arcaea.common.runtime import DEFINITION_VERSION, guard_resources

BATCH_ID = 'multi-contact-review-001'


def validate_evidence(record, ref, evidence):
    start, end = ref['startMs'], ref['endMs']
    if not record.get('startMs', 0) <= start < end <= record['durationMs']:
        raise ValueError('Review interval is outside the source chart')
    events = [e for e in record['events'] if not e.get('noinput')]
    kind = evidence['kind']
    if kind == 'two-holds-and-high-sky-tap-candidate':
        time = evidence['timeMs']
        lanes = {e['lane'] for e in events if e['kind'] == 'hold'
                 and e['time'] + 300 <= time <= e['end'] - 300}
        sky = any(e['kind'] == 'arc' and min(e['y0'], e['y1']) >= .75
                  and time in e.get('taps', []) for e in events)
        if not start <= time < end or len(lanes) < 2 or not sky:
            raise ValueError('Missing two sustained lanes and high sky-tap source marker')
    elif kind == 'sparse-discrete-contact-control':
        if any((e['kind'] == 'hold' or e['kind'] == 'arc' and e.get('type') == 'false')
               and e['time'] < end and e['end'] > start for e in events):
            raise ValueError('Control window contains a sustained input')
        times = [e['time'] for e in events if e['kind'] == 'tap' and start <= e['time'] < end]
        times += [t for e in events if e['kind'] == 'arc' for t in e.get('taps', []) if start <= t < end]
        packets = []
        for time in sorted(times):
            if packets and time - packets[-1][0] <= 2:
                packets[-1][1] += 1
            else:
                packets.append([time, 1])
        if not 12 <= len(times) <= 35 or max(n for _,n in packets) > 2 or any(b[0]-a[0] < 150 for a,b in zip(packets,packets[1:])):
            raise ValueError('Control does not match the sparse discrete-contact sampling rule')
    else:
        raise ValueError('Unknown source evidence kind')


def review_batch(request, sources):
    if request.get('batchId') != BATCH_ID or 'targetPerAxis' in request:
        raise ValueError('Unknown or ambiguous curated batch request')
    path = PROJECT_ROOT / 'data/reference/annotation-batches' / (BATCH_ID + '.json')
    manifest = json.loads(path.read_text())
    if manifest['axis'] != 'multi' or manifest['definitionVersion'] != DEFINITION_VERSION or len(manifest['questions']) != 10:
        raise ValueError('Invalid multi review manifest')
    existing = {t['id']: t for t in payloads(request.get('tasks', []))}
    tasks, ids = [], set()
    for spec in manifest['questions']:
        groups = []
        for side in ('left', 'right'):
            guard_resources()
            ref = spec[side]
            entry = sources.get(ref['chartId'])
            if not entry or entry['chart']['song_id'] != ref['songId']:
                raise ValueError('Review chart changed or lacks a current event artifact')
            if not ref.get('difficulty') or ref.get('level') is None:
                raise ValueError('Review question lacks chart difficulty')
            record = json.loads(entry['path'].read_text())
            validate_evidence(record, ref, spec['selectionEvidence'][side])
            song = ref['songId']
            groups.append((song_group(song), song_group(song, 3, 'inner')))
        if groups[0] != groups[1] or spec['left'] == spec['right']:
            raise ValueError('Invalid review pair or cross-fold comparison')
        task = dict(axis='multi', definitionVersion=DEFINITION_VERSION, source='multi-contact-review/1',
                    batchId=BATCH_ID, scaleAnchors=False, **spec,
                    instructions='Compare only additional-finger demand and control burden; unsure is valid.')
        task['id'] = hashlib.sha256(json.dumps(task, sort_keys=True).encode()).hexdigest()[:24]
        if task['id'] in ids:
            raise ValueError('Duplicate curated question')
        ids.add(task['id'])
        if task['id'] not in existing:
            tasks.append(task)
        elif existing[task['id']] != task:
            raise ValueError('Existing review question differs from its manifest')
    return dict(format='arcaea-annotation-pilot/1', tasks=tasks, labelsGenerated=0,
                batchId=BATCH_ID, batchQuestions=10, note='Only questions; source evidence never supplies an answer.')
