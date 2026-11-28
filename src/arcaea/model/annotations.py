"""Append-only question replenishment; never generates or revises human answers."""
from collections import Counter
import hashlib
from itertools import combinations
from arcaea.common import json_codec as json
import random

from arcaea.model.folds import song_group
from arcaea.common.runtime import AXES, DEFINITION_VERSION, guard_resources


def payloads(rows):
    for row in rows:
        value = row.get('payload', row)
        yield json.loads(value) if isinstance(value, str) else value


def pair_key(task):
    return tuple(sorted((task['left']['chartId'], task['right']['chartId'])))


def replenish(request, sources):
    target = request['targetPerAxis']
    if isinstance(target, bool) or not isinstance(target, int) or not 1 <= target <= 50:
        raise ValueError('targetPerAxis must be an integer from 1 to 50')
    excluded = set(request.get('excludeAxes', ['multi']))
    if not excluded <= set(AXES):
        raise ValueError('Unknown excluded aspect')
    existing = list(payloads(request.get('tasks', [])))
    counts = Counter(t['axis'] for t in existing)
    cells = {}
    for chart_id, entry in sorted(sources.items()):
        song = entry['chart']['song_id']
        cells.setdefault((song_group(song), song_group(song, 3, 'inner')), []).append(chart_id)
    cells = {cell: ids for cell, ids in cells.items() if len(ids) > 1}
    used_charts = Counter(ref['chartId'] for task in existing for ref in (task['left'], task['right']))
    created = []

    def reference(chart_id, axis):
        guard_resources()
        entry = sources[chart_id]
        chart = entry['chart']
        record = json.loads(entry['path'].read_text())
        values, start, end = record['values'], record.get('startMs', 0), record['durationMs']
        if not values or end <= start:
            raise ValueError('Cannot select a window from empty measurements')
        # These channels only locate candidate windows, never supply an answer.
        channel = {'arc': 5, 'rhythm': 8, 'reading': 9}.get(axis, 0)
        peak = start + max(range(len(values)), key=lambda i: values[i][channel]) * record['binMs']
        begin = start if axis == 'endurance' else max(start, min(peak - 4000, end - 8000))
        finish = end if axis == 'endurance' else min(end, begin + 8000)
        metadata = chart.get('metadata', {})
        if isinstance(metadata, str):
            metadata = json.loads(metadata)
        return dict(chartId=chart_id, sha=chart['sha'], title=chart['title'], songId=chart['song_id'],
                    difficulty=chart['difficulty'], level=chart.get('level', metadata.get('level')),
                    startMs=begin, endMs=finish,
                    contextStartMs=start if axis == 'endurance' else max(start, begin - 2000))

    for axis in AXES:
        if axis in excluded:
            continue
        previous = [t for t in existing if t['axis'] == axis]
        used_pairs = {pair_key(t) for t in previous}
        outer, inner, joint = Counter(), Counter(), Counter()
        for task in previous:
            ref = task['left']
            song = sources[ref['chartId']]['chart']['song_id'] if ref['chartId'] in sources else ref.get('songId')
            if song:
                cell = (song_group(song), song_group(song, 3, 'inner'))
                outer[cell[0]] += 1; inner[cell[1]] += 1; joint[cell] += 1
        while counts[axis] < target:
            index = counts[axis]
            # Cover missing outer folds first, then underrepresented inner cells.
            ordered = sorted(cells, key=lambda cell: (outer[cell[0]], joint[cell], inner[cell[1]],
                             hashlib.sha256(f'{axis}:{index}:{cell}'.encode()).hexdigest()))
            for cell in ordered:
                ids = cells[cell].copy()
                rng = random.Random(f'{axis}:supplement/1:{index}:{cell}:{DEFINITION_VERSION}')
                rng.shuffle(ids)
                candidates = (pair for pair in combinations(ids, 2) if tuple(sorted(pair)) not in used_pairs)
                pair = min(candidates, key=lambda pair: (max(used_charts[i] for i in pair),
                           sum(used_charts[i] for i in pair)), default=None)
                if pair is not None:
                    break
            else:
                raise ValueError(f'Not enough unique within-fold chart pairs for {axis}')
            refs = [reference(chart_id, axis) for chart_id in pair]
            task = dict(axis=axis, definitionVersion=DEFINITION_VERSION, left=refs[0], right=refs[1],
                        source='definition-supplement/1', scaleAnchors=False,
                        instructions='Compare only this aspect; unsure is a valid answer.')
            task['id'] = hashlib.sha256(json.dumps(task, sort_keys=True).encode()).hexdigest()[:24]
            created.append(task)
            counts[axis] += 1; used_pairs.add(tuple(sorted(pair))); used_charts.update(pair)
            outer[cell[0]] += 1; inner[cell[1]] += 1; joint[cell] += 1
    return dict(format='arcaea-annotation-pilot/1', tasks=created, labelsGenerated=0,
                targetPerAxis=target, excludedAxes=sorted(excluded), perAxis=dict(counts),
                note='Only new questions are returned; existing tasks and human answers are preserved.')
