"""Label-free event/measurement encoding and training-only normalization."""
from __future__ import annotations

import hashlib
from arcaea.common import json_codec as json
from pathlib import Path

import numpy as np
import torch

KINDS = ('tap', 'hold', 'arc', 'sky', 'timing', 'camera', 'scenecontrol', 'unmodeled')
FEATURE_VERSION = 'event-tensors/2'
EVENT_DIM = 73


from arcaea.model.folds import song_group


def signed_log(value):
    return np.sign(value) * np.log1p(abs(value))


def encode(measurement, start=None, end=None):
    if measurement.get('format') != 'arcaea-event-measurements/1':
        raise ValueError('Incompatible measurement format')
    duration = float(measurement['durationMs'])
    chart_start = float(measurement.get('startMs', 0))
    start = max(chart_start, float(chart_start if start is None else start))
    end = min(duration, float(duration if end is None else end))
    if not start < end:
        raise ValueError('Empty time selection')
    width = float(measurement['binMs'])
    values = np.asarray(measurement['values'], dtype=np.float32)
    if values.ndim != 2 or not len(values) or not np.isfinite(values).all():
        raise ValueError('Invalid or nonfinite measurement array')
    first_bin = int((start - chart_start) // width)
    selected = values[first_bin:max(first_bin + 1, int(np.ceil((end - chart_start) / width)))]
    summary = np.r_[selected.mean(0), selected.max(0), np.quantile(selected, .95, axis=0),
                    np.log1p((end - start) / 1000)].astype(np.float32)
    expanded = []
    for event in measurement['events']:
        expanded.append(event)
        if event.get('kind') == 'arc':
            for tap in event.get('taps', []):
                expanded.append({**event, 'kind': 'sky', 'time': tap, 'end': tap,
                                 'taps': [], 'parentStart': event['time']})
    preceding_timing = {}
    for event in expanded:
        if event.get('kind') == 'timing' and float(event['time']) < start:
            key = event.get('group', 0)
            if key not in preceding_timing or float(event['time']) >= float(preceding_timing[key]['time']):
                preceding_timing[key] = event
    carried = {id(event) for event in preceding_timing.values()}
    raw = sorted((e for e in expanded if 'time' in e and
                  (start <= float(e['time']) < end or
                   (float(e['time']) < start and float(e.get('end', e['time'])) > start) or id(e) in carried)),
                 key=lambda e: float(e['time']))
    packets = []
    previous = start
    # Same-time source order is deliberately absent from the tensor. Packet
    # mean/max/count preserves simultaneity without inventing a note ordering.
    i = 0
    while i < len(raw):
        t = max(start, float(raw[i]['time']))
        group = []
        while i < len(raw) and max(start, float(raw[i]['time'])) == t:
            event = raw[i]
            kind = event.get('kind', 'unmodeled')
            onehot = [float(kind == k) for k in KINDS]
            curve = ('s', 'b', 'si', 'so', 'sisi', 'siso', 'sosi', 'soso').index(event.get('curve', 's'))
            numeric = [event.get(k, 0.) for k in ('lane', 'x0', 'x1', 'y0', 'y1', 'color', 'bpm')]
            numeric += [float(event.get('end', t)) - float(event['time']), curve,
                        float(event.get('noinput', False)),
                        float(float(event['time']) < start),
                        len(event.get('taps', []))]
            types = [float(event.get('type') == k) for k in ('false', 'true', 'designant')]
            commands = [float(event.get('command') == k) for k in
                        ('enwidencamera', 'enwidenlanes', 'trackhide', 'trackshow', 'redline')]
            extra = [event.get('duration', 0), event.get('state', 0)]
            arguments = event.get('args', [])[:6]
            for value in arguments:
                try:
                    number = float(value)
                    extra.append(number if np.isfinite(number) else 0.)
                except (ValueError, TypeError):
                    extra.append(0.)
            extra += [0.] * (8 - len(extra))
            group.append(np.r_[onehot, [signed_log(float(x)) for x in numeric], types,
                               commands, [signed_log(float(x)) for x in extra]])
            i += 1
        matrix = np.asarray(group, dtype=np.float32)
        # 36 means + 36 maxima + one count; source data remains in the artifact.
        # Replace two redundant kind maxima with continuous relative time/gap.
        packet = np.r_[matrix.mean(0), matrix.max(0), np.log1p(len(group))]
        packet[36] = np.log1p((t - start) / 1000)
        packet[37] = np.log1p(max(0, t - previous))
        previous = t
        packets.append(packet)
    events = np.asarray(packets if packets else [np.zeros(EVENT_DIM)], dtype=np.float32)
    if events.shape[1] != EVENT_DIM or not np.isfinite(events).all():
        raise ValueError('Event schema mismatch')
    return dict(summary=np.sign(summary) * np.log1p(abs(summary)),
                measurements=(np.sign(selected) * np.log1p(abs(selected))).T,
                events=events)


class Normalizer:
    def fit(self, records):
        if not records:
            raise ValueError('No training records for normalization')
        self.state = {}
        for key in ('summary', 'measurements', 'events'):
            arrays = [r[key][None, :] if key == 'summary' else
                      r[key].T if key == 'measurements' else r[key] for r in records]
            # Online moments avoid concatenating every chart into one array.
            count = 0
            total = np.zeros(arrays[0].shape[1], dtype=np.float64)
            squares = total.copy()
            for array in arrays:
                count += len(array)
                total += array.sum(0, dtype=np.float64)
                squares += np.square(array.astype(np.float64)).sum(0)
            mean = total / count
            scale = np.sqrt(np.maximum(0, squares / count - mean ** 2))
            scale[scale < 1e-6] = 1
            self.state[key] = dict(mean=mean.tolist(), scale=scale.tolist())
        return self

    def apply(self, record):
        output = {}
        for key, value in record.items():
            mean, scale = (np.asarray(self.state[key][name], dtype=np.float32)
                           for name in ('mean', 'scale'))
            output[key] = ((value.T - mean) / scale).T if key == 'measurements' else (value - mean) / scale
        return output


def collate(records, normalizer=None, device='cpu'):
    if normalizer:
        records = [normalizer.apply(r) for r in records]
    batch = len(records)
    t = max(r['measurements'].shape[1] for r in records)
    n = max(len(r['events']) for r in records)
    channels, event_dim = records[0]['measurements'].shape[0], records[0]['events'].shape[1]
    measurements = np.zeros((batch, channels, t), dtype=np.float32)
    mmask = np.zeros((batch, t), dtype=bool)
    events = np.zeros((batch, n, event_dim), dtype=np.float32)
    emask = np.zeros((batch, n), dtype=bool)
    for i, record in enumerate(records):
        k, m = record['measurements'].shape[1], len(record['events'])
        measurements[i, :, :k], mmask[i, :k] = record['measurements'], True
        events[i, :m], emask[i, :m] = record['events'], True
    return {key: torch.as_tensor(value, device=device) for key, value in
            dict(summary=np.stack([r['summary'] for r in records]), measurements=measurements,
                 measurement_mask=mmask, events=events, event_mask=emask).items()}


def resolve_artifacts(request):
    root = Path(request['state']).resolve()
    import sqlite3
    database = sqlite3.connect(f'file:{root / "analyzer.sqlite3"}?mode=ro', uri=True)
    found = {}
    try:
        for row in request.get('charts', []):
            candidates = database.execute('SELECT path FROM artifacts WHERE input_sha=? '
                                          'AND stage=? AND dependency_sha=? ORDER BY created DESC',
                                          (row['sha'], 'event-measurements', request.get('coreHash', ''))).fetchall()
            if candidates:
                path = Path(candidates[0][0]).resolve()
                if not path.is_relative_to(root / 'artifacts'):
                    raise ValueError('Artifact path escapes state directory')
                found[row['id']] = dict(chart=row, path=path)
    finally:
        database.close()
    return found
