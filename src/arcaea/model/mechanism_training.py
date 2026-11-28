"""Candidate-only training. Official constants never supervise the eight heads."""
from __future__ import annotations

from collections import Counter
from arcaea.common import json_codec as json
from pathlib import Path
import random
import time

import numpy as np
import torch
from torch.nn import functional as F

from arcaea.model.encoding import FEATURE_VERSION, Normalizer, collate, encode, resolve_artifacts, song_group
from arcaea.model.networks import ARCHITECTURES, AspectModel
from arcaea.common.runtime import AXES, DEFINITION_VERSION, atomic_json, digest, initialize, guard_resources


def pilot(request):
    sources = resolve_artifacts(request)
    if 'batchId' in request:
        from arcaea.model.multi_review import review_batch
        return review_batch(request, sources)
    if 'targetPerAxis' in request:
        from arcaea.model.annotations import replenish
        return replenish(request, sources)
    if len(sources) < 2:
        raise ValueError('Extract at least two charts before creating pilot annotations')
    cells = {}
    for chart_id, entry in sources.items():
        song = entry['chart']['song_id']
        key = (song_group(song), song_group(song, 3, 'inner'))
        cells.setdefault(key, []).append(chart_id)
    cells = [sorted(ids) for _, ids in sorted(cells.items()) if len(ids) > 1]
    if not cells:
        raise ValueError('No within-fold pairs; import a larger library')
    tasks = []
    for axis_index, axis in enumerate(AXES):
        for index in range(4):
            ids = cells[(axis_index * 4 + index) % len(cells)]
            rng = random.Random(f'{axis}:{index}:{DEFINITION_VERSION}')
            left_id, right_id = rng.sample(ids, 2)
            refs = []
            for chart_id in (left_id, right_id):
                entry = sources[chart_id]
                record = json.loads(entry['path'].read_text())
                duration = record['durationMs']
                values = np.asarray(record['values'])
                channels = [0, 0, 0, 5, 8, 0, 0, 9]
                chart_start = record.get('startMs', 0)
                peak = chart_start + int(values[:, channels[axis_index]].argmax()) * record['binMs']
                start = chart_start if axis == 'endurance' else max(chart_start, min(peak - 4000, duration - 8000))
                end = duration if axis == 'endurance' else min(duration, start + 8000)
                refs.append(dict(chartId=chart_id, sha=entry['chart']['sha'], startMs=start,
                                 endMs=end, contextStartMs=chart_start if axis == 'endurance' else max(chart_start, start - 2000),
                                 title=entry['chart']['title'], songId=entry['chart']['song_id']))
            payload = dict(axis=axis, definitionVersion=DEFINITION_VERSION,
                           left=refs[0], right=refs[1], source='definition-pilot',
                           instructions='Compare only this aspect; unsure is a valid answer.',
                           scaleAnchors=False)
            import hashlib
            payload['id'] = hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()[:24]
            tasks.append(payload)
    return dict(format='arcaea-annotation-pilot/1', tasks=tasks, labelsGenerated=0,
                note='32 questions, not 32 labels. No synthetic answer is submitted.')


def pairs_from_request(request):
    sources = resolve_artifacts(request)
    tasks = {t['id']: json.loads(t['payload']) if isinstance(t['payload'], str) else t['payload']
             for t in request.get('tasks', [])}
    records, pairs = {}, []
    for annotation in request.get('annotations', []):
        answer = annotation.get('payload', annotation)
        if isinstance(answer, str):
            answer = json.loads(answer)
        task = tasks.get(answer['taskId'])
        if not task or answer.get('answer') == 'unsure':
            continue
        if answer['definitionVersion'] != DEFINITION_VERSION or task['definitionVersion'] != DEFINITION_VERSION:
            raise ValueError('Stale annotation definition')
        keys, songs = [], []
        for side in ('left', 'right'):
            ref = task[side]
            entry = sources.get(ref['chartId'])
            if not entry:
                raise ValueError(f'Changed/missing AFF for annotation {task["id"]}')
            key = (ref['chartId'], ref['startMs'], ref['endMs'])
            if key not in records:
                if len(records) >= 512:
                    raise ValueError('Snapshot exceeds 512 unique windows; use a bounded training cohort')
                guard_resources()
                records[key] = encode(json.loads(entry['path'].read_text()), ref['startMs'], ref['endMs'])
            keys.append(key)
            songs.append(entry['chart']['song_id'])
        if songs[0] == songs[1]:
            group = songs[0]
        elif song_group(songs[0]) != song_group(songs[1]) or song_group(songs[0], 3, 'inner') != song_group(songs[1], 3, 'inner'):
            raise ValueError('Pair crosses frozen song folds; regenerate within-fold comparisons')
        else:
            group = songs[0]
        target = {'left': 1., 'right': 0., 'tie': .5}[answer['answer']]
        pairs.append(dict(keys=keys, axis=AXES.index(task['axis']), target=target,
                          fold=song_group(group), inner=song_group(group, 3, 'inner'),
                          taskId=task['id'], songs=songs))
    return records, pairs


def metrics(model, pairs, records, normalizer, device):
    model.eval()
    correct, losses, counts = [], [], Counter()
    per_axis = {axis: [] for axis in AXES}
    per_axis_loss = {axis: [] for axis in AXES}
    if str(device) == 'cuda':
        torch.cuda.synchronize()
    started = time.monotonic()
    with torch.no_grad():
        for pair in pairs:
            output = model(collate([records[k] for k in pair['keys']], normalizer, device))
            difference = output[0, pair['axis']] - output[1, pair['axis']]
            probability = difference.sigmoid().item()
            counts[AXES[pair['axis']]] += 1
            losses.append(float(F.binary_cross_entropy_with_logits(difference, difference.new_tensor(pair['target']))))
            per_axis_loss[AXES[pair['axis']]].append(losses[-1])
            if pair['target'] != .5:
                value = int((probability > .5) == (pair['target'] > .5))
                correct.append(value)
                per_axis[AXES[pair['axis']]].append(value)
    if str(device) == 'cuda':
        torch.cuda.synchronize()
    macro_losses = [np.mean(v) for v in per_axis_loss.values() if v]
    return dict(pairs=len(pairs), directionalPairs=len(correct),
                pairAccuracy=float(np.mean(correct)) if correct else None,
                pairLogLoss=float(np.mean(losses)) if losses else None,
                macroLogLoss=float(np.mean(macro_losses)) if macro_losses else None,
                inferenceSeconds=time.monotonic() - started,
                perAxis={axis: dict(n=counts[axis], directional=len(per_axis[axis]),
                                    accuracy=float(np.mean(per_axis[axis])) if per_axis[axis] else None,
                                    logLoss=float(np.mean(per_axis_loss[axis])) if per_axis_loss[axis] else None)
                         for axis in AXES})


def fit(architecture, records, pairs, width, dropout, device, seed, epochs=100, validation=None):
    initialize(seed, str(device))
    keys = list(dict.fromkeys(key for pair in pairs for key in pair['keys']))
    normalizer = Normalizer().fit([records[k] for k in keys])
    first = records[keys[0]]
    model = AspectModel(architecture, len(first['summary']), first['measurements'].shape[0],
                        first['events'].shape[1], width, dropout).to(device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=.001, weight_decay=.01)
    best, best_state, stale = float('inf'), None, 0
    generator = random.Random(seed)
    for epoch in range(epochs):
        guard_resources()
        model.train()
        order = pairs.copy()
        generator.shuffle(order)
        for pair in order:
            output = model(collate([records[k] for k in pair['keys']], normalizer, device))
            difference = output[0, pair['axis']] - output[1, pair['axis']]
            loss = F.binary_cross_entropy_with_logits(difference, difference.new_tensor(pair['target']))
            # Pairwise labels do not identify an absolute scale. This only
            # bounds a candidate; it does NOT pretend to supply scale anchors.
            loss = loss + .001 * output.square().mean()
            if not torch.isfinite(loss).item():
                raise RuntimeError('Nonfinite training loss')
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 1)
            optimizer.step()
        if validation:
            value = metrics(model, validation, records, normalizer, device)['macroLogLoss']
            if value is not None and value < best - 1e-5:
                best = value
                best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
                stale = 0
            else:
                stale += 1
            if stale >= 10:
                break
    if best_state:
        model.load_state_dict(best_state)
    model.eval()
    return model, normalizer


def train(request, output):
    architecture = request.get('architecture', 'mlp')
    if architecture not in ARCHITECTURES:
        raise ValueError('Unsupported architecture')
    device = initialize(int(request.get('seed', 17)), request.get('device', 'cpu'))
    records, pairs = pairs_from_request(request)
    if len(pairs) < 8:
        return dict(status='insufficient-labels', pairs=len(pairs), publicationEligible=False,
                    reason='At least eight usable human comparisons are needed for an exploratory candidate; more are needed for validation.')
    width, dropout = int(request.get('width', 32)), float(request.get('dropout', .1))
    if width not in (16, 32) or dropout not in (.1, .3):
        raise ValueError('Bounded search allows width=16/32 and dropout=.1/.3')
    model, normalizer = fit(architecture, records, pairs, width, dropout, device,
                            int(request.get('seed', 17)), epochs=min(100, max(1, int(request.get('epochs', 100)))))
    weights = output / 'weights.pt'
    torch.save(model.cpu().state_dict(), weights)
    report = metrics(model, pairs, records, normalizer, 'cpu')
    manifest = dict(format='arcaea-aspect-candidate/1', featureVersion=FEATURE_VERSION,
                    definitionVersion=DEFINITION_VERSION, architecture=model.spec,
                    normalizer=normalizer.state, weights='weights.pt', weightsSha256=digest(weights),
                    axes=list(AXES), fit=report, seed=request.get('seed', 17),
                    status='candidate', publicationEligible=False, scaleCalibrated=False,
                    limitations=['Training fit is not held-out accuracy.',
                                 'Pairwise labels alone do not calibrate eight absolute scales.',
                                 'Human scale anchors and continuous contact-state legality are not validated for these learned heads.'])
    import importlib.metadata
    import hashlib
    manifest['environment'] = {p: importlib.metadata.version(p) for p in ('torch', 'numpy', 'scipy')}
    manifest['labelDigest'] = hashlib.sha256(json.dumps(request.get('annotations', []), sort_keys=True).encode()).hexdigest()
    manifest['measurementCoreHash'] = request.get('coreHash')
    manifest['encoderSemantics'] = manifest['featureVersion']
    atomic_json(output / 'manifest.json', manifest)
    return dict(status='candidate', manifest=str(output / 'manifest.json'), weightsSha256=manifest['weightsSha256'],
                publicationEligible=False, fit=report)


def compare(request, output):
    device = initialize(int(request.get('seed', 17)), request.get('device', 'cpu'))
    records, pairs = pairs_from_request(request)
    per_axis = Counter(AXES[p['axis']] for p in pairs)
    if any(per_axis[axis] < 10 for axis in AXES):
        return dict(status='insufficient-labels', perAxis=dict(per_axis), publicationEligible=False,
                    reason='Need at least ten comparisons per aspect before nested model selection; this minimum is not a credibility guarantee.')
    missing = []
    for outer_fold in range(5):
        train_pairs = [p for p in pairs if p['fold'] != outer_fold]
        test_pairs = [p for p in pairs if p['fold'] == outer_fold]
        cells = [('outer-test', test_pairs), ('outer-train', train_pairs)]
        for inner_fold in range(3):
            cells += [(f'inner-{inner_fold}-train', [p for p in train_pairs if p['inner'] != inner_fold]),
                      (f'inner-{inner_fold}-validation', [p for p in train_pairs if p['inner'] == inner_fold])]
        for cell, subset in cells:
            counts = Counter(AXES[p['axis']] for p in subset)
            for axis in AXES:
                if not counts[axis]:missing.append(dict(outerFold=outer_fold,cell=cell,axis=axis))
    if missing:
        return dict(status='insufficient-labels',perAxis=dict(per_axis),missingCells=missing,publicationEligible=False,
                    reason='Every outer and inner song fold needs human comparisons for all eight aspects; collect missing fold/axis cells before selecting an architecture.')
    epochs = min(100, max(1, int(request.get('epochs', 100))))
    configurations = [(16, .1), (16, .3), (32, .1), (32, .3)]
    families = {}
    for architecture in ARCHITECTURES:
        outer = []
        for fold in range(5):
            tr, te = [p for p in pairs if p['fold'] != fold], [p for p in pairs if p['fold'] == fold]
            if not tr or not te:
                continue
            trials = []
            for width, dropout in configurations:
                losses = []
                for inner in range(3):
                    train_pairs = [p for p in tr if p['inner'] != inner]
                    validation = [p for p in tr if p['inner'] == inner]
                    if not train_pairs or not validation:
                        continue
                    model, normalizer = fit(architecture, records, train_pairs, width, dropout, device,
                                            17, epochs, validation)
                    losses.append(metrics(model, validation, records, normalizer, device)['macroLogLoss'])
                trials.append(dict(width=width, dropout=dropout,
                                   loss=float(np.mean(losses)) if losses else None))
            eligible = [t for t in trials if t['loss'] is not None]
            if not eligible:
                continue
            chosen = min(eligible, key=lambda t: (t['loss'], t['width'], t['dropout']))
            evaluations = []
            for seed in (17, 29, 43):
                started = time.monotonic()
                model, normalizer = fit(architecture, records, tr, chosen['width'], chosen['dropout'],
                                        device, seed, epochs)
                evaluations.append(dict(seed=seed, metrics=metrics(model, te, records, normalizer, device),
                                        elapsedSeconds=time.monotonic() - started,
                                        parameters=sum(p.numel() for p in model.parameters())))
            outer.append(dict(fold=fold, chosen=chosen, seeds=evaluations))
            atomic_json(output / f'{architecture}-progress.json', dict(folds=outer))
        families[architecture] = dict(folds=outer)
    # Do not select a production winner from partial fold coverage, uncertain
    # definitions or absent rule/anchor validation.
    summaries = {}
    for name, family in families.items():
        evaluations = [seed for fold in family['folds'] for seed in fold['seeds']]
        # Seeds share the same held-out songs. Average within each outer fold
        # before computing uncertainty, rather than treating seeds as new data.
        losses = [float(np.mean([e['metrics']['macroLogLoss'] for e in fold['seeds']
                                  if e['metrics']['macroLogLoss'] is not None]))
                  for fold in family['folds']
                  if any(e['metrics']['macroLogLoss'] is not None for e in fold['seeds'])]
        if len(family['folds']) == 5 and len(losses) == 5:
            summaries[name] = dict(macroLogLoss=float(np.mean(losses)),
                                   standardError=float(np.std(losses, ddof=1) / np.sqrt(len(losses))) if len(losses)>1 else 0.,
                                   secondsPerPair=float(np.mean([e['metrics']['inferenceSeconds']/max(1,e['metrics']['pairs']) for e in evaluations])),
                                   parameters=float(np.mean([e['parameters'] for e in evaluations])))
    recommendation = None
    if summaries:
        best = min(summaries, key=lambda name: summaries[name]['macroLogLoss'])
        limit = summaries[best]['macroLogLoss'] + summaries[best]['standardError']
        recommendation = min((name for name in summaries if summaries[name]['macroLogLoss'] <= limit),
                             key=lambda name: (summaries[name]['secondsPerPair'], summaries[name]['parameters']))
    return dict(format='arcaea-model-comparison/1', status='research-comparison', families=families,
                summaries=summaries, researchRecommendation=recommendation,
                publicationEligible=False, scaleCalibrated=False,
                reason='Rule/anchor tests and independent human-label review remain required.')
