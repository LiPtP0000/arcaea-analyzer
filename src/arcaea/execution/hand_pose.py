"""Deterministic hand-pose research prototype, independent of native admission.

A hand has one reference point and orientation. Fingertip observations constrain
that reference through caller-supplied rest offsets and relative reach discs.
Common hand translation is charged once; relative finger motion is separate.
Parameters require explicit provenance. Synthetic profiles exercise mechanics;
they do not establish human reach, physical impossibility, or difficulty scores.

Search is over a finite pose lattice at supplied observation times. It retains
inactive-finger history and multiple exits. It does not certify continuous
inter-frame anatomy, native game legality, or complete segment composition.
"""
from copy import deepcopy
from dataclasses import dataclass
from bisect import bisect_right
import json
import math


def _number(value, name, minimum=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{name} must be finite')
    if minimum is not None and value < minimum:
        raise ValueError(f'{name} must be >= {minimum}')
    return float(value)


def _point(value, name):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f'{name} must have two coordinates')
    return tuple(_number(v, name) for v in value)


def _key(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def _rotate(point, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c*point[0]-s*point[1], s*point[0]+c*point[1]


def _subtract(a, b):
    return a[0]-b[0], a[1]-b[1]


def _square(point):
    return point[0]*point[0]+point[1]*point[1]


def _hand_point(point, hand):
    return (point[0], point[1]) if hand == 'L' else (1-point[0], point[1])


@dataclass(frozen=True)
class PoseProfile:
    """No built-in anthropometry, finger ranking, or calibrated cost weights."""
    name: str
    provenance: str
    fingers: dict
    angles: tuple
    weights: dict
    tolerance: float

    @classmethod
    def from_dict(cls, data):
        for key in ('name', 'provenance', 'coordinateUnit', 'fingers', 'anglesRadians', 'weights', 'tolerance'):
            if key not in data:
                raise ValueError(f'Missing profile field: {key}')
        if not data['name'] or not data['provenance']:
            raise ValueError('Profile name and provenance are required')
        if data['coordinateUnit'] != 'analyzer coordinate':
            raise ValueError('Profile coordinates must match the native analyzer coordinate')
        fingers = {}
        for name, spec in sorted(data['fingers'].items()):
            if name not in ('index', 'thumb', 'middle', 'ring'):
                raise ValueError(f'Unknown finger: {name}')
            fingers[name] = dict(rest=_point(spec['restOffset'], name),
                                 radius=_number(spec['reachRadius'], name, 0))
        if 'index' not in fingers:
            raise ValueError('The index finger must be described')
        angles = tuple(sorted(set(_number(a, 'angle') for a in data['anglesRadians'])))
        if not angles:
            raise ValueError('At least one orientation is required')
        weights = {k: _number(data['weights'][k], k, 0)
                   for k in ('handTranslation', 'fingerArticulation', 'handRotation')}
        return cls(data['name'], data['provenance'], fingers, angles, weights,
                   _number(data['tolerance'], 'tolerance', 0))


def _disc_intersections(a, ra, b, rb, tolerance):
    delta = _subtract(b, a)
    distance = math.hypot(*delta)
    if distance <= tolerance or distance > ra+rb+tolerance or distance < abs(ra-rb)-tolerance:
        return []
    along = (ra*ra-rb*rb+distance*distance)/(2*distance)
    height2 = ra*ra-along*along
    if height2 < -tolerance*max(1., ra*ra):
        return []
    height = math.sqrt(max(0., height2))
    x, y = a[0]+along*delta[0]/distance, a[1]+along*delta[1]/distance
    return [(x-height*delta[1]/distance, y+height*delta[0]/distance),
            (x+height*delta[1]/distance, y-height*delta[0]/distance)]


def pose_candidates(points, hand, profile, reference_hints=()):
    """Enumerate bounded reach-disc witnesses in a canonical left-hand frame.

    Single-contact observations leave orientation unobserved; retain its full
    configured lattice instead of inventing a uniquely observed hand pose.
    """
    if hand not in ('L', 'R'):
        raise ValueError('Hand must be L or R')
    canonical = {finger: _hand_point(_point(p, finger), hand) for finger, p in sorted(points.items())}
    if not canonical:
        return []
    if any(f not in profile.fingers for f in canonical):
        raise ValueError('A contacted finger is absent from the pose profile')
    output = []
    for angle in profile.angles:
        discs = []
        for name, point in canonical.items():
            spec = profile.fingers[name]
            discs.append((_subtract(point, _rotate(spec['rest'], angle)), spec['radius']))
        witnesses = [center for center, _ in discs]
        for center, radius in discs:
            witnesses.extend((center[0]+dx*radius, center[1]+dy*radius)
                             for dx, dy in ((-1, 0), (0, -1), (0, 1), (1, 0)))
        witnesses.extend(_point(p, 'reference hint') for p in reference_hints)
        # Interior central witnesses help distinguish translation from stretch.
        witnesses.append(tuple(sum(c[axis] for c, _ in discs)/len(discs) for axis in (0, 1)))
        for i, (center, radius) in enumerate(discs):
            for other, other_radius in discs[i+1:]:
                witnesses.extend(_disc_intersections(center, radius, other, other_radius, profile.tolerance))
        for reference in sorted(set(witnesses)):
            if any(math.dist(reference, center) > radius+profile.tolerance for center, radius in discs):
                continue
            local = {f: _subtract(_rotate(_subtract(p, reference), -angle), profile.fingers[f]['rest'])
                     for f, p in canonical.items()}
            output.append(dict(reference=list(reference), angle=angle,
                               relative={f: list(p) for f, p in local.items()},
                               observations={f: list(p) for f, p in canonical.items()}))
    return sorted(output, key=_key)


def _frames(values):
    result, previous = [], -math.inf
    for frame in values:
        time = _number(frame['timeMs'], 'frame time')
        if time <= previous:
            raise ValueError('Observation times must be strictly increasing')
        observations = {}
        for finger, point in sorted(frame['points'].items()):
            if finger.count('.') != 1 or finger.split('.')[0] not in ('L', 'R'):
                raise ValueError(f'Invalid physical finger: {finger}')
            observations[finger] = _point(point, finger)
        result.append(dict(timeMs=time, points=observations))
        previous = time
    if not result:
        raise ValueError('At least one observation frame is required')
    return result


def _advance(previous, candidate, time, hand, profile):
    relative_history = deepcopy(previous['fingerHistory']) if previous else {}
    translation = articulation = rotation = 0.
    if previous:
        dt = (time-previous['timeMs'])/1000
        if dt <= 0:
            raise ValueError('A continuation must advance time')
        translation = _square(_subtract(candidate['reference'], previous['pose']['reference']))/dt
        angle = candidate['angle']-previous['pose']['angle']
        angle = math.atan2(math.sin(angle), math.cos(angle))
        rotation = angle*angle/dt
    for name, point in candidate['relative'].items():
        last = relative_history.get(name)
        if last:
            dt = (time-last['timeMs'])/1000
            if dt <= 0:
                raise ValueError('Finger observations must advance time')
            articulation += _square(_subtract(point, last['relative']))/dt
        relative_history[name] = dict(timeMs=time, relative=point)
    features = dict(handTranslation=translation, fingerArticulation=articulation, handRotation=rotation)
    total = (previous['cost'] if previous else 0.)+sum(features[k]*profile.weights[k] for k in features)
    totals = {k: (previous['features'][k] if previous else 0.)+features[k] for k in features}
    pose = deepcopy(candidate)
    row = dict(timeMs=time, hand=hand, referencePoint=list(_hand_point(pose['reference'], hand)),
               angleHandFrameRadians=pose['angle'], relativeFingerOffsets=deepcopy(pose['relative']),
               observedPoints={f: list(_hand_point(p, hand)) for f, p in pose['observations'].items()})
    return dict(timeMs=time, hand=hand, profileSpec=_profile_spec(profile),
                pose=pose, fingerHistory=relative_history, cost=total, features=totals,
                path=(previous['path'] if previous else [])+[row])


def _profile_spec(profile):
    return dict(name=profile.name, provenance=profile.provenance, fingers=profile.fingers,
                angles=list(profile.angles), weights=profile.weights, tolerance=profile.tolerance)


def _state_key(state):
    # Palm-only merging would lose inactive fingers' return costs.
    return _key({k: state[k] for k in ('timeMs', 'pose', 'fingerHistory')})


def _retain(ordered, limit):
    # Different exits matter to the next segment even if more costly here.
    selected, used, poses = [], set(), set()
    for i, state in enumerate(ordered):
        pose = _key([state['pose']['reference'], state['pose']['angle']])
        if pose not in poses:
            poses.add(pose)
            selected.append(state)
            used.add(i)
            if len(selected) == limit:
                return selected
    for i, state in enumerate(ordered):
        if i not in used:
            selected.append(state)
            if len(selected) == limit:
                break
    return selected


def optimize_hand(frames, hand, profile, *, state_limit=32, exit_limit=8,
                  maximum_transitions=100000, entering_states=None, standard=None):
    """Fixed-work finite-lattice search. Costs are research units only.

    Limits are deterministic and explicitly reported. Failure to find a path
    is never reported as a proof of physical impossibility.
    """
    for name, value in [('state_limit', state_limit), ('exit_limit', exit_limit),
                        ('maximum_transitions', maximum_transitions)]:
        if isinstance(value, bool) or not isinstance(value, int) or value < 1:
            raise ValueError(f'{name} must be a positive integer')
    if hand not in ('L', 'R'):
        raise ValueError('Hand must be L or R')
    observations = _frames(frames)
    for frame in observations:
        for physical in frame['points']:
            if physical.split('.')[1] not in profile.fingers:
                raise ValueError(f'Unknown physical finger: {physical}')
    states = deepcopy(entering_states or [])
    if any(s.get('hand') != hand or _key(s.get('profileSpec')) != _key(_profile_spec(profile)) for s in states):
        raise ValueError('Entry states must use the same hand and complete profile')
    if any(s['timeMs'] >= observations[0]['timeMs'] for s in states):
        raise ValueError('Entry states must precede the first observation')
    standard_spec = standard.data if standard is not None else None
    if any(_key(s.get('handStandardSpec')) != _key(standard_spec) for s in states):
        raise ValueError('Entry states must use the same hand standard')
    transitions = visited = pruned = 0
    limited = False
    standard_assessments = []
    standard_excluded = False
    for frame in observations:
        points = {f.split('.')[1]: p for f, p in frame['points'].items() if f.startswith(hand+'.')}
        if standard is not None:
            assessment = standard.points({hand+'.'+f: p for f, p in points.items()})
            standard_assessments.append(dict(timeMs=frame['timeMs'], **assessment))
            if assessment['status'] == 'excluded':
                states = []; standard_excluded = True
                break
        if not points:
            # No hand observation: keep its physical state and last timestamp.
            # Free time remains available when the next real observation arrives.
            visited += 1
            continue
        candidates = pose_candidates(points, hand, profile,
                                     [s['pose']['reference'] for s in states])
        if not candidates:
            states = []
            break
        next_states = {}
        for previous in sorted(states, key=_state_key) if states else [None]:
            for candidate in candidates:
                if transitions >= maximum_transitions:
                    limited = True
                    break
                transitions += 1
                state = _advance(previous, candidate, frame['timeMs'], hand, profile)
                state['handStandardSpec'] = standard_spec
                key = _state_key(state)
                old = next_states.get(key)
                if old is None or (state['cost'], _key(state['path'])) < (old['cost'], _key(old['path'])):
                    next_states[key] = state
            if limited:
                break
        if limited:
            break  # Never expose a partly evaluated frame as a completed exit.
        ordered = sorted(next_states.values(), key=lambda s: (s['cost'], _state_key(s), _key(s['path'])))
        pruned += max(0, len(ordered)-state_limit)
        states = _retain(ordered, state_limit)
        visited += 1
    completed = visited == len(observations) and not limited
    exits = _retain(sorted(states, key=lambda s: (s['cost'], _state_key(s), _key(s['path']))), exit_limit) if completed else []
    observed = any(any(f.startswith(hand+'.') for f in r['points']) for r in observations)
    status = 'standard-excluded' if standard_excluded else 'work-limit' if limited else 'pose-path-found' if exits else 'unobserved-hand' if not observed else 'no-path-in-enumerated-pose-set'
    return dict(status=status, hand=hand, profile=profile.name, parameterProvenance=profile.provenance,
                framesVisited=visited, framesExpected=len(observations), transitions=transitions,
                statesPruned=pruned, completed=completed, exits=exits,
                searchOptimality='best in retained finite lattice; pruning may discard better paths',
                geometryScope='supplied observation times only',
                handStandard=standard_assessments,
                physicalValidityEstablished=False, compositionCertified=False)


def transition_features(before, after, duration_ms, profile):
    """Expose hand/finger motion separately for explicit pose witnesses."""
    duration = _number(duration_ms, 'duration', 0)/1000
    if duration == 0:
        raise ValueError('Transition duration must be positive')
    reference_before = _point(before['reference'], 'before reference')
    reference_after = _point(after['reference'], 'after reference')
    relative_before, relative_after = before['relative'], after['relative']
    angle = _number(after['angle'], 'angle')-_number(before['angle'], 'angle')
    angle = math.atan2(math.sin(angle), math.cos(angle))
    features = dict(handTranslation=_square(_subtract(reference_after, reference_before))/duration,
                    fingerArticulation=sum(_square(_subtract(_point(relative_after[f], f), _point(relative_before[f], f)))/duration
                                           for f in sorted(relative_before.keys() & relative_after.keys())),
                    handRotation=angle*angle/duration)
    return dict(features=features, cost=sum(profile.weights[k]*v for k, v in features.items()))


_NATIVE_STATE_FIELDS = ('activeContacts', 'futureContacts', 'fingerCarry', 'colorHolders',
                        'cooldowns', 'protectionTokens', 'completedJudgments', 'unfinishedJudgments',
                        'consumedDiscreteSources', 'holdStartedSources', 'spatiallySeenJudgments',
                        'activeGeometrySources', 'nextPhysicalDownContact', 'nextGroupEndSource',
                        'nextCanonicalEventMs', 'nextReplayTimeMs')


def boundary_bundle(native_snapshot, hand_results):
    """Pair the *unmodified* native snapshot with pose exits and cost history.

    Native capture currently labels planningBoundaryComplete=false. Adding a
    pose does not change that fact. A native replay/segment-composition check
    is still required; no boundary state is guessed from the final contact.
    """
    if (native_snapshot.get('format') != 'execution-boundary-state/1' or
            native_snapshot.get('status') != 'observed-canonical-event'):
        raise ValueError('A canonical native replay snapshot is required')
    missing = [k for k in _NATIVE_STATE_FIELDS if k not in native_snapshot.get('state', {})]
    if missing:
        raise ValueError(f'Incomplete native state fields: {missing}')
    time = _number(native_snapshot['timeMs'], 'boundary time')
    snapshots = {}
    for hand, result in sorted(hand_results.items()):
        if hand not in ('L', 'R') or result.get('hand') != hand or not result.get('completed'):
            raise ValueError('Each supplied hand must have a completed matching search')
        if result['status'] not in ('pose-path-found', 'unobserved-hand'):
            raise ValueError('A hand without a completed pose path cannot form an exit')
        if any(s['timeMs'] > time for s in result['exits']):
            raise ValueError('Pose exit lies after the native boundary')
        snapshots[hand] = deepcopy(result)
    for contact in native_snapshot['state']['activeContacts']:
        physical = contact['finger']
        hand, name = physical.split('.')
        exits = snapshots.get(hand, {}).get('exits', [])
        if not exits or any(s['timeMs'] != time or name not in s['pose']['relative'] for s in exits):
            raise ValueError('Active boundary contacts require a pose observation at the same time')
        # Store and check the actual point; a matching finger label alone is insufficient.
        expected = _point(contact['point'], physical)
        for state in exits:
            observed = state['path'][-1].get('observedPoints', {}).get(name)
            if observed is None or tuple(observed) != expected:
                raise ValueError('Pose observation differs from the native active contact')
    return dict(format='hand-pose-boundary/1', timeMs=time, nativeReplay=deepcopy(native_snapshot),
                hands=snapshots, planningBoundaryComplete=False, compositionCertified=False,
                requires=['native continuation replay', 'continuous hand-pose audit', 'calibrated profile'])


def boundary_differences(left, right):
    """Exact carry-state compatibility; list differences instead of resetting."""
    def carry(bundle):
        # Search counters and the number of earlier frames are diagnostics,
        # not carried physics. Preserve pose, idle history and accumulated cost.
        result = {}
        for hand, value in bundle.get('hands', {}).items():
            exits = [{k:s[k] for k in ('timeMs', 'hand', 'profileSpec', 'pose', 'fingerHistory', 'cost', 'features')}
                     for s in value['exits']]
            for original, copied in zip(value['exits'], exits):copied['handStandardSpec']=original.get('handStandardSpec')
            result[hand] = sorted(exits, key=_key)
        return result
    differences = [k for k in ('timeMs', 'nativeReplay') if _key(left.get(k)) != _key(right.get(k))]
    if _key(carry(left)) != _key(carry(right)):
        differences.append('hands')
    return differences


def observation_frames(plan, start_ms, end_ms, *, maximum_frames=256):
    """Read actual piecewise-linear contact positions without changing a plan.

    Include release endpoints as known positions of fingers at that instant,
    without asserting they are still pressed. Boundaries and path knots are
    observations, not a continuous anatomical feasibility certificate.
    """
    start = _number(start_ms, 'start time')
    end = _number(end_ms, 'end time')
    if end < start:
        raise ValueError('End precedes start')
    if isinstance(maximum_frames, bool) or not isinstance(maximum_frames, int) or maximum_frames < 1:
        raise ValueError('maximum_frames must be a positive integer')
    contacts, times, ids = [], {start, end}, set()
    for record in plan['contacts']:
        if record['id'] in ids:
            raise ValueError('Contact IDs must be unique')
        ids.add(record['id'])
        lo, hi = (_number(record[k], k) for k in ('startMs', 'endMs'))
        knots = [( _number(k['timeMs'], 'path time'), _point(k['point'], 'path point')) for k in record['path']]
        if hi <= lo or len(knots) < 2 or knots[0][0] != lo or knots[-1][0] != hi:
            raise ValueError('Contact path must cover a positive presence interval')
        if any(a[0] >= b[0] for a, b in zip(knots, knots[1:])):
            raise ValueError('Contact path times must strictly increase')
        if hi < start or lo > end:
            continue
        contacts.append((record['finger'], lo, hi, knots, [k[0] for k in knots]))
        times.update(t for t, _ in knots if start <= t <= end)
    if len(times) > maximum_frames:
        raise ValueError(f'{len(times)} observation frames exceed maximum_frames={maximum_frames}; choose a smaller interval')
    frames = []
    for time in sorted(times):
        points = {}
        for finger, lo, hi, knots, clock in contacts:
            if not lo <= time <= hi:
                continue
            i = min(len(knots)-1, max(1, bisect_right(clock, time)))
            a, b = knots[i-1], knots[i]
            u = (time-a[0])/(b[0]-a[0])
            point = [x+u*(y-x) for x, y in zip(a[1], b[1])]
            if finger in points and points[finger] != point:
                raise ValueError('One finger has inconsistent positions at the same time')
            points[finger] = point
        frames.append(dict(timeMs=time, points=points))
    return _frames(frames)
