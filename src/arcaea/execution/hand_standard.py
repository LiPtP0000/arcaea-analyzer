"""Executable elicited hand standard, separate from game-law and score models.

Bounds and preferences come from config/hand-standard.json. Native actual
consumption and color ownership identify techniques; declared source labels
never authorize one. No chart identifier or song-specific branch is used.
"""
from bisect import bisect_left, bisect_right
from collections import defaultdict
from copy import deepcopy
from dataclasses import dataclass
import itertools
import json
import math
from pathlib import Path

from arcaea.execution.representative_survey import arc_target

from arcaea.execution.hand_pose import _number, _point, _key

VERTICAL_ORDER = ('thumb', 'index', 'middle', 'ring')


def _finger(name):
    if not isinstance(name, str) or name.count('.') != 1:
        raise ValueError(f'Invalid physical finger: {name}')
    hand, finger = name.split('.')
    if hand not in ('L', 'R') or finger not in ('index', 'thumb', 'middle', 'ring'):
        raise ValueError(f'Unsupported physical finger: {name}')
    return hand, finger


@dataclass(frozen=True)
class HandStandard:
    data: dict
    lane: float
    sky: float
    tolerance: float

    @classmethod
    def from_dict(cls, data, geometry):
        data = deepcopy(data)
        if data.get('format') != 'execution-hand-standard/1':
            raise ValueError('Invalid hand standard format')
        if data['fingerPriority'] != ['index', 'thumb', 'middle', 'ring']:
            raise ValueError('Hand standard requires the declared strict finger priority')
        if tuple(data.get('verticalOrder', VERTICAL_ORDER)) != VERTICAL_ORDER:
            raise ValueError('Hand standard requires thumb, index, middle, ring vertical order')
        coordinate = data['coordinates']
        lane = _number(coordinate['floorLaneSpacing'], 'lane spacing', 0)
        sky = ((_number(geometry['affYOffset'], 'AFF y offset')+
                _number(geometry['affYScale'], 'AFF y scale')*coordinate['skyAffHeight'])/
               _number(geometry['analyzerUnitScale'], 'analyzer scale', 1e-15)-coordinate['floorY'])
        if lane <= 0 or sky <= 0:
            raise ValueError('Coordinate reference distances must be positive')
        data['maximumVerticalInversionFloorSkyFraction'] = _number(
            data.get('maximumVerticalInversionFloorSkyFraction', 0), 'vertical inversion fraction', 0)
        if 'maximumThumbArcVerticalInversionFloorSkyFraction' in data:
            key = 'maximumThumbArcVerticalInversionFloorSkyFraction'
            data[key] = _number(data[key], 'thumb Arc vertical inversion fraction', 0)
        if 'thumbContactHeightExclusive' in data:
            data['thumbContactHeightExclusive'] = _number(data['thumbContactHeightExclusive'], 'thumb height ceiling')
        for pair in data['pairs'].values():
            for key in ('horizontalLaneIntervals', 'verticalFloorSkyDistances'):
                if _number(pair[key], key, 0) <= 0:raise ValueError('Pair spans must be positive')
        for key in ('maximumPairChecks', 'maximumPointChecks', 'maximumCandidates'):
            value = data['limits'][key]
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError(f'{key} must be a positive integer')
        rate = data['anchoredGroundAlternation']
        if not 0 < rate['routinePressesPerSecond'] < rate['unstablePressesPerSecond']:
            raise ValueError('Routine and unstable task-specific rates must be ordered')
        return cls(data, lane, sky, _number(coordinate['tolerance'], 'tolerance', 0))

    def pair(self, first, second, a, b, *, thumb_arc=False):
        """One same-hand observation; bounds are axis-specific, not a circle."""
        hand, f = _finger(first); other_hand, g = _finger(second)
        a, b = _point(a, first), _point(b, second)
        if hand != other_hand:return dict(status='different-hands', issues=[], unknown=[], exposure=0.)
        if f == g:return dict(status='excluded', issues=['same-finger-overlap'], unknown=[], exposure=0.)
        names = sorted((f, g), key=self.data['fingerPriority'].index)
        name = '-'.join(names); rule = self.data['pairs'].get(name)
        lower, upper, low_point, high_point = (f, g, a, b) if VERTICAL_ORDER.index(f) < VERTICAL_ORDER.index(g) else (g, f, b, a)
        issues = []
        fraction = self.data['maximumVerticalInversionFloorSkyFraction']
        if thumb_arc and (lower, upper) == ('thumb', 'index'):
            fraction = self.data.get('maximumThumbArcVerticalInversionFloorSkyFraction', fraction)
        allowance = self.sky*fraction
        inversion = (low_point[1]-high_point[1])/self.sky
        if low_point[1]-high_point[1] > allowance+self.tolerance:
            issues.append(f'{lower}-above-{upper}')
        if rule is None:
            return dict(status='excluded' if issues else 'unassessed', issues=issues, unknown=[name], exposure=0.)
        x = abs(a[0]-b[0])/(self.lane*rule['horizontalLaneIntervals'])
        y = abs(a[1]-b[1])/(self.sky*rule['verticalFloorSkyDistances'])
        if x > 1+self.tolerance:issues.append('horizontal-span')
        if y > 1+self.tolerance:issues.append('vertical-span')
        if rule['horizontalOrder'] == 'middle-outside-index':
            index, middle = (a, b) if f == 'index' else (b, a)
            if (middle[0]-index[0])*(1 if hand == 'L' else -1) > self.tolerance:
                issues.append('index-middle-order')
        corner = rule['fullDiagonal'] == 'high-cost' and x >= 1-self.tolerance and y >= 1-self.tolerance
        return dict(status='excluded' if issues else 'high-cost' if corner else 'routine', issues=issues,
                    unknown=[], exposure=x*y if rule['fullDiagonal'] == 'high-cost' else 0.,
                    horizontalFraction=x, verticalFraction=y,
                    verticalInversionFloorSkyFraction=inversion, verticalInversionLimitFloorSkyFraction=fraction)

    def points(self, points):
        issues, unknown, high = [], [], False
        for finger, point in points.items():
            _, digit = _finger(finger)
            _, height = _point(point, finger)
            if digit == 'thumb' and height >= self.data.get('thumbContactHeightExclusive', math.inf):
                issues.append(dict(rule='thumb-contact-height', fingers=[finger]))
        for a, b in itertools.combinations(sorted(points), 2):
            row = self.pair(a, b, points[a], points[b]); high |= row['status'] == 'high-cost'
            issues.extend(dict(rule=r, fingers=[a, b]) for r in row['issues'])
            for pair in row['unknown']:
                # A triple with index is constrained through both calibrated
                # index pairs. Do not invent an independent thumb-middle cap.
                hand = a.split('.')[0]
                if pair == 'thumb-middle' and hand+'.index' in points:continue
                unknown.append(dict(pair=pair, hand=hand))
        return dict(status='excluded' if issues else 'unassessed' if unknown else 'high-cost' if high else 'routine',
                    issues=issues, unknown=unknown)


def load_standard(path=None, geometry=None):
    from arcaea.common.paths import ROOT
    from arcaea.app.pipeline import rule_definitions
    definitions = rule_definitions()
    if geometry is None:
        geometry = definitions['judgment.json']['geometry']
    data = json.loads(Path(path or ROOT/'config/hand-standard.json').read_text())
    profile = definitions['execution.json']['profile']
    for key in ('maximumVerticalInversionFloorSkyFraction',
                'maximumThumbArcVerticalInversionFloorSkyFraction', 'thumbContactHeightExclusive'):
        if key in profile:
            data.setdefault(key, profile[key])
    return HandStandard.from_dict(data, geometry)


def _contacts(plan):
    result = {}
    for raw in plan['contacts']:
        if raw['id'] in result:raise ValueError('Duplicate contact ID')
        _finger(raw['finger'])
        lo, hi = (_number(raw[k], k) for k in ('startMs', 'endMs'))
        path = [(_number(k['timeMs'], 'path time'), _point(k['point'], 'path point')) for k in raw['path']]
        if hi <= lo or len(path) < 2 or path[0][0] != lo or path[-1][0] != hi:
            raise ValueError('A contact needs a complete positive-time path')
        if any(a[0] >= b[0] for a, b in zip(path, path[1:])):raise ValueError('Path clocks must strictly increase')
        result[raw['id']] = dict(raw=raw, lo=lo, hi=hi, path=path, times=[p[0] for p in path])
    return result


def _at(contact, time):
    path = contact['path']; i = max(1, min(len(path)-1, bisect_right(contact['times'], time)))
    a, b = path[i-1], path[i]; u = (time-a[0])/(b[0]-a[0])
    return tuple(x+u*(y-x) for x, y in zip(a[1], b[1]))


def _arc_intervals(source, report, contacts):
    """Actual dye ownership intersected with actually hit Arc source intervals."""
    objects = {o['id']: o for o in source['objects']}
    hit_sources = defaultdict(set)
    for hit in report['judgmentHits']:
        obj = objects[hit['source']]
        if obj['kind'] == 'arc' and not obj['auxiliary']:hit_sources[hit['contact']].add(obj['id'])
    owners, intervals = {}, defaultdict(list)
    def close(color, end):
        if color not in owners:return
        cid, begin = owners.pop(color)
        for oid in sorted(hit_sources[cid]):
            obj = objects[oid]
            if obj['geometry']['color'] != color:continue
            lo, hi = max(begin, obj['timeMs']), min(end, obj['endMs'], contacts[cid]['hi'])
            if lo < hi:intervals[cid].append((lo, hi))
    for event in report['timelineAudit']['dye']:
        kind, color, time = event['kind'], event['color'], event['timeMs']
        if kind == 'acquire':
            close(color, time); cid = event['contact']
            if cid not in contacts:raise ValueError('Dye event references a missing contact')
            owners[color] = (cid, time)
        elif kind in ('proximity-release', 'protected-up', 'cooldown-start'):
            close(color, time)
    for color in list(owners):close(color, contacts[owners[color][0]]['hi'])
    merged = {}
    for cid, spans in intervals.items():
        rows = []
        for lo,hi in sorted(set(spans)):
            if rows and lo <= rows[-1][1]:rows[-1][1]=max(rows[-1][1],hi)
            else:rows.append([lo,hi])
        merged[cid]=rows
    return merged


def assess_plan(source, plan, standard=None):
    """Assess a fresh native check; callers must not trust historical reports."""
    standard = standard or load_standard()
    if source.get('timeOriginMs', 0) != plan.get('timeOriginMs', 0):raise ValueError('Source/plan time origins differ')
    contacts = _contacts(plan); report = plan['report']
    if not all(k in report for k in ('judgmentHits', 'timelineAudit')):
        raise ValueError('Actual native replay evidence is required')
    if not all(k in report['timelineAudit'] for k in ('dye', 'physicalInputConsumptions')):
        raise ValueError('Actual dye and physical input ledgers are required')
    issues, unknown, techniques = [], [], []
    exposure = twist = 0.; pair_checks = point_checks = 0
    ordered = sorted(contacts.values(), key=lambda c:(c['lo'], c['hi'], c['raw']['finger'], c['raw']['id']))
    thumb_height = standard.data.get('thumbContactHeightExclusive')
    objects = {o['id']:o for o in source['objects']}
    arc_sources = defaultdict(set)
    for hit in report['judgmentHits']:
        obj = objects[hit['source']]
        contact = contacts[hit['contact']]
        if obj['kind']=='arc' and not obj['auxiliary'] and max(obj['timeMs'], contact['lo']) < min(obj['endMs'], contact['hi']):
            arc_sources[hit['contact']].add(obj['id'])
    presses = report['timelineAudit']['physicalInputConsumptions']
    for i, a in enumerate(ordered):
        id_a = a['raw']['id']
        if thumb_height is not None and a['raw']['finger'].endswith('.thumb'):
            points = a['path'][:1] if arc_sources[id_a] else a['path']
            if point_checks+len(points) > standard.data['limits']['maximumPointChecks']:
                return dict(status='work-limit',stable=False,issues=issues,unknown=unknown,
                            pairChecks=pair_checks,pointChecks=point_checks)
            point_checks += len(points)
            violation = next((time for time, point in points if point[1] >= thumb_height), None)
            if violation is not None:
                issues.append(dict(rule='thumb-contact-height',contact=a['raw']['id'],timeMs=violation))
        for b in ordered[i+1:]:
            if b['lo'] >= a['hi']:break
            if a['raw']['finger'][0] != b['raw']['finger'][0]:continue
            pair_checks += 1
            if pair_checks > standard.data['limits']['maximumPairChecks']:
                return dict(status='work-limit', stable=False, issues=[], unknown=[], pairChecks=pair_checks-1)
            lo, hi = max(a['lo'], b['lo']), min(a['hi'], b['hi'])
            spans = set()
            if {_finger(c['raw']['finger'])[1] for c in (a, b)} == {'thumb', 'index'}:
                for x, y in itertools.product(arc_sources[id_a], arc_sources[b['raw']['id']]):
                    if x == y:
                        continue
                    left, right = objects[x], objects[y]
                    if any('curve' not in o['geometry'] for o in (left, right)):
                        continue
                    begin, end = max(left['timeMs'], right['timeMs']), min(left['endMs'], right['endMs'])
                    if max(begin, lo) >= min(end, hi):
                        continue
                    p, q = (arc_target(left, t) for t in (begin, end))
                    r, v = (arc_target(right, t) for t in (begin, end))
                    first, last = p[1]-r[1], q[1]-v[1]
                    tol = standard.tolerance
                    if p != q and r != v and (first < -tol < tol < last or last < -tol < tol < first):
                        spans.add((begin, end))
            times = sorted({lo, hi, *(t for c in (a,b) for t in c['times'] if lo < t < hi),
                            *(t for span in spans for t in span if lo < t < hi)})
            if point_checks+len(times)>standard.data['limits']['maximumPointChecks']:
                return dict(status='work-limit', stable=False, issues=issues, unknown=unknown,
                            pairChecks=pair_checks,pointChecks=point_checks)
            # Product exposure can peak inside a linear interval, unlike axis bounds.
            extra = []
            for begin, end in zip(times, times[1:]):
                p = tuple(x-y for x,y in zip(_at(a, begin), _at(b, begin)))
                q = tuple(x-y for x,y in zip(_at(a, end), _at(b, end)))
                dx, dy = q[0]-p[0], q[1]-p[1]
                if dx*dy:
                    u = -(p[0]*dy+p[1]*dx)/(2*dx*dy)
                    if 0 < u < 1:extra.append(begin+u*(end-begin))
            times = sorted(set(times+extra)); previous = None
            point_checks += len(times)
            if point_checks>standard.data['limits']['maximumPointChecks']:
                return dict(status='work-limit',stable=False,issues=issues,unknown=unknown,
                            pairChecks=pair_checks,pointChecks=point_checks-len(times))
            pair_issues, pair_unknown = set(), set()
            peak_thumb_inversion = None
            arc_segments = [any(begin <= (t+u)/2 < end for begin,end in spans)
                            for t,u in zip(times,times[1:])]
            for k,time in enumerate(times):
                pa, pb = _at(a, time), _at(b, time)
                thumb_arc = all(arc_segments[max(0,k-1):k+1])
                row = standard.pair(a['raw']['finger'], b['raw']['finger'], pa, pb, thumb_arc=thumb_arc)
                pair_issues.update(row['issues']); pair_unknown.update(row['unknown'])
                if 'thumb-above-index' in row['issues']:
                    inversion = row['verticalInversionFloorSkyFraction']
                    limit = row['verticalInversionLimitFloorSkyFraction']
                    if peak_thumb_inversion is None or inversion-limit > peak_thumb_inversion[0]-peak_thumb_inversion[1]:
                        peak_thumb_inversion = (inversion, limit, time)
                exposure = max(exposure, row['exposure'])
                if {a['raw']['finger'].split('.')[1],b['raw']['finger'].split('.')[1]} == {'index','thumb'}:
                    # Orient consistently by finger identity and hand reflection.
                    index, thumb = (pa,pb) if a['raw']['finger'].endswith('.index') else (pb,pa)
                    vector = ((index[0]-thumb[0])*(1 if a['raw']['finger'][0]=='L' else -1), index[1]-thumb[1])
                    if math.hypot(*vector) <= standard.tolerance:
                        previous = None
                    else:
                        if previous is not None:
                            twist += abs(math.atan2(previous[0]*vector[1]-previous[1]*vector[0],
                                                    previous[0]*vector[0]+previous[1]*vector[1]))
                        previous = vector
            pair_ids = sorted([a['raw']['id'],b['raw']['id']])
            for rule in sorted(pair_issues):
                finding = dict(rule=rule, contacts=pair_ids, startMs=lo, endMs=hi)
                if rule == 'thumb-above-index':
                    inversion, limit, time = peak_thumb_inversion
                    finding.update(timeMs=time, verticalInversionFloorSkyFraction=inversion,
                                   verticalInversionLimitFloorSkyFraction=limit)
                issues.append(finding)
            for pair in sorted(pair_unknown):
                if pair == 'thumb-middle':
                    # Only suppress the unknown if an index actually stays
                    # present throughout this exact overlap interval.
                    hand = a['raw']['finger'][0]
                    if any(c['raw']['finger']==hand+'.index' and c['lo']<=lo and c['hi']>=hi for c in ordered):continue
                unknown.append(dict(pair=pair, contacts=pair_ids, startMs=lo, endMs=hi))
    arc_intervals = _arc_intervals(source, report, contacts)
    def controllers(time, hand):
        return [contacts[c] for c, intervals in arc_intervals.items() if contacts[c]['raw']['finger'][0]==hand
                and any(lo <= time < hi for lo,hi in intervals)]
    chords = defaultdict(list)
    for press in presses:
        if press['contact'] not in contacts or press['source'] not in objects:raise ValueError('Invalid actual input ledger')
        c = contacts[press['contact']]; obj = objects[press['source']]; hand, finger = _finger(c['raw']['finger'])
        chords[(hand,obj['timeMs'])].append(press)
        if obj['kind']=='tap' and finger=='middle' and len(controllers(press['timeMs'],hand))>=2:
            issues.append(dict(rule='two-arc-controllers-plus-middle-ground', contact=press['contact'], timeMs=press['timeMs']))
    for (hand,nominal), chord in sorted(chords.items()):
        by_finger = {_finger(contacts[p['contact']]['raw']['finger'])[1]:p for p in chord}
        if {'index','middle','ring'} <= by_finger.keys() and all(objects[by_finger[f]['source']]['kind']=='tap' for f in ('index','middle','ring')):
            unknown.append(dict(technique='three-ground-index-middle-ring',timeMs=nominal,hand=hand))
        if not {'index','middle'} <= by_finger.keys():continue
        index, middle = by_finger['index'],by_finger['middle']
        at = min(index['timeMs'],middle['timeMs'])
        thumbs = [c for c in controllers(at,hand) if c['raw']['finger']==hand+'.thumb']
        if not thumbs:continue
        targets = [objects[p['source']] for p in (index,middle)]
        if all(o['kind']=='tap' for o in targets):
            issues.append(dict(rule='thumb-arc-plus-index-middle-ground-chord', timeMs=nominal, hand=hand))
        elif all(o['kind']=='sky' for o in targets):
            thumb = thumbs[0]
            if all(_at(contacts[p['contact']],p['timeMs'])[1] >= _at(thumb,p['timeMs'])[1]-standard.tolerance for p in (index,middle)):
                techniques.append(dict(kind='lower-thumb-arc-plus-upper-index-middle-arctaps', timeMs=nominal, hand=hand, status='routine'))
    rate_observations = _anchored_rates(contacts, arc_intervals, presses, objects, standard)
    for row in rate_observations:
        if row['status']=='unstable':issues.append(dict(rule='anchored-thumb-moving-index-rate', **row))
        elif row['status']=='unassessed':unknown.append(dict(technique='anchored-thumb-moving-index-rate', **row))
    fallback=[]
    if plan.get('fingerPolicy',{}).get('sameHandGeometryCompliant') is True:
        fallback=[dict(row,basis='existing native same-hand geometry; no new numeric reach inferred')
                  for row in unknown if 'pair' in row]
        unknown=[row for row in unknown if 'pair' not in row]
    kinds = {c['raw']['finger'] for c in ordered}
    priority = [sum(f.endswith('.'+name) for f in kinds) for name in reversed(standard.data['fingerPriority'][1:])]
    return dict(format='execution-hand-assessment/1', profile=standard.data['name'],
                status='excluded' if issues else 'unassessed' if unknown else 'high-cost' if exposure>=1-standard.tolerance else 'native-fallback' if fallback else 'routine',
                stable=not issues and not unknown, issues=issues, unknown=unknown, techniques=techniques,
                nativeGeometryFallbacks=fallback,calibrationComplete=not fallback,
                fingerPriorityKey=priority, pairChecks=pair_checks,pointChecks=point_checks,
                combinedSpanExposure=exposure, indexThumbTwistRadians=twist,
                anchoredRateObservations=rate_observations,
                numericTwistCostCalibrated=False, gameLegalityModified=False, officialScoreModified=False)


def _anchored_rates(contacts, arc_intervals, presses, objects, standard):
    result=[]; task=standard.data['anchoredGroundAlternation']; tol=standard.tolerance
    for cid,intervals in sorted(arc_intervals.items()):
        thumb=contacts[cid]
        if not thumb['raw']['finger'].endswith('.thumb'):continue
        if any(math.dist(thumb['path'][0][1],p)>tol for _,p in thumb['path']):continue
        index_name=thumb['raw']['finger'][0]+'.index'
        for lo,hi in sorted(intervals):
            events=sorted((p for p in presses if contacts[p['contact']]['raw']['finger']==index_name
                           and objects[p['source']]['kind']=='tap' and lo<=p['timeMs']<hi),key=lambda p:p['timeMs'])
            if len(events)<2:continue
            clocks=[p['timeMs'] for p in events]; best=None
            for start in range(len(events)-1):
                end=bisect_left(clocks,clocks[start]+1000*task['durationSeconds']-tol)
                if end>=len(events):break
                selected=events[start:end+1]
                duration=(clocks[end]-clocks[start])/1000
                points=[_at(contacts[p['contact']],p['timeMs']) for p in selected]
                spacing=task['groundLaneIntervals']*standard.lane
                if not all(abs(abs(a[0]-b[0])-spacing)<=tol and abs(a[1]-b[1])<=tol for a,b in zip(points,points[1:])):continue
                if not all(math.dist(p,points[i%2])<=tol for i,p in enumerate(points)):continue
                rate=(len(selected)-1)/duration
                if best is None or rate>best['pressesPerSecond']:
                    best=dict(thumbContact=cid,startMs=clocks[start],endMs=clocks[end],pressesPerSecond=rate,
                              status='unstable' if rate>=task['unstablePressesPerSecond']-tol
                              else 'routine' if rate<=task['routinePressesPerSecond']+tol else 'unassessed')
            if best:result.append(best)
    return result


def select_candidate(source, candidates, standard=None):
    """Choose only independently replayed legal, motion-clear stable candidates.

    Callers own independent replays. This function is also usable with native
    verifier outputs in a planning loop. It never relabels a rejected plan valid.
    """
    from arcaea.execution.corpus_runner import is_clean, motion_clear, ta_clear
    standard=standard or load_standard(); assessed=[]; eligible=[]
    if len(candidates)>standard.data['limits']['maximumCandidates']:raise ValueError('Candidate work limit exceeded')
    for name,plan in candidates:
        row=assess_plan(source,plan,standard)
        native=(is_clean(plan) and motion_clear(plan) and ta_clear(plan)
                and plan.get('fingerPolicy',{}).get('sameHandGeometryCompliant') is True)
        assessed.append(dict(name=name,nativeAccepted=native,handStandard=row))
        if native and row['stable']:
            work=_number(plan['measurements']['cost']['total'],'native work',0)
            # The user explicitly classified the full diagonal as a costly
            # fallback. Unfitted continuous exposure/twist signals must not
            # silently outweigh the existing work objective on ordinary poses.
            key=(*row['fingerPriorityKey'],int(row['status']=='high-cost'),work,
                 row['combinedSpanExposure'],row['indexThumbTwistRadians'],name)
            eligible.append((key,name,plan,row))
    winner=min(eligible,key=lambda x:x[0]) if eligible else None
    return dict(format='hand-standard-selection/1',report=dict(status='valid' if winner else 'unresolved'),
                selected=winner[1] if winner else None,plan=deepcopy(winner[2]) if winner else None,
                candidates=assessed,selectionOrder=['native acceptance','hand-standard stability','strict finger priority',
                                                  'explicit high-cost diagonal tier','native work',
                                                  'combined span and relative twist tie breaks','candidate label'],
                officialScoreModified=False)


def evaluate_aff(path, *, plan=None, standard=None, beam_width=12, timeout=60, work=None, native_call=None):
    """Live AFF entry: fresh native Source/checks, then deterministic selection."""
    if native_call is None:
        from arcaea.app.pipeline import native as native_call
    standard=standard or load_standard()
    source=native_call('judgment',path,timeout=timeout,work=work)
    generated=plan is None
    root=native_call('solve',path,settings=dict(beamWidth=beam_width),timeout=timeout,work=work) if generated else plan
    pool=[('primary',root)]+[(k,root[k]) for k in ('twoIndexCandidate','toolScopedCandidate','packetCompletionCandidate','certifiedSourceCandidate','diagnosticAlternative')
                            if isinstance(root.get(k),dict) and 'contacts' in root[k]]
    checked=[]; seen=set()
    for name,candidate in pool:
        physical=dict(format=candidate['format'],contacts=candidate['contacts'])
        key=_key(physical)
        if key in seen:continue
        seen.add(key)
        checked.append((name,native_call('check',path,plan=physical,timeout=timeout,work=work)))
    result=select_candidate(source,checked,standard)
    if result['selected'] is None:
        result['unselectedNativePlan']=deepcopy(checked[0][1])
    result['generation']=dict(freshAffSearch=generated,providedPlanChecked=not generated,nativeChecks=len(checked),
                              declaredReportsTrusted=False,historicalContactsUsedForGeneration=False)
    return result
