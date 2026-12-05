"""Parallel AFF-only B validation. Historical contacts never enter generation."""
import argparse
import bisect
import copy
import faulthandler
from collections import Counter
from datetime import datetime, timezone
import gzip
import os
import math
import multiprocessing
from pathlib import Path
from unittest.mock import Mock
import time
import resource
import signal
from arcaea.common.paths import ROOT
from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.execution.representative_survey import normal_motion_audit as _raw_motion_audit, point_at
from arcaea.execution.event_identity import event_rows, rule_events
from arcaea.app.pipeline import native as _native, configuration, rule_definitions




def normal_motion_audit(before, after, **kwargs):
    """Keep raw exterior geometry; compare motion in the fresh Source frame."""
    raw = _raw_motion_audit(before, after, **kwargs)
    def projection(plan):
        return plan.get('executionQualityMeasurements', {}).get('motionReview', {}).get('motionProjection')
    camera = projection(before)
    if camera is None:
        return raw
    if camera != projection(after):
        return dict(raw, normalGeometryChanged=True, outsideSpeedIncreased=True)
    keys = camera.get('keys', [])
    if not keys:
        return raw
    clocks = [k[0] for k in keys]
    def project(point, t):
        i = bisect.bisect_right(clocks, t)
        factor = 0 if i == 0 else keys[i-1][1]
        if 0 < i < len(keys):
            a, b = keys[i-1], keys[i]
            factor += (b[1]-a[1])*(t-a[0])/(b[0]-a[0])
        scale = 1/(1+.5*factor)
        return [.5+(point[0]-.5)*scale, point[1]*scale]
    def screen(plan):
        out = copy.deepcopy(plan)
        for c in out['contacts']:
            original = copy.deepcopy(c)
            lo, hi = c['path'][0]['timeMs'], c['path'][-1]['timeMs']
            times = {k['timeMs'] for k in c['path']}
            for i, a in enumerate(keys):
                if lo < a[0] < hi:
                    times.add(a[0])
                if i+1 < len(keys) and a[1] != keys[i+1][1]:
                    t, end = max(lo,a[0]), min(hi,keys[i+1][0])
                    while t < end:
                        times.add(t)
                        t += 20
            c['path'] = [dict(timeMs=t, point=project(point_at(original,t),t)) for t in sorted(times)]
        return out
    physical = _raw_motion_audit(screen(before), screen(after), **kwargs)
    physical['normalGeometryChanged'] = raw['normalGeometryChanged']
    physical['motionProjection'] = camera
    return physical


def refinement_shape_audit(before, after, moves, ta_windows=(), *, _windows_prepared=False):
    """Derive heuristic windows from verified input; audit bounded edits independently."""
    if any(m.get('kind') == 'mapped-region-eco' for m in moves):
        # Mapped ECO commits use native contact-specific write cones, not the
        # retired windowMs move schema. Keep an independent physical diagnostic
        # here; it cannot certify native edit permission or issue acceptance.
        return dict(normal_motion_audit(before, after),
                    auditScope='legacy-normal-motion-diagnostic',
                    nativeMappedWriteScopeEvaluated=False, acceptanceIssued=False)
    if not _windows_prepared and is_clean(before):
        from arcaea.execution.repair_windows import heuristic_repair_windows
        reference=dict(before)
        quality=dict(before.get('executionQualityMeasurements',{}))
        review=dict(quality.get('motionReview',{}))
        settings=rule_definitions()['execution.json']['search']['trajectoryRelaxation']['windowHeuristic']
        review['yellowRegions']=heuristic_repair_windows(before,review.get('yellowRegions',[]),settings)
        quality['motionReview']=review;reference['executionQualityMeasurements']=quality
        return refinement_shape_audit(reference,after,moves,ta_windows,_windows_prepared=True)
    if ta_windows:
        import copy
        reference = copy.deepcopy(before)
        regions = reference.setdefault('executionQualityMeasurements', {}).setdefault('motionReview', {}).setdefault('yellowRegions', [])
        old = {c['id']: c for c in before['contacts']}
        hits = before.get('report', {}).get('judgmentHits', [])
        for w in ta_windows:
            c = old.get(w.get('contact'))
            lo, hi, hit = w.get('startMs'), w.get('endMs'), w.get('hitTimeMs')
            if (c is None or c['finger'] != w.get('finger') or
                    any(not isinstance(t, (int, float)) or not math.isfinite(t) for t in (lo, hi, hit)) or
                    not c['startMs'] <= lo <= hit <= hi <= c['endMs'] or
                    lo < hit - 40 or hi > hit + 40 or
                    not any(h.get('contact') == c['id'] and abs(h['timeMs'] - hit) <= 40 for h in hits)):
                return dict(normalGeometryChanged=True, outsideSpeedIncreased=True)
            regions.append(dict(finger=c['finger'], startMs=lo, endMs=hi))
        review = after.get('executionQualityMeasurements', {}).get('motionReview', {})
        if not review.get('yellowLineClear') or review.get('route', {}).get('peakSpeed', math.inf) > review.get('peakSpeedThreshold', 0) + 1e-7:
            return dict(normalGeometryChanged=True, outsideSpeedIncreased=True)
        return refinement_shape_audit(reference, after, moves,_windows_prepared=True)
    if not moves:
        return normal_motion_audit(before, after)
    if any(m.get('kind') in ('eco-task-replan', 'eco-local-layer-reassignment') for m in moves):
        bad = dict(normalGeometryChanged=True, outsideSpeedIncreased=True)
        layered = any(m.get('kind') == 'eco-local-layer-reassignment' for m in moves)
        allowed_fingers = ('L.index', 'R.index')
        if layered:
            if not after.get('fingerPolicy', {}).get('fingerScopeSupported', False):
                return bad
            allowed_fingers += ('L.thumb', 'R.thumb', 'L.middle', 'R.middle', 'L.ring', 'R.ring')
        windows = []
        for move in moves:
            if move.get('kind') not in ('eco-task-replan', 'eco-hand-swap', 'eco-clock-relax', 'eco-local-layer-reassignment'):
                return bad
            lo, hi = move['windowMs']
            if not math.isfinite(lo) or not math.isfinite(hi) or hi < lo:
                return bad
            windows.append((lo, hi))
        before_yellow = list(before.get('executionQualityMeasurements', {}).get('motionReview', {}).get('yellowRegions', []))
        def inside_eco(t):
            return any(lo - 1e-7 <= t <= hi + 1e-7 for lo, hi in windows)
        def inside_any_path_window(finger, t):
            if inside_eco(t):
                return True
            return any(r.get('finger') == finger and r['startMs'] - 1e-7 <= t <= r['endMs'] + 1e-7 for r in before_yellow)
        old = {c['id']: c for c in before['contacts']}
        new = {c['id']: c for c in after['contacts']}
        changed = []
        for cid in old.keys() | new.keys():
            a, b = old.get(cid), new.get(cid)
            if a == b:
                continue
            if a is None or b is None:
                c = a or b
                if c['finger'] not in allowed_fingers:
                    return bad
                if not any(lo - 1e-7 <= c['startMs'] <= c['endMs'] <= hi + 1e-7 for lo, hi in windows):
                    return bad
                changed.append(c)
                continue
            topo_changed = False
            for key in ('finger', 'startMs', 'endMs', 'pressSource', 'sources'):
                if a.get(key) != b.get(key):
                    topo_changed = True
                    if a['finger'] not in allowed_fingers or b['finger'] not in allowed_fingers:
                        return bad
                    if key == 'sources':
                        if not any(a['startMs'] <= hi and a['endMs'] >= lo for lo, hi in windows):
                            return bad
                        continue
                    if key == 'pressSource' and inside_eco(a['startMs']) and inside_eco(b['startMs']):
                        continue
                    if key == 'finger' and all(inside_eco(c[t]) for c in (a,b) for t in ('startMs','endMs')):
                        continue
                    if key in ('startMs','endMs') and inside_eco(a[key]) and inside_eco(b[key]):
                        continue
                    return bad
            if topo_changed:
                changed.extend((a, b))
            for t in {k['timeMs'] for c in (a,b) for k in c['path']}:
                if not inside_any_path_window(a['finger'], t) and math.dist(point_at(a,t), point_at(b,t)) > 1e-7:
                    return bad
        # Only the free transfer immediately touching an edited endpoint is
        # padded. Contact geometry above is checked against unpadded windows.
        padded = list(windows)
        for plan in (before, after):
            for finger in allowed_fingers:
                cs = sorted((c for c in plan['contacts'] if c['finger']==finger), key=lambda c:c['startMs'])
                for a,b in zip(cs,cs[1:]):
                    if (a in changed and inside_eco(a['endMs'])) or (b in changed and inside_eco(b['startMs'])):
                        padded.append((a['endMs'], b['startMs']))
        regions = list(before.get('executionQualityMeasurements', {}).get('motionReview', {}).get('yellowRegions', []))
        regions.extend(dict(finger=f,startMs=lo,endMs=hi) for lo,hi in padded for f in allowed_fingers)
        # Route-only records preserve the real knots and transfers while giving
        # normal_motion_audit identical topology for its independent comparison.
        fingers = sorted({c['finger'] for c in before['contacts']} & {c['finger'] for c in after['contacts']})
        def route_plan(plan):
            contacts = []
            for finger in fingers:
                path = [k for c in sorted(plan['contacts'],key=lambda c:c['startMs']) if c['finger']==finger for k in c['path']]
                if not path:
                    continue
                contacts.append(dict(id=finger,finger=finger,startMs=0,endMs=0,path=path))
            return dict(contacts=contacts,executionQualityMeasurements=dict(motionReview=dict(before.get("executionQualityMeasurements", {}).get("motionReview", {}), yellowRegions=regions)))
        if layered:
            # The shared comparator freezes auxiliary *records*. Here topology
            # has already been checked, so compare each actual digit's route
            # independently through its base-route comparison primitive.
            audits = []
            old_routes, new_routes = route_plan(before), route_plan(after)
            for finger in fingers:
                def one_route(value):
                    contact = next(c for c in value['contacts'] if c['finger'] == finger)
                    contact = dict(contact, finger='L.index')
                    scoped = [dict(r, finger='L.index') for r in regions if r['finger'] == finger]
                    return dict(contacts=[contact], executionQualityMeasurements=dict(motionReview=dict(before.get("executionQualityMeasurements", {}).get("motionReview", {}), yellowRegions=scoped)))
                audits.append(normal_motion_audit(one_route(old_routes), one_route(new_routes)))
            return dict(normalGeometryChanged=any(a['normalGeometryChanged'] for a in audits),
                        outsideSpeedIncreased=any(a['outsideSpeedIncreased'] for a in audits),
                        outsideMotionBefore=sum(a.get('outsideMotionBefore', 0) for a in audits),
                        outsideMotionAfter=sum(a.get('outsideMotionAfter', 0) for a in audits),
                        maximumOutsideSpeedIncrease=max((a.get('maximumOutsideSpeedIncrease', 0) for a in audits), default=0),
                        auditedFingers=fingers)
        return normal_motion_audit(route_plan(before), route_plan(after))
    reference = dict(before)
    quality = dict(before.get('executionQualityMeasurements', {}))
    review = dict(quality.get('motionReview', {}))
    regions = list(review.get('yellowRegions', []))
    old = {c['id']: c for c in before['contacts']}
    new = {c['id']: c for c in after['contacts']}
    if old.keys() != new.keys():
        return dict(normalGeometryChanged=True, outsideSpeedIncreased=True)
    authorized = {}; authorizations = {}
    for move in moves:
        lo, hi = move['windowMs']
        if move['kind'] not in ('eco-hand-swap', 'eco-clock-relax') or hi < lo:
            return dict(normalGeometryChanged=True, outsideSpeedIncreased=True)
        for cid in move['contacts']:
            if cid not in old or cid not in new:
                return dict(normalGeometryChanged=True, outsideSpeedIncreased=True)
            authorizations.setdefault(cid, []).append(move)
        for finger in ('L.index', 'R.index'):
            regions.append(dict(finger=finger, startMs=lo, endMs=hi))
    for cid, episodes in authorizations.items():
        a, b = old[cid], new[cid]
        valid = a['finger'] in ('L.index', 'R.index') and b['finger'] in ('L.index', 'R.index')
        if a['finger'] != b['finger']:
            valid = valid and any(m['kind'] == 'eco-hand-swap' and
                m['windowMs'][0] <= min(a['startMs'], b['startMs']) and
                max(a['endMs'], b['endMs']) <= m['windowMs'][1] for m in episodes)
        for clock in ('startMs', 'endMs'):
            if a[clock] != b[clock]:
                valid = valid and (clock == 'endMs' or a.get('pressSource') is None) and any(m['kind'] == 'eco-clock-relax' and
                    m['windowMs'][0] <= min(a[clock], b[clock]) <= max(a[clock], b[clock]) <= m['windowMs'][1]
                    for m in episodes)
        valid = valid and b['endMs'] <= a['endMs']
        if b['startMs'] < a['startMs']:
            valid = valid and a.get('pressSource') is None and any(
                m['kind'] == 'eco-clock-relax' and
                m['windowMs'][0] <= b['startMs'] < a['startMs'] <= a['endMs'] <= m['windowMs'][1]
                for m in episodes)
            valid = valid and not any(c['id'] != cid and c['finger'] == b['finger'] and
                c['startMs'] < b['endMs'] and c['endMs'] > b['startMs']
                for c in after['contacts'])
        if not valid:
            return dict(normalGeometryChanged=True, outsideSpeedIncreased=True)
        authorized[cid] = b
    # Compare real before/after routes, with an explicit ECO window exemption.
    # Normal geometry auditing additionally understands authorized clock/finger
    # changes through its optional contact-specific authorization map.
    for plan in (before, after):
        for finger in ('L.index','R.index'):
            cs=sorted((c for c in plan['contacts'] if c['finger']==finger),key=lambda c:c['startMs'])
            for a,b in zip(cs,cs[1:]):
                if any((a['id'] in m['contacts'] and m['windowMs'][0]<=a['endMs']<=m['windowMs'][1]) or
                       (b['id'] in m['contacts'] and m['windowMs'][0]<=b['startMs']<=m['windowMs'][1]) for m in moves):
                    regions.append(dict(finger=finger,startMs=a['endMs'],endMs=b['startMs']))
    review['yellowRegions'] = regions
    quality['motionReview'] = review
    reference['executionQualityMeasurements'] = quality
    return normal_motion_audit(reference, after, eco_contacts=authorized)



def is_clean(plan):
    r=plan.get('report',{});p=plan.get('fingerPolicy',{})
    return (r.get('status')=='valid' and r.get('coverage')==1 and not r.get('sourceIssues') and not r.get('issues') and
            not r.get('timelineAudit',{}).get('ambiguities') and
            p.get('accepted') is True and p.get('fingerScopeSupported') is True)


def ta_clear(plan):
    ta = plan.get('executionQualityMeasurements', {}).get('touchAreaStability', {})
    return not ta or (ta.get('minimumStability', 0) >= .995 and ta.get('belowThresholdCount', 1) == 0)


def ta_refinement_progress(before, after, proof):
    """Retain native-proved partial placement for the next bounded round."""
    if ta_clear(before):
        return False
    if ta_clear(after):
        return True
    old = before.get('executionQualityMeasurements', {}).get('touchAreaStability', {})
    new = after.get('executionQualityMeasurements', {}).get('touchAreaStability', {})
    a, b = old.get('belowThresholdCount'), new.get('belowThresholdCount')
    progress = proof.get('taProgress', {})
    return (type(a) is int and type(b) is int and 0 < b < a and
            new.get('minimumStability', -1) >= old.get('minimumStability', 0) - 1e-14 and
            progress.get('partial') is True and
            progress.get('beforeBelowThresholdCount') == a and
            progress.get('afterBelowThresholdCount') == b and
            bool(proof.get('taPolishWindows')) and
            any(v.get('family') == 'ta-polish' and v.get('status') == 'accepted'
                for v in proof.get('audit', [])))


def motion_clear(plan):
    m=plan.get('executionQualityMeasurements',{}).get('motionReview',{})
    return m.get('yellowLineClear') is True and m.get('invalidRouteConditions',0)==0 and m.get('route',{}).get('untimedDisplacements')==0


def repair_peak_admissible(before,after):
    old=before.get('executionQualityMeasurements',{}).get('motionReview',{});new=after.get('executionQualityMeasurements',{}).get('motionReview',{})
    oq,nq=before.get('executionQualityMeasurements',{}),after.get('executionQualityMeasurements',{})
    if 'transitionMotion' in oq and 'transitionMotion' in nq:
        a,b=oq['transitionMotion'].get('transitionPeakSpeed'),nq['transitionMotion'].get('transitionPeakSpeed')
        limit=old.get('peakSpeedThreshold')
        return (a is not None and b is not None and limit is not None and b<=max(a,limit)+1e-7 and
            nq['transitionMotion'].get('untimedDisplacements',0)==0 and
            new.get('invalidRouteConditions',0)<=old.get('invalidRouteConditions',0))
    a,b=old.get('route',{}).get('peakSpeed'),new.get('route',{}).get('peakSpeed');limit=old.get('peakSpeedThreshold')
    return (a is not None and b is not None and limit is not None and b<=max(a,limit)+1e-7 and
        new.get('invalidRouteConditions',0)<=old.get('invalidRouteConditions',0) and
        max(new.get('peakSpeedRatio',b/limit),new.get('maximumDisplacementRatio',0),new.get('maximumReversalRatio',0))<=
        max(1,old.get('peakSpeedRatio',a/limit),old.get('maximumDisplacementRatio',0),old.get('maximumReversalRatio',0))+1e-7)


def partial_hand_repair_progress(before,after):
    """Independent fresh replays may prove progress within one E007 pair."""
    old,new=before['report'],after['report']
    oq,nq=before.get('executionQualityMeasurements',{}),after.get('executionQualityMeasurements',{})
    a,b=oq.get('arcHandActualEvents'),nq.get('arcHandActualEvents')
    if a is None or b is None or not 0<=b['count']<a['count']:return False
    if sum(a['ledger'].values())!=a['count'] or sum(b['ledger'].values())!=b['count']:return False
    if any(n>a['ledger'].get(k,0) for k,n in b['ledger'].items()):return False
    if rule_events(new,b)-rule_events(old,a):return False
    oa,na=old.get('timelineAudit',{}),new.get('timelineAudit',{})
    if event_rows(na.get('ambiguities',[]))-event_rows(oa.get('ambiguities',[])):return False
    if event_rows(na.get('physicalInputConsumptions',[]))!=event_rows(oa.get('physicalInputConsumptions',[])):return False
    if not {x['judgment'] for x in old.get('judgmentHits',[])}<={x['judgment'] for x in new.get('judgmentHits',[])}:return False
    if new.get('sourceIssues',[])!=old.get('sourceIssues',[]):return False
    if new.get('physicalContactPeak',0)>old.get('physicalContactPeak',0):return False
    if before.get('fingerPolicy',{}).get('fingerScopeSupported') and not after.get('fingerPolicy',{}).get('fingerScopeSupported'):return False
    return repair_peak_admissible(before,after)


def nominal_repair_progress(before,after):
    """Phase A: independently checked stable errors decrease without exchanges."""
    old,new=before['report'],after['report']
    a=rule_events(old,before.get('executionQualityMeasurements',{}).get('arcHandActualEvents'))
    b=rule_events(new,after.get('executionQualityMeasurements',{}).get('arcHandActualEvents'))
    oa,na=old['timelineAudit'],new['timelineAudit']
    x,y=event_rows(oa['ambiguities']),event_rows(na['ambiguities'])
    return (not b-a and not y-x and sum(b.values())+sum(y.values())<sum(a.values())+sum(x.values()) and
        {h['judgment'] for h in old['judgmentHits']}<={h['judgment'] for h in new['judgmentHits']} and
        {v['source'] for v in oa.get('physicalInputConsumptions',[])}<={v['source'] for v in na.get('physicalInputConsumptions',[])} and
        old.get('sourceIssues',[])==new.get('sourceIssues',[]) and new.get('physicalContactPeak',0)<=old.get('physicalContactPeak',0) and
        repair_peak_admissible(before,after))




def _complete_native_signoff(report):
    """Read-only structural audit; native() must supply this fresh report."""
    if not isinstance(report, dict) or report.get('format') != 'eda-signoff/2' or report.get('protocol') != 'dual-nominal-native/1':
        return False
    if not (report.get('passed') is True and report.get('softwareAccepted') is True and report.get('complete') is True and report.get('producerReportsTrusted') is False and report.get('relativeBaselineWaiver') is False):
        return False
    rows = report.get('scenarios')
    if not isinstance(rows, list) or report.get('robustnessRequired') is not False:
        return False
    expected = {(view, True, None, None) for view in ('original', 'mirror')}
    actual = [(r.get('view'), r.get('nominal'), r.get('domain'), r.get('direction')) for r in rows]
    views=report.get('views',{})
    if any(views.get(r.get('view')) != dict(passed=r.get('passed'),scenario=i) for i,r in enumerate(rows)):
        return False
    def physical(row):
        native, scope, motion = (row.get(k, {}) for k in ('native','scope','motion'))
        inputs=row.get('physicalInputs',{})
        counts=[inputs.get(k) for k in ('requiredDiscrete','consumedDiscrete','requiredHoldActivations')]
        return (native.get('status') == 'valid' and native.get('coverage') == 1 and native.get('issues') == []
                and native.get('sourceIssues') == [] and native.get('timelineAudit',{}).get('ambiguities') == []
                and scope.get('accepted') is True and scope.get('fingerScopeSupported') is True
                and row.get('responsibility',{}).get('violations') == []
                and row.get('responsibility',{}).get('freshNativeEvidence') is True
                and all(type(n) is int and n>=0 for n in counts) and counts[0]==counts[1]
                and inputs.get('missingDiscreteSources') == [] and inputs.get('missingHoldActivations') == []
                and row.get('perturbationsApplied') is False and row.get('robustnessRequired') is False
                and motion.get('yellowLineClear') is True and motion.get('invalidRouteConditions') == 0
                and motion.get('route',{}).get('untimedDisplacements') == 0)
    return (len(rows) == report.get('expectedScenarios') == report.get('actualScenarios') == 2
            and len(actual) == len(set(actual)) and set(actual) == expected
            and all(r.get('passed') is True and r.get('complete') is True and physical(r) for r in rows))


def native_signoff_complete(report):
    try:
        return _complete_native_signoff(report)
    except (KeyError, TypeError, ValueError, AttributeError):
        return False
