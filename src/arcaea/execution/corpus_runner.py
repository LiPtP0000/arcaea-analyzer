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


THREAD_ENV = ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS',
              'NUMEXPR_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS', 'ARCAEA_NATIVE_THREADS')


def positive_int(value):
    try:
        number = int(value)
        if number >= 1:
            return number
    except (ValueError, TypeError):
        pass
    raise argparse.ArgumentTypeError('Expected an integer >= 1')


def parse_jobs(value):
    cpus = os.cpu_count() or 1
    if value == 'auto':
        try:
            info = dict(line.split(':', 1) for line in Path('/proc/meminfo').read_text().splitlines())
            available = int(info['MemAvailable'].split()[0]) * 1024
            budget = guard_resources()
            available = min(available, budget['availableBytes']) - budget['reserveBytes']
        except (OSError, KeyError, ValueError, RuntimeError):
            return 1
        return max(1, min(cpus - 1, 4, int(max(0, available) / (1.25 * 1024**3))))
    jobs = positive_int(value)
    if jobs > cpus:
        raise argparse.ArgumentTypeError(f'jobs must be <= {cpus}')
    return jobs


def add_parallel_arguments(parser):
    parser.add_argument('--jobs', '--workers', type=parse_jobs, default=1)
    parser.add_argument('--threads-per-job', type=positive_int, default=1)


def clamp_threads(threads):
    for key in THREAD_ENV:
        os.environ[key] = str(threads)


def atomic_gzip(target, value):
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(target.name + f'.tmp.{os.getpid()}')
    try:
        temporary.write_bytes(gzip.compress(json.dumps(value, separators=(',', ':'),allow_nan=False).encode(), compresslevel=1, mtime=0))
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)


def refinement_shape_audit(before, after, moves, ta_windows=(), *, _windows_prepared=False):
    """Derive heuristic windows from verified input; audit bounded edits independently."""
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


def cpu_seconds():
    return sum(r.ru_utime + r.ru_stime for r in
               (resource.getrusage(resource.RUSAGE_SELF), resource.getrusage(resource.RUSAGE_CHILDREN)))


def runtime_diagnostics(plan, wall, cpu, maximum_seconds=28, repair_seconds=12, native_repair_seconds=None):
    stages = plan.get('generation', {}).get('stageSeconds', {}) or {}
    reasons = []
    if any('timed out' in str(entry.get('error','')).lower() or 'timeout' in str(entry.get('error','')).lower()
           for entry in plan.get('generation', {}).get('freshRepairAudit', [])) and 'externalRepair' not in reasons:
        reasons.append('externalRepair')
    if plan.get('trajectoryRefinement', {}).get('status') == 'watchdog-interrupted':
        reasons.append('trajectoryRefinement.watchdog-interrupted')
    ratio = round(wall / cpu, 3) if cpu > .001 else None
    ta = (plan.get('executionQualityMeasurements') or {}).get('touchAreaStability') or {}
    return dict(seconds=round(wall, 3), cpuSeconds=round(cpu, 3), wallToCpuRatio=ratio,
                wallClockTruncated=bool(reasons), wallClockTruncationReasons=reasons,
                workBudgetExhausted=bool(plan.get("workBudget",{}).get("optionalWorkExhausted") or any(r.get("repairWorkExhausted",False) for r in plan.get("generation",{}).get("freshRepairAudit",[])) or plan.get("search",{}).get("generationCompleted") is False or plan.get("trajectoryRefinement",{}).get("status") in ("work-budget-exhausted","budget-exhausted")),
                schedulerContention=bool(reasons and ratio is not None and ratio >= 2),
                minTouchAreaStability=ta.get('minimumStability', ta.get('minTouchAreaStability')),
                taBelowThresholdCount=ta.get('belowThresholdCount', ta.get('taBelowThresholdCount')))


def failed(row):
    return 'error' in row or not row.get('softwareAccepted', False)


def native(*args, **kwargs):
    work = kwargs.get('work')
    if work is not None and (Path(work) / 'cancelled').exists():
        raise ValueError('Chart cancelled after fail-fast')
    return _native(*args, **kwargs)


def _stop_native(work, force=False):
    """Signal only this active worker's native child, whose session native() owns."""
    try:
        worker = json.loads((work / 'worker.json').read_text())
        process = json.loads((work / 'process.json').read_text())
        pid, pgid = process['pid'], process['pgid']
        status = Path(f'/proc/{pid}/status').read_text()
        parent = int(next(line.split()[1] for line in status.splitlines() if line.startswith('PPid:')))
        if worker['active'] and parent == worker['pid'] and pgid == pid and os.getpgid(pid) == pgid:
            os.killpg(pgid, signal.SIGKILL if force else signal.SIGTERM)
    except (OSError, ValueError, KeyError, StopIteration):
        pass


def error_row(cid, error, seconds=0, **extra):
    return dict(id=cid, via='fresh-aff-error', valid=False, freshReplayCovered=False,
                redLineClear=False, yellowLineClear=False, softwareAccepted=False,
                humanFeasibilityCertified=False, seconds=round(seconds, 3),
                error=error, **extra)


def _run_task(connection, function, item, out, options):
    # Every chart owns a session, including jobs=1. Native calls own additional
    # sessions recorded in process.json; the signal handler reaps those children.
    faulthandler.enable()
    os.setsid()
    work = out / 'processes' / item['id'].replace(':', '--')
    work.mkdir(parents=True, exist_ok=True)
    def terminate(signum, frame):
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        _stop_native(work, force=True)
        deadline = time.monotonic() + .2
        while time.monotonic() < deadline:
            try:
                pid, _ = os.waitpid(-1, os.WNOHANG)
                if pid == 0:
                    time.sleep(.005)
            except ChildProcessError:
                break
        os._exit(1)
    signal.signal(signal.SIGTERM, terminate)
    atomic_json(work / 'worker.json', dict(pid=os.getpid(), pgid=os.getpgrp(), active=True))
    start = time.monotonic()
    try:
        try:
            row = function(item, out, **options)
        except Exception as error:
            row = error_row(item['id'], str(error), time.monotonic() - start)
        connection.send(row)
    finally:
        atomic_json(work / 'worker.json', dict(pid=os.getpid(), pgid=os.getpgrp(), active=False))
        connection.close()


def _stop_chart(process, work):
    # Let a completed worker finish its checkpoint bookkeeping before signalling.
    process.join(.01)
    # Signal the native session before its owning worker can disappear.
    _stop_native(work, force=True)
    try:
        if os.getpgid(process.pid) == process.pid:
            os.killpg(process.pid, signal.SIGTERM)
        elif process.is_alive():
            process.terminate()
    except ProcessLookupError:
        pass
    process.join(.35)
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    if process.is_alive():
        process.kill()
    process.join()
    atomic_json(work / 'worker.json', dict(pid=process.pid, pgid=process.pid, active=False))


def run_charts(items, out, *, jobs=1, threads_per_job=1, fail_fast=False,
               chart_timeout_seconds=0.0, function=None, **options):
    """Bound dispatch with a parent-side wall-clock watchdog per isolated chart."""
    if not math.isfinite(chart_timeout_seconds) or chart_timeout_seconds < 0:
        raise ValueError('chart_timeout_seconds must be finite and nonnegative')
    function = function or process_chart
    clamp_threads(threads_per_job)
    options['threads_per_job'] = threads_per_job
    context = multiprocessing.get_context('fork')
    active = {}; cursor = 0; cutoff = len(items)
    try:
        while active or cursor < min(len(items), cutoff):
            while len(active) < jobs and cursor < min(len(items), cutoff):
                guard_resources()
                item = items[cursor]
                work = out / 'processes' / item['id'].replace(':', '--')
                work.mkdir(parents=True, exist_ok=True)
                (work / 'cancelled').unlink(missing_ok=True)
                receiver, sender = context.Pipe(duplex=False)
                # Preserve serial injected-Mock call accounting across the fork.
                # The callable itself still executes only in the isolated worker.
                if jobs == 1 and isinstance(function, Mock):
                    function._increment_mock_call(item, out, **options)
                process = context.Process(target=_run_task, args=(sender, function, item, out, options))
                process.start(); sender.close()
                active[cursor] = (process, receiver, time.monotonic(), work)
                cursor += 1
            for index, (process, receiver, started, work) in list(active.items()):
                elapsed = time.monotonic() - started
                if chart_timeout_seconds and elapsed >= chart_timeout_seconds:
                    row = error_row(items[index]['id'], 'chart-hard-timeout', elapsed,
                                    chartHardTimeout=True, wallClockTruncated=True,
                                    wallClockTruncationReasons=['chartHardTimeout'])
                elif receiver.poll():
                    try:
                        row = receiver.recv()
                    except EOFError:
                        row = error_row(items[index]['id'], 'chart-worker-exited', elapsed)
                elif not process.is_alive():
                    row = error_row(items[index]['id'], 'chart-worker-exited', elapsed)
                else:
                    continue
                if row.get('error') == 'chart-worker-exited':
                    process.join(timeout=.05)
                _stop_chart(process, work)
                if row.get('error') == 'chart-worker-exited':
                    row['workerExitCode'] = process.exitcode
                receiver.close(); del active[index]
                yield index, row
                if fail_fast and failed(row):
                    cutoff = min(cutoff, index)
            for index in list(active):
                if index > cutoff:
                    process, receiver, _, work = active.pop(index)
                    (work / 'cancelled').touch()
                    _stop_chart(process, work); receiver.close()
            if active:
                time.sleep(.005)
    finally:
        for process, receiver, _, work in active.values():
            _stop_chart(process, work); receiver.close()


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


def motion_snapshot(stage,plan):
    r=plan.get('report',{});m=plan.get('executionQualityMeasurements',{}).get('motionReview',{})
    return dict(stage=stage,redLineClear=is_clean(plan),coverage=r.get('coverage'),
        issues=dict(Counter(x['rule'] for x in r.get('issues',[]))),
        e007Subtypes=dict(Counter(x.get('subtype','unspecified') for x in r.get('issues',[]) if x['rule']=='E007')),
        ambiguities=len(r.get('timelineAudit',{}).get('ambiguities',[])),yellowLineClear=motion_clear(plan),
        yellowRegions=m.get('yellowRegionCount'),yellowKinds=dict(Counter(x['kind'] for x in m.get('yellowEvents',[]))),
        peakSpeed=m.get('route',{}).get('peakSpeed'),motionDemand=m.get('route',{}).get('motionDemand'),
        yellowSeverity=max((m.get(k,0) for k in ('peakSpeedRatio','maximumDisplacementRatio','maximumReversalRatio')),default=0))


def summarize(cid,plan,seconds):
    r=plan.get('report',{});p=plan.get('fingerPolicy',{})
    m=plan.get('executionQualityMeasurements',{}).get('motionReview',{})
    s=plan.get('search',{});t=plan.get('trajectoryRefinement',{})
    complete=s.get('generationCompleted',False)
    refined=t.get('completed',False) and t.get('status') in ('early-accept','refined','unchanged','refined-budget-exhausted','budget-exhausted')
    stages=plan.get('generation',{}).get('motionStages',[])
    return dict(id=cid,via='fresh-aff-solve',redLineClear=is_clean(plan),yellowLineClear=motion_clear(plan),yellowRegions=m.get('yellowRegionCount'),yellowKinds=dict(Counter(x['kind'] for x in m.get('yellowEvents',[]))),motionStages=stages,nativeInitialDraft=plan.get('nativeInitialDraft'),stageSeconds=plan.get('generation',{}).get('stageSeconds'),e007Subtypes=dict(Counter(x.get('subtype','unspecified') for x in r.get('issues',[]) if x['rule']=='E007')),valid=is_clean(plan),generationCompleted=complete,initialSearchCompleted=complete,
        jointPlannerAccepted=plan.get('jointPlannerAudit',{}).get('acceptedActions',0),legacyOperatorHits=plan.get('legacyOperatorHits',{}),
        issues=len(r.get('issues',[])),ambiguities=len(r.get('timelineAudit',{}).get('ambiguities',[])),
        accepted=p.get('accepted'),scope=p.get('fingerScopeSupported'),coverage=r.get('coverage'),risks=r.get('counts',{}).get('risk'),
        rules=dict(Counter(x['rule'] for x in r.get('issues',[]))),motionStatus=m.get('status','not-measured'),
        shortWideTransitions=m.get('shortWideTransitions'),microWideTransitions=m.get('microWideTransitions'),routeMotion=m.get('route'),refinementStatus=t.get('status'),
        refinementCompleted=t.get('completed',False),freshReplayCovered=is_clean(plan),
        softwareAccepted=bool(complete and is_clean(plan) and refined and motion_clear(plan) and ta_clear(plan)),
        humanFeasibilityCertified=False,seconds=round(seconds,3))


def plan_telemetry(plan):
    report = plan.get('report') or {}
    policy = plan.get('fingerPolicy') or {}
    refine = plan.get('trajectoryRefinement') or {}
    certs = policy.get('certificates') or []
    ambiguity = report.get('timelineAudit', {}).get('ambiguities') or []
    return dict(ambiguityKinds=dict(Counter(x.get('kind', 'unspecified') for x in ambiguity)),
                ecoRounds=refine.get('ecoRoundsTriggered', 0),
                ecoApplied=len(refine.get('appliedEcoMoves') or []),
                peakSimultaneousContacts=report.get('physicalContactPeak'),
                certCount=len(certs),
                necessaryCertCount=sum(c.get('necessary') is True or c.get('basis') == 'necessary' for c in certs),
                appliedCertCount=len(policy.get('appliedCertificates') or []),
                fingerScopeSupported=policy.get('fingerScopeSupported'),
                sameHandGeometryCompliant=policy.get('sameHandGeometryCompliant'),
                e001Track0Count=sum(e.get('rule') == 'E001' and e.get('track') == 0 for e in report.get('issues', [])))


def root_cause_bucket(row):
    """Exclusive engineering triage, ordered by evidence rather than chart names."""
    if row.get('error') or row.get('chartHardTimeout'):
        return 'error-or-timeout'
    if row.get('softwareAccepted'):
        return 'pass'
    rules = row.get('rules', row.get('issues', {}))
    rules = rules if isinstance(rules, dict) else {}
    if row.get('redLineClear'):
        if row.get('refinementStatus') == 'watchdog-interrupted':
            return 'yellow-only-refine-watchdog'
        if row.get('ecoRounds', 0) and not row.get('ecoApplied', 0):
            return 'yellow-only-eco-unapplied'
        return 'yellow-only-other' if not row.get('yellowLineClear') else 'acceptance-incomplete'
    kinds = row.get('ambiguityKinds') or {}
    if not sum(rules.values()) and row.get('ambiguities', 0) and kinds and all('dye' in k.lower() or k in ('simultaneous-color-priority', 'simultaneous-touch-priority') for k in kinds):
        return 'dye-ambiguity-only'
    multi = ((row.get('peakSimultaneousContacts') or 0) > 2 or
             (row.get('appliedCertCount') or 0) > 0)
    if multi and rules.get('E001'):
        if row.get('sameHandGeometryCompliant') is False:
            return 'multifinger-ergonomic-e001'
        # Track-0 classification requires a track witness, not merely a high peak.
        if row.get('e001Track0Count', 0):
            return 'multifinger-track0-e001'
        return 'multifinger-other-e001'
    if not multi and (rules.get('E006') or rules.get('E007')):
        return 'two-index-e006-e007-cascade'
    if not multi and rules.get('E001'):
        return 'two-index-e001-residual'
    return 'other-red-failure'


def chart_record(row):
    """Compact records have rule counts; legacy summary rows keep numeric issues."""
    rules = row.get('rules', row.get('issues', {}))
    rules = rules if isinstance(rules, dict) else {}
    result = dict(id=row['id'], seconds=row.get('seconds'), cpuSeconds=row.get('cpuSeconds'),
        stageSeconds=row.get('stageSeconds') or {},
        redLineClear=row.get('redLineClear', row.get('valid', False)),
        yellowLineClear=row.get('yellowLineClear', False),
        softwareAccepted=row.get('softwareAccepted', False), issues=rules,
        issueTotal=row.get('issueTotal', row.get('issues') if isinstance(row.get('issues'), int) else sum(rules.values())),
        ambiguities=row.get('ambiguities', 0), ambiguityKinds=row.get('ambiguityKinds') or {},
        yellowRegions=row.get('yellowRegions'), refinementStatus=row.get('refinementStatus'),
        ecoRounds=row.get('ecoRounds', 0), ecoApplied=row.get('ecoApplied', 0),
        peakSimultaneousContacts=row.get('peakSimultaneousContacts'), certCount=row.get('certCount', 0),
        necessaryCertCount=row.get('necessaryCertCount', 0), appliedCertCount=row.get('appliedCertCount', 0),
        fingerScopeSupported=row.get('fingerScopeSupported', row.get('scope')),
        sameHandGeometryCompliant=row.get('sameHandGeometryCompliant'),
        minTouchAreaStability=row.get('minTouchAreaStability'),
        wallClockTruncationReasons=row.get('wallClockTruncationReasons') or [],
        error=row.get('error'), chartHardTimeout=row.get('chartHardTimeout', False),
        e001Track0Count=row.get('e001Track0Count', 0), humanFeasibilityCertified=False)
    result['rootCauseBucket'] = root_cause_bucket(result)
    return result


def aggregate_records(records):
    measured = [r for r in records if isinstance(r.get('seconds'), (int, float))
                and math.isfinite(r['seconds']) and r['seconds'] >= 0]
    values = sorted(float(r['seconds']) for r in measured)
    def percentile(fraction):
        if not values:
            return None
        position = (len(values) - 1) * fraction
        lo = int(position); hi = min(lo + 1, len(values) - 1)
        return round(values[lo] + (values[hi] - values[lo]) * (position - lo), 6)
    slow = sorted(measured,
                  key=lambda r: (-r['seconds'], r['id']))[:20]
    keys = ('id', 'seconds', 'stageSeconds', 'redLineClear', 'yellowLineClear', 'softwareAccepted', 'rootCauseBucket')
    latency = dict(p50=percentile(.5), p90=percentile(.9), p99=percentile(.99),
                   max=max(values) if values else None,
                   mean=sum(values)/len(values) if values else None,
                   totalChartSeconds=sum(values), top20Slowest=[{k:r[k] for k in keys} for r in slow])
    timeouts = dict(refineWatchdog=0, externalRepair=0, nativeSolve=0, chartHardTimeout=0)
    buckets = {}
    for row in sorted(records, key=lambda r:r['id']):
        reasons = row.get('wallClockTruncationReasons') or []
        timeouts['refineWatchdog'] += int(row.get('refinementStatus') == 'watchdog-interrupted' or 'trajectoryRefinement.watchdog-interrupted' in reasons)
        for key in ('externalRepair', 'nativeSolve', 'chartHardTimeout'):
            timeouts[key] += int(bool(row.get(key)) if key == 'chartHardTimeout' else key in reasons)
        bucket = buckets.setdefault(root_cause_bucket(row), dict(count=0, representativeChartIds=[]))
        bucket['count'] += 1
        if len(bucket['representativeChartIds']) < 5:
            bucket['representativeChartIds'].append(row['id'])
    return dict(latencyStats=latency, timeoutCounts=timeouts, rootCauseBuckets=dict(sorted(buckets.items())))


def write_records(path, rows):
    temporary = path.with_name(path.name + f'.tmp.{os.getpid()}')
    try:
        with temporary.open('w') as stream:
            for row in sorted(rows, key=lambda r:r['id']):
                stream.write(json.dumps(chart_record(row), sort_keys=True) + '\n')
            stream.flush(); os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def load_checkpoint(out):
    previous = {}
    for name in ('progress.jsonl', 'records.jsonl'):
        path = out / name
        if not path.exists():
            continue
        with path.open() as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                    if not isinstance(row, dict) or not isinstance(row.get('id'), str):
                        continue
                except (ValueError, TypeError):
                    continue  # A torn final append must not prevent recovery.
                if name == 'records.jsonl':
                    if row['id'] in previous:
                        continue
                    row = dict(row, rules=row.get('issues') or {}, issues=row.get('issueTotal', 0),
                               valid=row.get('redLineClear', False), freshReplayCovered=row.get('redLineClear', False))
                    if row.get('error') is None:
                        row.pop('error', None)
                previous[row['id']] = row
    for cid, row in previous.items():
        if row.get('error') or ('certCount' in row and 'ambiguityKinds' in row):
            continue
        try:
            with gzip.open(out / 'plans' / (cid.replace(':', '--') + '.json.gz'), 'rt') as stream:
                plan = json.load(stream)
            previous[cid] = dict(plan_telemetry(plan), **row)
        except (OSError, ValueError, EOFError, TypeError, AttributeError):
            pass
    return previous


def valid_plan(out, cid):
    try:
        with gzip.open(out / 'plans' / (cid.replace(':', '--') + '.json.gz'), 'rt') as stream:
            plan = json.load(stream)
        return isinstance(plan, dict) and isinstance(plan.get('contacts'), list) and isinstance(plan.get('report'), dict)
    except (OSError, ValueError, EOFError):
        return False


def legacy_operator_telemetry(rows):
    totals={}
    for chart in rows:
        for name,entry in chart.get('legacyOperatorHits',{}).items():
            total=totals.setdefault(name,dict(totalAttempts=0,totalHits=0,totalSeconds=0.,hitCharts=set()))
            total['totalAttempts']+=entry.get('attempts',0)
            total['totalHits']+=entry.get('hits',0)
            total['totalSeconds']+=entry.get('seconds',0.)
            if entry.get('hits',0)>0:total['hitCharts'].add(chart['id'])
    return {name:dict(total, totalSeconds=round(total['totalSeconds'],3),hitCharts=sorted(total['hitCharts']))
            for name,total in sorted(totals.items())}


def replay_input(plan, **options):
    """Keep explicit local permissions with contacts; never trust derived reports."""
    payload = {key: plan[key] for key in ('format', 'contacts', 'supplement', 'techniqueInvocations') if key in plan}
    return dict(payload, **options)


def incidental_gray_ta_failure(source, plan):
    ta = plan['executionQualityMeasurements']['touchAreaStability']
    witness = ta.get('worstWitness')
    if not witness or not witness.get('nativeColorReleased'):
        return False
    object_row = next((o for o in source['objects'] if o['id'] == witness['source']), None)
    contact = next((c for c in plan['contacts'] if c['id'] == witness['contact']), None)
    if object_row is None or object_row['kind'] != 'arc' or contact is None:
        return False
    hands = rule_definitions()['execution.json']['arcHandAssignment']['colorToHand']
    required = hands.get(str(int(object_row['geometry']['color'])))
    return bool(required) and not contact['finger'].startswith(required + '.')


def process_chart(item,out,*,beam_width=12,timeout=0,maximum_seconds=28,repair_seconds=12,repair_rounds=2,refine_rounds=3,threads_per_job=1,work_scale=1,fixed_arc_hands=False):
    """AFF, rules and explicit manifest tool declarations are the only inputs."""
    clamp_threads(threads_per_job)
    start=time.monotonic();cpu_start=cpu_seconds();slug=item['id'].replace(':','--');aff=Path(item['path']);work=out/'processes'/slug
    work.mkdir(parents=True,exist_ok=True)
    stage='judgment'
    try:
        source=native('judgment',aff,timeout=timeout,work=work)
        atomic_gzip(out/'judgment'/(slug+'.json.gz'),source)
        native_started=time.monotonic();stage='nativeSolve'
        settings=dict(beamWidth=beam_width,maximumSeconds=maximum_seconds,workScale=work_scale,deferTrajectoryRefinement=True)
        if fixed_arc_hands:
            settings['fixedArcHandProposals'] = True
        if 'supplement' in item:
            settings['supplement']=item['supplement']
        plan=native('solve',aff,settings=settings,timeout=timeout,work=work)
        native_seconds=time.monotonic()-native_started
        if plan.get('generation',{}).get('method')!='aff-only-native-search/1':
            raise ValueError('Engine did not identify fresh AFF-only generation')
        lineage={k:v for k,v in plan.items() if k not in ('format','contacts','report','measurements','fingerPolicy','executionQualityMeasurements','inputProfile','timeOriginMs')}
        stage='nativeCheck'
        checked=native('check',aff,plan=replay_input(plan),timeout=timeout,work=work)
        stages=[motion_snapshot('after-native-solve',checked)]
        repair_started=time.monotonic()
        repair_audit=[]
        def failures(value):
            report=value['report'];return (len(report['issues'])+len(report['timelineAudit']['ambiguities']),-len(report['judgmentHits']))
        requested_repair_seconds=repair_seconds
        for step in range(repair_rounds):
            if is_clean(checked):break
            policy = plan.get('fingerPolicy', {})
            applied = set(policy.get('appliedCertificates', []))
            pending_certificates = any(c.get('id') not in applied
                                       for c in policy.get('certificates', []))
            needs_reserved_repair = (plan.get('packetCompletion', {}).get('budgetExhausted', False)
                                     or pending_certificates
                                     or plan.get('stageBudgetAudit', {}).get('stageTwoSeconds', math.inf) <= 0)
            if (step == 0 and plan.get('multiFingerRepairBypass', {}).get('bypassed')
                    and not needs_reserved_repair):
                repair_audit.append(dict(round=1, applied=False, skipped='multi-finger-certified-bypass'))
                break
            if step >= repair_rounds:break
            if step > 0:repair_seconds=requested_repair_seconds
            try:
                stage='externalRepair'
                proposal=native('repair',aff,plan=replay_input(checked,workScale=work_scale,
                    repairOptions=dict(maximumSeconds=repair_seconds)),timeout=timeout,work=work)
                verified=native('check',aff,plan=replay_input(proposal),timeout=timeout,work=work)
            except ValueError as error:
                repair_audit.append(dict(round=step+1,applied=False,error=str(error)));break
            partial=failures(verified)==failures(checked) and partial_hand_repair_progress(checked,verified)
            peak_admitted=repair_peak_admissible(checked,verified)
            improves=nominal_repair_progress(checked,verified)
            repair_audit.append(dict(round=step+1,before=failures(checked),after=failures(verified),applied=improves,
                partialActualHandEventProgress=partial,
                physicalPeakAdmitted=peak_admitted,nominalEventContractAdmitted=improves,
                actualHandEventsBefore=checked.get('executionQualityMeasurements',{}).get('arcHandActualEvents',{}).get('count'),
                actualHandEventsAfter=verified.get('executionQualityMeasurements',{}).get('arcHandActualEvents',{}).get('count'),
                motionBefore=motion_snapshot('before-external-repair',checked),motionAfter=motion_snapshot('after-external-repair',verified),
                methods=proposal.get('replayRepairs',[]),arcHandRepairs=proposal.get('arcHandRepairAudit',[]),
                finalAdmission=proposal.get('repairFinalAdmission'),continuityCandidateAudit=proposal.get('continuityRepairAudit',[]),
                stageBudgetAudit=proposal.get('stageBudgetAudit'),packetCompletion=proposal.get('packetCompletion'),
                requestedSeconds=repair_seconds,workBudget=proposal.get("workBudget"),repairWorkExhausted=proposal.get("repairBudgetExhausted",False),
                acceptedWindowReplans=[x for x in proposal.get('localWindowReplanAudit',[]) if x.get('accepted')]))
            if not improves:break
            checked=verified
        repair_elapsed=time.monotonic()-repair_started
        stages.append(motion_snapshot('before-local-refinement',checked))
        stage_dir=out/'stages';stage_dir.mkdir(exist_ok=True)
        atomic_gzip(stage_dir/(slug+'.before-refine.json.gz'),checked)
        if is_clean(checked) and motion_clear(checked) and ta_clear(checked):
            lineage['trajectoryRefinement']=dict(status='early-accept',completed=True,replayChecks=0,
                reason='independent-replay-motion-and-touch-area-clear')
        elif not is_clean(checked):
            lineage['trajectoryRefinement']=dict(status='requires-unambiguous-legal-input',completed=False,replayChecks=0)
        else:
            lineage['trajectoryRefinement']=dict(status='deferred-motion-review',completed=False,replayChecks=0)
        lineage['generation']['freshRepairAudit']=repair_audit
        refinement_started=time.monotonic()
        refinement_audit=[];initial=checked['measurements'] if 'measurements' in checked else None
        shape_reference=checked
        ta_windows=[]
        initial_route=checked.get('executionQualityMeasurements',{}).get('motionReview',{}).get('route',{})
        for step in range(refine_rounds):
            review=checked.get('executionQualityMeasurements',{}).get('motionReview',{})
            if not is_clean(checked) or (motion_clear(checked) and ta_clear(checked)):break
            try:
                prior_eco=lineage.get('trajectoryRefinement',{})
                refine_options=dict(strength='deep',ecoRoundsUsed=prior_eco.get('ecoRoundsTriggered',0),appliedEcoMoves=prior_eco.get('appliedEcoMoves',[]))
                polished=native('refine',aff,plan=replay_input(checked,workScale=work_scale,refinementOptions=refine_options),timeout=timeout,work=work)
                candidate=native('check',aff,plan=replay_input(polished),timeout=timeout,work=work)
            except ValueError as error:
                refinement_audit.append(dict(round=step+1,applied=False,error=str(error)))
                lineage['trajectoryRefinement']=dict(status='operator-error',completed=False,error=str(error));break
            lineage['trajectoryRefinement']=polished['trajectoryRefinement']
            before=review['route'];after=candidate['executionQualityMeasurements']['motionReview']['route']
            if any(v[k] is None for v in (before,after,initial_route) for k in ('peakSpeed','motionDemand')):
                refinement_audit.append(dict(round=step+1,applied=False,reason='incomplete-motion-measurement'));break
            before_yreg=review['yellowRegionCount']
            after_yreg=candidate['executionQualityMeasurements']['motionReview']['yellowRegionCount']
            eco_moves=polished['trajectoryRefinement'].get('appliedEcoMoves',[])
            ta_improved=(after_yreg == before_yreg == 0 and
                ta_refinement_progress(checked,candidate,polished['trajectoryRefinement']))
            improved=ta_improved or after_yreg<before_yreg or (after_yreg<=before_yreg and
                (after['peakSpeed'],after['motionDemand'])<(before['peakSpeed'],before['motionDemand']))
            band=rule_definitions()['execution.json']['cost']['nearTieFraction']
            candidate_ta_windows=ta_windows+polished['trajectoryRefinement'].get('taPolishWindows',[])
            shape_audit=refinement_shape_audit(shape_reference,candidate,polished['trajectoryRefinement'].get('appliedEcoMoves',[]),candidate_ta_windows)
            metrics=candidate['measurements'];physical=(initial is not None and is_clean(candidate) and
                not shape_audit['normalGeometryChanged'] and not shape_audit['outsideSpeedIncreased'] and
                shape_audit.get('outsideMotionAfter',0)<=shape_audit.get('outsideMotionBefore',0)+1e-7 and
                (bool(eco_moves) or (ta_improved and bool(candidate_ta_windows)) or (metrics['cost']['total']<=initial['cost']['total']+1e-7 and
                metrics['tail2s']<=initial['tail2s']+band*max(1,initial['tail2s'])+1e-7 and
                metrics['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds']<=initial['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds']+band*max(1,initial['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds'])+1e-7)) and
                after_yreg<=before_yreg and
                ((ta_improved and after['peakSpeed'] <= candidate['executionQualityMeasurements']['motionReview']['peakSpeedThreshold']+1e-7) or
                 (after['peakSpeed']<=initial_route['peakSpeed']+1e-7 and after['motionDemand']<=initial_route['motionDemand']+1e-7)))
            refinement_audit.append(dict(round=step+1,status=polished['trajectoryRefinement']['status'],before=before,after=after,shapeAudit=shape_audit,proof=polished['trajectoryRefinement'],applied=bool(improved and physical)))
            if not improved or not physical:break
            checked=candidate;ta_windows=candidate_ta_windows;lineage['trajectoryRefinement']=polished['trajectoryRefinement']
            if (not polished['trajectoryRefinement'].get('searchCompleted',polished['trajectoryRefinement'].get('completed'))
                    and after_yreg >= before_yreg):break
        stages.append(motion_snapshot('after-local-refinement',checked))
        lineage['generation']['stageSeconds']=dict(nativeSolve=native_seconds,nativeInternalRepair=plan.get('nativeStageSeconds',{}).get('repair'),jointPlanning=plan.get('nativeStageSeconds',{}).get('jointPlanning'),externalRepair=repair_elapsed,externalRefinement=time.monotonic()-refinement_started,nativePostDraft=plan.get('nativeInitialDraft',{}).get('nativePostDraftSeconds'))
        lineage['generation']['motionStages']=stages
        lineage['generation']['freshRefinementAudit']=refinement_audit
        checked.update(lineage)
        # External repair can reveal a legal gray hit only after native search
        # has returned. Give its physical role allocation one fresh AFF retry.
        if (not fixed_arc_hands and not item.get('supplement') and is_clean(checked) and
                motion_clear(checked) and not ta_clear(checked) and
                not checked['fingerPolicy'].get('extraEpisodes') and incidental_gray_ta_failure(source, checked)):
            alternate_out = out / 'fixed-arc-hand-candidates'
            alternate_row = process_chart(item, alternate_out, beam_width=beam_width, timeout=timeout,
                maximum_seconds=maximum_seconds, repair_seconds=requested_repair_seconds, repair_rounds=repair_rounds,
                refine_rounds=refine_rounds, threads_per_job=threads_per_job, work_scale=work_scale, fixed_arc_hands=True)
            audit = dict(admitted=False, result=chart_record(alternate_row))
            if alternate_row.get('softwareAccepted'):
                with gzip.open(alternate_out / 'plans' / (slug + '.json.gz'), 'rt') as stream:
                    alternate = json.load(stream)
                # A complete alternative still has to retain every physical
                # Source obligation and stay inside the original two-index scope.
                old_inputs = {e['source'] for e in checked['report']['timelineAudit']['physicalInputConsumptions']}
                new_inputs = {e['source'] for e in alternate['report']['timelineAudit']['physicalInputConsumptions']}
                if old_inputs == new_inputs and not alternate['fingerPolicy'].get('extraEpisodes'):
                    checked = alternate
                    audit['admitted'] = True
            checked['lateFixedArcHandRecovery'] = audit
        atomic_gzip(out/'plans'/(slug+'.json.gz'),checked)
        wall=time.monotonic()-start
        row=summarize(item['id'],checked,wall)
        row.update(plan_telemetry(checked))
        internal_budget=rule_definitions().get('execution.json',{}).get('search',{}).get('replayRepair',{}).get('maximumSeconds',repair_seconds)
        row.update(runtime_diagnostics(checked,wall,cpu_seconds()-cpu_start,maximum_seconds,repair_seconds,internal_budget))
        return row
    except Exception as error:
        diagnostics=runtime_diagnostics({},time.monotonic()-start,cpu_seconds()-cpu_start,maximum_seconds,repair_seconds)
        if 'timed out' in str(error).lower() or 'timeout' in str(error).lower():
            diagnostics.update(wallClockTruncated=True,wallClockTruncationReasons=[stage])
        if stage=='nativeSolve':diagnostics['stageSeconds']={'nativeSolve':round(time.monotonic()-native_started,3)}
        return dict(id=item['id'],via='fresh-aff-error',valid=False,freshReplayCovered=False,
                    error=str(error),humanFeasibilityCertified=False,
                    redLineClear=False,yellowLineClear=False,softwareAccepted=False,
                    **diagnostics)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--manifest',type=Path,default=ROOT/'data/corpus.json')
    p.add_argument('--shard',type=int,default=0);p.add_argument('--num-shards',type=int,default=1)
    add_parallel_arguments(p);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--chart-id',action='append',default=[]);p.add_argument('--limit',type=int,default=0)
    p.add_argument('--beam-width',type=int,choices=range(1,65),default=12)
    p.add_argument('--work-scale',type=int,choices=range(1,17),default=1)
    p.add_argument('--timeout',type=float,default=0);p.add_argument('--maximum-seconds',type=float,default=28)
    p.add_argument('--repair-seconds',type=float,default=12);p.add_argument('--repair-rounds',type=int,choices=range(0,4),default=2)
    p.add_argument('--refine-rounds',type=int,choices=range(0,9),default=3)
    p.add_argument('--chart-timeout-seconds', type=float, default=0.0, help='Optional external watchdog; disabled by default')
    p.add_argument('--retry-errors', action='store_true', help='Retry checkpoint errors and interrupted charts')
    p.add_argument('--force',action='store_true',help='Regenerate this run from AFF again')
    p.add_argument('--fail-fast',action='store_true',help='Stop at the first runtime error or software acceptance failure')
    a=p.parse_args()
    if a.num_shards<1 or not 0<=a.shard<a.num_shards:p.error('Invalid shard')
    if a.limit<0 or a.timeout<0 or not 0<a.maximum_seconds<=28 or not 0<a.repair_seconds<=24:p.error('Invalid limit or time budget')
    if not math.isfinite(a.chart_timeout_seconds) or a.chart_timeout_seconds < 0:p.error('Invalid chart timeout')
    items=json.loads(a.manifest.read_text())
    if a.chart_id:
        unknown=set(a.chart_id)-{x['id'] for x in items}
        if unknown:p.error('Unknown chart IDs: '+','.join(sorted(unknown)))
        items=[x for x in items if x['id'] in a.chart_id]
    items=sorted(items,key=lambda x:x['id'])[a.shard::a.num_shards]
    if a.limit:items=items[:a.limit]
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=True)
    for name in ('plans','judgment','processes'):(out/name).mkdir(exist_ok=True)
    protocol=dict(format='fresh-aff-execution-validation/1',inputs=items,rules=rule_definitions(),
        configuration=configuration(),beamWidth=a.beam_width,maximumSeconds=a.maximum_seconds,budgetMode="operation-count",workScale=a.work_scale,
        timeout=a.timeout,chartTimeoutSeconds=a.chart_timeout_seconds,jobs=a.jobs,threadsPerJob=a.threads_per_job,historicalContacts=False,frozenOutputFallback=False,
        repairSeconds=a.repair_seconds,repairRounds=a.repair_rounds,
        refineRounds=a.refine_rounds,
        failFast=a.fail_fast,
        scope='Full native AFF generation and independent replay; motion screening and human validity separate.')
    path=out/'protocol.json'
    if path.exists() and json.loads(path.read_text())!=protocol:
        raise ValueError('Run rules, inputs or options changed; use a new output directory')
    atomic_json(path,protocol);progress=out/'progress.jsonl';previous={}
    if not a.force:
        previous=load_checkpoint(out)
        previous={cid:row for cid,row in previous.items()
                  if (not a.retry_errors if row.get('error') else valid_plan(out,cid))}
    prior_seconds=0.0
    if previous and (out/'summary.json').exists():
        try:
            prior_seconds=float(json.loads((out/'summary.json').read_text()).get('seconds',0))
            if not math.isfinite(prior_seconds) or prior_seconds < 0:prior_seconds=0.0
        except (OSError,ValueError,TypeError):
            pass
    rows=[];start=time.monotonic()
    atomic_json(out/'runner-process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),active=True,startedAt=datetime.now(timezone.utc).isoformat()))
    def write_summary(rows):
        summary=dict(format=protocol['format'],total=len(items),visited=len(rows),pending=len(items)-len(rows),
            replayClean=sum(x.get('valid',False) for x in rows),freshReplayCovered=sum(x.get('freshReplayCovered',False) for x in rows),
            redLineClean=sum(x.get('redLineClear',x.get('valid',False)) for x in rows),
            yellowLineClear=sum(x.get('yellowLineClear',False) for x in rows),
            motionScreenClear=sum(x.get('yellowLineClear',False) for x in rows),
            softwareAccepted=sum(x.get('softwareAccepted',False) for x in rows),
            errors=sum('error' in x for x in rows),historicalContacts=False,frozenOutputFallback=False,
            humanFeasibilityCertified=False,jobs=a.jobs,threadsPerJob=a.threads_per_job,seconds=prior_seconds+time.monotonic()-start,rows=rows)
        summary['legacyOperatorTelemetry']=legacy_operator_telemetry(rows)
        summary.update(aggregate_records([chart_record(row) for row in rows]))
        write_records(out/'records.jsonl',rows)
        atomic_json(out/'summary.json',summary)
        print(json.dumps({k:v for k,v in summary.items() if k!='rows'},ensure_ascii=False),flush=True)
    try:
        temporary=progress.with_name(progress.name+f'.tmp.{os.getpid()}')
        try:
            with temporary.open('w') as repaired:
                for cid in sorted(previous):
                    repaired.write(json.dumps(previous[cid])+'\n')
                repaired.flush();os.fsync(repaired.fileno())
            temporary.replace(progress)
        finally:
            temporary.unlink(missing_ok=True)
        with progress.open('a') as log:
            indexed={i:previous[item['id']] for i,item in enumerate(items) if item['id'] in previous}
            remaining=[item for item in items if item['id'] not in previous]
            indices={item['id']:i for i,item in enumerate(items)}
            options=dict(beam_width=a.beam_width,timeout=a.timeout,maximum_seconds=a.maximum_seconds,work_scale=a.work_scale,
                         repair_seconds=a.repair_seconds,repair_rounds=a.repair_rounds,refine_rounds=a.refine_rounds)
            for _,row in run_charts(remaining,out,jobs=a.jobs,threads_per_job=a.threads_per_job,
                                    fail_fast=a.fail_fast,chart_timeout_seconds=a.chart_timeout_seconds,**options):
                log.write(json.dumps(row)+'\n');log.flush();os.fsync(log.fileno())
                indexed[indices[row['id']]]=row
                rows=[indexed[i] for i in sorted(indexed)]
                write_summary(rows)
            rows=[indexed[i] for i in sorted(indexed)]
            write_summary(rows)
            if a.fail_fast and any(failed(row) for row in rows):
                atomic_json(out/'failure.json',next(row for row in rows if failed(row)))
            elif not any(failed(row) for row in rows):
                (out/'failure.json').unlink(missing_ok=True)
    finally:
        atomic_json(out/'runner-process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),active=False))
    return 0 if len(rows)==len(items) and all(x.get('softwareAccepted',False) and 'error' not in x for x in rows) else 1


if __name__=='__main__':raise SystemExit(main())
