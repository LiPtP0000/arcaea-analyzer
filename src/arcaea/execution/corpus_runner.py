"""Parallel AFF-only B validation. Historical contacts never enter generation."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import gzip
import json
import os
from pathlib import Path
import time
import resource
import signal
from concurrent.futures import ProcessPoolExecutor, wait, FIRST_COMPLETED
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.execution.representative_survey import normal_motion_audit
from arcaea.execution.event_identity import event_rows, rule_events
from arcaea.app.pipeline import native as _native, configuration, rule_definitions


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
        temporary.write_bytes(gzip.compress(json.dumps(value, separators=(',', ':')).encode(), compresslevel=1, mtime=0))
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)


def refinement_shape_audit(before, after, moves):
    """Authorize only actual bounded ECO changes; retain independent outside review."""
    if not moves:
        return normal_motion_audit(before, after)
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
                valid = valid and a.get('pressSource') is None and any(m['kind'] == 'eco-clock-relax' and
                    m['windowMs'][0] <= min(a[clock], b[clock]) <= max(a[clock], b[clock]) <= m['windowMs'][1]
                    for m in episodes)
        valid = valid and b['startMs'] >= a['startMs'] and b['endMs'] <= a['endMs']
        if not valid:
            return dict(normalGeometryChanged=True, outsideSpeedIncreased=True)
        authorized[cid] = b
    # Compare real before/after routes, with an explicit ECO window exemption.
    # Normal geometry auditing additionally understands authorized clock/finger
    # changes through its optional contact-specific authorization map.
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
    if (stages.get('nativeSolve') or 0) >= maximum_seconds - .5:
        reasons.append('nativeSolve')
    if (stages.get('nativeInternalRepair') or 0) >= (native_repair_seconds if native_repair_seconds is not None else repair_seconds) - .5:
        reasons.append('nativeInternalRepair')
    if plan.get('generation', {}).get('freshRepairAudit') and not is_clean(plan) and (stages.get('externalRepair') or 0) >= repair_seconds - .5:
        reasons.append('externalRepair')
    if plan.get('trajectoryRefinement', {}).get('status') == 'watchdog-interrupted':
        reasons.append('trajectoryRefinement.watchdog-interrupted')
    if plan.get('search', {}).get('generationCompleted') is False:
        reasons.append('search.generationCompleted')
    ratio = round(wall / cpu, 3) if cpu > .001 else None
    ta = (plan.get('executionQualityMeasurements') or {}).get('touchAreaStability') or {}
    return dict(seconds=round(wall, 3), cpuSeconds=round(cpu, 3), wallToCpuRatio=ratio,
                wallClockTruncated=bool(reasons), wallClockTruncationReasons=reasons,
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


def _initialize_worker(threads):
    clamp_threads(threads)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)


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


def _run_task(function, item, out, options):
    work = out / 'processes' / item['id'].replace(':', '--')
    work.mkdir(parents=True, exist_ok=True)
    if (work / 'cancelled').exists():
        return dict(id=item['id'], error='Chart cancelled after fail-fast', softwareAccepted=False)
    atomic_json(work / 'worker.json', dict(pid=os.getpid(), active=True))
    try:
        return function(item, out, **options)
    finally:
        atomic_json(work / 'worker.json', dict(pid=os.getpid(), active=False))


def run_charts(items, out, *, jobs=1, threads_per_job=1, fail_fast=False,
               function=None, **options):
    """Bound dispatch; retain earlier in-flight charts to determine the first failure."""
    function = function or process_chart
    clamp_threads(threads_per_job)
    options['threads_per_job'] = threads_per_job
    if jobs == 1:
        for index, item in enumerate(items):
            guard_resources()
            row = function(item, out, **options)
            yield index, row
            if fail_fast and failed(row):
                break
        return
    pool = ProcessPoolExecutor(max_workers=jobs, initializer=_initialize_worker,
                               initargs=(threads_per_job,))
    pending = {}; cancelled = {}; cursor = 0; cutoff = len(items); aborted = True
    try:
        while pending or cursor < min(len(items), cutoff):
            while len(pending) < jobs and cursor < min(len(items), cutoff):
                guard_resources()
                work = out / 'processes' / items[cursor]['id'].replace(':', '--')
                (work / 'cancelled').unlink(missing_ok=True)
                future = pool.submit(_run_task, function, items[cursor], out, options)
                pending[future] = cursor
                cursor += 1
            done, _ = wait(pending, return_when=FIRST_COMPLETED)
            for future in sorted(done, key=lambda f: pending[f]):
                index = pending.pop(future)
                if future.cancelled():
                    continue
                row = future.result()
                yield index, row
                if fail_fast and failed(row):
                    cutoff = min(cutoff, index)
            # Finish earlier indices, but stop later native process trees immediately.
            for future, index in list(pending.items()):
                if index > cutoff:
                    future.cancel()
                    work = out / 'processes' / items[index]['id'].replace(':', '--')
                    work.mkdir(parents=True, exist_ok=True)
                    (work / 'cancelled').touch()
                    _stop_native(work)
                    cancelled[future] = work
                    pending.pop(future)
            if cutoff < len(items) and not pending:
                break
        aborted = False
    finally:
        if aborted:
            for future, index in pending.items():
                future.cancel()
                cancelled[future] = out / 'processes' / items[index]['id'].replace(':', '--')
        if cancelled:
            deadline = time.monotonic() + .5
            while any(not f.done() for f in cancelled) and time.monotonic() < deadline:
                for future, work in cancelled.items():
                    if not future.done():
                        _stop_native(work)
                time.sleep(.01)
            for future, work in cancelled.items():
                if not future.done():
                    _stop_native(work, force=True)
            # Default SIGTERM is reserved for workers that did not return after their
            # native group was stopped. No signal exception crosses executor queues.
            if any(not f.done() for f in cancelled):
                for worker in list(pool._processes.values()):
                    if worker.is_alive():
                        worker.terminate()
        pool.shutdown(wait=True, cancel_futures=True)


def is_clean(plan):
    r=plan.get('report',{});p=plan.get('fingerPolicy',{})
    return (r.get('status')=='valid' and r.get('coverage')==1 and not r.get('sourceIssues') and not r.get('issues') and
            not r.get('timelineAudit',{}).get('ambiguities') and
            p.get('accepted') is True and p.get('fingerScopeSupported') is True)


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
        softwareAccepted=bool(complete and is_clean(plan) and refined and motion_clear(plan)),
        humanFeasibilityCertified=False,seconds=round(seconds,3))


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


def process_chart(item,out,*,beam_width=12,timeout=60,maximum_seconds=28,repair_seconds=12,repair_rounds=2,refine_rounds=3,threads_per_job=1):
    """Only AFF and rules are inputs; verification uses this invocation's contacts."""
    clamp_threads(threads_per_job)
    start=time.monotonic();cpu_start=cpu_seconds();slug=item['id'].replace(':','--');aff=Path(item['path']);work=out/'processes'/slug
    work.mkdir(parents=True,exist_ok=True)
    try:
        source=native('judgment',aff,timeout=timeout,work=work)
        atomic_gzip(out/'judgment'/(slug+'.json.gz'),source)
        native_started=time.monotonic()
        plan=native('solve',aff,settings=dict(beamWidth=beam_width,maximumSeconds=maximum_seconds,deferTrajectoryRefinement=True),timeout=timeout,work=work)
        native_seconds=time.monotonic()-native_started
        if plan.get('generation',{}).get('method')!='aff-only-native-search/1':
            raise ValueError('Engine did not identify fresh AFF-only generation')
        lineage={k:v for k,v in plan.items() if k not in ('format','contacts','report','measurements','fingerPolicy','executionQualityMeasurements','inputProfile','timeOriginMs')}
        checked=native('check',aff,plan=dict(format=plan['format'],contacts=plan['contacts']),timeout=timeout,work=work)
        stages=[motion_snapshot('after-native-solve',checked)]
        repair_started=time.monotonic()
        repair_audit=[]
        def failures(value):
            report=value['report'];return (len(report['issues'])+len(report['timelineAudit']['ambiguities']),-len(report['judgmentHits']))
        for step in range(repair_rounds):
            if is_clean(checked):break
            if step == 0 and plan.get('multiFingerRepairBypass', {}).get('bypassed'):
                repair_audit.append(dict(round=1, applied=False, skipped='multi-finger-certified-bypass'))
                break
            if (step == 0 and not plan.get('repairBudgetExhausted', False)
                    and plan.get('generationCompleted', plan.get('search', {}).get('generationCompleted', True))
                    and checked['contacts'] == plan['contacts'] and native_seconds < maximum_seconds - 2):
                repair_rounds = min(repair_rounds, 1)
                repair_seconds = min(repair_seconds, 6)
            if step >= repair_rounds:break
            try:
                proposal=native('repair',aff,plan=dict(format=checked['format'],contacts=checked['contacts'],
                    repairOptions=dict(maximumSeconds=repair_seconds)),timeout=timeout,work=work)
                verified=native('check',aff,plan=dict(format=proposal['format'],contacts=proposal['contacts']),timeout=timeout,work=work)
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
                acceptedWindowReplans=[x for x in proposal.get('localWindowReplanAudit',[]) if x.get('accepted')]))
            if not improves:break
            checked=verified
        repair_elapsed=time.monotonic()-repair_started
        stages.append(motion_snapshot('before-local-refinement',checked))
        stage_dir=out/'stages';stage_dir.mkdir(exist_ok=True)
        atomic_gzip(stage_dir/(slug+'.before-refine.json.gz'),checked)
        if is_clean(checked) and motion_clear(checked):
            lineage['trajectoryRefinement']=dict(status='early-accept',completed=True,replayChecks=0,
                reason='independent-replay-and-motion-screen-clear')
        elif not is_clean(checked):
            lineage['trajectoryRefinement']=dict(status='requires-unambiguous-legal-input',completed=False,replayChecks=0)
        else:
            lineage['trajectoryRefinement']=dict(status='deferred-motion-review',completed=False,replayChecks=0)
        lineage['generation']['freshRepairAudit']=repair_audit
        refinement_started=time.monotonic()
        refinement_audit=[];initial=checked['measurements'] if 'measurements' in checked else None
        shape_reference=checked
        initial_route=checked.get('executionQualityMeasurements',{}).get('motionReview',{}).get('route',{})
        for step in range(refine_rounds):
            review=checked.get('executionQualityMeasurements',{}).get('motionReview',{})
            if not is_clean(checked) or motion_clear(checked):break
            try:
                prior_eco=lineage.get('trajectoryRefinement',{})
                refine_options=dict(strength='deep',ecoRoundsUsed=prior_eco.get('ecoRoundsTriggered',0),appliedEcoMoves=prior_eco.get('appliedEcoMoves',[]))
                polished=native('refine',aff,plan=dict(format=checked['format'],contacts=checked['contacts'],refinementOptions=refine_options),timeout=timeout,work=work)
                candidate=native('check',aff,plan=dict(format=polished['format'],contacts=polished['contacts']),timeout=timeout,work=work)
            except ValueError as error:
                refinement_audit.append(dict(round=step+1,applied=False,error=str(error)))
                lineage['trajectoryRefinement']=dict(status='operator-error',completed=False,error=str(error));break
            lineage['trajectoryRefinement']=polished['trajectoryRefinement']
            before=review['route'];after=candidate['executionQualityMeasurements']['motionReview']['route']
            if any(v[k] is None for v in (before,after,initial_route) for k in ('peakSpeed','motionDemand')):
                refinement_audit.append(dict(round=step+1,applied=False,reason='incomplete-motion-measurement'));break
            improved=(after['peakSpeed'],after['motionDemand'])<(before['peakSpeed'],before['motionDemand'])
            band=rule_definitions()['execution.json']['cost']['nearTieFraction']
            shape_audit=refinement_shape_audit(shape_reference,candidate,polished['trajectoryRefinement'].get('appliedEcoMoves',[]))
            metrics=candidate['measurements'];physical=(initial is not None and is_clean(candidate) and
                not shape_audit['normalGeometryChanged'] and not shape_audit['outsideSpeedIncreased'] and
                shape_audit.get('outsideMotionAfter',0)<=shape_audit.get('outsideMotionBefore',0)+1e-7 and
                metrics['cost']['total']<=initial['cost']['total']+1e-7 and
                metrics['tail2s']<=initial['tail2s']+band*max(1,initial['tail2s'])+1e-7 and
                metrics['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds']<=initial['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds']+band*max(1,initial['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds'])+1e-7 and
                after['peakSpeed']<=initial_route['peakSpeed']+1e-7 and after['motionDemand']<=initial_route['motionDemand']+1e-7)
            refinement_audit.append(dict(round=step+1,status=polished['trajectoryRefinement']['status'],before=before,after=after,shapeAudit=shape_audit,proof=polished['trajectoryRefinement'],applied=bool(improved and physical)))
            if not improved or not physical:break
            checked=candidate;lineage['trajectoryRefinement']=polished['trajectoryRefinement']
            if not polished['trajectoryRefinement'].get('searchCompleted',polished['trajectoryRefinement'].get('completed')):break
        stages.append(motion_snapshot('after-local-refinement',checked))
        lineage['generation']['stageSeconds']=dict(nativeSolve=native_seconds,nativeInternalRepair=plan.get('nativeStageSeconds',{}).get('repair'),jointPlanning=plan.get('nativeStageSeconds',{}).get('jointPlanning'),externalRepair=repair_elapsed,externalRefinement=time.monotonic()-refinement_started,nativePostDraft=plan.get('nativeInitialDraft',{}).get('nativePostDraftSeconds'))
        lineage['generation']['motionStages']=stages
        lineage['generation']['freshRefinementAudit']=refinement_audit
        checked.update(lineage)
        atomic_gzip(out/'plans'/(slug+'.json.gz'),checked)
        wall=time.monotonic()-start
        row=summarize(item['id'],checked,wall)
        internal_budget=rule_definitions().get('execution.json',{}).get('search',{}).get('replayRepair',{}).get('maximumSeconds',repair_seconds)
        row.update(runtime_diagnostics(checked,wall,cpu_seconds()-cpu_start,maximum_seconds,repair_seconds,internal_budget))
        return row
    except Exception as error:
        return dict(id=item['id'],via='fresh-aff-error',valid=False,freshReplayCovered=False,
                    error=str(error),humanFeasibilityCertified=False,
                    **runtime_diagnostics({},time.monotonic()-start,cpu_seconds()-cpu_start,maximum_seconds,repair_seconds))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--manifest',type=Path,default=ROOT/'data/corpus.json')
    p.add_argument('--shard',type=int,default=0);p.add_argument('--num-shards',type=int,default=1)
    add_parallel_arguments(p);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--chart-id',action='append',default=[]);p.add_argument('--limit',type=int,default=0)
    p.add_argument('--beam-width',type=int,choices=range(1,65),default=12)
    p.add_argument('--timeout',type=float,default=60);p.add_argument('--maximum-seconds',type=float,default=28)
    p.add_argument('--repair-seconds',type=float,default=12);p.add_argument('--repair-rounds',type=int,choices=range(0,4),default=2)
    p.add_argument('--refine-rounds',type=int,choices=range(0,9),default=3)
    p.add_argument('--force',action='store_true',help='Regenerate this run from AFF again')
    p.add_argument('--fail-fast',action='store_true',help='Stop at the first runtime error or software acceptance failure')
    a=p.parse_args()
    if a.num_shards<1 or not 0<=a.shard<a.num_shards:p.error('Invalid shard')
    if a.limit<0 or a.timeout<=0 or not 0<a.maximum_seconds<=28 or not 0<a.repair_seconds<=24:p.error('Invalid limit or time budget')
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
        configuration=configuration(),beamWidth=a.beam_width,maximumSeconds=a.maximum_seconds,
        timeout=a.timeout,jobs=a.jobs,threadsPerJob=a.threads_per_job,historicalContacts=False,frozenOutputFallback=False,
        repairSeconds=a.repair_seconds,repairRounds=a.repair_rounds,
        refineRounds=a.refine_rounds,
        failFast=a.fail_fast,
        scope='Full native AFF generation and independent replay; motion screening and human validity separate.')
    path=out/'protocol.json'
    if path.exists() and json.loads(path.read_text())!=protocol:
        raise ValueError('Run rules, inputs or options changed; use a new output directory')
    atomic_json(path,protocol);progress=out/'progress.jsonl';previous={}
    if progress.exists() and not a.force:
        for line in progress.read_text().splitlines():
            row=json.loads(line);previous[row['id']]=row
    rows=[];start=time.monotonic()
    atomic_json(out/'runner-process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),active=True,startedAt=datetime.now(timezone.utc).isoformat()))
    def write_summary(rows):
        summary=dict(format=protocol['format'],total=len(items),visited=len(rows),pending=len(items)-len(rows),
            replayClean=sum(x['valid'] for x in rows),freshReplayCovered=sum(x['freshReplayCovered'] for x in rows),
            redLineClean=sum(x.get('redLineClear',x.get('valid',False)) for x in rows),
            yellowLineClear=sum(x.get('yellowLineClear',False) for x in rows),
            motionScreenClear=sum(x.get('yellowLineClear',False) for x in rows),
            softwareAccepted=sum(x.get('softwareAccepted',False) for x in rows),
            errors=sum('error' in x for x in rows),historicalContacts=False,frozenOutputFallback=False,
            humanFeasibilityCertified=False,jobs=a.jobs,threadsPerJob=a.threads_per_job,seconds=time.monotonic()-start,rows=rows)
        summary['legacyOperatorTelemetry']=legacy_operator_telemetry(rows)
        atomic_json(out/'summary.json',summary)
        print(json.dumps({k:v for k,v in summary.items() if k!='rows'},ensure_ascii=False),flush=True)
    try:
        with progress.open('w' if a.force else 'a') as log:
            indexed={i:previous[item['id']] for i,item in enumerate(items) if item['id'] in previous}
            remaining=[item for item in items if item['id'] not in previous]
            indices={item['id']:i for i,item in enumerate(items)}
            options=dict(beam_width=a.beam_width,timeout=a.timeout,maximum_seconds=a.maximum_seconds,
                         repair_seconds=a.repair_seconds,repair_rounds=a.repair_rounds,refine_rounds=a.refine_rounds)
            for _,row in run_charts(remaining,out,jobs=a.jobs,threads_per_job=a.threads_per_job,
                                    fail_fast=a.fail_fast,**options):
                log.write(json.dumps(row)+'\n');log.flush()
                indexed[indices[row['id']]]=row
                rows=[indexed[i] for i in sorted(indexed)]
                write_summary(rows)
            rows=[indexed[i] for i in sorted(indexed)]
            write_summary(rows)
            if a.fail_fast and any(failed(row) for row in rows):
                atomic_json(out/'failure.json',next(row for row in rows if failed(row)))
    finally:
        atomic_json(out/'runner-process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),active=False))
    return 0 if len(rows)==len(items) and all(x.get('softwareAccepted',False) and 'error' not in x for x in rows) else 1


if __name__=='__main__':raise SystemExit(main())
