from arcaea.execution.signoff_audit import normal_motion_audit, refinement_shape_audit, is_clean, ta_clear, ta_refinement_progress, motion_clear, repair_peak_admissible, partial_hand_repair_progress, nominal_repair_progress
from arcaea.execution.corpus_reporting import runtime_diagnostics, failed, motion_snapshot, summarize, plan_telemetry, root_cause_bucket, chart_record, aggregate_records, write_records, legacy_operator_telemetry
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


def cpu_seconds():
    return sum(r.ru_utime + r.ru_stime for r in
               (resource.getrusage(resource.RUSAGE_SELF), resource.getrusage(resource.RUSAGE_CHILDREN)))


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
            if is_clean(checked) and motion_clear(checked) and ta_clear(checked):break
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
            # Native ECO owns physical transaction admission. Python retains
            # independent replay/audit evidence without choosing a candidate.
            improved = polished['contacts'] != checked['contacts']
            candidate_ta_windows=ta_windows+polished['trajectoryRefinement'].get('taPolishWindows',[])
            shape_audit=refinement_shape_audit(shape_reference,candidate,polished['trajectoryRefinement'].get('appliedEcoMoves',[]),candidate_ta_windows)
            physical = improved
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
