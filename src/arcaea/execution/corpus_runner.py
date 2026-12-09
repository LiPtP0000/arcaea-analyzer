"""Parallel AFF-only B validation. Historical contacts never enter generation."""
import argparse
import faulthandler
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
from arcaea.app.pipeline import native as _native, configuration, rule_definitions
from arcaea.app.chart_variants import official_input
from arcaea.execution.corpus_reporting import (
    aggregate_records, chart_record, failed, plan_telemetry, root_cause_bucket,
    runtime_diagnostics, summarize, write_records,
)
from arcaea.execution.signoff_audit import (
    is_clean, motion_clear, nominal_repair_progress, normal_motion_audit,
    partial_hand_repair_progress, refinement_shape_audit, repair_peak_admissible,
    ta_clear, ta_refinement_progress,
)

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
    cpus = len(os.sched_getaffinity(0))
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


def supplement_binding(value):
    chart_id, separator, path = value.partition('=')
    if not separator or not chart_id or not path:
        raise argparse.ArgumentTypeError('Expected CHART_ID=FILE')
    return chart_id, Path(path)


def attach_supplements(items, bindings):
    """Materialize chart-local authorizations by manifest ID before selecting a shard."""
    by_id = {item['id']: item for item in items}
    loaded = {}
    for chart_id, path in bindings:
        if chart_id not in by_id:
            raise ValueError(f'Supplement references unknown chart ID: {chart_id}')
        if chart_id in loaded:
            raise ValueError(f'Duplicate supplement binding: {chart_id}')
        supplement = json.loads(path.read_text())
        if not isinstance(supplement, dict) or not isinstance(supplement.get('tools'), list):
            raise ValueError(f'Supplement for {chart_id} must contain a tools array')
        if 'supplement' in by_id[chart_id] and by_id[chart_id]['supplement'] != supplement:
            raise ValueError(f'Supplement conflicts with the manifest entry for {chart_id}')
        loaded[chart_id] = supplement
    return [dict(item, supplement=loaded[item['id']]) if item['id'] in loaded else item
            for item in items]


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


def _run_task(connection, function, item, out, options, cpus):
    # Every chart owns a session, including jobs=1. Native calls own additional
    # sessions recorded in process.json; the signal handler reaps those children.
    faulthandler.enable()
    os.setsid()
    os.sched_setaffinity(0, cpus)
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
        row['cpuAffinity'] = sorted(os.sched_getaffinity(0))
        row['workerPeakRssKiB'] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        row['nativePeakRssKiB'] = resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss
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
               chart_timeout_seconds=0.0, function=None, on_tick=None, **options):
    """Bound dispatch with a parent-side wall-clock watchdog per isolated chart."""
    if not math.isfinite(chart_timeout_seconds) or chart_timeout_seconds < 0:
        raise ValueError('chart_timeout_seconds must be finite and nonnegative')
    function = function or process_chart
    clamp_threads(threads_per_job)
    options['threads_per_job'] = threads_per_job
    context = multiprocessing.get_context('fork')
    available_cpus = sorted(os.sched_getaffinity(0))
    if jobs < 1 or threads_per_job < 1:
        raise ValueError('jobs and threads-per-job must be positive')
    if jobs * threads_per_job > len(available_cpus):
        raise ValueError('jobs × threads-per-job exceeds the available CPU affinity')
    slots = [available_cpus[start:start + threads_per_job]
             for start in range(0, jobs * threads_per_job, threads_per_job)]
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
                cpus = slots.pop(0)
                process = context.Process(target=_run_task, args=(sender, function, item, out, options, cpus))
                process.start(); sender.close()
                active[cursor] = (process, receiver, time.monotonic(), work, cpus)
                cursor += 1
            for index, (process, receiver, started, work, cpus) in list(active.items()):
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
                slots.append(cpus)
                yield index, row
                if fail_fast and failed(row):
                    cutoff = min(cutoff, index)
            for index in list(active):
                if index > cutoff:
                    process, receiver, _, work, cpus = active.pop(index)
                    (work / 'cancelled').touch()
                    _stop_chart(process, work); receiver.close()
                    slots.append(cpus)
            if active:
                if on_tick is not None:
                    on_tick()
                time.sleep(.005)
    finally:
        for process, receiver, _, work, _ in active.values():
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


def process_chart(item, out, *, beam_width=12, timeout=0, threads_per_job=1, work_scale=1,
                  congestion=None):
    """Generate from AFF once. The native flow owns ECO and independent Signoff."""
    clamp_threads(threads_per_job)
    start = time.monotonic()
    cpu_start = cpu_seconds()
    slug = item['id'].replace(':', '--')
    aff = Path(item['path'])
    work = out / 'processes' / slug
    stage = 'nativeSolve'
    work.mkdir(parents=True, exist_ok=True)
    checkpoint = work / 'red-clear-checkpoint.json'
    checkpoint.unlink(missing_ok=True)
    try:
        settings = dict(beamWidth=beam_width, workScale=work_scale, redClearCheckpointFile=str(checkpoint))
        if congestion is not None:
            settings['congestion'] = congestion
        if 'supplement' in item:
            settings['supplement'] = item['supplement']
        native_started = time.monotonic()
        plan = native('solve', aff, settings=settings, timeout=timeout, work=work)
        native_elapsed = time.monotonic() - native_started
        if plan.get('generation', {}).get('method') != 'aff-only-native-search/1':
            raise ValueError('Engine did not identify fresh AFF-only generation')
        timings = plan.get('stageSeconds', {})
        required = ('generation', 'legalityRepair', 'motionOptimization', 'finalSignoff')
        if not all(type(timings.get(key)) in (int, float) and
                   math.isfinite(timings[key]) and timings[key] >= 0 for key in required):
            raise ValueError('Engine did not report the four directly timed flow stages')
        work_budget = plan.get('routePreservation', {}).get('totalWork', plan.get('workBudget', {}))
        recorded_work = {key: value for key, value in work_budget.items()
                         if key in ('probeChecks', 'replayChecks', 'checkpoints')}
        plan['recordedWork'] = recorded_work
        stage = 'savePlan'
        atomic_gzip(out / 'plans' / (slug + '.json.gz'), plan)
        wall = time.monotonic() - start
        row = summarize(item['id'], plan, wall)
        row['selectedProfile'] = (plan.get('routePreservation') or {}).get('selectedProfile') or 'mapped-release'
        row['designantMode'] = item.get('designantMode', 'authored')
        if isinstance(row['nativeInitialDraft'], dict):
            draft = row['nativeInitialDraft']
            row['nativeInitialDraft'] = {key: draft[key] for key in (
                'stage', 'seconds', 'missedJudgments', 'actualWrongHandEvents', 'redLineClear',
            ) if key in draft}
        search = plan.get('search', {})
        row['generationProbes'] = search.get('candidates')
        row['congestionRequested'] = congestion
        if 'congestion' in search:
            row['congestion'] = search['congestion']
        if 'legalityEco' in plan:
            row['legalityEco'] = {key: plan['legalityEco'][key] for key in (
                'initialDefectCount', 'remainingDefectCount', 'committedWindows', 'stopReason',
            ) if key in plan['legalityEco']}
        row.update(plan_telemetry(plan), recordedWork=recorded_work, nativeSolveWallSeconds=native_elapsed,
                   flowStages=plan.get('flowStages', {}))
        row.update(runtime_diagnostics(plan, wall, cpu_seconds() - cpu_start))
        if plan.get('redClearCheckpoint', {}).get('saved') and checkpoint.is_file():
            row['redClearCheckpoint'] = str(checkpoint.relative_to(out))
        if 'redClearPolish' in plan:
            row['redClearPolish'] = plan['redClearPolish']
        return row
    except Exception as error:
        elapsed = time.monotonic() - start
        diagnostics = runtime_diagnostics({}, elapsed, cpu_seconds() - cpu_start)
        if 'timed out' in str(error).lower() or 'timeout' in str(error).lower():
            diagnostics.update(wallClockTruncated=True, wallClockTruncationReasons=[stage])
        diagnostics.pop('seconds')
        if checkpoint.is_file():
            diagnostics['redClearCheckpoint'] = str(checkpoint.relative_to(out))
        return error_row(item['id'], str(error), elapsed, **diagnostics)



def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--manifest',type=Path,default=ROOT/'data/corpus.json')
    p.add_argument('--shard',type=int,default=0);p.add_argument('--num-shards',type=int,default=1)
    add_parallel_arguments(p);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--chart-id',action='append',default=[]);p.add_argument('--limit',type=int,default=0)
    p.add_argument('--supplement',action='append',type=supplement_binding,default=[],
                   metavar='CHART_ID=FILE',help='Attach explicit chart-local tools before sharding')
    p.add_argument('--beam-width',type=int,choices=range(1,65),default=12)
    p.add_argument('--congestion',action=argparse.BooleanOptionalAction,default=None,
                   help='Override congestion-driven Global PnR for an A/B run')
    p.add_argument('--work-scale',type=int,choices=range(1,17),default=1)
    p.add_argument('--timeout',type=float,default=0)
    p.add_argument('--chart-timeout-seconds', type=float, default=0.0, help='Optional external watchdog; disabled by default')
    p.add_argument('--retry-errors', action='store_true', help='Retry checkpoint errors and interrupted charts')
    p.add_argument('--force',action='store_true',help='Regenerate this run from AFF again')
    p.add_argument('--fail-fast',action='store_true',help='Stop at the first runtime error or software acceptance failure')
    a=p.parse_args()
    if a.num_shards<1 or not 0<=a.shard<a.num_shards:p.error('Invalid shard')
    if a.limit<0 or not math.isfinite(a.timeout) or a.timeout<0:p.error('Invalid limit or time budget')
    affinity = sorted(os.sched_getaffinity(0))
    if a.jobs * a.threads_per_job > len(affinity):p.error('jobs × threads-per-job exceeds the available CPU affinity')
    if not math.isfinite(a.chart_timeout_seconds) or a.chart_timeout_seconds < 0:p.error('Invalid chart timeout')
    items=json.loads(a.manifest.read_text())
    if isinstance(items,dict):items=items['charts']
    if len({item['id'] for item in items})!=len(items):p.error('Duplicate chart IDs in manifest')
    try:
        items=attach_supplements(items,a.supplement)
    except (ValueError,OSError) as error:
        p.error(str(error))
    if a.chart_id:
        unknown=set(a.chart_id)-{x['id'] for x in items}
        if unknown:p.error('Unknown chart IDs: '+','.join(sorted(unknown)))
        items=[x for x in items if x['id'] in a.chart_id]
    items=sorted(items,key=lambda x:x['id'])[a.shard::a.num_shards]
    if a.limit:items=items[:a.limit]
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=True)
    items=[official_input(item,out/'inputs') for item in items]
    for name in ('plans','processes'):(out/name).mkdir(exist_ok=True)
    protocol=dict(format='fresh-aff-execution-validation/1',acceptanceProtocol='dual-nominal-native/1',robustnessRequired=False,inputs=items,rules=rule_definitions(),
        timingProtocol='direct-aff-to-draft-and-eco-signoff/1',
        configuration=configuration(),beamWidth=a.beam_width,budgetMode="operation-count",workScale=a.work_scale,
        timeout=a.timeout,chartTimeoutSeconds=a.chart_timeout_seconds,jobs=a.jobs,threadsPerJob=a.threads_per_job,historicalContacts=False,frozenOutputFallback=False,
        cpuAffinity=affinity[:a.jobs*a.threads_per_job],
        failFast=a.fail_fast,
        scope='Full native AFF generation and independent replay; motion screening and human validity separate.')
    if a.congestion is not None:
        protocol['congestion'] = a.congestion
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
            originalPassed=sum(x.get('originalPassed') is True for x in rows),mirrorPassed=sum(x.get('mirrorPassed') is True for x in rows),
            robustnessDiagnosticRuns=sum(x.get('robustnessDiagnostics',{}).get('requested') is True for x in rows),
            errors=sum('error' in x for x in rows),historicalContacts=False,frozenOutputFallback=False,
            humanFeasibilityCertified=False,jobs=a.jobs,threadsPerJob=a.threads_per_job,seconds=prior_seconds+time.monotonic()-start,rows=rows)
        summary['draftComplete']=sum(row.get('generationCompleted') is True for row in rows)
        summary['flowStageCounts']={
            stage: {key: sum(row.get('flowStages',{}).get(stage,{}).get(key) is True for row in rows)
                    for key in ('redLineClear','yellowLineClear')}
            for stage in ('draft','legality','motion')
        }
        summary['generationAtLeastFiveSeconds']=[
            {'id': row['id'], 'seconds': row['stageSeconds']['generation']}
            for row in rows if row.get('stageSeconds',{}).get('generation',-1) >= 5
        ]
        summary['generationMissing']=len(items)-sum(
            'generation' in row.get('stageSeconds',{}) for row in rows)
        summary['draftCompleteUnderFiveSeconds']=sum(
            row.get('generationCompleted') is True and
            row.get('stageSeconds',{}).get('generation', math.inf) < 5 for row in rows)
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
            options=dict(beam_width=a.beam_width,timeout=a.timeout,work_scale=a.work_scale)
            if a.congestion is not None:
                options['congestion'] = a.congestion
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
