from tests.common.signoff_support import protocol_report
"""Parallel infrastructure tests use fresh synthetic plans, never native artifacts."""
import argparse
import gzip
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))

from arcaea.execution import corpus_runner as runner
from arcaea.execution import ruler_validation as ruler


def fake_native(command, aff, **kwargs):
    work = kwargs['work']
    assert work.name == Path(aff).stem.replace(':', '--')
    assert work.is_dir()
    assert all(os.environ[key] == '1' for key in runner.THREAD_ENV)
    if command == 'judgment':
        return {'fresh': True}
    return dict(signoff=protocol_report(), trajectoryRefinement=dict(status='unchanged',completed=False), format='test', contacts=[], generation={'method': 'aff-only-native-search/1'},
                search={'generationCompleted': True},
                report=dict(status='valid', coverage=1, sourceIssues=[], issues=[], timelineAudit={}),
                fingerPolicy=dict(accepted=True, fingerScopeSupported=True),
                executionQualityMeasurements=dict(motionReview=dict(yellowLineClear=True,yellowRegionCount=0,yellowRegions=[],
                    invalidRouteConditions=0, route=dict(untimedDisplacements=0,peakSpeed=0,motionDemand=0)),
                    touchAreaStability=dict(minimumStability=.995, belowThresholdCount=0)))


def delayed_chart(item, out, **options):
    time.sleep(item.get('delay', .01))
    return dict(id=item['id'], valid=True, freshReplayCovered=True,
                softwareAccepted=not item.get('fail', False),
                env={key: os.environ.get(key) for key in runner.THREAD_ENV})


@pytest.mark.parametrize('argv,expected', [([], 1), (['--jobs', '1'], 1),
    (['--jobs', '2'], 2), (['--workers', '2'], 2), (['--jobs', 'auto'], 4),
    (['--threads-per-job', '1'], 1)])
def test_cli(monkeypatch, argv, expected):
    monkeypatch.setattr(runner.os, 'cpu_count', lambda: 8)
    monkeypatch.setattr(runner, 'guard_resources', lambda: dict(availableBytes=16*1024**3, reserveBytes=2*1024**3))
    original_read = Path.read_text
    monkeypatch.setattr(Path, 'read_text', lambda path, *a, **kw: 'MemAvailable: 16777216 kB\n' if str(path) == '/proc/meminfo' else original_read(path, *a, **kw))
    parser = argparse.ArgumentParser()
    runner.add_parallel_arguments(parser)
    args = parser.parse_args(argv)
    assert args.jobs == expected
    assert args.threads_per_job == 1


@pytest.mark.parametrize('argv', [['--jobs','0'], ['--jobs','999999'], ['--jobs','oops'], ['--threads-per-job','0']])
def test_invalid_cli(argv):
    parser = argparse.ArgumentParser()
    runner.add_parallel_arguments(parser)
    with pytest.raises(SystemExit):
        parser.parse_args(argv)


@pytest.mark.parametrize('jobs', [1, 2])
def test_environment(tmp_path, jobs):
    rows = list(runner.run_charts([dict(id='a')], tmp_path, jobs=jobs,
                threads_per_job=2, function=delayed_chart))
    assert set(rows[0][1]['env'].values()) == {'2'}


def test_chart_isolation_atomic_and_diagnostics(tmp_path, monkeypatch):
    monkeypatch.setattr(runner, 'native', fake_native)
    monkeypatch.setattr(runner, 'rule_definitions', lambda: {})
    for cid in ('a:future','b:future'):
        row = runner.process_chart(dict(id=cid, path=cid+'.aff'), tmp_path)
        assert 'error' not in row
        assert row['minTouchAreaStability'] == .995
        assert row['taBelowThresholdCount'] == 0
        assert row['cpuSeconds'] >= 0
        slug = cid.replace(':', '--')
        assert (tmp_path/'processes'/slug).is_dir()
        for folder, name in [('judgment', slug+'.json.gz'), ('stages', slug+'.before-refine.json.gz'), ('plans', slug+'.json.gz')]:
            assert json.loads(gzip.decompress((tmp_path/folder/name).read_bytes()))
    assert not list(tmp_path.rglob('*.tmp*'))


def test_manifest_tools_survive_independent_replay(tmp_path, monkeypatch):
    supplement = {'tools': [{'tool': 'single-hand-dual-arc', 'segments': [{'id': 'local'}]}]}
    invocations = [{'id': 'local', 'technique': 'single-hand-dual-arc'}]
    calls = []
    def with_tools(command, aff, **kwargs):
        calls.append(command)
        result = fake_native(command, aff, **kwargs)
        if command == 'judgment':
            return result
        payload = kwargs['settings'] if command == 'solve' else kwargs['plan']
        assert payload['supplement'] == supplement
        if command != 'solve':
            assert payload['techniqueInvocations'] == invocations
            assert 'report' not in payload
        result.update(supplement=supplement, techniqueInvocations=invocations)
        return result
    monkeypatch.setattr(runner, 'native', with_tools)
    monkeypatch.setattr(runner, 'rule_definitions', lambda: {})
    row = runner.process_chart(dict(id='a', path='a.aff', supplement=supplement), tmp_path)
    assert 'error' not in row
    assert row['softwareAccepted']
    assert calls == ['judgment', 'solve', 'check', 'signoff']
    saved = json.loads(gzip.decompress((tmp_path/'plans/a.json.gz').read_bytes()))
    assert saved['supplement'] == supplement
    assert saved['techniqueInvocations'] == invocations


def test_atomic_replace_uses_pid(tmp_path, monkeypatch):
    original = Path.replace
    seen = []
    def replace(source, target):
        seen.append(source.name)
        assert source.name.endswith(f'.tmp.{os.getpid()}')
        return original(source, target)
    monkeypatch.setattr(Path, 'replace', replace)
    runner.atomic_gzip(tmp_path/'plan.gz', {'x':1})
    assert len(seen) == 1


def invoke_main(tmp_path, monkeypatch, jobs, fail_fast=False):
    tmp_path.mkdir(parents=True, exist_ok=True)
    manifest = tmp_path/'manifest.json'
    manifest.write_text(json.dumps([dict(id='c', delay=.01), dict(id='b', delay=.01, fail=fail_fast),
                                    dict(id='a', delay=.15, fail=fail_fast)]))
    monkeypatch.setattr(runner, 'process_chart', delayed_chart)
    monkeypatch.setattr(runner, 'configuration', lambda: {})
    monkeypatch.setattr(runner, 'rule_definitions', lambda: {})
    monkeypatch.setattr(sys, 'argv', ['runner', '--manifest', str(manifest), '--out', str(tmp_path/'out'), '--jobs',str(jobs)] + (['--fail-fast'] if fail_fast else []))
    code = runner.main()
    summary = json.loads((tmp_path/'out/summary.json').read_text())
    return code, summary


def test_deterministic_main_order(tmp_path, monkeypatch):
    snapshots = []
    original = runner.atomic_json
    def capture(path, value):
        if path.name == 'summary.json':
            ids = [row['id'] for row in value['rows']]
            assert ids == sorted(ids)
            snapshots.append(ids)
        original(path, value)
    monkeypatch.setattr(runner, 'atomic_json', capture)
    one = invoke_main(tmp_path/'one', monkeypatch, 1)
    two = invoke_main(tmp_path/'two', monkeypatch, 2)
    assert one[0] == two[0] == 0
    assert one[1]['rows'] == two[1]['rows']
    assert snapshots


def test_fail_fast_earliest_index(tmp_path, monkeypatch):
    code, summary = invoke_main(tmp_path, monkeypatch, 2, True)
    assert code == 1
    failure = json.loads((tmp_path/'out/failure.json').read_text())
    assert failure['id'] == 'a'
    assert [r['id'] for r in summary['rows']] == ['a', 'b']
    assert not (tmp_path/'out/processes/c').exists()


def test_truncation_and_contention():
    plan = dict(generation=dict(stageSeconds=dict(nativeSolve=28, nativeInternalRepair=12, externalRepair=12), freshRepairAudit=[{}]),
                trajectoryRefinement=dict(status='watchdog-interrupted'), search=dict(generationCompleted=False))
    row = runner.runtime_diagnostics(plan, 30, 10)
    assert row['wallToCpuRatio'] == 3
    assert row['schedulerContention'] and row['wallClockTruncated']
    assert row['wallClockTruncationReasons'] == ['trajectoryRefinement.watchdog-interrupted']
    assert row['workBudgetExhausted']
    plan['trajectoryRefinement'] = dict(status='work-budget-exhausted')
    count_limited = runner.runtime_diagnostics(plan, 300, 100)
    assert count_limited['workBudgetExhausted'] and not count_limited['wallClockTruncated']
    assert row['minTouchAreaStability'] is None
    assert runner.runtime_diagnostics({}, 1, 0)['wallToCpuRatio'] is None
    assert not runner.runtime_diagnostics({}, 20, 1)['schedulerContention']


def test_ruler_uses_shared_parallel_cli():
    assert ruler.add_parallel_arguments is runner.add_parallel_arguments


def native_chart(item, out, **options):
    from arcaea.app.pipeline import native
    if item['id'] == 'a':
        deadline = time.monotonic() + 5
        while not (out/'native.pid').exists() and time.monotonic() < deadline:
            time.sleep(.01)
        return dict(id='a', softwareAccepted=False)
    native('solve', out/'native.pid', work=out/'processes'/item['id'])
    return dict(id=item['id'], softwareAccepted=True)


def test_fail_fast_reaps_native_session(tmp_path, monkeypatch):
    from arcaea.app import pipeline
    binary = tmp_path/'fake-native'
    binary.write_text('#!'+sys.executable+'\nimport os,sys,time\nfrom pathlib import Path\nPath(sys.argv[2]).write_text(str(os.getpid()))\ntime.sleep(30)\n')
    binary.chmod(0o755)
    monkeypatch.setattr(pipeline, 'configuration', lambda: dict(engine=str(binary), rules='rules'))
    rows = list(runner.run_charts([dict(id='a'), dict(id='b')], tmp_path, jobs=2,
                                  fail_fast=True, function=native_chart))
    assert rows[0][1]['id'] == 'a'
    pid = int((tmp_path/'native.pid').read_text())
    with pytest.raises(ProcessLookupError):
        os.kill(pid, 0)


def test_auto_memory_limit(monkeypatch):
    monkeypatch.setattr(runner.os, 'cpu_count', lambda: 32)
    monkeypatch.setattr(runner, 'guard_resources', lambda: dict(availableBytes=4*1024**3, reserveBytes=2*1024**3))
    assert runner.parse_jobs('auto') == 1


@pytest.mark.parametrize('bypass,exhausted,expected_calls,expected_budget', [
    (True, False, 0, None), (False, False, 1, 12), (False, True, 1, 12)])
def test_completed_native_repair_is_not_repeated(tmp_path, monkeypatch, bypass, exhausted, expected_calls, expected_budget):
    calls = []
    def incomplete_native(command, aff, **kwargs):
        if command == 'repair':
            calls.append(kwargs['plan']['repairOptions']['maximumSeconds'])
        result = fake_native(command, aff, **kwargs)
        if command == 'judgment':
            return result
        result['report'].update(status='unresolved', issues=[dict(rule='E001', sources=['source'])],
                                judgmentHits=[], timelineAudit=dict(ambiguities=[]))
        result['signoff']=protocol_report(False)
        if command == 'solve':
            result['repairBudgetExhausted'] = exhausted
            result['multiFingerRepairBypass'] = dict(bypassed=bypass)
        return result
    monkeypatch.setattr(runner, 'native', incomplete_native)
    monkeypatch.setattr(runner, 'rule_definitions', lambda: {})
    row = runner.process_chart(dict(id='mf:future', path='mf:future.aff'), tmp_path)
    assert 'error' not in row, row
    assert len(calls) == expected_calls
    if calls:
        assert calls == [expected_budget]
    if bypass:
        plan = json.loads(gzip.decompress((tmp_path/'plans/mf--future.json.gz').read_bytes()))
        assert plan['generation']['freshRepairAudit'][0]['skipped'] == 'multi-finger-certified-bypass'


def test_eco_shape_audit_requires_bounded_base_episode():
    import copy
    contact = dict(id='episode', finger='L.index', startMs=0, endMs=8,
                   pressSource='tap', sources=['tap'],
                   path=[dict(timeMs=0, point=[0, 0]), dict(timeMs=8, point=[0, 0])])
    before = dict(contacts=[contact], executionQualityMeasurements=dict(motionReview=dict(yellowRegions=[])))
    after = copy.deepcopy(before)
    after['contacts'][0]['finger'] = 'R.index'
    move = dict(kind='eco-hand-swap', contacts=['episode'], windowMs=[-20, 40])
    assert runner.refinement_shape_audit(before, after, [])['normalGeometryChanged']
    assert not runner.refinement_shape_audit(before, after, [move])['normalGeometryChanged']
    assert runner.refinement_shape_audit(before, after, [dict(move, windowMs=[1, 40])])['normalGeometryChanged']
    auxiliary = copy.deepcopy(before)
    auxiliary['contacts'][0]['finger'] = 'L.thumb'
    assert runner.refinement_shape_audit(auxiliary, after, [move])['normalGeometryChanged']


def test_eco_shape_audit_never_authorizes_press_down_shift():
    import copy
    before = dict(contacts=[dict(id='episode', finger='L.index', startMs=0, endMs=8,
        pressSource='tap', sources=['tap'], path=[dict(timeMs=0, point=[0, 0]), dict(timeMs=8, point=[0, 0])])])
    after = copy.deepcopy(before)
    after['contacts'][0]['startMs'] = 1
    after['contacts'][0]['path'][0]['timeMs'] = 1
    move = dict(kind='eco-clock-relax', contacts=['episode'], windowMs=[-20, 40])
    assert runner.refinement_shape_audit(before, after, [move])['normalGeometryChanged']


def test_heuristic_window_closes_air_transfer_but_freezes_next_down():
    import copy
    from arcaea.execution.repair_windows import heuristic_repair_windows
    def contact(cid, lo, hi):
        return dict(id=cid, finger='L.index', startMs=lo, endMs=hi, pressSource=None, sources=[],
                    path=[dict(timeMs=lo,point=[0,0]),dict(timeMs=hi,point=[0,0])])
    before=dict(contacts=[contact('control',0,900),contact('next',1200,1208),contact('outside',3000,3008)],
                report=dict(status='valid',coverage=1,timelineAudit=dict(ambiguities=[])),
                fingerPolicy=dict(accepted=True,fingerScopeSupported=True),
                executionQualityMeasurements=dict(motionReview=dict(yellowRegions=[
                    dict(finger='L.index',startMs=400,endMs=800,contacts=['control'])])))
    seeds=before['executionQualityMeasurements']['motionReview']['yellowRegions']
    windows=heuristic_repair_windows(before,seeds,{})
    assert (windows[0]['startMs'],windows[0]['endMs'])==(0,1200)
    candidate=copy.deepcopy(before)
    candidate['contacts'][0]['path'][-1]['point'][0]=.1
    audit=runner.refinement_shape_audit(before,candidate,[])
    assert not audit['normalGeometryChanged'] and not audit['outsideSpeedIncreased']
    candidate['contacts'][1]['path'][-1]['point'][0]=.1
    assert runner.refinement_shape_audit(before,candidate,[])['normalGeometryChanged']
    bounded=heuristic_repair_windows(before,seeds,dict(maximumPathKnots=1))
    assert bounded[0]['selection']=='bounded-seed-transfer-closure'
    assert bounded[0]['endMs']<3000


def record_fixture(cid='a', **kwargs):
    return dict(id=cid, seconds=1., valid=True, freshReplayCovered=True,
                redLineClear=True, yellowLineClear=True, softwareAccepted=True,
                rules={}, issues=0, **kwargs)


def test_records_schema_and_summary_latency(tmp_path, monkeypatch):
    _, summary = invoke_main(tmp_path, monkeypatch, 2)
    rows = [json.loads(line) for line in (tmp_path/'out/records.jsonl').read_text().splitlines()]
    assert [r['id'] for r in rows] == ['a', 'b', 'c']
    required = set('id seconds cpuSeconds stageSeconds redLineClear yellowLineClear softwareAccepted issues issueTotal ambiguities ambiguityKinds yellowRegions refinementStatus ecoRounds ecoApplied peakSimultaneousContacts certCount necessaryCertCount appliedCertCount fingerScopeSupported sameHandGeometryCompliant minTouchAreaStability wallClockTruncationReasons error rootCauseBucket'.split())
    assert required <= rows[0].keys()
    assert all(isinstance(r['issues'], dict) for r in rows)
    assert summary['rootCauseBuckets']['pass']['count'] == 3
    assert summary['historicalContacts'] is summary['frozenOutputFallback'] is summary['humanFeasibilityCertified'] is False
    assert all(isinstance(r.get('issues', 0), int) for r in summary['rows'])


def test_latency_interpolation_and_timeout_counts():
    rows = [runner.chart_record(dict(record_fixture(str(i)), seconds=i)) for i in range(1, 101)]
    rows[0].update(chartHardTimeout=True, wallClockTruncationReasons=['nativeSolve','externalRepair'], refinementStatus='watchdog-interrupted')
    aggregate = runner.aggregate_records(rows)
    latency = aggregate['latencyStats']
    assert latency['p50'] == 50.5
    assert latency['p90'] == 90.1
    assert latency['p99'] == 99.01
    assert latency['max'] == 100 and latency['mean'] == 50.5 and latency['totalChartSeconds'] == 5050
    assert len(latency['top20Slowest']) == 20 and latency['top20Slowest'][0]['id'] == '100'
    assert aggregate['timeoutCounts'] == dict(refineWatchdog=1, externalRepair=1, nativeSolve=1, chartHardTimeout=1)
    assert runner.aggregate_records([])['latencyStats']['p50'] is None


@pytest.mark.parametrize('fields,bucket', [
    ({'softwareAccepted':True}, 'pass'),
    ({'error':'oops'}, 'error-or-timeout'),
    ({'redLineClear':True, 'refinementStatus':'watchdog-interrupted'}, 'yellow-only-refine-watchdog'),
    ({'redLineClear':True, 'ecoRounds':2, 'ecoApplied':0}, 'yellow-only-eco-unapplied'),
    ({'redLineClear':True}, 'yellow-only-other'),
    ({'ambiguities':2, 'ambiguityKinds':{'simultaneous-color-priority':2}}, 'dye-ambiguity-only'),
    ({'ambiguities':2, 'ambiguityKinds':{'unknown':2}}, 'other-red-failure'),
    ({'issues':{'E001':1}, 'peakSimultaneousContacts':4, 'e001Track0Count':1}, 'multifinger-track0-e001'),
    ({'issues':{'E001':1}, 'peakSimultaneousContacts':4, 'sameHandGeometryCompliant':False}, 'multifinger-ergonomic-e001'),
    ({'issues':{'E006':1,'E007':2}}, 'two-index-e006-e007-cascade'),
    ({'issues':{'E001':1}}, 'two-index-e001-residual'),
    ({'issues':{'T003':1}}, 'other-red-failure'),
])
def test_root_cause_classification(fields, bucket):
    row = dict(id='chart', softwareAccepted=False, redLineClear=False, yellowLineClear=False)
    row.update(fields)
    assert runner.chart_record(row)['rootCauseBucket'] == bucket


def checkpoint_chart(item, out, **options):
    with (out/'calls.jsonl').open('a') as stream:
        stream.write(json.dumps(item['id'])+'\n')
    if item['id'] == 'bad' and not (out/'retry-ready').exists():
        return runner.error_row(item['id'], 'synthetic-error')
    runner.atomic_gzip(out/'plans'/(item['id']+'.json.gz'), dict(contacts=[], report={}))
    return record_fixture(item['id'])


def test_resume_retry_errors_records_fallback_and_force(tmp_path, monkeypatch):
    manifest = tmp_path/'manifest.json'
    manifest.write_text(json.dumps([dict(id='ok'),dict(id='bad')]))
    out = tmp_path/'out'
    monkeypatch.setattr(runner, 'process_chart', checkpoint_chart)
    monkeypatch.setattr(runner, 'rule_definitions', lambda:{})
    monkeypatch.setattr(runner, 'configuration', lambda:{})
    args = ['runner','--manifest',str(manifest),'--out',str(out)]
    def invoke(*extra):
        monkeypatch.setattr(sys,'argv',args+list(extra))
        return runner.main()
    assert invoke() == 1
    calls = (out/'calls.jsonl').read_text()
    # A torn progress tail does not invalidate earlier completed rows.
    with (out/'progress.jsonl').open('a') as stream:
        stream.write('{"id":')
    assert invoke() == 1
    assert (out/'calls.jsonl').read_text() == calls
    (out/'progress.jsonl').unlink()
    (out/'retry-ready').touch()
    assert invoke('--retry-errors') == 0
    assert [json.loads(x) for x in (out/'calls.jsonl').read_text().splitlines()] == ['bad','ok','bad']
    assert invoke('--retry-errors') == 0
    assert len((out/'records.jsonl').read_text().splitlines()) == 2
    (out/'plans/ok.json.gz').write_bytes(b'broken')
    assert invoke() == 0  # Invalid completed plan is regenerated.
    assert len((out/'calls.jsonl').read_text().splitlines()) == 4
    assert invoke('--force') == 0
    assert len((out/'calls.jsonl').read_text().splitlines()) == 6


def hanging_chart(item, out, **options):
    if item['id'] == 'good':
        return record_fixture('good')
    from arcaea.app.pipeline import native
    native('solve', out/'native.pid', work=out/'processes'/item['id'], timeout=30)
    return record_fixture(item['id'])


@pytest.mark.parametrize('jobs', [1, 2])
def test_hard_timeout_reaps_native_and_continues(tmp_path, monkeypatch, jobs):
    from arcaea.app import pipeline
    binary = tmp_path/'fake-native'
    binary.write_text('#!'+sys.executable+'\nimport os,sys,time,signal\nfrom pathlib import Path\nsignal.signal(signal.SIGTERM,signal.SIG_IGN)\nPath(sys.argv[2]).write_text(str(os.getpid()))\ntime.sleep(30)\n')
    binary.chmod(0o755)
    monkeypatch.setattr(pipeline,'configuration',lambda:dict(engine=str(binary),rules='rules'))
    start = time.monotonic()
    rows = dict((row['id'],row) for _,row in runner.run_charts(
        [dict(id='bad'),dict(id='good')],tmp_path,jobs=jobs,function=hanging_chart,chart_timeout_seconds=.3))
    assert time.monotonic()-start < 3
    assert rows['bad']['error'] == 'chart-hard-timeout' and rows['bad']['chartHardTimeout']
    assert all(rows['bad'][key] is False for key in ('redLineClear','yellowLineClear','softwareAccepted'))
    assert rows['good']['softwareAccepted']
    pid = int((tmp_path/'native.pid').read_text())
    with pytest.raises(ProcessLookupError):
        os.kill(pid,0)
    assert all(not json.loads(p.read_text())['active'] for p in (tmp_path/'processes').glob('*/worker.json'))


def test_timeout_disabled(tmp_path):
    rows = list(runner.run_charts([dict(id='a',delay=.1)],tmp_path,function=delayed_chart,chart_timeout_seconds=0))
    assert rows[0][1]['softwareAccepted']


def test_plan_telemetry():
    row = runner.plan_telemetry(dict(report=dict(physicalContactPeak=4, timelineAudit=dict(ambiguities=[dict(kind='dye')])),
        fingerPolicy=dict(certificates=[dict(basis='necessary'),dict(basis='ergonomic')],appliedCertificates=['c'],fingerScopeSupported=True,sameHandGeometryCompliant=True),
        trajectoryRefinement=dict(ecoRoundsTriggered=2,appliedEcoMoves=[{}])))
    assert row['necessaryCertCount'] == 1 and row['certCount'] == 2 and row['appliedCertCount'] == 1
    assert row['ecoRounds'] == 2 and row['ecoApplied'] == 1 and row['ambiguityKinds'] == {'dye':1}


def write_test_run(path, rows, legacy=False):
    path.mkdir()
    runner.atomic_json(path/'summary.json',dict(total=len(rows),visited=len(rows),seconds=10,rows=rows))
    if not legacy:
        runner.write_records(path/'records.jsonl',rows)
    return path


def test_report_single_compare_subsets_and_cli(tmp_path, capsys):
    from arcaea.execution import sprint3_728_report as report
    a = record_fixture('a')
    b = dict(record_fixture('b'), softwareAccepted=False,redLineClear=False,rules={'E001':2},issues=2)
    baseline = write_test_run(tmp_path/'before',[a,b])
    final = write_test_run(tmp_path/'after',[dict(a,softwareAccepted=False),dict(b,softwareAccepted=True,redLineClear=True)])
    manifest = tmp_path/'subset.json'
    manifest.write_text(json.dumps([dict(id='a'),dict(id='b'),dict(id='missing')]))
    text = report.render_report(final,baseline,manifest,manifest)
    assert '**REGRESSION DETECTED**' in text and 'Baseline -> final' in text
    assert '27-group subset' in text and '42-chart subset' in text and 'missing' in text
    assert 'E001/E006/E007=' in text and 'Top-20 slowest' in text
    assert '| softwareAccepted | 1 | b | 1 | a |' in text
    assert '| softwareAccepted | 1/3 | a, missing | b | a |' in text
    destination = tmp_path/'report.md'
    assert report.main(['--run',str(final),'--out-md',str(destination)]) == 0
    assert destination.read_text() == capsys.readouterr().out
    assert 'REGRESSION DETECTED' not in destination.read_text()


def test_report_legacy_plan_enrichment(tmp_path, monkeypatch):
    from arcaea.execution import sprint3_728_report as report
    directory = write_test_run(tmp_path/'legacy',[dict(record_fixture(),rules={'E001':1},issues=1,softwareAccepted=False,redLineClear=False)],legacy=True)
    plan = dict(contacts=[],report=dict(physicalContactPeak=4),fingerPolicy=dict(certificates=[dict(basis='necessary')]),trajectoryRefinement=dict(ecoRoundsTriggered=2))
    runner.atomic_gzip(directory/'plans/a.json.gz',plan)
    _, rows = report.load_run(directory)
    assert rows['a']['certCount'] == 1 and rows['a']['necessaryCertCount'] == 1
    assert rows['a']['issues'] == {'E001':1} and rows['a']['seconds'] == 1
    text = report.render_report(directory)
    assert 'multifinger-other-e001' in text and 'p99Seconds' in text
    (directory/'plans/a.json.gz').write_bytes(b'bad gzip')
    assert report.load_run(directory)[1]['a']['issues'] == {'E001':1}


def crashing_chart(item, out, **options):
    if item['id'] == 'exit':
        os._exit(3)
    raise RuntimeError('worker exception')


def test_worker_crash_and_exception_are_structured(tmp_path):
    rows = [row for _,row in runner.run_charts([dict(id='exit'),dict(id='raise')],tmp_path,
                                             function=crashing_chart,jobs=2)]
    assert {r['error'] for r in rows} == {'chart-worker-exited','worker exception'}
    assert all(not r['softwareAccepted'] for r in rows)
    assert next(r for r in rows if r['error']=='chart-worker-exited')['workerExitCode']==3


@pytest.mark.parametrize('value', ['-1', 'nan', 'inf'])
def test_invalid_hard_timeout_cli(tmp_path, monkeypatch, value):
    monkeypatch.setattr(sys,'argv',['runner','--out',str(tmp_path),'--chart-timeout-seconds',value])
    with pytest.raises(SystemExit):
        runner.main()


def test_report_compare_cli_and_missing_baseline_pass(tmp_path):
    before = write_test_run(tmp_path/'before',[record_fixture('missing')])
    after = write_test_run(tmp_path/'after',[record_fixture('new')])
    result = subprocess.run([sys.executable,'-m','arcaea.execution.sprint3_728_report',
        '--run',str(after),'--compare',str(before)],capture_output=True,text=True,
        env=dict(os.environ,PYTHONPATH=str(Path(runner.__file__).parents[2])),timeout=10)
    assert result.returncode == 0, result.stderr
    assert '**REGRESSION DETECTED**' in result.stdout
    assert '| Missing from final | 1 | missing |' in result.stdout
    assert '| softwareAccepted | 0 | — | 1 | missing |' in result.stdout


def test_report_plan_only_summary_does_not_invent_latency(tmp_path):
    from arcaea.execution import sprint3_728_report as report
    directory = tmp_path/'old'
    directory.mkdir()
    runner.atomic_json(directory/'summary.json',dict(total=1,visited=1,seconds=3))
    plan = dict(contacts=[],report=dict(status='valid',coverage=1,issues=[],sourceIssues=[],timelineAudit={}),
                fingerPolicy=dict(accepted=True,fingerScopeSupported=True),search=dict(generationCompleted=True),
                trajectoryRefinement=dict(status='early-accept',completed=True),
                executionQualityMeasurements=dict(motionReview=dict(yellowLineClear=True,invalidRouteConditions=0,route=dict(untimedDisplacements=0))))
    runner.atomic_gzip(directory/'plans/chart--future.json.gz',plan)
    _, rows = report.load_run(directory)
    assert not rows['chart:future']['softwareAccepted']
    assert rows['chart:future']['seconds'] is None
    assert '| p50Seconds | — |' in report.render_report(directory)


def test_serial_injected_mock_is_still_isolated(tmp_path):
    from unittest.mock import Mock
    function = Mock(side_effect=lambda item,out,**options:dict(id=item['id'],pid=os.getpid(),softwareAccepted=True))
    rows = list(runner.run_charts([dict(id='a')],tmp_path,function=function))
    function.assert_called_once()
    assert rows[0][1]['pid'] != os.getpid()


def test_native_solve_timeout_is_counted_below_soft_budget(tmp_path, monkeypatch):
    def timeout_native(command, aff, **kwargs):
        if command == 'solve':
            raise ValueError('Native worker timed out; its process group was stopped.')
        return fake_native(command,aff,**kwargs)
    monkeypatch.setattr(runner,'native',timeout_native)
    row = runner.process_chart(dict(id='a',path='a.aff'),tmp_path,timeout=.01)
    assert not row['softwareAccepted']
    assert row['wallClockTruncationReasons'] == ['nativeSolve']
    assert runner.aggregate_records([runner.chart_record(row)])['timeoutCounts']['nativeSolve'] == 1
    diagnostics = runner.runtime_diagnostics(dict(generation=dict(freshRepairAudit=[dict(error='Native worker timed out')])),1,1)
    assert 'externalRepair' in diagnostics['wallClockTruncationReasons']


def test_legacy_checkpoint_recovers_plan_telemetry(tmp_path):
    (tmp_path/'progress.jsonl').write_text(json.dumps(record_fixture('a'))+'\n')
    runner.atomic_gzip(tmp_path/'plans/a.json.gz',dict(contacts=[],report={},
        fingerPolicy=dict(certificates=[dict(basis='necessary')],appliedCertificates=['c'])))
    row = runner.load_checkpoint(tmp_path)['a']
    assert row['certCount'] == row['necessaryCertCount'] == row['appliedCertCount'] == 1
    assert row['issues'] == 0 and row['softwareAccepted']


def test_task_replan_split_checks_exterior_geometry_and_transfers():
    import copy
    def contact(cid, finger, lo, hi, x):
        return dict(id=cid, finger=finger, startMs=lo, endMs=hi,
                    sources=[], pressSource=None,
                    path=[dict(timeMs=lo, point=[x,0]), dict(timeMs=hi, point=[x,0])])
    before = dict(contacts=[contact('donor','L.index',0,100,0),
                            contact('outside','R.index',150,200,1)])
    after = copy.deepcopy(before)
    after['contacts'].append(contact('split','R.index',40,48,0))
    move = dict(kind='eco-task-replan',contacts=['donor','split'],windowMs=[20,80])
    audit = runner.refinement_shape_audit(before,after,[move])
    assert not audit['normalGeometryChanged']
    assert not audit['outsideSpeedIncreased']
    assert runner.refinement_shape_audit(before,after,[])['normalGeometryChanged']
    escaped = copy.deepcopy(after)
    escaped['contacts'][1]['path'][0]['point'][0] = .9
    assert runner.refinement_shape_audit(before,escaped,[move])['normalGeometryChanged']
    escaped = copy.deepcopy(after)
    escaped['contacts'][0]['path'][0]['point'][0] = .1
    assert runner.refinement_shape_audit(before,escaped,[move])['normalGeometryChanged']
    assert runner.refinement_shape_audit(before,after,[dict(move,windowMs=[50,80])])['normalGeometryChanged']
    auxiliary = copy.deepcopy(after)
    auxiliary['contacts'][-1]['finger'] = 'R.thumb'
    assert runner.refinement_shape_audit(before,auxiliary,[move])['normalGeometryChanged']


def test_clock_relax_can_trim_release_without_moving_real_press():
    import copy
    c = dict(id='pressed',finger='L.index',startMs=0,endMs=100,
             pressSource='tap',sources=['tap'],
             path=[dict(timeMs=0,point=[0,0]),dict(timeMs=100,point=[0,0])])
    before=dict(contacts=[c]);after=copy.deepcopy(before)
    after['contacts'][0]['endMs']=80
    after['contacts'][0]['path'][-1]['timeMs']=80
    move=dict(kind='eco-clock-relax',contacts=['pressed'],windowMs=[60,120])
    assert not runner.refinement_shape_audit(before,after,[move])['normalGeometryChanged']
    after['contacts'][0]['startMs']=1
    after['contacts'][0]['path'][0]['timeMs']=1
    assert runner.refinement_shape_audit(before,after,[dict(move,windowMs=[0,120])])['normalGeometryChanged']


def test_progressing_work_repair_retains_configured_followup(tmp_path, monkeypatch):
    calls=[]
    def progressing(command,aff,**kwargs):
        if command=='repair':calls.append(kwargs['plan']['repairOptions']['maximumSeconds'])
        value=fake_native(command,aff,**kwargs)
        if command=='judgment':return value
        count=max(0,2-len(calls))
        value['report'].update(status='unresolved' if count else 'valid',coverage=1,
            issues=[dict(rule='E001',sources=[str(i)]) for i in range(count)],
            judgmentHits=[],timelineAudit=dict(ambiguities=[]))
        review=value['executionQualityMeasurements']['motionReview']
        review.update(peakSpeedThreshold=10,route=dict(peakSpeed=0,motionDemand=0,untimedDisplacements=0))
        return value
    monkeypatch.setattr(runner,'native',progressing)
    monkeypatch.setattr(runner,'rule_definitions',lambda:{})
    row=runner.process_chart(dict(id='progress:future',path='progress:future.aff'),tmp_path)
    assert 'error' not in row,row
    assert calls==[12,12]
    assert row['redLineClear']


@pytest.mark.parametrize('eco',[False,True])
def test_refinement_topology_cost_allowance_requires_authorized_eco(tmp_path, monkeypatch, eco):
    import copy
    def contact(cid, finger, lo, hi):
        return dict(id=cid,finger=finger,startMs=lo,endMs=hi,pressSource=None,sources=[],
                    path=[dict(timeMs=lo,point=[0,0]),dict(timeMs=hi,point=[0,0])])
    def cost_native(command,aff,**kwargs):
        value=fake_native(command,aff,**kwargs)
        if command=='judgment':return value
        contacts=copy.deepcopy(kwargs.get('plan',{}).get('contacts',[contact('donor','L.index',0,100)]))
        polished=command=='refine' or any(c.get('method')=='polished' for c in contacts)
        if command=='refine':
            contacts[0]['method']='polished'
            if eco:
                added=contact('press','R.index',40,48);added['pressSource']='sky'
                contacts.append(added)
            value['trajectoryRefinement']=dict(status='refined',completed=True,searchCompleted=True,
                ecoRoundsTriggered=1 if eco else 0,
                appliedEcoMoves=[dict(kind='eco-task-replan',contacts=['donor','press'],windowMs=[0,100])] if eco else [])
        value['contacts']=contacts
        value['measurements']=dict(cost=dict(total=11 if polished else 10),tail2s=11 if polished else 10,
            ergonomics=dict(baseIndexSideExposureCoordinateSquaredSeconds=0))
        value['executionQualityMeasurements']['motionReview'].update(yellowRegionCount=0 if polished else 1,
            yellowRegions=[dict(finger='L.index',startMs=0,endMs=100,contacts=['donor'])],
            yellowLineClear=polished,route=dict(peakSpeed=5 if polished else 20,motionDemand=8 if polished else 10,untimedDisplacements=0))
        return value
    monkeypatch.setattr(runner,'native',cost_native)
    monkeypatch.setattr(runner,'rule_definitions',lambda:{'execution.json':{'cost':{'nearTieFraction':.001},'search':{'trajectoryRelaxation':{'windowHeuristic':{}}}}})
    row=runner.process_chart(dict(id='cost:future',path='cost:future.aff'),tmp_path,refine_rounds=1)
    assert 'error' not in row,row
    assert row['softwareAccepted'] is True  # the fresh native protocol, rather than Python cost, owns admission


def test_clock_relax_early_nonpress_entry_requires_free_bounded_calendar():
    import copy
    def episode(cid, lo, hi):
        return dict(id=cid, finger='L.index', startMs=lo, endMs=hi,
                    pressSource=None, sources=[],
                    path=[dict(timeMs=lo, point=[0, 0]), dict(timeMs=hi, point=[0, 0])])
    before = dict(contacts=[episode('previous', 0, 10), episode('arc', 40, 80)])
    after = copy.deepcopy(before)
    after['contacts'][1]['startMs'] = 20
    after['contacts'][1]['path'][0]['timeMs'] = 20
    move = dict(kind='eco-clock-relax', contacts=['arc'], windowMs=[15, 90])
    audit = runner.refinement_shape_audit(before, after, [move])
    assert not audit['normalGeometryChanged']
    assert not audit['outsideSpeedIncreased']
    assert runner.refinement_shape_audit(before, after, [dict(move, windowMs=[30, 90])])['normalGeometryChanged']
    assert runner.refinement_shape_audit(before, after, [dict(move, kind='eco-hand-swap')])['normalGeometryChanged']
    pressed = copy.deepcopy(before)
    pressed['contacts'][1]['pressSource'] = 'tap'
    assert runner.refinement_shape_audit(pressed, after, [move])['normalGeometryChanged']
    overlap = copy.deepcopy(after)
    overlap['contacts'][0]['endMs'] = 25
    overlap['contacts'][0]['path'][-1]['timeMs'] = 25
    assert runner.refinement_shape_audit(before, overlap, [move])['normalGeometryChanged']


@pytest.mark.parametrize('progress', [True, False])
def test_watchdog_round_continues_only_after_applied_region_progress(tmp_path, monkeypatch, progress):
    import copy
    calls = []
    def progressing(command, aff, **kwargs):
        value = fake_native(command, aff, **kwargs)
        if command == 'judgment':
            return value
        contacts = copy.deepcopy(kwargs.get('plan', {}).get('contacts', [dict(
            id='arc', finger='L.index', startMs=0, endMs=100, pressSource=None, sources=[],
            path=[dict(timeMs=0, point=[0, 0]), dict(timeMs=100, point=[0, 0])])]))
        if command == 'refine':
            calls.append(command)
            contacts[0]['round'] = len(calls)
            value['trajectoryRefinement'] = dict(status='watchdog-interrupted' if len(calls) == 1 else 'refined',
                completed=len(calls) > 1, searchCompleted=len(calls) > 1, appliedEcoMoves=[])
        round_number = contacts[0].get('round', 0)
        regions = max(0, 2-round_number) if progress else 2
        value['contacts'] = contacts
        value['measurements'] = dict(cost=dict(total=1), tail2s=1,
            ergonomics=dict(baseIndexSideExposureCoordinateSquaredSeconds=0))
        value['executionQualityMeasurements']['motionReview'].update(
            yellowRegionCount=regions, yellowLineClear=regions == 0,
            yellowRegions=[dict(finger='L.index',startMs=0,endMs=100,contacts=['arc'])],
            route=dict(peakSpeed=20-regions if not progress else 20-round_number,
                       motionDemand=10-round_number, untimedDisplacements=0))
        value["signoff"]=protocol_report(regions==0)
        return value
    monkeypatch.setattr(runner, 'native', progressing)
    monkeypatch.setattr(runner, 'rule_definitions', lambda: {'execution.json': {'cost': {'nearTieFraction': .001}, 'search': {'trajectoryRelaxation': {'windowHeuristic': {}}}}})
    row = runner.process_chart(dict(id='rounds:future',path='rounds:future.aff'),tmp_path)
    assert 'error' not in row, row
    assert len(calls) == (2 if progress else 1)
    assert row['softwareAccepted'] is progress


def test_ta_polish_authorizes_only_hit_support_and_absolute_speed():
    import copy
    before = dict(contacts=[dict(id='arc',finger='L.index',startMs=0,endMs=200,
        pressSource=None,sources=[],path=[dict(timeMs=t,point=[0,0]) for t in (0,60,100,140,200)])],
        report=dict(judgmentHits=[dict(contact='arc',timeMs=100)]))
    after = copy.deepcopy(before)
    after['contacts'][0]['path'][2]['point'][0] = .001
    after['executionQualityMeasurements'] = dict(motionReview=dict(yellowLineClear=True,
        peakSpeedThreshold=10,route=dict(peakSpeed=.025,motionDemand=.001)))
    window = dict(contact='arc',finger='L.index',startMs=60,endMs=140,hitTimeMs=100)
    assert not runner.refinement_shape_audit(before,after,[],[window])['normalGeometryChanged']
    assert runner.refinement_shape_audit(before,after,[])['normalGeometryChanged']
    assert runner.refinement_shape_audit(before,after,[],[dict(window,startMs=0)])['normalGeometryChanged']
    after['executionQualityMeasurements']['motionReview']['route']['peakSpeed'] = 11
    assert runner.refinement_shape_audit(before,after,[],[window])['normalGeometryChanged']


def test_recorded_ta_floor_is_required_for_software_acceptance():
    plan = dict(
        report=dict(status='valid',coverage=1,sourceIssues=[],issues=[],timelineAudit={}),
        fingerPolicy=dict(accepted=True,fingerScopeSupported=True),
        search=dict(generationCompleted=True),trajectoryRefinement=dict(completed=True,status='refined'),
        executionQualityMeasurements=dict(motionReview=dict(yellowLineClear=True,
            route=dict(untimedDisplacements=0)),touchAreaStability=dict(minimumStability=.9949,belowThresholdCount=1)))
    assert not runner.summarize('synthetic:future',plan,0)['softwareAccepted']
    plan['executionQualityMeasurements']['touchAreaStability'].update(minimumStability=.995,belowThresholdCount=0)
    assert not runner.summarize('synthetic:future',plan,0)['softwareAccepted']
    plan['signoff']=protocol_report()
    assert runner.summarize('synthetic:future',plan,0)['softwareAccepted']


def test_partial_ta_progress_requires_native_proof_and_independent_counts():
    import copy
    def sample(count, minimum):
        return dict(executionQualityMeasurements=dict(touchAreaStability=dict(
            belowThresholdCount=count, minimumStability=minimum)))
    before, after = sample(3, .2), sample(1, .2)
    proof = dict(taProgress=dict(partial=True,beforeBelowThresholdCount=3,
        afterBelowThresholdCount=1),taPolishWindows=[dict(contact='arc')],
        audit=[dict(family='ta-polish',status='accepted')])
    assert runner.ta_refinement_progress(before,after,proof)
    assert not runner.ta_clear(after)
    for field in ['taProgress','taPolishWindows','audit']:
        missing = copy.deepcopy(proof)
        missing.pop(field)
        assert not runner.ta_refinement_progress(before,after,missing)
    assert not runner.ta_refinement_progress(before,sample(2,.2),proof)
    assert not runner.ta_refinement_progress(before,sample(1,.1),proof)
    assert not runner.ta_refinement_progress(before,sample(3,.3),proof)
    assert runner.ta_refinement_progress(before,sample(0,1),{})


@pytest.mark.parametrize('proved', [False, True])
def test_partial_ta_rounds_keep_progress_without_premature_acceptance(tmp_path,monkeypatch,proved):
    import copy
    calls=[]
    def polishing(command,aff,**kwargs):
        value=fake_native(command,aff,**kwargs)
        if command=='judgment':
            return value
        contacts=copy.deepcopy(kwargs.get('plan',{}).get('contacts',[dict(
            id='arc',finger='L.index',startMs=0,endMs=100,pressSource=None,sources=[],round=0,
            path=[dict(timeMs=0,point=[0,0]),dict(timeMs=100,point=[0,0])])]))
        if command=='refine':
            calls.append(command)
            prior=contacts[0].get('round',0)
            contacts[0]['round']=prior+1 if proved else prior
            value['trajectoryRefinement']=dict(status='refined',completed=True,searchCompleted=True,
                appliedEcoMoves=[],taPolishWindows=[dict(contact='arc',finger='L.index',
                    startMs=40,endMs=60,hitTimeMs=50)],
                taProgress=dict(partial=True,beforeBelowThresholdCount=3-prior,
                    afterBelowThresholdCount=2-prior),
                audit=[dict(family='ta-polish',status='accepted' if proved else 'rejected')])
        step=contacts[0].get('round',0)
        value['contacts']=contacts
        value['report']['judgmentHits']=[dict(contact='arc',timeMs=50)]
        value['measurements']=dict(cost=dict(total=10+step),tail2s=10+step,
            ergonomics=dict(baseIndexSideExposureCoordinateSquaredSeconds=0))
        quality=value['executionQualityMeasurements']
        quality['touchAreaStability']=dict(minimumStability=1 if step==3 else 0,
            belowThresholdCount=3-step)
        quality['motionReview'].update(yellowRegionCount=0,yellowRegions=[],peakSpeedThreshold=10,
            route=dict(peakSpeed=1,motionDemand=1,untimedDisplacements=0))
        value["signoff"]=protocol_report(step==3)
        return value
    monkeypatch.setattr(runner,'native',polishing)
    monkeypatch.setattr(runner,'rule_definitions',lambda:{'execution.json':dict(
        cost=dict(nearTieFraction=.001),search=dict(trajectoryRelaxation=dict(windowHeuristic={})))})
    row=runner.process_chart(dict(id='partial:future',path='partial:future.aff'),tmp_path,refine_rounds=3)
    assert 'error' not in row,row
    assert len(calls)==(3 if proved else 1)
    assert row['softwareAccepted'] is proved
    assert row['minTouchAreaStability']==(1 if proved else 0)


def test_local_layer_reassignment_audits_auxiliary_exterior_and_scope():
    import copy
    def contact(cid, finger, lo, hi, x):
        return dict(id=cid, finger=finger, startMs=lo, endMs=hi,
                    sources=[], pressSource=None,
                    path=[dict(timeMs=lo, point=[x,0]), dict(timeMs=hi, point=[x,0])])
    before = dict(contacts=[contact('index','L.index',20,80,.2),
                            contact('thumb','L.thumb',20,80,.4),
                            contact('outside','L.thumb',100,200,.4)])
    after = copy.deepcopy(before)
    after['contacts'][0]['finger'] = 'L.thumb'
    after['contacts'][1]['finger'] = 'L.index'
    after['fingerPolicy'] = dict(fingerScopeSupported=True)
    move = dict(kind='eco-local-layer-reassignment', contacts=['index','thumb'], windowMs=[20,80])
    audit = runner.refinement_shape_audit(before,after,[move])
    assert not audit['normalGeometryChanged']
    assert not audit['outsideSpeedIncreased']
    escaped = copy.deepcopy(after)
    escaped['contacts'][2]['path'][1]['point'][0] = .8
    assert runner.refinement_shape_audit(before,escaped,[move])['normalGeometryChanged']
    assert runner.refinement_shape_audit(before,after,[dict(move,windowMs=[30,80])])['normalGeometryChanged']
    after['fingerPolicy']['fingerScopeSupported'] = False
    assert runner.refinement_shape_audit(before,after,[move])['normalGeometryChanged']


def test_exterior_motion_uses_verified_camera_without_allowing_geometry_edits():
    def sample(end):
        return dict(contacts=[dict(id='index', finger='L.index', startMs=0, endMs=100,
                                  path=[dict(timeMs=0,point=[1.,0.]),dict(timeMs=100,point=[end,0.])])],
                    executionQualityMeasurements=dict(motionReview=dict(
                        motionProjection=dict(frame='fixed-screen-enwidencamera/1',keys=[[0.,0.],[100.,1.]]))))
    before, after = sample(1.), sample(1.25)
    audit = runner.normal_motion_audit(before,after)
    # (x-.5)/(1+.005*t) is constant for the second world path. Its screen
    # motion is zero, but changing healthy exterior geometry remains forbidden.
    assert audit['normalGeometryChanged']
    assert not audit['outsideSpeedIncreased']
    assert audit['outsideMotionAfter'] < 1e-12
    assert audit['outsideMotionBefore'] > 0
    after['executionQualityMeasurements']['motionReview']['motionProjection']['keys'] = []
    assert runner.normal_motion_audit(before,after)['outsideSpeedIncreased']


def test_exterior_motion_full_enwiden_preserves_the_physical_energy_scale():
    def sample(end):
        return dict(contacts=[dict(id='index',finger='L.index',startMs=0,endMs=100,
                                  path=[dict(timeMs=0,point=[0.,0.]),dict(timeMs=100,point=[end,0.])])],
                    executionQualityMeasurements=dict(motionReview=dict(
                        motionProjection=dict(frame='fixed-screen-enwidencamera/1',keys=[[0.,1.]]))))
    audit = runner.normal_motion_audit(sample(1.),sample(.75))
    assert abs(audit['outsideMotionBefore']-10*4/9) < 1e-10
    assert abs(audit['outsideMotionAfter']-10*.75**2*4/9) < 1e-10
