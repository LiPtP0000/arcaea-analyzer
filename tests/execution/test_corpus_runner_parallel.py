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
    return dict(format='test', contacts=[], generation={'method': 'aff-only-native-search/1'},
                search={'generationCompleted': True},
                report=dict(status='valid', coverage=1, sourceIssues=[], issues=[], timelineAudit={}),
                fingerPolicy=dict(accepted=True, fingerScopeSupported=True),
                executionQualityMeasurements=dict(motionReview=dict(yellowLineClear=True,
                    invalidRouteConditions=0, route=dict(untimedDisplacements=0)),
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
    assert len(row['wallClockTruncationReasons']) == 5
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
    (True, False, 0, None), (False, False, 1, 6), (False, True, 1, 12)])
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
