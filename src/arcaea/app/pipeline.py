"""Bounded, resumable phase pipeline. SQLite indexes compressed shared artifacts."""
from contextlib import contextmanager
from datetime import datetime, timezone
import gzip
import hashlib
import os
import resource
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
import tempfile
import time

from arcaea.common.paths import ROOT
from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.app.chart_variants import official_input

SEMANTICS = dict(judgment='judgment/2', execution='execution/2', demands='demands/2')


def configuration():
    path=Path(os.environ.get('ANALYZER_CONFIG',str(ROOT/'config/app.json')))
    return json.loads(path.read_bytes())


def rule_definitions():
    folder=ROOT/configuration()['rules']
    return {p.name: json.loads(p.read_bytes()) for p in sorted(folder.glob('*.json'))}


def native(command, path, plan=None, settings=None, timeout=0, work=None):
    """One owned process group with bounded files; no annotation/model dependency."""
    guard_resources()
    config = configuration()
    binary = ROOT/config['engine']
    if not binary.is_file():
        raise ValueError('Engine is missing. Run: ./analyzer build')
    work = Path(work or os.environ.get('ANALYZER_WORK_DIR', ROOT/'runs/processes')); work.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=work, prefix='worker-') as temporary:
        folder = Path(temporary)
        args = [str(binary), command, str(Path(path).resolve())]
        if plan is not None or settings is not None:
            input_path = folder/'input.json'; atomic_json(input_path, plan if plan is not None else settings)
            args.append(str(input_path))
        file_limit = 128 * 1024**2
        def limits():
            resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
            resource.setrlimit(resource.RLIMIT_FSIZE, (file_limit, file_limit))
        with (folder/'output.json').open('w+b') as output, (folder/'errors.log').open('w+b') as errors:
            worker_environment=os.environ.copy();worker_environment['ARCAEA_RULES_DIR']=str(ROOT/config['rules'])
            process = subprocess.Popen(args, stdout=output, stderr=errors, start_new_session=True, preexec_fn=limits,env=worker_environment)
            atomic_json(work/'process.json', dict(pid=process.pid, pgid=process.pid, command=args,
                        startedAt=datetime.now(timezone.utc).isoformat()))
            try:
                code = process.wait(timeout=None if timeout == 0 else timeout)
            except BaseException as error:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM)
                    try: process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL); process.wait()
                if isinstance(error, subprocess.TimeoutExpired):
                    raise ValueError('Native worker timed out; its process group was stopped.')
                raise
            if code:
                if code == -signal.SIGXFSZ:
                    raise ValueError(f'Native {command} exceeded its {file_limit // 1024**2} MiB file limit.')
                errors.seek(0); message = errors.read(8192).decode('utf8', errors='replace').strip()
                raise ValueError(message or f'Native worker exited with code {code}.')
            if settings and settings.get('diagnosticTimings'):
                errors.seek(0);sys.stderr.write(errors.read(8192).decode('utf8',errors='replace'))
            output.seek(0); return json.loads(output.read())


class Registry:
    def __init__(self, directory=None):
        config = configuration()
        self.directory = Path(directory or ROOT/config['data']).resolve(); self.directory.mkdir(parents=True, exist_ok=True)
        self.cache = self.directory/'cache'
        self.db = sqlite3.connect(self.directory/'index.sqlite3')
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.executescript('''
        CREATE TABLE IF NOT EXISTS corpus(id TEXT PRIMARY KEY,song_id TEXT NOT NULL,path TEXT NOT NULL);
        CREATE TABLE IF NOT EXISTS artifacts(key TEXT PRIMARY KEY,stage TEXT NOT NULL,semantics TEXT NOT NULL,path TEXT NOT NULL,dependencies TEXT NOT NULL,metadata TEXT NOT NULL);
        CREATE TABLE IF NOT EXISTS runs(id TEXT PRIMARY KEY,directory TEXT NOT NULL,configuration TEXT NOT NULL,status TEXT NOT NULL);
        CREATE TABLE IF NOT EXISTS run_items(run_id TEXT NOT NULL,chart_id TEXT NOT NULL,result TEXT NOT NULL,PRIMARY KEY(run_id,chart_id));
        ''')

    def close(self): self.db.close()

    def phase(self, stage, path, dependencies, options, producer, refresh=False):
        # Hashes identify cache content only. They do not authorize a run/release.
        key_input = dict(stage=stage, semantics=SEMANTICS[stage], dependencies=dependencies,
                         rules=rule_definitions(), options=options)
        digest = hashlib.sha256(Path(path).read_bytes()+json.dumps(key_input, sort_keys=True).encode()).hexdigest()
        cached = self.db.execute('SELECT path FROM artifacts WHERE key=?', (digest,)).fetchone()
        if cached and not refresh and Path(cached[0]).is_file():
            with gzip.open(cached[0], 'rb') as stream: value = json.loads(stream.read())
            return value, digest, True
        value = producer()
        target = self.cache/stage/(digest+'.json.gz'); target.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=target.parent,suffix='.tmp',delete=False) as handle:
            temporary=Path(handle.name)
        try:
            with gzip.open(temporary,'wb',compresslevel=1) as stream: stream.write(json.dumps(value,allow_nan=False).encode())
            temporary.replace(target)
        finally:
            temporary.unlink(missing_ok=True)
        with self.db:
            self.db.execute('INSERT OR REPLACE INTO artifacts VALUES(?,?,?,?,?,?)',
                (digest, stage, SEMANTICS[stage], str(target), json.dumps(dependencies), json.dumps(options)))
        return value, digest, False


def inputs(args):
    if getattr(args, 'file', None):
        return [dict(id=Path(p).stem, song_id=Path(p).parent.name, path=str(Path(p).resolve())) for p in args.file]
    if getattr(args, 'corpus', None):
        return [dict(id=p.relative_to(args.corpus).as_posix(), song_id=p.parent.name, path=str(p.resolve()))
                for p in sorted(args.corpus.rglob('*.aff'))]
    manifest = getattr(args, 'manifest', None) or ROOT/configuration()['corpusManifest']
    rows = json.loads(Path(manifest).read_bytes())
    # This manifest intentionally has no official or human-label columns.
    return [dict(id=r['id'], song_id=r['song_id'], path=r['path']) for r in rows]


def run(args):
    guard_resources()
    previous = None
    if args.resume:
        directory = Path(args.resume).resolve(); previous = json.loads((directory/'manifest.json').read_bytes())
        saved = previous['configuration']; run_id = previous['id']
        explicit_inputs = any(getattr(args,key,None) for key in ('file','corpus','manifest'))
        rows = inputs(args) if explicit_inputs else saved['inputs']
        if args.beam_width is None: args.beam_width = saved['beamWidth']
        if args.stages is None: args.stages = saved['stages']
        if not args.data: args.data = previous.get('dataDirectory')
    else:
        rows = inputs(args)
    args.beam_width = args.beam_width or 12
    args.stages = args.stages or ['judgment','execution','demands']
    if 'demands' in args.stages and 'execution' not in args.stages:
        raise ValueError('The demands stage requires execution in --stages.')
    if args.limit: rows = rows[:args.limit]
    if not rows: raise ValueError('No AFF inputs selected.')
    if len({r['id'] for r in rows}) != len(rows):
        for i,row in enumerate(rows): row['id']=str(i+1)+'-'+row['id']
    registry=Registry(getattr(args,'data',None))
    try:
        if not previous:
            run_id=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S-%fZ')
            directory=Path(args.output or ROOT/'runs'/run_id).resolve();directory.mkdir(parents=True,exist_ok=False)
        rows=[official_input(row,directory/'inputs') for row in rows]
        selected=dict(semantics=SEMANTICS,stages=args.stages,beamWidth=args.beam_width,
                      inputs=rows,annotationInput=False,officialInput=False,rules=rule_definitions())
        if previous and previous['configuration']!=selected:
            raise ValueError('Resume configuration or rule definitions differ from the saved run. Start a new run for changed rules.')
        with registry.db:
            registry.db.execute('INSERT OR REPLACE INTO runs VALUES(?,?,?,?)',(run_id,str(directory),json.dumps(selected),'running'))
            registry.db.executemany('INSERT OR REPLACE INTO corpus VALUES(?,?,?)',[(r['id'],r['song_id'],r['path']) for r in rows])
        started=time.monotonic();results=[]
        completed={r['id']:r for r in previous['rows']} if previous and not args.fresh else {}
        def checkpoint():
            summary=dict(id=run_id,format='analysis-run/2',configuration=selected,completed=len(results),total=len(rows),
                         seconds=(previous.get('seconds',0) if previous else 0)+time.monotonic()-started,
                         dataDirectory=str(registry.directory.resolve()),rows=results,
                         counts={name:sum(r['status']==name for r in results) for name in ('valid','unresolved','unsupported','error')})
            atomic_json(directory/'manifest.json',summary)
            return summary
        if not previous: checkpoint()
        workers=getattr(args,'workers',1)
        if not 1<=workers<=8: raise ValueError('--workers must be between 1 and 8.')
        budget=guard_resources()
        if workers>1 and budget['availableBytes']<budget['reserveBytes']+workers*512*1024**2:
            raise ValueError('Insufficient memory headroom for requested workers.')
        def process(row):
            if row['id'] in completed and completed[row['id']]['status']!='error': return completed[row['id']]
            local=Registry(registry.directory) if workers>1 else registry
            work=directory/('worker-'+str(rows.index(row))) if workers>1 else directory
            try:
                guard_resources(); result = dict(id=row['id'], path=row['path'], artifacts={}, cacheHits={})
                try:
                    source, source_key, reused = local.phase('judgment', row['path'], [], {},
                        lambda: native('judgment', row['path'], timeout=args.timeout, work=work), args.fresh)
                    result['artifacts']['judgment'] = source_key; result['cacheHits']['judgment'] = reused
                    result['sourceJudgments'] = len(source['judgments']); result['scoreCount'] = source['scoreCount']
                    result['status'] = 'unsupported' if source['issues'] else 'valid'
                    if source['issues']: result['issues'] = source['issues']
                    if 'execution' in args.stages and result['status']=='valid':
                        plan, plan_key, reused = local.phase('execution', row['path'], [source_key], dict(beamWidth=args.beam_width),
                            lambda: native('solve', row['path'], settings=dict(beamWidth=args.beam_width), timeout=args.timeout, work=work), args.fresh)
                        result['artifacts']['execution'] = plan_key; result['cacheHits']['execution'] = reused
                        result.update(status=plan['report']['status'], counts=plan['report']['counts'],
                                      coverage=plan['report']['coverage'], physicalContactPeak=plan['report']['physicalContactPeak'], issues=plan['report']['issues'])
                        if 'fingerPolicy' in plan:
                            result['handPolicy']=plan['fingerPolicy']['status']
                            if result['status']=='valid' and not plan['fingerPolicy']['accepted']:
                                result['status']='unresolved'
                                result['issues']=[*result['issues'],dict(rule='T005',reason='No admitted two-index or necessary-extra witness',sources=[])]
                        ambiguities=plan['report'].get('timelineAudit',{}).get('ambiguities',[])
                        result['dyeAmbiguities']=len(ambiguities)
                        if ambiguities and result['status']=='valid':
                            result['status']='unresolved'
                            result['issues']=[*result['issues'],dict(rule='J010',reason='Unresolved simultaneous dye-acquisition order',sources=[])]
                        if 'demands' in args.stages and result['status']=='valid':
                            facts, key, reused = local.phase('demands', row['path'], [source_key,plan_key], {},
                                lambda: native('demands', row['path'], plan=plan, timeout=args.timeout, work=work), args.fresh)
                            result['artifacts']['demands'] = key; result['cacheHits']['demands'] = reused
                            result['demands'] = facts['features']
                except (ValueError, OSError) as error:
                    result.update(status='error', error=str(error))
                return result
            finally:
                if workers>1: local.close()
        def outcomes():
            if workers==1:
                for row in rows: yield process(row)
                return
            # Bound in-flight work and retained plans. Results retain input order.
            from concurrent.futures import ThreadPoolExecutor
            from collections import deque
            with ThreadPoolExecutor(max_workers=workers) as pool:
                pending=deque();iterator=iter(rows)
                for _ in range(workers):
                    row=next(iterator,None)
                    if row is not None: pending.append(pool.submit(process,row))
                while pending:
                    yield pending.popleft().result()
                    row=next(iterator,None)
                    if row is not None:
                        guard_resources();pending.append(pool.submit(process,row))
        try:
          for i,result in enumerate(outcomes()):
            row=rows[i]
            results.append(result)
            with registry.db:
                registry.db.execute('INSERT OR REPLACE INTO run_items VALUES(?,?,?)', (run_id, row['id'], json.dumps(result)))
            if len(results)%10==0 or result['status']=='error': checkpoint()
            print(f"[{i+1}/{len(rows)}] {row['id']}: {result['status']}", flush=True)
        finally:
            summary = checkpoint()
        with registry.db: registry.db.execute('UPDATE runs SET status=? WHERE id=?', ('complete',run_id))
        print(f"Report: {directory/'manifest.json'}", flush=True)
        return 2 if summary['counts']['error'] else 1 if summary['counts']['unresolved'] or summary['counts']['unsupported'] else 0
    finally:
        registry.close()
