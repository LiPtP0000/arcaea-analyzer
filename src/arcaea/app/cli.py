#!/usr/bin/env python3
"""The single English command-line entrypoint."""
import argparse
import gzip
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))
from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.app.pipeline import configuration, native, run, rule_definitions


def load(path):
    path = Path(path)
    if path.suffix == '.gz':
        with gzip.open(path, 'rb') as stream: return json.loads(stream.read())
    return json.loads(path.read_bytes())


def rules(args):
    decks = list(rule_definitions().values())
    if args.group: decks = [d for d in decks if d['group']==args.group]
    identifiers = [r['id'] for d in decks for r in d['rules']]
    if len(set(identifiers)) != len(identifiers): raise ValueError('Duplicate design rule identifiers.')
    if args.json: output = json.dumps(decks, indent=2)
    elif args.markdown:
        lines = ['# Design rules', '', 'Generated from the executable rule definitions. Do not edit this table manually.', '',
                 '| ID | Group | Level | Rule | Detection |', '|---|---|---|---|---|']
        for deck in decks:
            for r in deck['rules']: lines.append(f"| {r['id']} | {deck['group']} | {r['level']} | {r['name']} | {r['detector']} |")
        output = '\n'.join(lines)+'\n'
    else:
        output = '\n'.join(f"{r['id']:6} {r['level']:12} {r['name']}" for d in decks for r in d['rules'])
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True); args.output.write_text(output+'\n')
        print(f'Rules: {args.output}')
    else: print(output)
    return 0


def result_output(result, args):
    if args.output:
        atomic_json(args.output, result); print(f'Report: {args.output}')
    else: print(json.dumps(result, indent=2))
    report = result.get('report', result)
    return 1 if report.get('status') in ('unresolved','unsupported') or report.get('timelineAudit',{}).get('ambiguities') or result.get('issues') or result.get('explanationStatus')=='unresolved' or result.get('fingerPolicy',{}).get('status')=='two-index-search-unresolved' else 0


def clear_runs(runs_dir):
    try:
        runs_stat = runs_dir.lstat()
    except FileNotFoundError:
        print('No run directories to clear.')
        return 0
    if not stat.S_ISDIR(runs_stat.st_mode):
        raise ValueError(f'Expected a real runs directory at {runs_dir}')

    with os.scandir(runs_dir) as entries:
        directories = {}
        for entry in sorted(entries, key=lambda entry: entry.name):
            try:
                info = entry.stat(follow_symlinks=False)
            except FileNotFoundError:
                continue
            if stat.S_ISDIR(info.st_mode):
                directories[str(len(directories) + 1)] = (entry.name, info)
    if not directories:
        print('No run directories to clear.')
        return 0

    print(f'Run directories in {runs_dir}')
    for number, (name, _) in directories.items():
        print(f'  {number}. {name!r}')

    try:
        selection = input('Select numbers separated by spaces or commas (Enter to cancel): ')
        numbers = list(dict.fromkeys(selection.replace(',', ' ').split()))
        if not numbers:
            print('Cancelled.')
            return 0
        if any(number not in directories for number in numbers):
            raise ValueError('Select only the directory numbers shown above.')
        selected = [directories[number] for number in numbers]
        print('Directories to permanently delete, including their contents:')
        for name, _ in selected:
            print(f'  {name!r}')
        if input('Type yes to confirm: ').strip().lower() != 'yes':
            print('Cancelled.')
            return 0
    except EOFError:
        print('\nCancelled.')
        return 0
    except KeyboardInterrupt:
        print('\nCancelled.')
        return 130

    failed = False
    for name, info in selected:
        path = runs_dir / name
        if not os.path.samestat(runs_stat, runs_dir.lstat()):
            raise ValueError(f'Runs directory changed after listing: {runs_dir}')
        try:
            if not os.path.samestat(info, path.lstat()):
                raise ValueError('Directory changed after listing.')
            shutil.rmtree(path)
        except (OSError, ValueError) as error:
            print(f'Could not delete {name!r}: {error}', file=sys.stderr)
            failed = True
        else:
            print(f'Deleted {name!r}.')
    return 2 if failed else 0


def _add_solve_all_arguments(q, *, include_supplement: bool = True):
    from arcaea.execution.corpus_runner import supplement_binding
    q.add_argument('--all', action='store_true', help='自动求解全库全部谱面（含普通与异象版本）。')
    q.add_argument('--max_cores', '--max-cores', dest='max_cores', type=int, default=None,
                   help='分配给求解器的最大 CPU 核数（每核绑定单线程原生求解进程）。')
    q.add_argument('--manifest', type=Path, help='指定谱面清单 JSON（默认使用 data/corpus.json）。')
    q.add_argument('--resume', type=Path, help='断点续跑已有的全库求解目录。')
    q.add_argument('--rerun-failed', action='store_true', help='配合 --resume 使用：仅重跑上次未通过（FAIL/异常）的谱面，保留其余已通过结果。')
    q.add_argument('--rerun-chart', action='append', default=[], metavar='CHART_ID',
                   help='配合 --resume 使用：仅重跑指定谱面 ID（可多次传入），保留其余已完成结果。')
    if include_supplement:
        q.add_argument('--supplement', '--chart-supplement', dest='supplements', action='append',
                       type=supplement_binding, default=[], metavar='CHART_ID=FILE',
                       help='为指定谱面挂载显式 tools（格式 CHART_ID=FILE，可多次传入；会覆盖默认挂载）。')
    else:
        q.add_argument('--chart-supplement', dest='supplements', action='append',
                       type=supplement_binding, default=[], metavar='CHART_ID=FILE',
                       help='全库模式下为指定谱面挂载显式 tools（格式 CHART_ID=FILE，可多次传入）。')
    q.add_argument('--no-default-supplements', action='store_true',
                   help='禁用自动挂载 config/execution-supplements/*.json 中的全部 tools。')
    q.add_argument('--chart-id', action='append', default=[], help='仅求解指定谱面 ID（可多次传入，支持 __anomaly 后缀）。')
    q.add_argument('--limit', type=int, default=0, help='仅求解前 N 张谱面（0 表示全部）。')
    q.add_argument('--fail-fast', action='store_true', help='记录首个未通过双视图验收的谱面后停止派发并回收在跑的子进程。')
    q.add_argument('--refresh', type=float, default=2.0, help='实时中文仪表盘刷新间隔秒数（默认 2.0 秒）。')
    q.add_argument('--no-anomaly', action='store_true', help='跳过异象谱自动展开（仅按原始 728 谱面清单求解）。')
    q.add_argument('--no-preserve-passing-routes', action='store_true', help='关闭路线保留多候选回退，仅跑主路线。')
    q.add_argument('--plain', action='store_true', help='以逐帧追加方式输出仪表盘，不清屏。')


def parser():
    p = argparse.ArgumentParser(prog='analyzer', description='AFF judgment, joint execution, independent demands and model research.')
    p.add_argument('--config', type=Path, help='Use an explicit application/profile configuration.')
    _add_solve_all_arguments(p)
    p.add_argument('--output', '--out', dest='output', type=Path, help='全库求解输出目录（默认自动创建 runs/solve-all-<时间戳>）。')
    p.add_argument('--beam-width', type=int, default=None)
    p.add_argument('--work-scale', type=int, choices=range(1, 17), default=None)
    p.add_argument('--timeout', type=int, default=0)
    commands = p.add_subparsers(dest='command', required=False)
    r = commands.add_parser('rules', help='Inspect or export the J/E/T design rules.')
    r.add_argument('--group', choices=('judgment','execution','techniques'))
    r.add_argument('--json', action='store_true'); r.add_argument('--markdown', action='store_true'); r.add_argument('--output', type=Path)
    for stage, actions in (('judgment', ('inspect','check')), ('execution', ('solve','check','identify','invoke','hand-standard','repair','complete','roles','handoffs','entries','legalize','optimize','recover-inputs','route-windows','boundary-state','refine','macro-replace','alternatives','explain','audit','reference','export','sensitivity','coordination-trace')), ('demands', ('extract',))):
        sub = commands.add_parser(stage, help=f'Run the {stage} stage.').add_subparsers(dest='action', required=True)
        for action in actions:
            q = sub.add_parser(action)
            if stage == 'execution' and action == 'coordination-trace':
                q.add_argument('--run', type=Path, required=True, help='Completed execution-sensitivity directory.')
                q.add_argument('--chart-id', required=True, help='Development chart in that saved comparison.')
                q.add_argument('--output', type=Path, required=True, help='Frame/component coordination trace JSON.')
                q.add_argument('--timeout', type=int, default=60)
                continue
            if stage == 'execution' and action == 'sensitivity':
                q.add_argument('--run', type=Path, required=True, help='Frozen B run with plans and judgments.')
                q.add_argument('--contract', type=Path, required=True, help='Frozen 510/100 development contract.')
                q.add_argument('--model', type=Path, required=True, help='Fixed A model; never refitted or activated.')
                q.add_argument('--output', type=Path, required=True, help='New resumable audit directory.')
                q.add_argument('--references', type=Path, help='Optional frozen development video observations.')
                q.add_argument('--chart-id', action='append', help='Restrict to explicit development IDs.')
                q.add_argument('--limit', type=int, default=0)
                q.add_argument('--timeout', type=int, default=60)
                q.add_argument('--max-alternatives', type=int, choices=range(0, 5), default=2)
                continue
            if action=='export':
                q.add_argument('--run',type=Path,required=True)
                q.add_argument('--output',type=Path,required=True,help='New directory for the portable JudgmentSet/ExecutionPlan/quality interface.')
                q.add_argument('--solver-snapshot',type=Path,help='Frozen offline solver directory; copies its engine and source archive.')
                q.add_argument('--max-seconds',type=int,default=1800)
                q.add_argument('--timeout',type=int,default=60)
                continue
            if action=='audit':
                q.add_argument('--run',type=Path,required=True)
                q.add_argument('--output',type=Path)
                q.add_argument('--details',type=Path,help='Save complete per-chart source/hand/path explanations as compressed JSON.')
                continue
            if action=='reference':
                q.add_argument('--run',type=Path,required=True)
                q.add_argument('--references',type=Path,required=True)
                q.add_argument('--output',type=Path)
                continue
            if stage=='execution' and action=='invoke':
                q.add_argument('--invocations',type=Path,required=True,help='Explicit local technique invocation array; normalized ExecutionPlan milliseconds.')
            if stage=='execution' and action=='refine':
                q.add_argument('--strength',choices=('small','normal','deep'),default='normal')
            if stage=='execution' and action=='boundary-state':
                q.add_argument('--time-ms',type=float,required=True,help='Observe an existing full-clock event in normalized ExecutionPlan milliseconds.')
            q.add_argument('--file', type=Path, required=not (stage=='execution' and action=='solve')); q.add_argument('--plan', type=Path, required=stage=='execution' and action in ('invoke','check','repair','complete','roles','handoffs','entries','legalize','optimize','recover-inputs','route-windows','boundary-state','refine','macro-replace','alternatives','explain'))
            q.add_argument('--output', '--out', dest='output', type=Path); q.add_argument('--timeout', type=int, default=0)
            q.add_argument('--beam-width', type=int, default=12)
            if stage=='execution' and action=='hand-standard':
                q.add_argument('--standard-profile',type=Path,default=ROOT/'config/hand-standard.json',
                               help='Explicit elicited hand standard; native legality checks remain mandatory.')
            if stage=='execution':
                q.add_argument('--work-scale',type=int,choices=range(1,17),default=1)
            if stage=='execution' and action=='solve':
                q.add_argument('--supplement',type=Path,help='Chart-local JSON supplement containing explicitly scoped tools.')
                q.add_argument('--compare-two-index',action='store_true',help='After an AFF-required segmented solve, replay an index-only comparison draft using remaining work.')
                q.add_argument('--diagnostic-timings',action='store_true',help='Write native stage timings to stderr without changing the plan.')
                _add_solve_all_arguments(q, include_supplement=False)
    q = commands.add_parser('run', help='Run the serial, resumable phase pipeline; no implicit fit or deployment.')
    source = q.add_mutually_exclusive_group()
    source.add_argument('--file', type=Path, action='append'); source.add_argument('--corpus', type=Path); source.add_argument('--manifest', type=Path)
    q.add_argument('--output', type=Path); q.add_argument('--resume', type=Path); q.add_argument('--data', type=Path)
    q.add_argument('--limit', type=int, default=0); q.add_argument('--beam-width', type=int); q.add_argument('--timeout', type=int, default=0)
    q.add_argument('--stages', nargs='+', choices=('judgment','execution','demands'))
    q.add_argument('--fresh', action='store_true')
    q.add_argument('--workers', type=int, choices=(1,2,3), default=1, help='Bounded native chart workers (default: 1).')
    commands.add_parser('clear', help='Select and permanently delete directories under runs/.',
                        description='Select direct subdirectories of runs/ by number, then confirm permanent deletion.')
    q = commands.add_parser('build', help='Build the native engine and checks with clang++ (default: 2 jobs).')
    q.add_argument('--directory', type=Path, default=ROOT/'build/current')
    q.add_argument('--compiler', type=Path, default=Path('clang++'), help='Clang C++ compiler executable or path.')
    q.add_argument('-j', '--jobs', type=int, choices=(1,2), default=2, help='Bounded build jobs (default: 2).')
    q.add_argument('--target', nargs='+', help='Build only named CMake targets, e.g. analyzer-engine (default: all).')
    q = commands.add_parser('serve', help='Serve the selected model; frozen A deployments preserve the existing analysis API.')
    q.add_argument('--deployment', choices=('current',), default='current'); q.add_argument('--port', type=int, default=8796)
    q = commands.add_parser('pages', help='Build GitHub Pages with exported analysis data.')
    q.add_argument('--export-data', action='store_true', help='Refresh public analysis JSON from the selected local snapshot first.')
    q = commands.add_parser('share', help='Explicitly enable an expiring read-only JSON gateway; Ctrl+C revokes it.')
    q.add_argument('--port', type=int, default=8797)
    q.add_argument('--upstream', default='http://127.0.0.1:8796')
    q.add_argument('--minutes', type=float, default=60)
    q = commands.add_parser('test', help='Run stage-owned tests and checks.')
    q.add_argument('--suite', choices=('native-core','product','model','research','browser','formulas','all'), default='product')
    q.add_argument('--list', action='store_true')
    q = commands.add_parser('model', help='Fit or evaluate separately from execution planning.')
    q.add_argument('action', choices=('fit','evaluate')); q.add_argument('--run', type=Path, required=True)
    q.add_argument('--labels', type=Path); q.add_argument('--calibration', type=Path); q.add_argument('--model', type=Path)
    q.add_argument('--output', type=Path, required=True); q.add_argument('--ridge', type=float, default=.01)
    from arcaea.model.independent import parser as independent_parser
    independent_parser(commands)
    from arcaea.model.independent_refine import parser as refinement_parser
    refinement_parser(commands)
    return p


def main():
    p = parser(); args = p.parse_args()
    if args.config: os.environ["ANALYZER_CONFIG"]=str(args.config.resolve())
    try:
        if getattr(args,'beam_width',None) is not None and args.beam_width not in range(1,65): p.error('--beam-width must be between 1 and 64.')
        if getattr(args,'timeout',1) < 0 or getattr(args,'limit',0) < 0: p.error('Timeout and limit must be nonnegative; zero timeout waits for completion.')
        if args.command is None:
            if getattr(args,'all',False) or getattr(args,'resume',None):
                from arcaea.app.solve_all import run_cli as solve_all_run
                return solve_all_run(args)
            p.error('A subcommand or --all is required.')
        if args.command=='rules': return rules(args)
        if args.command=='a-study':
            from arcaea.model.independent import main as independent_main
            return independent_main(args)
        if args.command=='a-refine':
            from arcaea.model.independent_refine import main as refinement_main
            return refinement_main(args)
        if args.command=='run': return run(args)
        if args.command=='clear': return clear_runs(ROOT/'runs')
        if args.command in ('judgment','execution','demands'):
            if args.command=='execution' and args.action=='coordination-trace':
                from arcaea.model.coordination_trace import main as coordination_trace
                return coordination_trace(args)
            if args.command=='execution' and args.action=='sensitivity':
                from arcaea.execution.sensitivity import main as sensitivity
                return sensitivity(args)
            if args.command=='execution' and args.action=='export':
                from arcaea.execution.export import main as export
                return export(args)
            if args.command=='execution' and args.action=='audit':
                from arcaea.execution.audit import main as audit
                return audit(args)
            if args.command=='execution' and args.action=='reference':
                from arcaea.execution.reference import main as reference
                return reference(args)
            if args.command=='judgment': value = native('judgment', args.file, timeout=args.timeout)
            elif args.command=='execution' and args.action=='hand-standard':
                import tempfile
                from arcaea.execution.hand_standard import evaluate_aff, load_standard
                with tempfile.TemporaryDirectory(prefix='arcaea-hand-standard-') as folder:
                    value=evaluate_aff(args.file,plan=load(args.plan) if args.plan else None,
                                       standard=load_standard(args.standard_profile),beam_width=args.beam_width,
                                       timeout=args.timeout,work=Path(folder))
            elif args.command=='execution' and args.action=='explain':
                from arcaea.execution.explain import explain
                source=native('judgment',args.file,timeout=args.timeout)
                plan=native('check',args.file,plan=load(args.plan),timeout=args.timeout)
                value=explain(source,plan,plan['report'],rule_definitions()['techniques.json'])
            elif args.command=='execution':
                if args.action=='solve' and (getattr(args,'all',False) or getattr(args,'resume',None)):
                    if args.file: p.error('--file cannot be combined with --all or --resume.')
                    from arcaea.app.solve_all import run_cli as solve_all_run
                    return solve_all_run(args)
                if args.action=='solve' and not args.file:
                    p.error('the following arguments are required: --file (or pass --all)')
                prepared_plan=load(args.plan) if args.plan else None
                if prepared_plan is not None:prepared_plan["workScale"]=args.work_scale
                if args.action=='invoke':prepared_plan['techniqueInvocations']=load(args.invocations)
                if args.action=='refine':prepared_plan['refinementOptions']=dict(strength=args.strength)
                if args.action=='macro-replace':
                    # The worker reconstructs its ledger and authorization from
                    # physical contacts. Old audit snapshots can exceed its input bound.
                    prepared_plan={key:prepared_plan[key] for key in (
                        'format','timeOriginMs','contacts','supplement','techniqueInvocations','workScale','redClearCheckpoint',
                    ) if key in prepared_plan}
                if args.action=='boundary-state':prepared_plan['boundaryTimeMs']=args.time_ms
                solve_settings=None
                if args.action=='solve':
                    solve_settings=dict(beamWidth=args.beam_width,workScale=args.work_scale,
                                        diagnosticTimings=args.diagnostic_timings,
                                        preservePassingRoutes=not args.no_preserve_passing_routes)
                    if args.compare_two_index:solve_settings['compareTwoIndex']=True
                    if args.supplement:solve_settings['supplement']=load(args.supplement)
                value = native(args.action if args.action in ('identify','invoke','check','repair','complete','roles','handoffs','entries','legalize','optimize','recover-inputs','route-windows','boundary-state','refine','macro-replace','alternatives') else 'solve', args.file,
                               plan=prepared_plan,
                               settings=solve_settings, timeout=args.timeout)
            else:
                plan = load(args.plan) if args.plan else native('solve', args.file, settings=dict(beamWidth=args.beam_width), timeout=args.timeout)
                if plan['report']['status']!='valid': return result_output(plan,args)
                value = native('demands',args.file,plan=plan,timeout=args.timeout)
            return result_output(value,args)
        if args.command=='build':
            guard_resources()
            subprocess.run(['cmake','-S',str(ROOT),'-B',str(args.directory),'-DCMAKE_BUILD_TYPE=Release',
                            '-DCMAKE_CXX_COMPILER='+str(args.compiler)],check=True)
            targets = ['--target', *args.target] if args.target else []
            return subprocess.run(['cmake','--build',str(args.directory),'-j'+str(args.jobs),*targets]).returncode
        if args.command=='serve':
            selected=ROOT/'models'/load(ROOT/'models/active.json')['modelVersion']
            if load(selected/'model.json').get('format')=='independent-a-model/1':
                from arcaea.app.independent_frontend import serve
                return serve(args.port)
            config = configuration()['deployment']; binary = ROOT/config['engine']
            if not binary.is_file(): raise ValueError('The preserved deployment binary is missing.')
            os.execv(str(binary), [str(binary),'serve','--root',str(ROOT/config['source']),'--state',str(ROOT/config['state']),'--port',str(args.port)])
        if args.command=='pages':
            from arcaea.app.pages import build, export_data
            if args.export_data: export_data()
            return build(require_data=True)
        if args.command=='share':
            from arcaea.app.sharing import serve as share
            return share(args.port, args.upstream, args.minutes)
        if args.command=='test':
            from arcaea.app.testing import main as tests
            return tests(args)
        if args.command=='model':
            from arcaea.model.commands import main as model
            return model(args)
        raise ValueError('Unknown command.')
    except (ValueError, RuntimeError, OSError, subprocess.CalledProcessError) as error:
        print(f'Analyzer error: {error}', file=sys.stderr); return 2
    except KeyboardInterrupt:
        if args.command == 'clear':
            print('\nCleanup interrupted. Some selected files may already have been deleted.', file=sys.stderr)
            return 130
        print('Analyzer interrupted; the owned active worker was stopped.', file=sys.stderr); return 130


if __name__=='__main__':
    sys.exit(main())
