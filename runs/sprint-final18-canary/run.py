"""Run the 36-chart comparison with the baseline's worker reservation wrapper."""
import argparse
import fcntl
import json
import os
import resource
import shutil
import sys
import time
from contextlib import contextmanager
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BASE = ROOT / 'runs/acceptance-728-latest-20261208'
TARGETS = """viciousheroism:beyond yourbestnightmare:beyond deinosphainein:future aethercrest:eternal axiumcrisis:beyond designant:beyond lamia:future nhelv:beyond altergate:future stasis:future cataclysmcry:inscribed singularity:beyond testify:beyond arcanaeden:beyond cocorocosmetic:future qualia:beyond tempestissimo:beyond deinosphainein:inscribed""".split()
CONTROLS = """pragmatism:beyond wereallgonnadie:eternal rivenpilgrim:inscribed worldvanquisher:future undyingmacula:eternal freemyself:future grandspell:future heavensdoor:beyond aethercrest:future arcanaeden:future heavenlycaress:beyond eternitybreak:future dualdependency:future dullblade:future dontfightmusic:future iconoclast:future freefall:beyond feelssoright:future""".split()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=['before', 'after'])
    parser.add_argument('--jobs', default=4, type=int, choices=range(1, 13))
    parser.add_argument('--label', help='New result directory name for another revision')
    parser.add_argument('--chart', action='append', choices=TARGETS + CONTROLS, help='Diagnostic subset')
    parser.add_argument('--target-order', action='store_true', help='Dispatch the target group in the listed order first')
    parser.add_argument('--resume', action='store_true', help='Continue the saved engine and manifest')
    parser.add_argument('--cpu-offset', type=int, default=0, help='First slot in the protocol CPU list')
    args = parser.parse_args()
    label = args.label or args.phase
    if Path(label).name != label or label in ('.', '..'):
        parser.error('label must be one directory name')
    if args.chart and not args.label:
        parser.error('diagnostic subsets require a separate label')
    protocol = json.loads((BASE / 'protocol.json').read_text())
    by_id = {item['id']: item for item in protocol['inputs']}
    charts = [by_id[key] for key in (args.chart or TARGETS + CONTROLS)]
    out = HERE / label
    if (out / 'manifest.json').exists() and not args.resume:
        parser.error('use a new label, or --resume to continue the saved run')
    out.mkdir(exist_ok=True)
    config = protocol['configuration'].copy()
    if args.phase == 'after':
        snapshot = out / 'analyzer-engine'
        if not args.resume:
            shutil.copy2(ROOT / 'build/current/analyzer-engine', snapshot)
        config['engine'] = str(snapshot)
    assert config['baselineSolveSettings']['preservePassingRoutes'] is True
    manifest = out / 'manifest.json'
    if args.resume and json.loads(manifest.read_text()) != charts:
        parser.error('saved chart selection differs')
    manifest.write_text(json.dumps(charts))
    rules = {p.name: json.loads(p.read_text()) for p in Path(config['rules']).glob('*.json')}
    if rules != protocol['rules']:
        parser.error('archive rules differ from baseline protocol')
    resource.setrlimit(resource.RLIMIT_FSIZE, (256 * 1024**2, 256 * 1024**2))
    config_path = out / 'engine-config.json'
    config_path.write_text(json.dumps(config))
    os.environ['ANALYZER_CONFIG'] = str(config_path)
    for key in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS']:
        os.environ[key] = '1'
    slots = protocol['cpuAffinity']
    if not 0 <= args.cpu_offset < len(slots) or args.jobs > len(slots):
        parser.error('requested CPUs are outside the baseline affinity')
    cpus = (slots[args.cpu_offset:] + slots[:args.cpu_offset])[:args.jobs]
    os.sched_setaffinity(0, cpus)
    sys.path.insert(0, str(ROOT / 'src'))
    from arcaea.common.runtime import atomic_json, guard_resources
    from arcaea.execution import corpus_runner

    # Match the baseline reservation format so overlapping development runs
    # share one lock and account for every active chart across both binaries.
    registry = HERE / 'before'
    registry.mkdir(exist_ok=True)
    reserved = registry / 'memory-reservations.json'
    estimates = json.loads((BASE / 'worker-memory-estimates.json').read_text())
    memory = guard_resources()
    ceiling = min(10240, (memory['availableBytes'] - memory['reserveBytes']) // 1024**2)
    if ceiling <= 0:
        raise RuntimeError('No worker memory budget')

    @contextmanager
    def reserve(chart):
        pid = str(os.getpid())
        need = min(ceiling, estimates[chart])
        with (registry / 'memory.lock').open('a') as lock:
            def active():
                saved = json.loads(reserved.read_text()) if reserved.exists() else {}
                return {key: row for key, row in saved.items() if Path('/proc', key).exists()}

            while True:
                fcntl.flock(lock, fcntl.LOCK_EX)
                try:
                    guard_resources()
                    rows = active()
                    if sum(row['mib'] for row in rows.values()) + need <= ceiling:
                        rows[pid] = dict(chart=chart, mib=need)
                        atomic_json(reserved, rows)
                        break
                finally:
                    fcntl.flock(lock, fcntl.LOCK_UN)
                time.sleep(.25)
            try:
                yield
            finally:
                fcntl.flock(lock, fcntl.LOCK_EX)
                rows = active()
                rows.pop(pid, None)
                atomic_json(reserved, rows)
                fcntl.flock(lock, fcntl.LOCK_UN)

    dispatch = corpus_runner.run_charts
    baseline_rows = [json.loads(line) for line in (BASE / 'records.jsonl').read_text().splitlines()]
    measured = {row['id']: row['seconds'] for row in baseline_rows}

    def run_in_order(items, out, **options):
        if args.target_order:
            positions = {key: i for i, key in enumerate(TARGETS + CONTROLS)}
            ordered = sorted(items, key=lambda item: positions[item['id']])
        else:
            ordered = sorted(items, key=lambda item: -measured[item['id']])
        yield from dispatch(ordered, out, **options)

    native = corpus_runner.native
    process = corpus_runner.process_chart

    def solve(command, *params, settings=None, **kwargs):
        if command == 'solve':
            settings = dict(settings or {}, **config['baselineSolveSettings'])
        return native(command, *params, settings=settings, **kwargs)

    def run_chart(item, dest, **kwargs):
        with reserve(item['id']):
            return process(item, dest, **kwargs)

    corpus_runner.run_charts = run_in_order
    corpus_runner.native = solve
    corpus_runner.process_chart = run_chart
    sys.argv = [str(__file__), '--out', str(out), '--manifest', str(out / 'manifest.json'),
                '--jobs', str(args.jobs), '--threads-per-job', str(protocol['threadsPerJob']),
                '--beam-width', str(protocol['beamWidth']), '--work-scale', str(protocol['workScale']),
                '--congestion' if protocol['congestion'] else '--no-congestion']
    corpus_runner.main()


if __name__ == '__main__':
    main()
