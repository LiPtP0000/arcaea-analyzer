"""Chart-parallel corpus runner with indexed history and independent replay."""
import argparse, gzip, json, os, signal, subprocess, sys, tempfile, threading, time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src'))
from arcaea.execution.seed_index import load_index, read_plan

ENGINE = ROOT / 'build/current/analyzer-engine'
CORPUS_PATH = ROOT / 'data/corpus.json'
MAX_FALLBACK_REPAIR_SEEDS = 5


def slug_of(cid: str) -> str:
    return cid.replace(':', '--')


def run_engine(args, timeout_s: float):
    t0 = time.monotonic()
    p = subprocess.Popen(
        [str(ENGINE), *args],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        cwd=ROOT,
        start_new_session=True,
    )
    try:
        out, err = p.communicate(timeout=timeout_s)
        return p.returncode, out, err, round(time.monotonic() - t0, 3)
    except BaseException:
        try:
            os.killpg(p.pid, signal.SIGTERM)
            p.communicate(timeout=2)
        except Exception:
            try:
                os.killpg(p.pid, signal.SIGKILL)
                p.communicate(timeout=2)
            except Exception:
                pass
        if isinstance(sys.exc_info()[1], subprocess.TimeoutExpired):
            return -9, b'', b'timeout', round(time.monotonic() - t0, 3)
        raise


def call_with_plan(cmd: str, aff: str, contacts, extra_args=(), timeout_s: float = 42.0):
    payload = json.dumps({'format': 'execution-plan/2', 'contacts': contacts}, separators=(',', ':')).encode()
    fd = None
    tmp_path = None
    try:
        if hasattr(os, 'memfd_create'):
            fd = os.memfd_create('plan-in')
            os.write(fd, payload)
            plan_arg = f'/proc/self/fd/{fd}'
            pass_fds = (fd,)
        else:
            shm_dir = '/dev/shm' if os.path.isdir('/dev/shm') else None
            tf = tempfile.NamedTemporaryFile(dir=shm_dir, prefix='plan-in-', suffix='.json', delete=False)
            try:
                tf.write(payload)
            finally:
                tf.close()
            tmp_path = tf.name
            plan_arg = tmp_path
            pass_fds = ()
        t0 = time.monotonic()
        p = subprocess.Popen(
            [str(ENGINE), cmd, aff, plan_arg, *extra_args],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            pass_fds=pass_fds,
            cwd=ROOT,
            start_new_session=True,
        )
        try:
            out, err = p.communicate(timeout=timeout_s)
            return p.returncode, out, err, round(time.monotonic() - t0, 3)
        except BaseException:
            try:
                os.killpg(p.pid, signal.SIGTERM)
                p.communicate(timeout=2)
            except Exception:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.communicate(timeout=2)
                except Exception:
                    pass
            if isinstance(sys.exc_info()[1], subprocess.TimeoutExpired):
                return -9, b'', b'timeout', round(time.monotonic() - t0, 3)
            raise
    finally:
        if fd is not None:
            os.close(fd)
        if tmp_path is not None:
            try:
                os.unlink(tmp_path)
            except OSError:
                pass


def is_clean(plan: dict) -> bool:
    rep = plan.get('report') or {}
    ambs = (rep.get('timelineAudit') or {}).get('ambiguities') or []
    fp = plan.get('fingerPolicy') or {}
    return (
        rep.get('status') == 'valid'
        and len(rep.get('issues') or []) == 0
        and len(ambs) == 0
        and fp.get('accepted') is True
        and fp.get('fingerScopeSupported') is True
    )


def score_tuple(plan: dict):
    rep = plan.get('report') or {}
    ambs = (rep.get('timelineAudit') or {}).get('ambiguities') or []
    fp = plan.get('fingerPolicy') or {}
    return (
        0 if is_clean(plan) else 1,
        0 if fp.get('accepted') is True else 1,
        0 if fp.get('fingerScopeSupported') is True else 1,
        len(rep.get('issues') or []) + len(ambs),
        len(rep.get('issues') or []),
    )


def load_b728_index():
    """Keep the runner entry point, now backed by the complete history index."""
    return load_index(ROOT)


def verify_check(aff: str, plan: dict):
    rc, out, err, _ = call_with_plan('check', aff, plan['contacts'], timeout_s=30.0)
    if rc != 0:
        return None, err.decode('utf8', 'replace')[-300:]
    checked = json.loads(out)
    for k in ('selection', 'twoIndexSearch', 'ergonomicCandidateAudit', 'replayRepairs'):
        if k in plan and k not in checked:
            checked[k] = plan[k]
    return checked, ''


def ergonomic_refresh(aff: str, clean_plan: dict) -> dict:
    has_ergo = any(c.get('basis') == 'ergonomic' for c in (clean_plan.get('fingerPolicy') or {}).get('certificates', []))
    if not has_ergo:
        return clean_plan
    rc, out, _, _ = call_with_plan('repair', aff, clean_plan['contacts'], ('--timeout', '6'), timeout_s=20.0)
    if rc != 0:
        return clean_plan
    try:
        rep = json.loads(out)
        chk, _ = verify_check(aff, rep)
        if chk is not None and is_clean(chk):
            return chk
    except Exception:
        pass
    return clean_plan


def process_chart(item: dict, out_dir: Path, b728_idx: dict, force: bool = False):
    cid = item['id']
    aff = item['path']
    slug = slug_of(cid)
    plan_out = out_dir / 'plans' / f'{slug}.json.gz'
    judg_out = out_dir / 'judgment' / f'{slug}.json.gz'

    existing = None
    if plan_out.exists():
        try:
            existing = read_plan(plan_out)
        except Exception:
            pass

    t0 = time.monotonic()
    rc_j, out_j, err_j, _ = run_engine(['judgment', aff], timeout_s=30.0)
    if rc_j != 0:
        return {'id': cid, 'valid': False, 'via': 'judgment-error', 'error': err_j.decode('utf8', 'replace')[-300:], 'seconds': round(time.monotonic() - t0, 3)}
    judg_out.write_bytes(gzip.compress(out_j, compresslevel=1))

    best_plan = None
    best_via = 'none'

    def consider(cand: dict, via: str):
        nonlocal best_plan, best_via
        checked, _ = verify_check(aff, cand)
        if checked is None:
            return False
        if best_plan is None or score_tuple(checked) < score_tuple(best_plan):
            best_plan = checked
            best_via = via
        return is_clean(checked)

    # Preserve the independently checked incumbent even when still unresolved.
    if existing is not None and existing.get('contacts'):
        if consider(existing, 'cached-verified') and not force:
            return save_and_row(cid, best_plan, best_via, plan_out, t0)

    # Check all indexed historical witnesses before spending time on new search.
    # Old reports only order this list: every actual contact set is replayed.
    fallback_paths = b728_idx.get(cid, [])
    if isinstance(fallback_paths, Path):  # Existing callers may supply one seed.
        fallback_paths = [('goal-b-728', fallback_paths)]
    checked_seeds = [(score_tuple(best_plan), 'incumbent', plan_out)] if best_plan is not None else []
    seen = {plan_out.resolve()}
    for label, sp in fallback_paths:
        sp = Path(sp)
        if sp.resolve() in seen:
            continue
        seen.add(sp.resolve())
        try:
            seed = read_plan(sp)
            if not seed.get('contacts'):
                continue
            checked, _ = verify_check(aff, seed)
            if checked is None:
                continue
            if best_plan is None or score_tuple(checked) < score_tuple(best_plan):
                best_plan, best_via = checked, f'fallback_check:{label}'
            if is_clean(checked) and not force:
                return save_and_row(cid, best_plan, best_via, plan_out, t0)
            checked_seeds.append((score_tuple(checked), label, sp))
        except (OSError, ValueError, KeyError, TypeError):
            continue

    # Fresh search remains available if no historical witness clears (or forced).
    rc_s, out_s, _, _ = run_engine(['solve', aff], timeout_s=50.0)
    if rc_s == 0:
        try:
            sol = json.loads(out_s)
            if consider(sol, 'fresh_solve'):
                return save_and_row(cid, best_plan, best_via, plan_out, t0)
            cur = sol
            stalls = 0
            for step in range(3):
                rc_r, out_r, _, _ = call_with_plan('repair', aff, cur['contacts'], ('--timeout', '24'), timeout_s=45.0)
                if rc_r != 0:
                    break
                rep_plan = json.loads(out_r)
                if consider(rep_plan, f'fresh_solve_repair_{step+1}'):
                    return save_and_row(cid, best_plan, best_via, plan_out, t0)
                if score_tuple(rep_plan) < score_tuple(cur):
                    cur = rep_plan
                    stalls = 0
                else:
                    stalls += 1
                    if stalls >= 1:
                        break
        except Exception:
            pass

    # Expanding the index must not multiply expensive repair calls without bound.
    # All seeds were checked; repair the five best actual reports at most.
    for _, label, sp in sorted(checked_seeds)[:MAX_FALLBACK_REPAIR_SEEDS]:
        try:
            seed = read_plan(sp)
            if not seed.get('contacts'):
                continue
            if consider(seed, f'fallback_check:{label}'):
                best_plan = ergonomic_refresh(aff, best_plan)
                return save_and_row(cid, best_plan, best_via, plan_out, t0)
            cur = seed
            for step in range(2):
                rc_r, out_r, _, _ = call_with_plan('repair', aff, cur['contacts'], ('--timeout', '24'), timeout_s=45.0)
                if rc_r != 0:
                    break
                rep_plan = json.loads(out_r)
                if consider(rep_plan, f'fallback_repair_{step+1}:{label}'):
                    return save_and_row(cid, best_plan, best_via, plan_out, t0)
                if score_tuple(rep_plan) < score_tuple(cur):
                    cur = rep_plan
                else:
                    break
        except Exception:
            continue

    return save_and_row(cid, best_plan, best_via, plan_out, t0)


def save_and_row(cid: str, plan, via: str, plan_out: Path, t0: float):
    dt = round(time.monotonic() - t0, 3)
    if plan is None:
        return {'id': cid, 'valid': False, 'via': via, 'issues': 9999, 'ambiguities': 0, 'accepted': False, 'seconds': dt}
    temporary = plan_out.with_name(plan_out.name + f'.{os.getpid()}.{threading.get_ident()}.tmp')
    temporary.write_bytes(gzip.compress(json.dumps(plan, separators=(',', ':')).encode(), compresslevel=1))
    temporary.replace(plan_out)
    rep = plan['report']
    ambs = (rep.get('timelineAudit') or {}).get('ambiguities') or []
    fp = plan.get('fingerPolicy') or {}
    ergo_used = sum(1 for seg in fp.get('multiFingerSegments', []) if seg.get('basis') == 'ergonomic' and seg.get('usedInPlan'))
    rules = dict(Counter(i.get('rule') for i in rep.get('issues') or []))
    return {
        'id': cid, 'valid': is_clean(plan), 'via': via,
        'issues': len(rep.get('issues') or []), 'ambiguities': len(ambs),
        'accepted': fp.get('accepted'), 'scope': fp.get('fingerScopeSupported'),
        'peak': rep.get('physicalContactPeak'), 'ergoUsed': ergo_used,
        'rules': rules, 'seconds': dt,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--shard', type=int, required=True)
    ap.add_argument('--num-shards', type=int, default=3)
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--force', action='store_true')
    args = ap.parse_args()

    corpus = json.loads(CORPUS_PATH.read_text())
    items = [item for idx, item in enumerate(corpus) if idx % args.num_shards == args.shard]
    out_dir = args.out.resolve()
    (out_dir / 'plans').mkdir(parents=True, exist_ok=True)
    (out_dir / 'judgment').mkdir(parents=True, exist_ok=True)

    b728_idx = load_b728_index()
    t_all = time.monotonic()
    rows = []
    lock = threading.Lock()
    prog = (out_dir / 'progress.jsonl').open('w')
    done_cnt = 0

    with ThreadPoolExecutor(max_workers=max(1, min(args.workers, 4))) as pool:
        futs = {pool.submit(process_chart, item, out_dir, b728_idx, args.force): item for item in items}
        for fut in as_completed(futs):
            row = fut.result()
            with lock:
                rows.append(row)
                done_cnt += 1
                prog.write(json.dumps(row) + '\n')
                prog.flush()
                if done_cnt % 15 == 0 or not row['valid'] or done_cnt == len(items):
                    n_ok = sum(1 for r in rows if r['valid'])
                    print(f"[shard {args.shard}] {done_cnt}/{len(items)} valid={n_ok}/{done_cnt} last={row['id']} ok={row['valid']} peak={row.get('peak')} via={row['via']} ({row['seconds']}s) elapsed={time.monotonic()-t_all:.1f}s", flush=True)
    prog.close()

    rows.sort(key=lambda r: r['id'])
    valid_cnt = sum(1 for r in rows if r['valid'])
    via_cnt = dict(Counter(r['via'] for r in rows))
    unresolved = [r for r in rows if not r['valid']]
    summary = {
        'shard': args.shard, 'numShards': args.num_shards, 'workers': args.workers,
        'total': len(rows), 'valid': valid_cnt, 'unresolved': len(unresolved),
        'viaCounts': via_cnt,
        'ergoAdoptedCharts': sum(1 for r in rows if r.get('ergoUsed', 0) > 0),
        'elapsedSeconds': round(time.monotonic() - t_all, 2),
        'unresolvedRows': unresolved,
        'rows': rows,
    }
    (out_dir / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(f"SHARD {args.shard} DONE: {valid_cnt}/{len(rows)} valid, unresolved={len(unresolved)}, elapsed={summary['elapsedSeconds']}s", flush=True)


if __name__ == '__main__':
    main()
