"""全库并发排指求解器（支持正常谱/异象谱自动展开与中文部件级实时仪表盘）。"""
from __future__ import annotations

from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import re
import resource
import shutil
import signal
import sys
import time
import unicodedata

from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.app.pipeline import configuration, native as _pipeline_native, rule_definitions
from arcaea.execution import corpus_runner
from arcaea.execution.corpus_reporting import aggregate_records, chart_record, write_records

DESIGNANT_ARC_RE = re.compile(r"\barc\([^;\n]*,\s*designant\s*\)")
DESIGNANT_HEADER_RE = re.compile(r"^DesignantMode:.*\r?\n", flags=re.M)
DEFAULT_SUPPLEMENTS_DIR = ROOT / "config" / "execution-supplements"
DIFFICULTY_ABBR = {
    "pst": "past",
    "prs": "present",
    "ftr": "future",
    "byd": "beyond",
    "etr": "eternal",
    "ins": "inscribed",
}


def discover_default_supplements(items: list[dict], directory: Path = DEFAULT_SUPPLEMENTS_DIR) -> list[tuple[str, Path]]:
    if not directory.is_dir():
        return []
    present = {item["id"] for item in items}
    bindings: list[tuple[str, Path]] = []
    for path in sorted(directory.glob("*.json")):
        if "-" not in path.stem:
            continue
        song, abbr = path.stem.rsplit("-", 1)
        difficulty = DIFFICULTY_ABBR.get(abbr.lower())
        if not difficulty:
            continue
        chart_id = f"{song}:{difficulty}"
        if chart_id in present:
            bindings.append((chart_id, path.resolve()))
    return bindings


def apply_supplements(
    items: list[dict],
    *,
    use_defaults: bool = True,
    explicit_bindings: list[tuple[str, Path]] | None = None,
) -> tuple[list[dict], dict[str, str]]:
    merged: dict[str, Path] = {}
    if use_defaults:
        for chart_id, path in discover_default_supplements(items):
            merged[chart_id] = path
    for chart_id, path in (explicit_bindings or []):
        merged[chart_id] = Path(path).resolve()
    if not merged:
        return items, {}
    base_items = [
        {k: v for k, v in item.items() if k != "supplement"} if item["id"] in merged else item
        for item in items
    ]
    attached = corpus_runner.attach_supplements(base_items, sorted(merged.items()))
    summary = {
        cid: str(path.relative_to(ROOT) if path.is_relative_to(ROOT) else path)
        for cid, path in sorted(merged.items())
    }
    return attached, summary

PROFILE_LABELS = {
    "mapped-release": "蛇简化",
    "source-end": "蛇保持",
    "incumbent-causal-repair": "修复 I",
    "local-portfolio": "多策略重搜I",
    "portfolio-causal-repair": "修复II",
    "alternate-release-portfolio": "多策略重搜II",
    "alternate-causal-repair": "修复III",
    "local-residual-repair": "残留缺陷修复",
    "local-residual-polish": "残留运动精修",
}


def _display_width(text: str) -> int:
    width = 0
    for ch in text:
        width += 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
    return width


def _pad(text: str, width: int) -> str:
    cur = _display_width(text)
    if cur <= width:
        return text + " " * (width - cur)
    out = []
    acc = 0
    limit = max(1, width - 1)
    for ch in text:
        w = 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
        if acc + w > limit:
            break
        out.append(ch)
        acc += w
    return "".join(out) + "…" + " " * max(0, width - acc - 1)


def _truncate(text: str, width: int) -> str:
    if _display_width(text) <= width:
        return text
    out = []
    acc = 0
    limit = max(1, width - 1)
    for ch in text:
        w = 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
        if acc + w > limit:
            break
        out.append(ch)
        acc += w
    return "".join(out) + "…"


def _duration(seconds: float) -> str:
    total = max(0, int(seconds))
    hours, rem = divmod(total, 3600)
    minutes, secs = divmod(rem, 60)
    if hours:
        return f"{hours:02d}:{minutes:02d}:{secs:02d}"
    return f"{minutes:02d}:{secs:02d}"


def _read_json(path: Path) -> dict:
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def _proc_info(pid: int | None, uptime: float, hz: int, page_size: int):
    if not pid:
        return None
    try:
        raw = Path(f"/proc/{pid}/stat").read_text()
        fields = raw.rsplit(") ", 1)[1].split()
        if fields[0] == "Z":
            return None
        ppid = int(fields[1])
        elapsed = max(0.0, uptime - int(fields[19]) / hz)
        rss_mib = int(fields[21]) * page_size // 1048576
        return ppid, elapsed, rss_mib
    except (OSError, ValueError, IndexError):
        return None


def _mem_available_gib() -> float:
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith("MemAvailable:"):
                return int(line.split()[1]) / (1024.0 * 1024.0)
    except (OSError, ValueError):
        pass
    return 0.0


def _select_cpus(max_cores: int | None) -> list[int]:
    available = sorted(os.sched_getaffinity(0))
    if not available:
        raise ValueError("当前进程没有可用的 CPU 亲和核。")
    if max_cores is None:
        try:
            budget = guard_resources()
            headroom_gib = max(0.0, (budget["availableBytes"] - budget["reserveBytes"]) / (1024**3))
            auto_cores = max(1, min(len(available), 12, int(headroom_gib / 0.85) or 1))
        except RuntimeError:
            auto_cores = 1
        target = auto_cores
    else:
        if max_cores < 1 or max_cores > len(available):
            raise ValueError(f"--max_cores 必须在 1 到 {len(available)} 之间（当前收到 {max_cores}）。")
        target = max_cores
    # Prefer spaced CPU IDs (even slots first) to reduce SMT sibling contention.
    if target * 2 <= len(available):
        even = [c for i, c in enumerate(available) if i % 2 == 0]
        if len(even) >= target:
            return even[:target]
    return available[:target]


def _has_designant_arcs(aff_path: Path) -> bool:
    try:
        text = aff_path.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return False
    return bool(DESIGNANT_ARC_RE.search(text))


def _materialize_mode_aff(source_path: Path, target_path: Path, mode: str) -> str:
    raw = source_path.read_text(encoding="utf-8")
    cleaned = DESIGNANT_HEADER_RE.sub("", raw)
    body = f"DesignantMode:{mode}\n{cleaned}"
    target_path.parent.mkdir(parents=True, exist_ok=True)
    if not target_path.exists() or target_path.read_text(encoding="utf-8") != body:
        tmp = target_path.with_name(target_path.name + f".{os.getpid()}.tmp")
        tmp.write_text(body, encoding="utf-8")
        tmp.replace(target_path)
    return str(target_path.resolve())


def build_corpus_items(manifest_path: Path, out: Path, *, include_anomaly: bool = True,
                       chart_ids: list[str] | None = None, limit: int = 0) -> tuple[list[dict], dict]:
    raw = json.loads(manifest_path.read_text())
    base_rows = raw["charts"] if isinstance(raw, dict) else raw
    items: list[dict] = []
    normal_count = 0
    anomaly_pairs = 0
    inputs_dir = out / "inputs"

    for row in base_rows:
        cid = row["id"]
        src = Path(row["path"])
        if include_anomaly and _has_designant_arcs(src):
            anomaly_pairs += 1
            slug = cid.replace(":", "--")
            normal_aff = _materialize_mode_aff(src, inputs_dir / f"{slug}--normal.aff", "normal")
            anomaly_aff = _materialize_mode_aff(src, inputs_dir / f"{slug}--anomaly.aff", "anomaly")
            items.append(dict(
                id=cid,
                song_id=row.get("song_id", cid.split(":")[0]),
                path=normal_aff,
                sourcePath=str(src),
                designantMode="normal",
            ))
            items.append(dict(
                id=f"{cid}__anomaly",
                song_id=row.get("song_id", cid.split(":")[0]),
                path=anomaly_aff,
                sourcePath=str(src),
                designantMode="anomaly",
            ))
        else:
            normal_count += 1
            items.append(dict(
                id=cid,
                song_id=row.get("song_id", cid.split(":")[0]),
                path=str(src),
                designantMode="authored",
            ))

    if chart_ids:
        wanted = set(chart_ids)
        known = {item["id"] for item in items}
        unknown = wanted - known
        if unknown:
            raise ValueError("未知谱面 ID: " + ", ".join(sorted(unknown)))
        order = {cid: idx for idx, cid in enumerate(chart_ids)}
        items = sorted([item for item in items if item["id"] in wanted], key=lambda x: order[x["id"]])
    else:
        items = _sort_heaviest_first(items)

    if limit > 0:
        items = items[:limit]

    stats = dict(
        baseCharts=len(base_rows),
        ordinaryCharts=normal_count,
        anomalyPairs=anomaly_pairs,
        expandedTotal=normal_count + anomaly_pairs * 2,
        selectedTotal=len(items),
    )
    return items, stats


def _load_historical_hints() -> tuple[dict[str, float], dict[str, int]]:
    durations: dict[str, float] = {}
    memory_mib: dict[str, int] = {}
    base_dir = ROOT / "runs/acceptance-728-latest-20261208"
    records = base_dir / "records.jsonl"
    if records.exists():
        for line in records.read_text().splitlines():
            try:
                row = json.loads(line)
                if isinstance(row.get("id"), str) and isinstance(row.get("seconds"), (int, float)):
                    durations[row["id"]] = float(row["seconds"])
            except ValueError:
                continue
    estimates = base_dir / "worker-memory-estimates.json"
    if estimates.exists():
        try:
            loaded = json.loads(estimates.read_text())
            for k, v in loaded.items():
                if isinstance(v, (int, float)):
                    memory_mib[k] = int(v)
        except ValueError:
            pass
    # Use measured whole-process peaks from the newest finished whole-corpus
    # run. Older estimates can miss multi-GiB allocation during repair.
    runs = ROOT / "runs"
    candidates = sorted((*runs.glob("*/records.jsonl"), *runs.glob("*/*/records.jsonl")),
                        key=lambda path: path.stat().st_mtime_ns, reverse=True)
    for historical in candidates:
        summary = _read_json(historical.with_name("summary.json"))
        stats = summary.get("corpusStats") or {}
        expected = stats.get("expandedTotal")
        if not expected or summary.get("visited") != expected or summary.get("pending") != 0:
            continue
        latest_durations, latest_memory = {}, {}
        with historical.open() as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                chart_id = row.get("id")
                if not isinstance(chart_id, str):
                    continue
                elapsed = row.get("seconds")
                if isinstance(elapsed, (int, float)) and elapsed >= 0:
                    latest_durations[chart_id] = float(elapsed)
                worker, native = row.get("workerPeakRssKiB"), row.get("nativePeakRssKiB")
                if isinstance(worker, int) and isinstance(native, int) and worker > 0 and native > 0:
                    latest_memory[chart_id] = (worker + native + 1023) // 1024
        durations.update(latest_durations)
        memory_mib.update(latest_memory)
        break
    return durations, memory_mib


def _sort_heaviest_first(items: list[dict]) -> list[dict]:
    durations, _ = _load_historical_hints()

    def weight(item: dict):
        base_id = item["id"].removesuffix("__anomaly")
        elapsed = durations.get(item["id"], durations.get(base_id))
        if elapsed is not None:
            return (-elapsed, item["id"])
        try:
            size = Path(item["path"]).stat().st_size
        except OSError:
            size = 0
        return (-size / 10000.0, item["id"])

    return sorted(items, key=weight)


def _format_chart_label(item_id: str, mode_map: dict[str, str]) -> str:
    mode = mode_map.get(item_id, "authored")
    if mode == "normal":
        return f"{item_id} [正常]"
    if mode == "anomaly":
        base = item_id.removesuffix("__anomaly")
        return f"{base} [异象]"
    return item_id


def _rpad(text: str, width: int) -> str:
    cur = _display_width(text)
    if cur <= width:
        return " " * (width - cur) + text
    return _truncate(text, width)


def _wrap_display(text: str, width: int, max_lines: int = 2) -> list[str]:
    if not text:
        return [""]
    if _display_width(text) <= width:
        return [text]
    lines: list[str] = []
    buf: list[str] = []
    acc = 0
    for ch in text:
        w = 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
        if acc + w > width and buf:
            lines.append("".join(buf))
            if len(lines) >= max_lines - 1:
                rest_idx = sum(len(x) for x in lines)
                lines.append(_truncate(text[rest_idx:], width))
                return lines
            buf = [ch]
            acc = w
        else:
            buf.append(ch)
            acc += w
    if buf:
        lines.append("".join(buf))
    return lines or [""]


def _format_window_span(window_ms) -> str:
    if isinstance(window_ms, list) and len(window_ms) == 2:
        try:
            return f"{window_ms[0]/1000.0:.1f}..{window_ms[1]/1000.0:.1f}s"
        except (TypeError, ValueError):
            pass
    return "—"


def render_dashboard(out: Path, cpus: list[int], total: int, mode_map: dict[str, str],
                     corpus_stats: dict, started_mono: float, cmd_banner: str,
                     refresh_sec: float, completed_rows: list[dict],
                     recent_rows: list[dict]) -> str:
    now_str = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    elapsed_all = _duration(time.monotonic() - started_mono)
    if sys.stdout.isatty():
        term_cols = shutil.get_terminal_size((188, 40)).columns
    else:
        term_cols = int(os.environ.get("COLUMNS", "188") or "188")
        if term_cols < 160:
            term_cols = 188
    term_cols = max(124, min(240, term_cols))

    uptime = float(Path("/proc/uptime").read_text().split()[0])
    hz = os.sysconf("SC_CLK_TCK")
    page_size = os.sysconf("SC_PAGE_SIZE")
    runner = _read_json(out / "runner-process.json")
    runner_pid = runner.get("pid")

    active_by_cpu: dict[int, dict] = {}
    processes_dir = out / "processes"
    if processes_dir.exists():
        for worker_path in processes_dir.glob("*/worker.json"):
            folder = worker_path.parent
            worker = _read_json(worker_path)
            if not worker.get("active"):
                continue
            wpid = worker.get("pid")
            winfo = _proc_info(wpid, uptime, hz, page_size)
            if not winfo or (runner_pid and winfo[0] != runner_pid):
                continue
            try:
                aff = os.sched_getaffinity(wpid)
                if len(aff) != 1:
                    continue
                (cpu,) = aff
            except (OSError, ValueError):
                continue

            chart_id = folder.name.replace("--", ":")
            native_meta = _read_json(folder / "process.json")
            cinfo = _proc_info(native_meta.get("pid"), uptime, hz, page_size)
            live = _read_json(folder / "status.json")
            wait_meta = _read_json(folder / "wait.json")

            if cinfo and cinfo[0] == wpid:
                display_pid = native_meta["pid"]
                rss = cinfo[2]
                running_native = True
            else:
                display_pid = wpid
                rss = winfo[2]
                running_native = False

            active_by_cpu[cpu] = dict(
                chart_id=chart_id,
                pid=display_pid,
                elapsed=_duration(winfo[1]),
                rss=rss,
                running_native=running_native,
                live=live,
                wait=wait_meta,
                has_native=bool(native_meta) and (folder / "process.json").exists()
                and (folder / "process.json").stat().st_mtime_ns >= worker_path.stat().st_mtime_ns,
            )

    passed = sum(
        bool(r.get("softwareAccepted") and r.get("originalPassed") and r.get("mirrorPassed"))
        for r in completed_rows
    )
    failed_cnt = len(completed_rows) - passed
    pct = (100.0 * len(completed_rows) / total) if total else 100.0
    mem_gib = _mem_available_gib()

    lines = []
    lines.append(
        f"Every {refresh_sec:.1f}s: {cmd_banner}   |   {now_str}   |   已运行 {elapsed_all}   |   输出 {out.relative_to(ROOT) if out.is_relative_to(ROOT) else out}"
    )
    expand_note = (
        f"全库 {corpus_stats.get('ordinaryCharts', 0)}普通 + {corpus_stats.get('anomalyPairs', 0)}×2(正常/异象) = {corpus_stats.get('expandedTotal', total)}"
        if corpus_stats.get("anomalyPairs", 0) > 0
        else f"谱面数 {total}"
    )
    lines.append(
        f"进度 {len(completed_rows)}/{total} ({pct:5.1f}%)   PASS {passed}   FAIL/异常 {failed_cnt}   "
        f"活跃核 {len(active_by_cpu)}/{len(cpus)}   可用内存 {mem_gib:.1f} GiB   [{expand_note}]"
    )

    # Continuous unbroken box-drawing columns:
    # CPU │ PID │ 耗时 │ MiB │ 谱面 (模式) │ 路线 │ 当前阶段 │ 细粒度操作（部件级）
    w_cpu, w_pid, w_time, w_mem = 3, 6, 5, 4
    w_chart, w_route, w_stage = 26, 12, 22
    fixed = (w_cpu + w_pid + w_time + w_mem + w_chart + w_route + w_stage) + 7 * 3
    w_detail = max(56, term_cols - fixed)
    widths = [w_cpu, w_pid, w_time, w_mem, w_chart, w_route, w_stage, w_detail]

    def hline(junction: str) -> str:
        return junction.join(
            "─" * (w + (1 if idx in (0, len(widths) - 1) else 2))
            for idx, w in enumerate(widths)
        )

    def fmt_row(cells: list[str], right_align: set[int] = frozenset({0, 1, 2, 3})) -> str:
        formatted = []
        for idx, (text, width) in enumerate(zip(cells, widths)):
            cell = _rpad(text, width) if idx in right_align else _pad(text, width)
            formatted.append(cell)
        return " │ ".join(formatted)

    lines.append(hline("┬"))
    lines.append(fmt_row(["CPU", "PID", "耗时", "MiB", "谱面 (模式)", "路线", "当前阶段", "细粒度操作（部件级）"]))
    lines.append(hline("┼"))

    for cpu in cpus:
        entry = active_by_cpu.get(cpu)
        if not entry:
            lines.append(fmt_row([str(cpu), "—", "—", "—", "—", "—", "空闲", "等待派发下一张谱面"]))
            continue

        chart_label = _format_chart_label(entry["chart_id"], mode_map)
        live = entry["live"]
        if entry["running_native"] and live.get("format") == "live-solver-status/1":
            stage_main = live.get("stageLabel") or live.get("stage") or "原生求解"
            substage = live.get("substage") or ""
            stage_full = f"{stage_main}:{substage}" if substage and substage != stage_main else stage_main
            stage_lines = _wrap_display(stage_full, w_stage, max_lines=2)
            # Fill remaining stage-column sub-rows with strategy, candidate target, and replay counters
            extra_stage: list[str] = []
            strat = live.get("strategyLabel") or ""
            cand = live.get("candidate") or ""
            prof_raw = live.get("profile") or ""
            route_col = PROFILE_LABELS.get(prof_raw) or live.get("profileLabel") or "—"
            if strat:
                extra_stage.append(f"策略:{strat}")
            if cand and cand not in (route_col, substage, stage_main, live.get("profileLabel")):
                extra_stage.append(f"目标:{cand}")
            replays = live.get("replayChecks", 0)
            max_replays = live.get("maxReplayChecks", 0)
            if max_replays:
                extra_stage.append(f"回放:{replays}/{max_replays}")
            stage_col_rows = stage_lines + extra_stage
            while len(stage_col_rows) < 4:
                stage_col_rows.append("")

            action_text = live.get("action") or "正在推进搜索…"

            lines.append(fmt_row([
                str(cpu),
                str(entry["pid"]),
                entry["elapsed"],
                str(entry["rss"]),
                chart_label,
                route_col,
                stage_col_rows[0],
                action_text,
            ]))

            # Three detail sub-rows aligned to the continuous vertical grid:
            # 1) 正运行 xx/xx 乐句，<时间段>
            # 2) 总缺陷：<红区> / <黄区>
            # 3) 已提交 <提交内容>
            phrase = int(live.get("phrase", 0) or 0)
            total_phrases = int(live.get("totalPhrases", 0) or 0)
            win_span = _format_window_span(live.get("windowMs"))
            red_v = live.get("defects", -1)
            yel_v = live.get("yellowRegions", -1)
            red_s = str(red_v) if isinstance(red_v, int) and red_v >= 0 else "-"
            yel_s = str(yel_v) if isinstance(yel_v, int) and yel_v >= 0 else "-"
            recent = live.get("recentOps") or []
            if recent:
                last_op = str(recent[-1].get("op") or "").removeprefix("✓ ").strip() or "无"
            else:
                last_op = "无"

            sub_rows = [
                f"正运行 {phrase:02d}/{total_phrases:02d} 乐句，{win_span}",
                f"总缺陷：{red_s} / {yel_s}",
                f"已提交 {last_op}",
            ]
            for idx_sub, sub_text in enumerate(sub_rows):
                lines.append(fmt_row(["", "", "", "", "", "", stage_col_rows[idx_sub + 1], sub_text]))
        else:
            if entry["wait"].get("waitingMemory"):
                stage_col = "等待内存"
                detail_col = f"预计需 {entry['wait'].get('needMiB', '?')} MiB（受 WSL 内存上限保护）"
            elif entry["has_native"]:
                stage_col = "收尾:保存方案"
                detail_col = "原生求解已退出，正在校验遥测并压缩写入 plans/*.json.gz"
            else:
                stage_col = "准备:启动引擎"
                detail_col = "正在初始化单核隔离进程与 AFF 输入"
            lines.append(fmt_row([
                str(cpu),
                str(entry["pid"]),
                entry["elapsed"],
                str(entry["rss"]),
                chart_label,
                "—",
                stage_col,
                detail_col,
            ]))

    lines.append(hline("┴"))
    if recent_rows:
        lines.append("最近完成（最多 10 张，总耗时含全部候选尝试，阶段耗时取终选路线）:")
        for row in recent_rows[-10:]:
            times = row.get("stageSeconds") or {}
            stages = "  ".join(
                f"{name} {times[k]:.1f}s"
                for k, name in (
                    ("generation", "生成"),
                    ("legalityRepair", "合法性"),
                    ("motionOptimization", "运动优化"),
                    ("finalSignoff", "终审"),
                )
                if isinstance(times.get(k), (int, float))
            )
            ok = bool(row.get("originalPassed") and row.get("mirrorPassed") and row.get("softwareAccepted"))
            badge = "✓ PASS" if ok else "✗ FAIL"
            prof_raw = row.get("selectedProfile") or "mapped-release"
            prof_zh = PROFILE_LABELS.get(prof_raw, prof_raw)
            chart_label = _format_chart_label(row["id"], mode_map)
            err = f"  [{row['error']}]" if row.get("error") else ""
            lines.append(
                f"  {badge}  {_pad(chart_label, 28)}  总 {_duration(row.get('seconds', 0)):>6}  "
                f"[{_pad(prof_zh, 12)}]  {stages}{err}"
            )
    else:
        lines.append("最近完成: 尚无已完成谱面，等待首批谱面终审完成…")

    return "\n".join(lines) + "\n"


def run_cli(args) -> int:
    guard_resources()
    config = configuration()
    binary = ROOT / config["engine"]
    if not binary.is_file():
        raise ValueError(f"未找到原生求解器二进制 {binary}，请先执行: ./analyzer build")

    max_cores = getattr(args, "max_cores", None)
    cpus = _select_cpus(max_cores)
    jobs = len(cpus)
    os.sched_setaffinity(0, cpus)
    corpus_runner.clamp_threads(1)

    resume_dir = getattr(args, "resume", None)
    output_dir = getattr(args, "output", None)
    if resume_dir:
        out = Path(resume_dir).resolve()
        if not (out / "protocol.json").exists():
            raise ValueError(f"续跑目录缺少 protocol.json: {out}")
        existing_runner = _read_json(out / "runner-process.json")
        existing_pid = existing_runner.get("pid")
        if existing_runner.get("active") and existing_pid and existing_pid != os.getpid() and Path("/proc", str(existing_pid)).exists():
            raise ValueError(
                f"续跑目录 {out} 当前仍有运行中的主进程 (PID {existing_pid})，"
                "请等待其结束后再执行 --resume，避免并发覆盖进度文件。"
            )
    elif output_dir:
        out = Path(output_dir).resolve()
    else:
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        out = (ROOT / "runs" / f"solve-all-{stamp}").resolve()

    out.mkdir(parents=True, exist_ok=True)
    for name in ("plans", "processes", "inputs"):
        (out / name).mkdir(exist_ok=True)

    include_anomaly = not getattr(args, "no_anomaly", False)
    preserve_routes = not getattr(args, "no_preserve_passing_routes", False)
    beam_width = getattr(args, "beam_width", None) or 12
    work_scale = getattr(args, "work_scale", None) or 1
    timeout = getattr(args, "timeout", 0) or 0
    refresh_sec = max(0.5, float(getattr(args, "refresh", 2.0) or 2.0))
    plain_mode = bool(getattr(args, "plain", False)) or not sys.stdout.isatty()
    chart_ids = list(getattr(args, "chart_id", None) or [])
    limit = int(getattr(args, "limit", 0) or 0)
    use_default_supplements = not bool(getattr(args, "no_default_supplements", False))
    explicit_supplements = list(getattr(args, "supplements", None) or [])
    rerun_failed = bool(getattr(args, "rerun_failed", False))
    rerun_charts = list(getattr(args, "rerun_chart", None) or [])

    manifest_path = Path(getattr(args, "manifest", None) or (ROOT / config["corpusManifest"]))
    if resume_dir:
        protocol = json.loads((out / "protocol.json").read_text())
        items = protocol["inputs"]
        items, attached_supplements = apply_supplements(
            items, use_defaults=use_default_supplements, explicit_bindings=explicit_supplements
        )
        protocol["inputs"] = items
        if attached_supplements:
            protocol["supplements"] = attached_supplements
        atomic_json(out / "protocol.json", protocol)
        corpus_stats = protocol.get("corpusStats", dict(selectedTotal=len(items)))
        preserve_routes = protocol.get("preservePassingRoutes", preserve_routes)
        beam_width = protocol.get("beamWidth", beam_width)
        work_scale = protocol.get("workScale", work_scale)
    else:
        items, corpus_stats = build_corpus_items(
            manifest_path, out, include_anomaly=include_anomaly, chart_ids=chart_ids, limit=limit
        )
        if not items:
            raise ValueError("未选中任何待求解谱面。")
        items, attached_supplements = apply_supplements(
            items, use_defaults=use_default_supplements, explicit_bindings=explicit_supplements
        )
        protocol = dict(
            format="fresh-aff-execution-validation/1",
            acceptanceProtocol="dual-nominal-native/1",
            robustnessRequired=False,
            inputs=items,
            supplements=attached_supplements,
            corpusStats=corpus_stats,
            rules=rule_definitions(),
            timingProtocol="direct-aff-to-draft-and-eco-signoff/1",
            configuration=config,
            beamWidth=beam_width,
            budgetMode="operation-count",
            workScale=work_scale,
            timeout=timeout,
            chartTimeoutSeconds=0.0,
            jobs=jobs,
            threadsPerJob=1,
            historicalContacts=False,
            frozenOutputFallback=False,
            cpuAffinity=cpus,
            failFast=False,
            congestion=True,
            preservePassingRoutes=preserve_routes,
            includeAnomaly=include_anomaly,
            scope="Full native AFF generation and independent replay (normal + anomaly).",
        )
        atomic_json(out / "protocol.json", protocol)

    mode_map = {item["id"]: item.get("designantMode", "authored") for item in items}

    # Resume support via existing corpus_runner checkpoint format
    progress = out / "progress.jsonl"
    previous = corpus_runner.load_checkpoint(out)
    previous = {
        cid: row for cid, row in previous.items()
        if not row.get("error") and corpus_runner.valid_plan(out, cid)
    }
    if rerun_failed:
        previous = {
            cid: row for cid, row in previous.items()
            if row.get("softwareAccepted") and row.get("originalPassed") and row.get("mirrorPassed")
        }
    if rerun_charts:
        known_ids = {item["id"] for item in items}
        unknown_rerun = sorted(set(rerun_charts) - known_ids)
        if unknown_rerun:
            raise ValueError("未知 --rerun-chart 谱面 ID: " + ", ".join(unknown_rerun))
        for cid in rerun_charts:
            previous.pop(cid, None)

    # Memory reservation guard (same safe mechanism as 728 baseline)
    _, mem_estimates = _load_historical_hints()
    budget = guard_resources()
    ceiling_mib = min(10240, max(512, (budget["availableBytes"] - budget["reserveBytes"]) // (1024**2)))
    reserved_file = out / "memory-reservations.json"
    lock_file = out / "memory.lock"

    @contextmanager
    def reserve_memory(chart_id: str, work_dir: Path):
        pid_key = str(os.getpid())
        base_id = chart_id.removesuffix("__anomaly")
        need = min(ceiling_mib, mem_estimates.get(chart_id, mem_estimates.get(base_id, 512)))
        wait_file = work_dir / "wait.json"
        waiting_written = False
        with lock_file.open("a") as lock:
            def active_rows():
                old = _read_json(reserved_file)
                return {k: v for k, v in old.items() if Path("/proc", k).exists()}

            while True:
                fcntl.flock(lock, fcntl.LOCK_EX)
                try:
                    try:
                        guard_resources()
                        mem_ok = True
                    except RuntimeError:
                        mem_ok = False
                    rows = active_rows()
                    if mem_ok and sum(r.get("mib", 0) for r in rows.values()) + need <= ceiling_mib:
                        rows[pid_key] = dict(chart=chart_id, mib=need)
                        atomic_json(reserved_file, rows)
                        break
                finally:
                    fcntl.flock(lock, fcntl.LOCK_UN)
                if not waiting_written:
                    atomic_json(wait_file, dict(waitingMemory=True, needMiB=need))
                    waiting_written = True
                time.sleep(0.25)
            wait_file.unlink(missing_ok=True)
            try:
                yield
            finally:
                fcntl.flock(lock, fcntl.LOCK_EX)
                rows = active_rows()
                rows.pop(pid_key, None)
                atomic_json(reserved_file, rows)
                fcntl.flock(lock, fcntl.LOCK_UN)

    # Hook native() & process_chart() for child workers forked by corpus_runner.run_charts
    old_native = corpus_runner.native
    old_process = corpus_runner.process_chart

    def tracked_native(command, path, plan=None, settings=None, timeout=0, work=None):
        if command == "solve":
            merged = dict(settings or {})
            merged["preservePassingRoutes"] = preserve_routes
            if work is not None:
                status_path = Path(work) / "status.json"
                status_path.unlink(missing_ok=True)
                merged["statusFile"] = str(status_path)
            settings = merged
        return _pipeline_native(command, path, plan=plan, settings=settings, timeout=timeout, work=work)

    def tracked_process(item, destination, **kwargs):
        slug = item["id"].replace(":", "--")
        work_dir = destination / "processes" / slug
        work_dir.mkdir(parents=True, exist_ok=True)
        with reserve_memory(item["id"], work_dir):
            row = old_process(item, destination, **kwargs)
        # Attach selected candidate profile from the saved plan for concise summary display.
        try:
            import gzip
            with gzip.open(destination / "plans" / f"{slug}.json.gz", "rt") as stream:
                plan = json.load(stream)
            rp = plan.get("routePreservation") or {}
            row["selectedProfile"] = rp.get("selectedProfile") or "mapped-release"
            row["designantMode"] = item.get("designantMode", "authored")
        except (OSError, ValueError):
            pass
        return row

    corpus_runner.native = tracked_native
    corpus_runner.process_chart = tracked_process

    cmd_banner = f"./analyzer --all --max_cores {jobs}"
    started_mono = time.monotonic()
    indexed = {i: previous[item["id"]] for i, item in enumerate(items) if item["id"] in previous}
    indices = {item["id"]: i for i, item in enumerate(items)}
    remaining = [item for item in items if item["id"] not in previous]
    completed_list = [indexed[i] for i in sorted(indexed)]
    recent_completed = list(completed_list)
    last_draw = 0.0

    def draw_once(final: bool = False):
        nonlocal last_draw
        last_draw = time.monotonic()
        frame = render_dashboard(
            out, cpus, len(items), mode_map, corpus_stats,
            started_mono, cmd_banner, refresh_sec, completed_list, recent_completed,
        )
        if not plain_mode:
            sys.stdout.write("\033[2J\033[H" + frame)
        else:
            sys.stdout.write(frame + ("\n" if not final else ""))
        sys.stdout.flush()

    def maybe_draw():
        if time.monotonic() - last_draw >= refresh_sec:
            draw_once()

    def write_summary(rows: list[dict]):
        summary = dict(
            format=protocol["format"],
            total=len(items),
            visited=len(rows),
            pending=len(items) - len(rows),
            replayClean=sum(x.get("valid", False) for x in rows),
            freshReplayCovered=sum(x.get("freshReplayCovered", False) for x in rows),
            redLineClean=sum(x.get("redLineClear", x.get("valid", False)) for x in rows),
            yellowLineClear=sum(x.get("yellowLineClear", False) for x in rows),
            motionScreenClear=sum(x.get("yellowLineClear", False) for x in rows),
            softwareAccepted=sum(x.get("softwareAccepted", False) for x in rows),
            originalPassed=sum(x.get("originalPassed") is True for x in rows),
            mirrorPassed=sum(x.get("mirrorPassed") is True for x in rows),
            errors=sum("error" in x for x in rows),
            jobs=jobs,
            threadsPerJob=1,
            seconds=time.monotonic() - started_mono,
            corpusStats=corpus_stats,
            rows=rows,
        )
        summary.update(aggregate_records([chart_record(r) for r in rows]))
        write_records(out / "records.jsonl", rows)
        atomic_json(out / "summary.json", summary)

    atomic_json(
        out / "runner-process.json",
        dict(pid=os.getpid(), pgid=os.getpgrp(), active=True, startedAt=datetime.now(timezone.utc).isoformat()),
    )

    # Rewrite clean progress.jsonl from verified previous rows
    tmp_progress = progress.with_name(progress.name + f".tmp.{os.getpid()}")
    try:
        with tmp_progress.open("w") as repaired:
            for cid in sorted(previous):
                repaired.write(json.dumps(previous[cid], ensure_ascii=False) + "\n")
            repaired.flush()
            os.fsync(repaired.fileno())
        tmp_progress.replace(progress)
    finally:
        tmp_progress.unlink(missing_ok=True)

    draw_once()

    interrupted = False
    prev_sigterm = signal.getsignal(signal.SIGTERM)
    def _handle_sigterm(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, _handle_sigterm)
    try:
        with progress.open("a") as log:
            for _, row in corpus_runner.run_charts(
                remaining,
                out,
                jobs=jobs,
                threads_per_job=1,
                beam_width=beam_width,
                timeout=timeout,
                work_scale=work_scale,
                congestion=True,
                on_tick=maybe_draw,
            ):
                log.write(json.dumps(row, ensure_ascii=False) + "\n")
                log.flush()
                os.fsync(log.fileno())
                indexed[indices[row["id"]]] = row
                completed_list = [indexed[i] for i in sorted(indexed)]
                recent_completed.append(row)
                write_summary(completed_list)
                draw_once()
            write_summary(completed_list)
    except KeyboardInterrupt:
        interrupted = True
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        atomic_json(
            out / "runner-process.json",
            dict(pid=os.getpid(), pgid=os.getpgrp(), active=False),
        )
        corpus_runner.native = old_native
        corpus_runner.process_chart = old_process

    if interrupted or not remaining:
        draw_once(final=True)
    final_rows = list(completed_list)
    passed = sum(
        bool(r.get("softwareAccepted") and r.get("originalPassed") and r.get("mirrorPassed"))
        for r in final_rows
    )
    if interrupted:
        print(
            f"\n已中断（已完成 {len(final_rows)}/{len(items)}，PASS {passed}）。"
            f"可用以下命令断点续跑:\n  ./analyzer --all --resume {out} --max_cores {jobs}",
            file=sys.stderr,
        )
        return 130

    print(
        f"全部完成: {len(final_rows)}/{len(items)}   PASS {passed}   FAIL/异常 {len(final_rows)-passed}   "
        f"耗时 {_duration(time.monotonic() - started_mono)}   报告: {out / 'summary.json'}",
        flush=True,
    )
    return 0 if len(final_rows) == len(items) and passed == len(items) else 1
