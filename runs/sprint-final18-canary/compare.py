"""Render per-chart dual Signoff results for two complete Canary runs."""
import argparse
import gzip
import json
from pathlib import Path

from run import CONTROLS, HERE, TARGETS


def records(folder):
    protocol = json.loads((folder / 'protocol.json').read_text())
    if protocol['acceptanceProtocol'] != 'dual-nominal-native/1':
        raise ValueError(f'{folder} used a different acceptance protocol')
    rows = [json.loads(line) for line in (folder / 'records.jsonl').read_text().splitlines()]
    by_id = {r['id']: r for r in rows}
    if len(rows) != 36 or set(by_id) != set(TARGETS + CONTROLS):
        raise ValueError(f'{folder} contains {len(rows)} records')
    return by_id, protocol


def status(row):
    if row.get('error'):
        return 'ERROR'
    if row['softwareAccepted'] and row['originalPassed'] and row['mirrorPassed']:
        return 'PASS'
    return 'FAIL'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('before', type=Path, nargs='?', default=HERE / 'before')
    parser.add_argument('after', type=Path, nargs='?', default=HERE / 'release')
    args = parser.parse_args()
    before, p = records(args.before)
    after, q = records(args.after)
    for key in ['inputs', 'rules', 'acceptanceProtocol', 'workScale', 'beamWidth', 'congestion']:
        if p[key] != q[key]:
            raise ValueError(f'Incomparable {key}')
    for protocol in [p, q]:
        if protocol['configuration']['baselineSolveSettings'] != {'preservePassingRoutes': True}:
            raise ValueError('Route preservation settings changed')
    for group, charts in [('目标谱面', TARGETS), ('防回退谱面', CONTROLS)]:
        count = lambda sample: sum(status(sample[key]) == 'PASS' for key in charts)
        print(f'## {group}（修改前 {count(before)}/18，修改后 {count(after)}/18）\n')
        print('|谱面|前 → 后|原谱 / 镜像（后）|原谱错误数（前 → 后）|覆盖率（后）|黄区（后）|耗时 s（前 → 后）|原生峰值 MiB（前 → 后）|')
        print('|---|---|---|---:|---:|---:|---:|---:|')
        for key in charts:
            a, b = before[key], after[key]
            views = ['PASS' if b.get(f'{v}Passed') else 'FAIL' for v in ('original', 'mirror')]
            rss = lambda row: round(row['nativePeakRssKiB'] / 1024)
            print(f'|{key}|{status(a)} → {status(b)}|{" / ".join(views)}|'
                  f'{a.get("issueTotal")} → {b.get("issueTotal")}|{b.get("coverage")}|{b.get("yellowRegions")}|'
                  f'{a["seconds"]:.1f} → {b["seconds"]:.1f}|{rss(a)} → {rss(b)}|')
        print()
    for label, folder in [('修改前', args.before), ('修改后', args.after)]:
        summary = json.loads((folder / 'summary.json').read_text())
        sample = before if folder == args.before else after
        peak = max(row.get('nativePeakRssKiB', 0) for row in sample.values()) / 1024
        print(f'{label}整轮墙钟耗时 {summary["seconds"]:.1f} s，单谱最高原生 RSS {peak:.0f} MiB。')
    print()
    unresolved = [key for key in TARGETS + CONTROLS if status(after[key]) != 'PASS']
    if unresolved:
        print('## 未通过谱面的重放证据\n')
    for key in unresolved:
        row = after[key]
        if row.get('error'):
            print(f'- `{key}` 求解异常 {row["error"]}')
            continue
        with gzip.open(args.after / 'plans' / (key.replace(':', '--') + '.json.gz')) as file:
            plan = json.load(file)
        findings = []
        for view in plan['signoff']['scenarios']:
            if view['passed']:
                continue
            issues = view['native']['issues']
            unresolved_scope = [e for e in view['scope']['extraEpisodes']
                                if e['status'] == 'two-index-search-unresolved']
            yellow = view['motion']['yellowEvents']
            symptoms = []
            if issues:
                first = min(issues, key=lambda issue: issue['startMs'])
                symptoms.append(f'{first["rule"]} {first["startMs"]:.2f} ms {",".join(first["sources"])}')
            if unresolved_scope:
                ep = unresolved_scope[0]
                edge = ep.get('firstQuotaExcessMs')
                reason = f'配额 {edge:.2f} ms' if edge is not None else ','.join(ep['uncoveredSources'])
                symptoms.append(f'Scope {ep["contact"]} {reason}')
            if yellow:
                event = max(yellow, key=lambda event: event['ratio'])
                symptoms.append(f'黄区 {view["motion"]["yellowRegionCount"]}，{event["kind"]} '
                                f'{event["witnessStartMs"]:.2f} ms，阈值的 {event["ratio"]:.2f} 倍')
            findings.append(f'{view["view"]} ' + '，'.join(symptoms))
        stages = []
        eco = plan.get('legalityEco', {})
        if eco:
            stages.append(f'Legality {eco.get("initialDefectCount")} → {eco.get("remainingDefectCount")} '
                          f'({eco.get("stopReason")}, {eco.get("replayChecks")} 次回放)')
        macro = plan.get('macroReplacement', {})
        if macro:
            stages.append(f'Macro {macro.get("stopReason", macro.get("status"))}')
        for attempt in reversed(macro.get('attempts', []) + eco.get('attempts', [])):
            windows = attempt.get('windowSearch', [])
            if isinstance(windows, dict):
                windows = [windows]
            misses = [w for w in windows if isinstance(w, dict) and w.get('firstLostJudgment')]
            if misses:
                window = misses[-1]
                lost = window['firstLostJudgment']
                stages.append(f'拒绝的候选丢失 {lost.get("source")} {lost.get("judgment")}，'
                              f'{lost.get("timeMs")} ms，局部出口 '
                              f'{window.get("locallyAdmissibleExits", 0)}/{window.get("beamExits", 0)}')
                break
        print(f'- `{key}` ' + '；'.join(findings + stages))
    print()
    print('耗时含从 AFF 生成、ECO、终审和保存结果。内存为该谱原生子进程最大 RSS。')


if __name__ == '__main__':
    main()
