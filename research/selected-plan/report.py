"""Render the grouped metrics and chart residual tables from the frozen audit."""
import argparse
from pathlib import Path

from compare import BANDS, read


def render(audit):
    report = audit['report']
    rows = [r for r in audit['rows'] if r['official'] is not None]
    parts = []

    def put(*lines):
        parts.extend(lines)

    def display(stats):
        return f"{stats['mae']:.4f} / {stats['rmse']:.4f} / {stats['bias']:+.4f} / {stats['ge05']}"

    for title, suffix in [('分组 OOF', 'OOF'), ('全库拟合', 'Full')]:
        put(f'## {title}', '', '数值顺序为 MAE / RMSE / Bias / |误差|≥0.5 张数。Bias 为预测减官方定数。', '',
            '| 官方区间 | 张数 | 基线 | 新模型 |', '|---|---:|---:|---:|')
        baseline, candidate = (report[k + suffix] for k in ('baseline', 'candidate'))
        for name in ('整体', *(band[0] for band in BANDS)):
            put(f'| {name} | {baseline[name]["n"]} | {display(baseline[name])} | {display(candidate[name])} |')
        name = '11.6–12.0'
        before, after = (report['ceiling'][k + suffix] for k in ('baseline', 'candidate'))
        put(f'| {name} | {before["n"]} | {display(before)} | {display(after)} |', '')

    put('## 分组消融', '', '| 特征组 | 全库 OOF MAE | 9.7–9.9 OOF MAE | 11.0+ OOF MAE |',
        '|---|---:|---:|---:|')
    for label, values in report['ablations'].items():
        put(f'| {label} | {values["整体"]["mae"]:.4f} | {values["9.7–9.9"]["mae"]:.4f} | {values["11.0+"]["mae"]:.4f} |')
    put('', '## 11.0+ 全部谱面', '',
        '| 谱面 | 官方 | OOF 基线 | OOF 新模型 | 全库基线 | 全库新模型 | 全库新误差 |',
        '|---|---:|---:|---:|---:|---:|---:|')
    for r in sorted(rows, key=lambda item: (-item['official'], item['id'])):
        y = r['official']
        if y >= 11:
            estimates = ' | '.join(f'{r[k]:.3f}' for k in ('baselineOOF', 'candidateOOF', 'baselineFull', 'candidateFull'))
            put(f'| `{r["id"]}` | {y:.1f} | {estimates} | {r["candidateFull"]-y:+.3f} |')

    put('', '## 各层剩余偏差最大的三张谱面', '',
        '| 官方区间 | 谱面 | 官方 | 全库基线 | 全库新模型 | 全库新误差 |',
        '|---|---|---:|---:|---:|---:|')
    for band, lo, hi in BANDS:
        subset = [r for r in rows if lo <= r['official'] < hi]
        worst = sorted(subset, key=lambda r: -abs(r['candidateFull']-r['official']))[:3]
        for r in worst:
            put(f'| {band} | `{r["id"]}` | {r["official"]:.1f} | {r["baselineFull"]:.3f} | '
                f'{r["candidateFull"]:.3f} | {r["candidateFull"]-r["official"]:+.3f} |')
    return '\n'.join(parts) + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('audit', type=Path)
    args = parser.parse_args()
    print(render(read(args.audit)), end='')
