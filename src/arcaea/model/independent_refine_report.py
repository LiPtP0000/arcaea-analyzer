"""Reports for development-only continuation; never read the sealed test."""
import csv
import json
from pathlib import Path
import subprocess
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json
from arcaea.model.independent import read


def n(value):return '—' if value is None else f'{value:.4f}'


def render(directory):
    contract=read(directory/'contract.json');result=read(directory/'development.json');model=read(directory/'candidate.json');local=read(directory/'local-calibration.json');aim=read(directory/'aim-formula-audit.json') if (directory/'aim-formula-audit.json').exists() else None
    baseline=next(e for e in result['experiments'] if e['name']=='matched-parent');chosen=next(e for e in result['experiments'] if e['name']==result['selected']);software=read(directory/'software.json') if (directory/'software.json').exists() else {}
    lines=['# A 开发续轮：局部证据与端点约束','',f'模型：`{model["modelVersion"]}`。仅使用原训练 510 张、验证 100 张；社区样本分别为 124、32 张。',
        '', '**没有重新评估最终保留集，也没有新的独立最终验证。** 原保留集已在首轮打开，本轮 CLI 不提供 finalize 动作。这里的改进都属于开发结果。',
        '', '本轮没有重新选择 B、启动求解、修改游戏判定或执行代价；所有输入来自首轮已复制的固定 B/AFF/Source。当前模型、8796 和数据库保护结果见 protected-after.json。',
        '', '## 实际结果与剩余问题','',
        f'- 预先声明的开发标准通过：{result["developmentCriteriaPassed"]}。选择的是 `{result["selected"]}`，不是整体发布通过。',
        f'- 社区验证 MAE：{n(baseline["validation"]["community"]["overall"]["mae"])} → {n(chosen["validation"]["community"]["overall"]["mae"])}；宏平均：{n(baseline["validation"]["community"]["macroMAE"])} → {n(chosen["validation"]["community"]["macroMAE"])}。',
        f'- 官方低端 MAE：{n(baseline["validation"]["official"]["low"]["mae"])} → {n(chosen["validation"]["official"]["low"]["mae"])}；社区高端 MAE：{n(baseline["validation"]["community"]["high"]["mae"])} → {n(chosen["validation"]["community"]["high"]["mae"])}。',
        '- 官方 7 档只有 2 张验证样本，本轮误差反而上升；不能用合并的低端平均数掩盖该退步。手序公式的完整有效性仍未通过。',
        '- 另已更正物理含义：Source 任务起点不是实际 down 次数；对象暴露不是手指占用下界；编写的中心轨迹也不是必要移动下界。数值未偷偷改变，这些代理仍列为未解决项，见 formula-issues.md。',
        '', '## 局部可测范围','',
        '局部检查逐项核对 Source 判定 ID、来源、命中接触及接触时段，并读取固定检查器的错误/歧义。缺失、未定位问题、畸形路径和未准入额外手指保持未知。普通精度风险单列，不当作漏判或预测输入。耐力必须有完整可信前缀。',
        '这些条件只能证明固定路径片段的输入覆盖，不能证明手序最优或手法解释完整。未用这些片段拼成一份新的全谱执行方案。',
        '', '| 需求 | 有局部支持的谱数 | 全谱支持 | 已知秒数 / 总秒数 | 官方等级分布 |', '|---|---:|---:|---|---|']
    for axis,p in local['populations'].items():lines.append(f'| {axis} | {p["chartsWithAnySupport"]} | {p["chartsWithFullSupport"]} | {p["supportedSeconds"]:.1f} / {p["totalSeconds"]:.1f} | {p["officialBands"]} |')
    if (directory/'local-coverage.json').exists():
        coverage=read(directory/'local-coverage.json')['groups'];lines+=['', '| 等级/独立 AFF 需求层 | 秒数 | aim 已知占比 | 协调已知占比 | 耐力完整前缀占比 |', '|---|---:|---:|---:|---:|']
        for name,g in coverage.items():
            if name=='all' or name.startswith(('official-','density-')) or name in ('certified-multi','arc-trajectory>=3','reading>.25'):
                q=g['knownFraction'];lines.append(f'| {name} | {g["seconds"]:.1f} | {q["aim"]:.3f} | {q["coordination"]:.3f} | {q["endurance"]:.3f} |')
    lines+=['', '上述计数不能替代难段覆盖率。每谱 local/*.json.gz 保留逐段空缺、问题区间、来源和接触，完整历史缺失时耐力仍为 null。',
        '', '| 人工开发对照 | 总数 | 局部可测 | 符合 |', '|---|---:|---:|---:|']
    for axis,p in local['byAxis'].items():lines.append(f'| {axis} | {p["total"]} | {p["measured"]} | {p["agreement"]} |')
    lines+=['', '同一批人工对照用于公式开发，不能称为独立验证。仅接受度≥4且属于训练歌曲的正值原型可影响尺度；评分不当成需求强度。缺失和不一致保留。多指开发片段仍缺少完整支持。',
        '', '## 同划分的单因素与组合实验','',
        '每个实验记录其父实验。训练阶段的端点约束只限制训练标签分组平均偏差，推理仍只读需求量。标签没有被改写，官方/社区定数或等级没有作为输入列。凸性候选限制归一化需求在高端的斜率不得下降；其退步结果完整保留。',
        '', '| 实验 | 单因素父实验 | 社区 MAE | 社区宏平均 | 最差社区等级 | 官方低端 MAE |', '|---|---|---:|---:|---:|---:|']
    for e in result['experiments']:
        if e['status']!='fitted':lines.append(f'| {e["name"]} | {e["parent"]} | {e["status"]}: {e["reason"]} | — | — | — |');continue
        m=e['validation'];lines.append(f'| {e["name"]} | {e["parent"] or "基线"} | {n(m["community"]["overall"]["mae"])} | {n(m["community"]["macroMAE"])} | {n(m["community"]["worstBandMAE"])} | {n(m["official"]["low"]["mae"])} |')
    lines+=['', '选择标准在拟合前保存：社区整体 MAE 相对基线最多增加 0.01，社区宏平均下降、最差等级不退步，且官方低端 MAE 不退步；满足后选择更低宏平均。其他 Pareto 方案见 development.json，不因其中某项更好就宣称整体更好。',
        '', '## 完整目标与分等级误差','', '| 划分 | 目标 | n | MAE | 偏差 | 宏平均 | 最差等级 |', '|---|---|---:|---:|---:|---:|---:|']
    for split in ('training','validation'):
        for target in ('community','official'):
            m=chosen[split][target];o=m['overall'];lines.append(f'| {split} | {target} | {o["n"]} | {n(o["mae"])} | {n(o["bias"])} | {n(m["macroMAE"])} | {n(m["worstBandMAE"])} |')
    lines+=['', '| 目标 | 等级 | 验证 n | MAE | 偏差 |', '|---|---:|---:|---:|---:|']
    for target in ('community','official'):
        for band,m in chosen['validation'][target]['bands'].items():lines.append(f'| {target} | {band} | {m["n"]} | {n(m["mae"])} | {n(m["bias"])} |')
    lines+=['', '## 相同条件下重训消融','', '| 去掉 | 状态 | 社区验证 MAE | ΔMAE |', '|---|---|---:|---:|']
    for a in result['refittedAblations']:
        lines.append(f'| {a["omitted"]} | {a["status"]} | {n(a["validation"]["community"]["overall"]["mae"])} | {n(a["deltaCommunityMAE"])} |' if a['status']=='fitted' else f'| {a["omitted"]} | {a["status"]}: {a["reason"]} | — | — |')
    lines+=['', '负 ΔMAE 表示去掉后更好；无收益和退步不删除。约束不可行的消融不会偷偷放宽约束或删样本。',
        '', '## 质量、手法、偏科、稀疏多指、读谱','', '| 子集 | 社区 n / MAE / 偏差 | 官方 n / MAE / 偏差 |', '|---|---|---|']
    for name,m in chosen['validation']['subsets'].items():
        c,o=m['community'],m['official'];lines.append(f'| {name} | {c["n"]} / {n(c["mae"])} / {n(c["bias"])} | {o["n"]} / {n(o["mae"])} / {n(o["bias"])} |')
    d=chosen['validation']['communityVsOfficial'];lines+=['',f'社区相对官方真实平均偏移 {n(d["actualMeanDelta"])}，预测平均偏移 {n(d["predictedMeanDelta"])}；方向一致率 {n(d["nonzeroDirectionAgreement"])}；偏移排序 Spearman {n(d["delta"]["spearman"])}。',
        '', '## B 快照替换和组重采样','',f'预先指定的替代 B、相同 A 参数下，预测平均绝对变化 {n(result["snapshotSensitivity"]["meanAbsolutePredictionChange"])}，P95 {n(result["snapshotSensitivity"]["p95AbsolutePredictionChange"])}。未按 A 误差选择替代输入。',
        f'训练歌曲组重采样 {result["stability"]["completed"]}/{result["stability"]["requested"]} 次；验证预测排序 5/50/95 分位={result["stability"]["rankingSpearmanQuantiles"]}；轴贡献排序对应分位={result["stability"].get("axisContributionOrderSpearmanQuantiles")}。',
        '完整权重和平均贡献区间见 development.json:stability；逐次参数与贡献见 bootstrap.npz。排序稳定不等于各轴权重已被可靠识别。']
    if aim:
        lines+=['', '## Aim 公式重建试验','', '此试验只用已恢复的人工开发片段，不读总分误差选择公式。各变体使用相同的局部可测分母，未进入本轮总分模型。', '', '| 变体 | 可测 / 总数 | 符合 / 相同分母 |', '|---|---|---|']
        for mode,m in aim['summary'].items():lines.append(f'| {mode} | {m["measured"]} / {m["total"]} | {m["commonAgreement"]} / {m["commonMeasured"]} |')
        lines+=['', 'region-bits 虽增加一项开发意见符合，但会把必需的纯竖直落手误记为零，构造检验否决其作为完整 Aim 公式。补入独立位移项恢复了该要求，但没有提高现有意见符合数。first-consumption 时间变体还需要同步划清 Arc 进段与控制边界；暂不合入总分模型。',
            '每次移动的 Source 目标、容差、必要位移、精度与可用时间保存在 aim-witness/*.json.gz；特殊滚速下的移动尾后目标未知时不填零。']
    lines+=['', '## 验收与续跑','',f'软件检查：{json.dumps(software,ensure_ascii=False)}。',
        '开发端点标准通过；整体验收仍未通过：7 档退步、多指标注支持不足、多个手序公式与开发意见仍不一致，且本轮没有新的独立最终评估。未部署，未改 models/active.json。',
        '', '```sh',f'./analyzer a-refine status --directory {directory}',
        f'./analyzer a-study explain --directory {directory} --chart-id CHART_ID --output EXPLANATION.json','```',
        '', 'candidate.json 是可复现的开发模型；contract.json 是输入及排除保留集的契约；development.json 是完整误差、消融及稳定性；local-calibration.json 和 aim-formula-audit.json 保留公式证据；checkpoint.json 记录未完成工作。']
    (directory/'report.md').write_text('\n'.join(lines)+'\n')
    predictions=read(directory/'predictions.json')
    with (directory/'errors.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=['id','group','split','community','official','estimate','communityError','officialError']);writer.writeheader()
        for r in predictions:writer.writerow({**{k:r[k] for k in ('id','group','split','community','official','estimate')},'communityError':r['estimate']-r['community'] if r['community'] is not None else None,'officialError':r['estimate']-r['official']})
    program="import fs from 'node:fs';import {modelFormulas} from './formula-catalog.mjs';process.stdout.write(JSON.stringify(modelFormulas(JSON.parse(fs.readFileSync(process.argv[1])),JSON.parse(fs.readFileSync('config/formulas.json')))));"
    output=subprocess.run(['node','--single-threaded','--input-type=module','-e',program,str(directory/'candidate.json')],cwd=ROOT,capture_output=True,check=True,timeout=20)
    formulas=json.loads(output.stdout);atomic_json(directory/'formula-description.json',formulas)
    doc=['# 开发候选公式', '',f'参数读取自 `{model["modelVersion"]}`。局部证据与 Aim 重建尚不是整谱公式的独立验证。']
    for card in formulas['relation']+formulas['aspects']:doc+=['','## '+card['title'],'',card['note'],'']+['$$\n'+e+'\n$$' for e in card['equations']]
    (directory/'formula-description.md').write_text('\n'.join(doc)+'\n')
    if aim:
        program="import fs from 'node:fs';import {independentAimStudyFormulas} from './formula-catalog.mjs';process.stdout.write(JSON.stringify(independentAimStudyFormulas(JSON.parse(fs.readFileSync('config/formulas.json')),JSON.parse(fs.readFileSync(process.argv[1])))));"
        output=subprocess.run(['node','--single-threaded','--input-type=module','-e',program,str(directory/'aim-formula-audit.json')],cwd=ROOT,capture_output=True,check=True,timeout=20)
        atomic_json(directory/'aim-formula-description.json',json.loads(output.stdout))
    print('Development report: '+str(directory/'report.md'))
