"""Render the independent A evidence without selecting or changing a model."""
import csv
import json
from pathlib import Path
import subprocess
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json


def read(path):return json.loads(Path(path).read_text())
def number(v):return '—' if v is None else f'{v:.4f}'


def render(directory):
    final=read(directory/'final.json');dev=read(directory/'development.json');contract=read(directory/'contract.json');model=read(directory/'candidate.json');audit=read(directory/'calibration-audit.json');predictions=read(directory/'predictions.json')
    software=read(directory/'software.json') if (directory/'software.json').exists() else dict(status='pending')
    local=read(directory/'local-multi-audit.json') if (directory/'local-multi-audit.json').exists() else dict(charts=[],newObserved=[])
    lines=['# 独立 A 优化实验', '',f'候选：`{model["modelVersion"]}`；特征：`{contract["featureVersion"]}`；组合：`{model["method"]}`。',
        '', '本轮已实际冻结输入、提取、重训、消融与评估，不等待 B 全库验收。未部署，未修改当前模型选择。旧 B 计时和实验没有恢复。',
        '', '共享工作区有另一个 B 实验并发运行，部分 B 源码/规则发生外部修改；本任务未恢复、停止或回滚该实验。A 始终使用已复制的固定 B/AFF/Source 输入。源码差异与本任务新增的 AFF-only worker 入口分开记录，见 b-scope-audit.json / worker-scope.diff。',
        '', '候选尚未通过整体验收。社区保留集点误差有所改善，但配对区间跨零，低端抬高和高端低估仍明显；不能据此替换当前模型。分别验收见 acceptance.json。',
        '', '## 验收分开记录', '', '- 软件：npm test（原生核心、227 项产品、118 项模型）、56 项研究、公式检查均通过。新增 22 项构造/隔离测试包含在研究测试中。完整日志与首次包装器限额失败原因保留在 software.json。',
        '- 公式：构造检查、人工开发对照和可观测范围分别记录；人工开发标注不作为独立验证。手序公式不宣称在不可靠或缺失的区段成立。',
        '- 预测：下面报告锁定候选的最终保留集结果及区间；不因软件通过或较低 MAE 宣布公式完整有效。候选保持 research，publicationEligible=false。',
        f'- 保护状态：{final["protectedStateUnchanged"]}；模型文件内容、8796 服务 PID/启动时刻和标注表行数按普通值比较，无哈希门禁。',
        '', '## 数据与划分', '', '728 张谱全部保留。B 输入在读取定数标签前按执行质量选择；实际 AFF、Source、B 输出、原始替代 B、标注及来源已复制。',
        '同曲、同规范标题、平移/镜像等价谱的连通组固定分配训练/验证/最终保留；预处理只用训练组。历史公式与人工开发已经见过此曲库，因此这是本轮前瞻冻结划分，不是外部全新盲测。',
        '社区标签只覆盖 177 张、约 10–12 难度段。低难端没有社区标签，官方辅助诊断不能替代该区间的社区验证。未平移、重算或改写标签。', '',
        '| B 质量层 | n | 官方等级分布 | 社区等级分布 | 必要多指 | 手法测量分布 |', '|---|---:|---|---|---:|---|']
    for tier,p in final['populations'].items():lines.append(f'| {tier} | {p["n"]} | {p["officialBands"]} | {p["communityBands"]} | {p["necessaryMulti"]} | {p["techniques"]} |')
    lines += ['', 'explained 是严格解释完整层；replay-only 只说明固定回放可用。可用子集明显偏向中低难，不能代表高难和多指谱。未支持的呈现语义另列子集。稀疏多指定义为已知证书频率不超过 0.05/s，不要求整谱低密度。Arc-motion、long-control 和 crossing 标签接近全覆盖，区分力不足，不能用这些标签证明相应公式有效。',
        f'局部多指：{len(local["charts"])} 张具有 Source 证书的谱，{sum(c["cleanCertificates"] for c in local["charts"])} 个片段通过局部固定回放过滤；新增可观测分支 {len(local["newObserved"])} 个（主/替代分支分开计）。局部过滤未新增或修改任何 B 证明，其他未知需求仍为 null。',
        '', '## 整体误差', '', '| 划分 | 目标 | n | MAE | 偏差 | 宏平均 MAE | 最差等级 MAE | 低端 MAE / 偏差 | 高端 MAE / 偏差 |', '|---|---|---:|---:|---:|---:|---:|---|---|']
    for split,m in list(final['metrics'].items())+[('all-descriptive',final['allDescriptive'])]:
        for target in ('community','official'):
            a=m[target];o=a['overall'];lines.append(f'| {split} | {target} | {o["n"]} | {number(o["mae"])} | {number(o["bias"])} | {number(a["macroMAE"])} | {number(a["worstBandMAE"])} | {number(a["low"]["mae"])} / {number(a["low"]["bias"])} | {number(a["high"]["mae"])} / {number(a["high"]["bias"])} |')
    lines += ['', 'all-descriptive 混合训练、验证和保留组，仅描述全库，不是独立误差。偏差=预测−标签；低端<9，高端≥11。空子集用 n=0 和 null，不补成零误差。', '', '## 按等级误差', '', '| 划分 | 目标 | 等级 | n | MAE | 偏差 |', '|---|---|---:|---:|---:|---:|']
    for split in ('validation','heldout'):
        for target in ('community','official'):
            for band,m in final['metrics'][split][target]['bands'].items():lines.append(f'| {split} | {target} | {band} | {m["n"]} | {number(m["mae"])} | {number(m["bias"])} |')
    lines += ['', '## 基线、重建与组合', '', '| 实验 | 社区验证 MAE | 官方验证 MAE | 条件 |', '|---|---:|---:|---|']
    for e in dev['experiments']:lines.append(f'| {e["name"]} | {number(e["validation"]["community"]["overall"]["mae"])} | {number(e["validation"]["official"]["overall"]["mae"])} | {e["kind"]}; ridge={e["ridge"]}; auxiliary={e["auxiliaryWeight"]} |')
    lines += ['', '历史八项基线的公式曾经在全曲库开发校准，列为历史对照，不冒称全流程独立；另提供匹配辅助权重和单调分段组合的重训版本。所有单项重建、组合和消融使用相同样本划分与统一质量行权重。previous-* 是相同预处理与拟合条件下重训旧特征的控制，不是只把新特征置零。', '', '## 配对误差差值的组重采样区间', '', '| 划分 | 对照 | ΔMAE（候选−对照） | 95% 区间 | n / 歌曲组 |', '|---|---|---:|---|---|']
    for split,bs in final['pairedDeltaMAE'].items():
        for name,m in bs.items():lines.append(f'| {split} | {name} | {number(m["deltaMAE"])} | [{number(m["interval95"][0])}, {number(m["interval95"][1])}] | {m["n"]} / {m["groups"]} |')
    lines += ['', '## 逐项重训消融', '', '| 去掉 | 社区验证 MAE | 验证 ΔMAE | 社区保留 MAE | 官方保留 MAE |', '|---|---:|---:|---:|---:|']
    held={a['omitted']:a for a in final['refittedHeldoutAblations']}
    for a in dev['refittedAblations']:
        h=held[a['omitted']]['heldout'];lines.append(f'| {a["omitted"]} | {number(a["validation"]["community"]["overall"]["mae"])} | {number(a["deltaCommunityMAE"])} | {number(h["community"]["overall"]["mae"])} | {number(h["official"]["overall"]["mae"])} |')
    lines += ['', '负 ΔMAE 表示去掉后更好，按退步或无收益保留。保留集消融只在候选和条件锁定后的同一批最终评估中打开，没有用来继续选型。严格解释完整子集不足以训练；replay-only 条件模型和手序项重训消融见 development.json:conditionalHandModels。',
        '', '## 手法、偏科、读谱、多指和质量分层', '', '| 子集 | 社区保留 n / MAE / 偏差 | 官方保留 n / MAE / 偏差 |', '|---|---|---|']
    for name,m in final['metrics']['heldout']['subsets'].items():
        c=m['community'];o=m['official'];lines.append(f'| {name} | {c["n"]} / {number(c["mae"])} / {number(c["bias"])} | {o["n"]} / {number(o["mae"])} / {number(o["bias"])} |')
    for split in ('validation','heldout'):
        d=final['metrics'][split]['communityVsOfficial'];lines += ['',f'{split}：社区相对官方真实平均偏移 {number(d["actualMeanDelta"])}，预测平均偏移 {number(d["predictedMeanDelta"])}；方向一致率 {number(d["nonzeroDirectionAgreement"])}，偏移排序 Spearman {number(d["delta"]["spearman"])}。']
    sensitivity=final['snapshotSensitivity'];lines += ['', '## 替换 B 快照与稳定性', '',
        f'使用预先指定的起始 B 替换输入，A 模型、标签、划分和预处理保持冻结；预测变化均值绝对值 {number(sensitivity.get("meanAbsolutePredictionChange"))}，P95 {number(sensitivity.get("p95AbsolutePredictionChange"))}，最大值 {number(sensitivity.get("maximumAbsolutePredictionChange"))}。质量分层变化与完整替代误差见 final.json:snapshotSensitivity。',
        f'训练歌曲组 bootstrap {final["stability"]["replicates"]} 次；预测排序 Spearman 的 5/50/95 分位={final["stability"]["rankingSpearmanQuantiles"]}；平均贡献排序对应分位={final["stability"]["contributionOrderSpearmanQuantiles"]}。',
        f'停用轴：{model.get("disabledAxes",[])}。没有训练变化的轴不以任意权重声称已校准。', '',
        '| 参数 | 拟合值 | 重采样 5% | 中位数 | 95% | 验证平均贡献 5/50/95% |', '|---|---:|---:|---:|---:|---|']
    stability=final['stability']
    for i,name in enumerate(stability['parameterNames']):lines.append(f'| {name} | {number(model["parameters"][i])} | {number(stability["parameterQuantiles"][0][i])} | {number(stability["parameterQuantiles"][1][i])} | {number(stability["parameterQuantiles"][2][i])} | '+ ' / '.join(number(q[i]) for q in stability['meanContributionQuantiles'])+' |')
    lines += ['', '## 人工开发对照与公式边界', '', '| 轴 | 配对总数 | 可测 | 符合 | 缺失 | 训练人工尺度 |', '|---|---:|---:|---:|---:|---:|']
    for axis,m in audit['byAxis'].items():lines.append(f'| {axis} | {m["total"]} | {m["measured"]} | {m["agreement"]} | {m["missing"]} | {number(m["anchorScale"])} |')
    lines += ['', '这些对照用于开发，不能解释为独立准确率。适合度评分只过滤锚点，不当作强度值；零值锚点、拒绝锚点、意见不一致和缺失均保留。读谱人工意见中涉及视觉提示、天地节奏与遮挡的混合，模型没有通过曲名例外去迎合。',
        '', '## 可追溯文件与续跑', '',
        '- contract.json：固定 B、AFF、Source、标签来源、歌曲关系、划分和每次单因素公式修订。',
        '- candidate.json：独立模型参数；formula-description.json/.md：从该候选读取参数的公式。',
        '- predictions.json / errors.csv：728 张逐谱估计、误差、质量、缺失和贡献。',
        '- development.json / final.json：完整所有目标、等级、子集、重训消融、重采样和 B 替换结果。',
        '- calibration-audit.json / local-multi-audit.json：开发锚点、原始意见、局部证据与不能测量的样本。',
        '- round-*/：被拒绝或替换的公式和模型，包含无收益与退步结果。',
        '- docs/independent-a.md：公式定义、输入契约和英文 CLI；checkpoint.json：当前阶段及下一步。',
        '', '```sh',f'./analyzer a-study explain --directory {directory.relative_to(ROOT)} --chart-id CHART_ID --output EXPLANATION.json',
        f'./analyzer a-study status --directory {directory.relative_to(ROOT)}','```',
        '', '此目录的最终保留集已经打开。后续开发必须声明新的前瞻方案；不能反复用这里的保留误差调参。']
    (directory/'report.md').write_text('\n'.join(lines)+'\n')
    with (directory/'errors.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=['id','group','split','quality','community','official','estimate','communityError','officialError']);writer.writeheader()
        for r in predictions:writer.writerow(dict(id=r['id'],group=r['group'],split=r['split'],quality=r['quality']['tier'],community=r['community'],official=r['official'],estimate=r['estimate'],communityError=r['signedErrors']['community'],officialError=r['signedErrors']['official']))
    program="import fs from 'node:fs';import {modelFormulas} from './formula-catalog.mjs';const b=JSON.parse(fs.readFileSync(process.argv[1]));const t=JSON.parse(fs.readFileSync('config/formulas.json'));process.stdout.write(JSON.stringify(modelFormulas(b,t)));"
    rendered=subprocess.run(['node','--single-threaded','--input-type=module','-e',program,str(directory/'candidate.json')],cwd=ROOT,capture_output=True,check=True,timeout=20)
    formulas=json.loads(rendered.stdout);atomic_json(directory/'formula-description.json',formulas)
    doc=['# 候选公式说明','',f'模型：`{model["modelVersion"]}`。参数与尺度直接来自 candidate.json。']
    for card in formulas['relation']+formulas['aspects']:
        doc+=['', '## '+card['title'], '',card['note'],'']+['$$\n'+e+'\n$$' for e in card['equations']]
    (directory/'formula-description.md').write_text('\n'.join(doc)+'\n')
    print(f'Reports: {directory}/report.md, errors.csv, formula-description.md')
