# 社区主观定数 benchmark

原始 benchmark CSV 和验证脚本随源码维护；生成的 JSON 报告、逐谱预测 CSV 仅保留本地，文中的这类报告链接需在有本机研究产物的工作区查看。

这组 CSV 转录用户提供的三张社区投票截图，用于模型的**整谱主观难度对照**。不覆盖官方定数，不自动进入训练，也不是八项能力的单项真值。

## 文件与覆盖

| 文件 | 内容 |
| --- | --- |
| `community-subjective.csv` | 177 张谱面，每谱一行，包含主观结果、原图基准定数、票数、总权重和可见分布。 |
| `community-visible-distribution.csv` | 同一批谱面的 1,947 条可见分布格，每谱 11 格。 |
| `community-transcription-corrections.csv` | 23 处数值 OCR 修正或字符清理记录。 |
| `community-image-summary.csv` | `11.PNG` 最后“数据总览”行的原值，单独保存，不作为谱面。 |
| `validate.py` | 标准库检查：行数、来源坐标、数值、主观结果对账、宽表与长表一致性。 |

来源是 [`../10low.PNG`](../10low.PNG)（57 行）、[`../10high.PNG`](../10high.PNG)（61 行）、[`../11.PNG`](../11.PNG)（59 行谱面，另有 1 行总览）。图中基准定数范围 9.9～12.0，主观结果范围 9.952～12.033。已映射为 128 张 FTR、29 张 BYD、20 张 ETR；177 个 `chart_id` 均唯一，并与当前 728 张参考谱面曲库逐条匹配成功（177/177）。这是截图覆盖的 177 张谱，不代表该难度区间的完整曲库。

逐谱样本量为 240～1,161。`11.PNG` 总览行在“总权重”列下显示 1189、在“票数”列下显示 995，这里仅转录，不擅自将其解释为参与人数。两张 10 档图与 11 档图的调查轮次、人群及加权方法是否相同仍不明确。

## 主表字段

| 字段 | 含义 |
| --- | --- |
| `benchmark_id` | 按来源图和原行号生成的稳定记录标识。 |
| `chart_id`、`song_id` | 与 Analyzer 曲库一致的 `song_id:difficulty` 和歌曲 ID，仅用于匹配测量及预测结果。 |
| `title`、`difficulty` | 本地曲库规范曲名与难度，难度取 `future`、`beyond`、`eternal`。 |
| `difficulty_source` | `explicit-suffix`：原图可见 FTR/BYD/ETR；`unsuffixed-ftr-and-catalog`：原图未标后缀，按 FTR 且经曲库核对；`catalog-unique-title-variant`：专属谱名确定变体；`catalog-unique-title-and-constant`：标题与图中基准定数在该歌曲候选中唯一匹配，后缀未见或被截断。 |
| `mapping_status` | `matched` 表示已目视确认歌曲或谱面变体，并在曲库找到对应记录；不是预测准确性的评价。 |
| `source_image`、`source_row` | 仓库根目录相对图片路径、从表头下一行开始计数的原图数据行号（1 起算）。 |
| `source_bbox` | 原 PNG 中该行的 `x0,y0,x1,y1` 像素区域，右、下边界不包含在区域内。 |
| `source_title_ocr` | OCR 原始标题，用于定位和审计。保留错字、空格错误和原图截断；**不是规范曲名，也不能直接当作训练标识**。应使用已核对的 `chart_id`、`title`。 |
| `source_constant` | 原图“定数”列，作为原图投票的比较基准，原值保留。 |
| `subjective_constant` | 原图“结果”列，benchmark 的主观定数目标，保留 3 位小数。它是截图发布的聚合结果，聚合方法未提供。 |
| `reported_delta` | 原图“变动”列。所有 177 行满足 `subjective_constant = source_constant + reported_delta`。 |
| `reported_total_weight` | 原图“总权重”列。不是原始整数票数。 |
| `reported_vote_count` | 原图“票数”列的整数，按原图原值保存；不等于用户口述的 500。 |
| `reported_missing_percent` | 原图“未获取”列，单位为百分数（例如 `40.27` 表示 40.27%）。未获取的准确调查定义未知，不直接解释为未通关率、未拥有率或弃权率。 |
| `weight_delta_m05`…`weight_delta_p05` | 原图从 −0.5 到 +0.5 的 11 个可见分布格；`m` 表示负数，`p` 表示正数。每格为显示出来的加权值，**不是整数票数或百分比**。 |
| `visible_weight_sum` | 11 个可见格的精确十进制加和。 |
| `total_minus_visible_weight` | `reported_total_weight - visible_weight_sum`，保留原图可见分布与总权重之间的残差。 |
| `catalog_constant`、`catalog_constant_matches_source` | 导入时本地曲库的定数及其是否与原图基准相等，仅供版本差异核对。 |
| `transcription_status`、`notes` | 转录方式和标题截断、难度消歧、基准差异说明。 |

长表中的 `delta_bin` 是原图列名；`absolute_bin = source_constant + delta_bin` 只是列位置换算。`visible_weight` 与主表相应格完全相同，不能视为该绝对难度点的原始投票人数。

## 分布完整性

截图仅能看到 −0.5～+0.5 的 11 列。75 行的可见格之和与“总权重”相差超过 0.55，不能全部用显示舍入解释。例如 Astral Quantization 的总权重为 1518.26，可见格之和为 1352.20，残差为 166.06。图中未提供这些残差的来源：可能存在未展示的分档、特殊处理或其他聚合规则，不能自行确定。

因此这里**不补齐缺失权重，不把可见格归一化成完整概率分布，也不从可见格重算主观定数替换“结果”列**。少数小幅负残差保留，它们可由格值显示精度产生。完整分布拟合或按票数估计置信区间，需要原问卷数据和权重定义。

## 映射与转录方法

先逐图查看，随后使用已有 minerU 环境中的 RapidOCR ONNX，在单线程 CPU 上按表格单元识别，保留原数字精度；再回看图片核对标题、难度、数值和特殊字符。数值修正包含 `∞`→`8`、漏掉的小数点、`111`→`1111`，以及多余百分号、空格，逐处记录在修正表中。OCR 临时产物不作为发布数据。

歌曲和谱面映射对照 `arcaea-b50/Resources/chart-constants.json` 与现有 songlist，不用近似曲名结果直接自动确认。专属谱名如 Red and Blue and Green、Singularity VVVIP、overdead.、PRAGMATISM -RESURRECTION- 和 Vicious [ANTi] Heroism 已对应到各自 BYD；同名的 8-EM、Third Sun、Rain of Conflict in a Radiant Abyss、Twilight Concerto、MEGALOVANIA (Camellia Remix) 等按标题和定数消歧到 ETR。La'qryma of the Wasteland 对应 BYD。`[X]`、`Ⅱ` 等 OCR 难识别标题也已核对。

仅一条原图基准与当前曲库不一致：INTERNET YAMERO FTR 在图中为 9.9，导入时曲库为 10.0。两者都保留，不将图中的 `9.952` 主观结果平移成新的数值。

## 使用方式与限制

```sh
python3 docs/benchmarks/validate.py
```

评估时按 `chart_id` 与单谱预测连接，目标使用 `subjective_constant`；报告匹配率、MAE、排序一致性及 FTR/BYD/ETR、原图分组的结果。无匹配谱面应列出，不静默删除。可分别对比背景修正前后估计，但此问卷没有独立的背景或耐力标签，不能据此证明某个背景系数或耐力定义成立。

本次数据没有加入训练。以后若用它选模型、调整经验参数或修正曲名特例，就必须记录这种使用，后续结果不能再称为对这组标签的独立盲测。这些谱面可能已在官方定数训练集中；新的主观标签不等于全新歌曲留出集。

目前没有未映射的谱面、空缺的可见数值或待确认的单个读数。仍待补充的是调查来源、日期、实际样本规模、加权与未获取定义，以及可见分布残差的解释。源图压缩、文字截断和人工转录仍可能带来错误，应保留源图与行号供复核。

## 本次候选对照

固定候选完成官方标签选型后，另行对照这 177 个主观标签，未用本表调参。结果为 [candidate-evaluation.json](candidate-evaluation.json)，逐谱预测为 [candidate-predictions.csv](candidate-predictions.csv)，实现与误差口径见 [0.41 报告](../model-041.md)。当前主观定数的歌曲留出 MAE 从 0.2078 变为 0.2128，没有改善；背景后的全量拟合 MAE 不能与留出误差混为一谈。
