# A 与 B CLI 使用手册

在仓库根目录运行 `./analyzer`。命令和参数名为英文；本手册说明每条命令实际做什么、读写哪些结果，以及怎样从 B 手序追到 A 定数。

## 1 先区分 A 和 B

| 部分 | 输入 | 输出 | 主要入口 |
|---|---|---|---|
| 判断层 | AFF、判断规则 | Source 对象、输入义务和判定时间窗 | `judgment` |
| B 执行层 | AFF、规则 | 具体手指、按下和释放时间、路径、重放结果 | `execution`、`run` |
| 原生需求层 | AFF、选定 B 手序 | 原生八项需求和局部证据 | `demands extract` |
| 当前独立 A | 与模型配套的测量指标、冻结 B 输入 | 定数、各项贡献、局部解释 | 当前服务的 `/api/a/`、离线 `point_details` |
| A 研究 | 冻结 AFF、B、开发标签、研究配置 | 提取结果、候选、消融和评估报告 | `a-study`、`a-refine` |

B 目前通过规则搜索手序，没有训练出的机器学习手序策略。A 训练的是指标到定数的映射。`demands extract` 的原生输出与独立 A 的特征合同不同，不能把八个原生数值直接冒充 A 所需的全部字段。

当前命令树没有 `a predict` 或 `model predict`。下面第 5 节给出已有的 A 查询方法。`model fit/evaluate` 是另一套原生校准接口，不能拿当前独立 A 模型直接调用它。

## 2 环境、配置和帮助

```sh
./analyzer --help
./analyzer execution --help
./analyzer execution sensitivity --help
./analyzer a-study --help
./analyzer a-refine --help
```

启动器默认使用 `/home/liptp/miniconda3/envs/minerU/bin/python`，可用 `ANALYZER_PYTHON` 覆盖，并将数值库设为单线程。它不通过 `config/app.json.python` 选择解释器。自定义应用配置放在顶层命令之前：

```sh
./analyzer --config /absolute/path/profile.json execution solve --file chart.aff
```

应用配置决定原生引擎、规则目录、数据目录等。当前模型由 `models/active.json` 选择；服务、工具和脚本应读取这个选择，不在源码中写死发布版本。

```sh
python3 - <<'PY'
import json
from pathlib import Path
selection = json.loads(Path('models/active.json').read_text())
model = Path('models') / selection['modelVersion'] / 'model.json'
print(model)
PY
```

引擎不存在或修改了 C++ 时再编译：

```sh
./analyzer build
```

`build` 统一使用 `clang++`，默认 `-j2`；资源不足时用 `./analyzer build -j1`。可用 `--compiler /path/to/clang++` 指定 Clang 路径，不再支持 GCC。`npm run configure` 和直接运行 CMake 也使用 Clang。

核心库和原生测试默认预编译公共 `json.hpp`，避免每个源文件重复解析完整 JSON 头文件。本机安装了 `ccache` 时自动启用，缓存放在 `build/ccache`，容量上限为 512 MiB，不修改全局缓存配置；它主要帮助恢复以前编译过的相同输入，首次编译仍需生成对象文件。可用 CMake 选项 `ARCAEA_ENABLE_PCH=OFF`、`ARCAEA_ENABLE_CCACHE=OFF` 分别关闭。Release 仍使用原有优化等级和严格浮点选项。

只改原生引擎时可运行 `./analyzer build --target analyzer-engine`；也可指定 `analyzer-server`、`analyzer-core-test`，或在 `--target` 后列出多个目标。省略 `--target` 时编译全部目标。运行完整测试前仍需编译相应测试、服务和共享库。

WSL 编译、批处理、回归前，先读本机 `/home/liptp/skills/wsl-runtime-guard/SKILL.md`，检查内存、swap、cgroup 和磁盘；从单任务开始。批处理建议 `--workers 1`。原生工作进程有独立进程组、超时和 128 MiB 单文件限制。

### 清理运行目录

运行 `./analyzer clear`，输入 `runs/` 下一级目录的编号。可以一次选多个，用空格或逗号分隔，例如 `1,3 5`。核对待删除的目录后输入 `yes`，命令会永久删除所选目录及其内容，包括其中受 Git 跟踪的文件。直接按回车可以取消。`runs/` 直属的普通文件和符号链接不会列入选项。

## 3 对一张 AFF 求 B 手序

可先运行 `./analyzer execution identify --file chart.aff --output constraints.json`，
只用 AFF 和规则联合识别敷判定候选与多指证据。`sharedCoverCandidates` 给出固定公共区域和候选点；
`necessaryMultiFingerEvidence` 与 `ergonomicMultiFingerOptions` 分别保留必要性和可选方案，
`freshDownObligations`、`holdActivationObligations` 保留不能省略的输入条件。
这些结果可以同时出现，不按对象数量强行给整段分类；完整执行仍由 `solve` 和 `check` 决定。
`bounded-incomplete` 表示识别额度耗尽，找不到候选也不表示无法敷判定。
普通 `solve` 自动运行这一步，并通过同一几何内核枚举共享静置候选，结果保存在 `affIdentification`。

人工启用的局部工具放在求解输入的可选 `supplement.tools` 字段中，按谱面单独提供。
CLI 用 `--supplement supplement.json` 读取该字段的内容。例如：

```json
{
  "tools": [
    {
      "tool": "single-hand-dual-arc",
      "segments": [
        {
          "id": "local-dual-1",
          "startMs": 1000,
          "endMs": 2000,
          "bindings": [
            {"source": "object-12", "finger": "L.index"},
            {"source": "object-13", "finger": "L.thumb"}
          ]
        }
      ]
    }
  ]
}
```

时间使用减去 `timeOriginMs` 后的 ExecutionPlan 毫秒；示例 Source ID 和时间须替换。
原生 `solve` 输入是 `{"beamWidth":12,"supplement":{"tools":[...]}}`。
`tools` 为可扩展列表，每个工具可列出多个 `segments`；当前注册 `single-hand-dual-arc`，未知工具报错。
每个蓝/红绑定支持 `source` 或同色 `sources` 数组，且求解段落必须包含绑定 Source 的完整时间范围；
当前不自动切开跨界 Source。段落只准许绑定的工具和对象，不授权其他时间、对象或手指。
白魔王的人工声明保存于 `config/execution-supplements/pragmatism-byd.json`：

```sh
./analyzer execution solve --file chart.aff \
  --supplement config/execution-supplements/pragmatism-byd.json --output plan.json
```

这个文件只提供人工工具范围和绑定，不提供接触轨迹或按下时序；自动求解仍须生成并验收它们。
输出保留 `supplement` 和展开后的 `techniqueInvocations`，独立 `check` 重验，二者不一致时报错。
不传补充字段时保持默认规则，不按曲名自动读取补丁。结尾敷判定继续通过 AFF 自动识别和搜索。

将 `analyzer_chart` 换成实际路径。输出 JSON 的父目录会由程序创建。

```sh
analyzer_chart='/absolute/path/chart.aff'
analyzer_work='runs/manual-example'

./analyzer judgment inspect --file "$analyzer_chart" --output "$analyzer_work/source.json"
./analyzer execution solve --file "$analyzer_chart" --output "$analyzer_work/plan.json"
./analyzer execution check --file "$analyzer_chart" --plan "$analyzer_work/plan.json" --output "$analyzer_work/checked.json"
./analyzer execution explain --file "$analyzer_chart" --plan "$analyzer_work/plan.json" --output "$analyzer_work/explanation.json"
./analyzer demands extract --file "$analyzer_chart" --plan "$analyzer_work/plan.json" --output "$analyzer_work/native-demands.json"
```

| 文件 | 先看哪些字段 |
|---|---|
| `source.json` | `objects`、`judgments`、`issues`、`timeOriginMs` |
| `plan.json`、`checked.json` | `report.status`、`report.coverage`、`report.issues`、`report.timelineAudit.ambiguities`、`fingerPolicy` |
| 同上 | `contacts` 是实际手指和路径；`measurements.cost.total` 是程序动作成本，`measurements.tail2s` 是片段压力 |
| `explanation.json` | Source、触点和手别的解释，以及仍未解决的技术必要性 |
| `native-demands.json` | 原生测量结果；不是独立 A 的定数预测 |

`check` 会从实际触点重新计算，不能靠输入 JSON 自带的“成功”、命中列表或低成本声明通过。`report.status=valid` 说明给定时刻和路径的重放符合当前规则；还应看手指使用规则、精度风险、解释完整性。它不证明打法最省力或符合所有玩家习惯。

`solve` 可设置 `--beam-width 1..64`、`--timeout`，默认分别为 12 和 0（无外部超时）。单谱和批量默认启用路线保留，可用 `--no-preserve-passing-routes` 只跑主路线。用 `--diagnostic-timings` 将阶段耗时写到 stderr。输出中的 `routePreservation` 包含逐路线及合计耗时。

原生时间通常相对 `timeOriginMs` 归一化；换回 AFF 原时间要加上这个偏移。`boundary-state --time-ms` 接收归一化执行时间，不能直接填视频秒数。

## 4 B 的修复、优化和批处理

`execution invoke --file chart.aff --plan plan.json --invocations local.json --output invoked.json`
显式调用局部 `single-hand-dual-arc` 打法。声明绑定归一化时间段、蓝红 Source 和同手食指／拇指，
仅豁免匹配事件的 E007；完整判定、染色、冷却、容量与同手几何仍须通过。
命令复用实际控制触点的路径和时钟，只生成声明中的手指分配；跨出声明窗口的触点需先拆段。
普通 `solve` 不自动调用此打法。声明格式和验收边界见 [打法说明](execution-techniques.md#explicit-local-single-hand-dual-arc)。

下面每条变换命令都接收 `--file AFF --plan PLAN --output RESULT`。计划输入支持普通 JSON 和 `.json.gz`。需要的实验开关由所用规则配置控制；部分操作默认关闭。

| 命令 | 用途 |
|---|---|
| `execution repair` | 有界地修复路径、进出手和缺失判定，保留未修复问题 |
| `execution complete` | 在必要性证据支持下补齐缺失输入 |
| `execution roles` | 在允许的边界上优化左右食指分工 |
| `execution handoffs` | 比较经验证的换手方案 |
| `execution entries` | 拆分离散按键与较晚的持续控制起点 |
| `execution legalize` | 通过既有触点内的局部路径补回持续判定 |
| `execution optimize` | 从同一原始输入比较多个结构变化 |
| `execution recover-inputs` | 在实际空隙中尝试恢复离散输入 |
| `execution route-windows` | 有界地比较双手局部路线；实验性操作 |
| `execution refine` | 对红线合法且触发连续时间窗黄线的局部片段统一精修，默认保留正常形状；`--strength small/normal/deep` 只控制预算 |
| `execution alternatives` | 验证某段重复是否存在交替反例，保留独立方案 |
| `execution boundary-state` | 观察既有完整重放时刻，额外必填 `--time-ms` |

例如：

```sh
./analyzer execution roles --file chart.aff --plan plan.json --output roles.json
./analyzer execution refine --file chart.aff --plan plan.json --strength normal --output refined.json
```

`disabled-by-rule`、`unchanged` 表示没有应用改进，即使命令退出码为 0。检查各操作自己的审计对象，如 `roleOptimization`、`trajectoryRefinement`。运动能量、速度等是声明的程序指标，不是人体能量或能力上限。

精修固定手指、触点身份与真实 down 时刻，允许经完整重放的释放余量优化；静止 Arc 起始不会因删点而消失。`watchdog-interrupted` 表示未完成，只保留此前完整验收的检查点；不得把中断结果纳入正常完成结果的严格镜像认证。具体合同见 [轨迹精修](execution-refinement.md)。

查看规则和开关：

```sh
./analyzer rules --group execution --json --output runs/execution-rules.json
./analyzer rules --markdown --output runs/design-rules.md
```

批处理入口：

```sh
./analyzer run --manifest data/corpus.json --output runs/manual-batch --limit 3 --workers 1
./analyzer run --resume runs/manual-batch
./analyzer execution audit --run runs/manual-batch --output runs/manual-batch-audit.json --details runs/manual-batch-details
```

`run` 默认执行判断、B、原生需求三阶段；只要前两阶段时可加 `--stages judgment execution`。它不训练 A，也不自动发布模型。`--limit` 限制所选输入列表的前 N 项，不是“再增加 N 项”；继续扩大范围应使用完整清单的新研究配置。

查看 `manifest.json` 的 `counts` 和每行状态。`unresolved`、`unsupported`、`error` 都留在总数中。恢复时输入、规则和配置必须匹配；改变规则应新建 run。`--fresh` 不能代替算法语义版本更新。

独立视频参考和便携导出：

```sh
./analyzer execution reference --run B_RUN --references DEVELOPMENT_OBSERVATIONS.json --output runs/reference-check.json
./analyzer execution export --run B_RUN --output runs/new-portable-interface --solver-snapshot FROZEN_SOLVER_DIRECTORY
```

参考对照描述逻辑手通道，不能自行补出不可见的物理手指。`export` 会重新构造 Source、重放计划，并导出可独立使用的证据；这些命令都不自动宣布完整 B 验收通过。

## 5 查询当前 A 定数

### 5.1 通过已有服务查询

`./analyzer serve --port 8796` 启动当前选择的模型。端口已被正式服务占用时，使用已有服务即可。

```sh
curl -fsS http://127.0.0.1:8796/api/a/model
curl -fsS --get --data-urlencode 'id=superambulance:future' http://127.0.0.1:8796/api/a/predict
curl -fsS --get --data-urlencode 'id=superambulance:future' http://127.0.0.1:8796/api/a/explain
```

独立 A 使用 `/api/a/model`，原模型接口 `/api/model` 仍描述保留的旧后端。`/api/a/charts` 列出当前覆盖情况；覆盖范围以当前快照为准。

预测结果重点看 `estimate`、`features`、`axisContributions`、`localSensitivity`、`imputedPopulationAxes`。各项贡献加截距必须等于定数；贡献不是“真实技能占比”，局部敏感度也不是因果效应。

`POST /api/a/predict` 支持 `{"chartId":"..."}`、`{"aff":"..."}` 或 `{"features":{...}}`。AFF 方式只查找精确匹配的冻结输入，未知 AFF 返回 422；它不会现场调用任意 B 版本补算新定数。特征方式必须提供模型所需全部字段，未知值用 `null`；它不能提供没有来源的片段解释。

### 5.2 离线读取当前冻结 A

以下脚本读取当前选择和配套快照，不启动服务、不训练、不改快照。它调用当前 A 已有的 `point_details`，并不是一个不存在的 `analyzer model predict` 命令。

```sh
./src/arcaea/app/python.sh - 'superambulance:future' <<'PY'
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path('src').resolve()))
from arcaea.model.independent import read, point_details
selected = read(Path('models/active.json'))['modelVersion']
folder = Path('models') / selected
model = read(folder / 'model.json')
if model['format'] != 'independent-a-model/1':
    raise SystemExit('The selected model is not an independent A bundle')
snapshot = Path(read(folder / 'deployment.json')['snapshot'])
chart_id = sys.argv[1]
record = read(snapshot / 'features' / (chart_id.replace(':', '--') + '.json.gz'))
print(json.dumps(point_details(record['features'], model), ensure_ascii=False, indent=2))
PY
```

这只对快照中已有的特征预测。对于新 AFF，应先声明、验证和冻结相应 B 及测量合同，再进入 A 研究；现阶段没有对任意 AFF 自动完成全部步骤并获得已验证独立 A 定数的单条命令。

## 6 固定 A 比较不同 B 手序

从第 2 节打印的结果取得模型路径，替换下列占位符。`FROZEN_B_RUN` 必须含 `plans/` 和 `judgment/`；开发合同须为冻结的 510 训练、100 验证记录。

```sh
./analyzer execution sensitivity \
  --run FROZEN_B_RUN \
  --contract DEVELOPMENT_CONTRACT \
  --model FIXED_A_MODEL.json \
  --output runs/new-sensitivity \
  --chart-id superambulance:future \
  --timeout 60
```

| 参数 | 含义 |
|---|---|
| `--chart-id` | 可重复指定；省略时比较合同内全部开发谱面 |
| `--limit` | 排序后取前 N 张；0 表示全部 |
| `--references` | 可选开发视频标注；只作报告，不选择手序 |
| `--max-alternatives` | 额外保留的换手候选数，0..4，默认 2 |

候选包括原手序、换手、落点及出发时机方案。每份不同计划都由原规则重新检查；A 的参数不重训。B 的推荐选择只看动作指标，不用 A 的定数或定数误差。推荐替代须至少改善一项受监测负担，并保持其他负担和精度风险不变差。

输出：`protocol.json` 保存固定模型、规则和样本；`report.json` 保存各候选、失败尝试、特征和贡献变化；`candidates.csv` 提供平表；`charts/<ID>/` 保存 AFF、Source、各份计划和单谱报告。重复完全相同的命令可恢复。候选分差仅覆盖实际搜索保留的方案，不是统计置信区间。

进一步拆解协调项：

```sh
./analyzer execution coordination-trace \
  --run runs/new-sensitivity \
  --chart-id superambulance:future \
  --output runs/coordination-trace.json
```

该命令读取前一步固定的 A，拆出交叉、交叉变化、相位、难段权重和最终协调贡献；同时重新检查“只换手别”“只改几何”“只改 x”“只改 y”的对照方案。需要配套的基线时间线快照和当前 floored-spline A。若原候选改变了路径时钟，对应因子会报告 `factor-not-applicable`，不会强行拼接。它不修改协调公式。具体算法见 [当前协调项说明](coordination.md)。

## 7 A 的研究命令

这些命令需要完整、可读取的父研究资料。目录被归档或输入文件已移除时，不能靠新建空目录恢复历史研究。

### 7.1 新研究与首次最终评估

| `a-study` 动作 | 用途 |
|---|---|
| `freeze` | 按当前研究实现的来源列表冻结输入、划分和合同；先核对来源配置 |
| `extract` | 串行提取待完成谱面；`--limit` 在这里表示最多提取多少张待处理谱面 |
| `refine-multi`、`refine-reading`、`refine-rhythm`、`refine-local-multi` | 对应的历史测量修订阶段 |
| `develop` | 训练和验证选型 |
| `retrain-coordination` | 用新的双手不均匀节奏项重训；须显式传入 `--contract`，只用冻结的 510/100 开发划分 |
| `finalize` | 对锁定候选作一次最终评估；会打开最终留出标签 |
| `explain` | 指定 `--chart-id`，输出指标与贡献解释，可加 `--output` |
| `report`、`status` | 生成研究报告或显示检查点 |

共同必填 `--directory`；`--replicates` 默认 200。`finalize` 至少需要 20 次重采样；`--resume-final` 只用于相同锁定候选与设置的中断恢复。已经用过的最终留出不能再拿来调参，也不能重新命名为新盲测。

```sh
./analyzer a-study extract --directory EXISTING_STUDY --limit 3
./analyzer a-study explain --directory EXISTING_STUDY --chart-id CHART_ID --output runs/a-explanation.json
```

协调项重训示例：

```sh
./analyzer a-study retrain-coordination \
  --directory runs/new-coordination-fit \
  --contract DEVELOPMENT_STUDY/contract.json
```

该动作默认读取 `models/active.json` 所选 A 及其部署输入快照，也可用 `--model MODEL/model.json`、`--snapshot SNAPSHOT` 显式指定。它复用冻结 B 的实际手别，改用 Source 标称节奏，移除协调中的空间交叉与交叉变化。其他原始指标保持不变；尺度、节点、缺失值预处理及全部系数只用训练集重拟合，验证集只评估，不打开封存输入。另拟合旧指标对照，用于核对训练设置。

`--limit N` 可先提取 N 张待处理谱面；同目录再次运行、不传 `--limit` 即续做。父模型、标签划分或参数变动时应使用新目录。结果包含 `model.json`、`report.json`、`predictions.csv`，报告分别列出全部开发社区标签与仅验证集的误差前十。该动作不修改线上模型选择。

### 7.2 已封存研究的开发续做

`a-refine` 只在已有训练和验证部分续做，没有 `finalize` 动作。

| 阶段 | 动作 |
|---|---|
| 准备与基础诊断 | `prepare`、`localize`、`calibrate`、`trace-audit`、`coverage` |
| 定位几何 | `aim-audit` |
| 协调几何、依赖、记忆 | `coordination-audit`；`dependency-audit/fit/report`；`memory-audit/fit/report` |
| Arc 参考 | `arc-reference-audit`；`role-context-audit/fit/report` |
| 多指 | `multi-evidence-audit/fit/report`；`multi-geometry-audit/fit/report` |
| 残差几何 | `residual-geometry-prepare/fit/report` |
| 爆发、耐力、进出手 | `burst-audit/fit/report`；`endurance-audit/fit/report`；`entry-audit`、`entry-preferred`、`entry-fit`、`entry-report` |
| 组合与整体验证 | `joint-prepare/fit/report`；`fit`、`resample`、`report`、`status` |

表中的 `audit/fit/report` 是三个完整动作名，例如 `memory-audit`、`memory-fit`、`memory-report`。

共同必填 `--directory`；准备和机制审计通常需要 `--parent`，应按 [开发续做协议](independent-a-development.md) 所述父阶段链路使用。`entry-fit` 使用 `--endurance-parent`。`--replicates` 默认 200；`--limit` 用于支持续提取的动作，不是所有审计都读取它。

```sh
./analyzer a-refine prepare --parent COMPLETE_PARENT_STUDY --directory runs/new-a-development
./analyzer a-refine localize --directory runs/new-a-development --limit 3
./analyzer a-refine status --directory runs/new-a-development
```

`a-study` 和 `a-refine` 的入口会记录进程文件；即使是 `status` 或 `explain`，也不要将它们理解成对目录绝无写入的接口。当前冻结 A 的普通查询优先用第 5 节。

### 7.3 原生模型校准接口

```sh
./analyzer model fit --run ACCEPTED_RUN --labels labels.json --calibration calibration.json --output runs/native-candidate.json
./analyzer model evaluate --run ACCEPTED_RUN --model runs/native-candidate.json --output runs/native-predictions.json
```

这两个动作要求 run 的 `bAcceptance.accepted=true`，并检查校准、模型与输入的判断和执行语义。全谱 `valid` 数量够多不会自动写入完整验收结论。当前独立 A 查询不走这个原生预测器。

`fit` 写候选，不修改 `models/active.json`。没有独立评估的拟合结果只说明训练内表现。

## 8 检查、退出码和排错

```sh
npm test
npm run test:research
npm run check:formulas
./analyzer test --list
```

还可选 `./analyzer test --suite native-core/product/model/research/browser/formulas/all` 中的单一 suite 名称。上面斜杠表示可选值，不能作为一个参数整体输入。

| 退出码 | 含义 |
|---|---|
| 0 | 命令成功或给定方案有效；不等于指标改进、模型有效或完整 B 验收 |
| 1 | 未解决、不支持、参考对照不符，或敏感度任务存在失败等 |
| 2 | 参数或运行错误 |
| 130 | 用户中断 |

| 现象 | 处理 |
|---|---|
| `Engine is missing` | 按资源限制构建引擎 |
| `disabled-by-rule` | 查看该操作的实验开关与当前 profile；不要改成功字段 |
| `Resume configuration ... differ` | 核对输入、参数和规则；有意改变条件时使用新目录 |
| A 缺少字段 | 按当前模型 `features` 提供全部指标，未知用 `null`，不要填 0 冒充测量 |
| AFF 查询 422 | 它不在冻结 A 输入中；不要拿原后端分数冒充当前 A |
| `B acceptance is required` | 使用正确的原生验收流程；独立 A 的查询和开发是另一条接口 |
| 超时、OOM、资源不足 | 保存日志和配置，确认本任务进程树退出；按 runtime guard 缩小任务后再运行 |

软件检查、规则合法性、指标是否符合实际能力、定数预测准确性，是四类不同证据。完整研究协议见 [A 研究](independent-a.md)、[开发续做](independent-a-development.md)、[架构](architecture.md) 和 [执行技术](execution-techniques.md)。
