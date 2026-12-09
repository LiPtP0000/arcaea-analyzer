# 手序求解器架构与运行笔记

这份笔记根据当前代码库中的实现（主要位于 `src/arcaea/execution/eda/`、`src/arcaea/execution/`、`src/arcaea/app/solve_all.py`、`rules/` 及相关说明文档），梳理当前手序求解器从读取 AFF 谱面到完成独立双视图终审、需求测量与全库并发调度的完整结构，并统一对齐当前实时仪表盘与遥测中的中文命名规则。

与早期按“粗布局 / 精细布局 / 轨迹布线”串行推进的草案相比，当前实现已经整合为一条围绕同一条原生时间轴执行的连续流程，并在外层由 **7 档多路线升级链** 统一保通：**设计展开与几何识别 → 全局布局（`global-pnr`） → [可选] 草稿耦合预修补（`draft-coupling`） → 合法性修复（`legality-eco`） → 运动优化（`motion-eco`） → [可选] 宏区替换（`macro-eco`）与宏区后运动精修（`macro-motion-polish`） → 双视图终审（`signoff`） → 负荷与人体工学测量**。

### 当前核心命名对照

| 维度 | 内部标识 | 当前中文命名 | 含义说明 |
| :--- | :--- | :--- | :--- |
| **路线（Profile）** | `mapped-release` | **蛇简化** | 默认映射释放路线，双视图通过即停止 |
| | `source-end` | **蛇保持** | 音弧驻留采用源端点（`_arcDwellUsesSourceEnd`） |
| | `incumbent-causal-repair` | **修复 I** | 复用前两路中更优基准草稿，仅做定向因果修补 |
| | `local-portfolio` | **多策略重搜I** | 开启局部组合重搜、多指运动优先与连续配额回放 |
| | `portfolio-causal-repair` | **修复II** | 上一步有改善时，对新基准执行定向因果修补 |
| | `alternate-release-portfolio` | **多策略重搜II** | 切换另一套音弧释放策略执行局部组合重搜 |
| | `alternate-causal-repair` | **修复III** | 上一步有改善时，再执行一轮定向因果修补 |
| **策略（Strategy）** | `two-index` | **双指** | 仅使用左右食指的常规搜索 |
| | `aff-required-segmented` | **AFF多指分区** | AFF 必要性证书证明需 3 指及以上时的分区搜索 |
| | `phrase-scoped-capacity` | **乐句多指配额** | 含合法人体工学额外指作用域的乐句配额搜索 |
| | `tool-scoped` | **工具授权多指** | 由显式 `supplement.tools` 声明授权的局部多指搜索 |
| **主阶段（Stage）** | `global-pnr` | **全局布局** / **复用基准草稿** | 乐句切分与束搜索，或沿用已有最佳草稿 |
| | `draft-coupling` | **草稿耦合预修补** | 合法化前针对长条抢色导致 `E006` 的联合回放修补 |
| | `legality-eco` | **合法性修复** | 扫描红线与越权缺陷、定向修补、局部窗口重排(PnR) |
| | `motion-eco` | **运动优化** | 红线清零后执行区域轨迹精修，消除黄区与急折返 |
| | `macro-eco` | **宏区替换** | 集群重排、跨候选窗口移植与局部精修 |
| | `macro-motion-polish` | **宏区后运动精修** | 宏区替换清零红区后，对残留黄区做二次轨迹优化 |
| | `signoff` | **双视图终审** | 原谱与水平镜像双视图独立全谱物理回放签核 |
| **阶段耗时口径** | `generation` / `legalityRepair` / `motionOptimization` / `finalSignoff` | **生成** / **合法性** / **运动优化** / **终审** | 完成榜按终选路线统计的 4 项阶段耗时 |
| **物件与缺陷** | `tap` / `sky` / `hold` / `arc` | **地键** / **天键** / **长条** / **音弧（蛇）** | 谱面四类基本物件 |
| | 红线缺陷 / 运动黄线区域 | **红区** / **黄区** | 仪表盘中 `总缺陷：红区 / 黄区` 的实时计数 |

代码中借用的几组工程缩写含义如下：
- **Elaboration（设计展开）**：把原始谱面转换为带有判定义务、手别要求、手指证书和投影视图的只读规格对象（`DesignSpec`）。
- **PnR（布局布线）**：同时确定每个物件由哪根手指接触、何时按下抬起，以及触点在时间轴上的连续移动路径。
- **DRC（设计规则检查）**：由 `DrcOracle` 执行的独立规则与时间轴重放检查，核验命中、消费、染色和物理连贯性。
- **ECO（工程变更）**：在全局初版手序生成之后，仅针对发现问题的局部时间窗和有写权限的触点做增量修改与重验。
- **Signoff（终审签核）**：完全不依赖求解过程中间报告的独立最终验收阶段。

---

## 一、问题边界与核心原则

### 1.1 手指集合与硬件容量上限

求解器面向平板多指环境（配置位于 `rules/execution.json` 的 `profile` 字段）：

- **基准双指**：左食指 `L.index`、右食指 `R.index`。
- **辅助手指**（按生成与同代价排序优先级排列）：左/右拇指 `L.thumb / R.thumb`、左/右中指 `L.middle / R.middle`、左/右无名指 `L.ring / R.ring`。
- **并发上限**：任意时刻同时接触屏幕的物理触点数上限为 `maximumSimultaneousContacts = 5`。

辅助手指不能因为“双指搜索没找到解”就自动启用。除了基准双指外，任何额外手指都必须有前置条件支持：要么来自 AFF 原生推导的必要性或人体工学证书（`finger_grants.cpp`），要么来自用户随请求显式传入的局部执行工具声明（`supplement.tools`）。如果在真实谱面中遇到 6 键同时按下的无滑键多押包，求解器会在 5 指合法方案的基础上保留第 6 个按键的物理需求并输出容量超限诊断（`E004`），不会通过删除按键来凑出合法结果。

### 1.2 三项核心设计约束

1. **上游声明不作为合法依据**
   接触记录中的 `sources`、`pressSource` 或局部预测标记只用于辅助搜索和候选排序。任何阶段要确认某个计划是否成立，都必须把实际接触路径和起止时间交给独立重放器（`DrcOracle` / `timeline`）重新计算消费与命中。
2. **游戏合法性（红区）与运动审查（黄区）分开**
   - **红线 / 红区（`redLineClear`）**：涵盖 `E001–E007`（`E001漏判`、非法手指、非连续路径、超容量、`E005同指重叠`、`E006红弧/错色`、`E007换手违规`）、`J001–J010`（判定与输入规则）、`T001`（多押拆成未授权滑键）、`辅指越权(Scope)` 以及逐事件`染色歧义`（`ambiguities`）。红线全部归零才算游戏物理合法。
   - **黄线 / 黄区（`yellowLineClear`）**：由 `review_route_motion` 按公开固定尺度检查连续运动峰速、时间窗位移与短窗折返距离。黄区用于筛选高速或急折返动作，本身不属于游戏判定规则。
3. **主验收协议与可选鲁棒性诊断分离**
   最终验收采用 `eda-signoff/2`，只检查原谱与水平镜像两个未施加人为扰动的完整重放结果。触摸区稳定度（TA ≥ 0.995）和 6 方向局部时空扰动仅作为可选的离线诊断项（`includeRobustnessDiagnostics: true`），不参与否决主验收。

### 1.3 底层物理与判定公理摘要

- **坐标与相机投影**：判定采用归一化平面坐标（`affXScale = 850`、`affYScale = 450`、`affYOffset = 100`）。地键轨道中心位于 `0.5 * lane - 0.75`，半宽 `0.25`，纵坐标上限 `(1 + 4.5 * 0.4) / 8.5`；音弧与天键半宽 `rx = 1.9 / 8.5`、半高 `ry = 2.5 / 8.5`，低空物件（`y <= 5.5 / 8.5`）允许上方更高触点覆盖。在含 `enwidencamera` 等场景变化的谱面上，`MotionFrame` 通过 `rates::project` 将触点坐标投影到固定屏幕空间后再计算运动速度与能量。
- **连接图与长条可用窗（`J001–J005`）**：BPM ≥ 256 时按折半规则计算物量并乘以密度系数；负/零密度或零 BPM 直接标记为未建模（`J008`）。同类型音弧满足横向差 `< 0.1`、纵向精确相等、时间差 `< 10ms` 即构成判定连接，同色连通分量构成颜色组（Color Group）。含变速、停顿或倒流时，连续物件可用窗口由滚动原函数 `primitive` 与判定窗求交得出，保留合法的尾后窗口；`noinput` 非黑线音弧作为辅助几何体保留，参与灰蛇释放判断。
- **离散消费、Designant 模式与长条激活（`J006 / J007`）**：离散按键目标窗口为大 Pure $\pm 25\text{ms}$（游戏消费窗口为 $[-120\text{ms}, +100\text{ms}]$），单次真实按下（最小驻留 `8ms`）至多消费 1 个离散物件（包含 Designant 模式下的零分输入；全库运行时，含 `designant` 音弧的谱面会自动展开为 `[正常]` 与 `[异象]` 两套独立谱面求解）。消费优先级为：时间更早优先；同刻时天键优先于地键；但未激活的长条会阻塞同刻及更晚的天键。长条必须由落点位于当前判定盒内的真实按下激活；激活状态在抬手后保持，允许后续其他手指接管或拖入覆盖；单 tick 的长条同样保持长条判定窗口，不转化为地键。
- **全局染色状态机与 `E007`（`J010 / E006 / E007`）**：每张谱面中每个颜色同时最多绑定 1 个持有触点。多触点竞争时按先起手音弧优先、最老触点优先分配；同一步内出现同龄触点竞争或异色共用最老触点竞争时，记录逐事件染色歧义（仅在单步内去重，不跨灰蛇区间合并）。当任意两段在场异色音弧（含 `noinput` 辅助蛇）欧氏距离严格小于 `200 / 850` 时，解除对应颜色绑定。非灰蛇状态下同色颜色组正常结束时，若处于冷却则清除冷却，否则授予 1 枚全局保护 Token；有色触点抬手时若存在保护 Token 则消耗之，否则触发 `1000ms` 冷却。`E007` 在每个实际消费到的音弧判定瞬间检查 `nativeColorReleased`：未消染时，color 0（蓝）归左手、color 1（红）归右手；已消染时允许任意手指；一旦分离立即恢复固定手别约束。未产生得分判定的误触获取同样进入染色账本，用于追溯后续 `E006` 阻塞。

---

## 二、求解器流水线与 7 档路线升级链

整个求解过程由 `src/arcaea/execution/eda/flow_driver.cpp` 中的 `run_eda_flow` 与 `run_eda_attempt` 统一调度。

### 2.1 单次尝试内部流水线（`run_eda_attempt`）

```mermaid
flowchart TD
  AFF["AFF 谱面与可选 supplement.tools"] --> ELAB["1. 设计展开 elaborate 与 AFF 几何识别 identify_aff_constraints"]
  ELAB --> PNR["2. 全局布局 global-pnr（或修复路线复用基准草稿）"]
  PNR --> DRAFT["初版物理草稿 nativeInitialDraft"]
  DRAFT -->|"红区未清 & 多策略重搜触发长条抢色 E006"| DCOUP["2.5 草稿耦合预修补 draft-coupling"]
  DCOUP --> LECO["3. 合法性修复 legality-eco"]
  DRAFT -->|"红区未清"| LECO
  DRAFT -->|"红区已清"| MECO_CHECK{"黄区是否清零?"}
  LECO -->|"红区已清"| MECO_CHECK
  LECO -->|"红区未清"| MACRO_ECO["5. 宏区替换 macro-eco"]
  MECO_CHECK -->|"是"| EARLY["直接跳过精修 early-accept"]
  MECO_CHECK -->|"否"| MECO["4. 运动优化 motion-eco"]
  MECO -->|"仍有红/黄区"| MACRO_ECO
  MECO -->|"均已清零"| SIGNOFF["6. 双视图终审 signoff 与需求测量 demands"]
  MACRO_ECO -->|"红区已清但仍有黄区"| MPOLISH["5.5 宏区后运动精修 macro-motion-polish"]
  MACRO_ECO -->|"其余情况"| SIGNOFF
  MPOLISH --> SIGNOFF
  EARLY --> SIGNOFF
```

### 2.2 7 档多路线保通升级链（`preservePassingRoutes`）

开启 `preservePassingRoutes`（且非 `nativeDraftOnly`）时，`run_eda_flow` 会按序推进最多 7 条路线，**一旦某条路线通过双视图终审（`softwareAccepted == true`）立即停止**：

1. **蛇简化（`mapped-release`）**：默认映射释放路线；绝大多数常规谱面在此直接通过。
2. **蛇保持（`source-end`）**：若蛇简化未通过，切换音弧驻留至源端点（`_arcDwellUsesSourceEnd = true`）重跑。
3. **修复 I（`incumbent-causal-repair`）**：若前两路均未通过，从两者中选出更优的现行最佳方案，跳过全局重搜（`复用基准草稿`），在开启 `_localPortfolio`、`_multiMotionFirst`、`_replayContinuousQuota` 且限定 `_directedOnly = true` 的条件下直接做定向因果修补。
4. **多策略重搜I（`local-portfolio`）**：沿用现行最佳对应的音弧释放策略（蛇简化或蛇保持），启动完整的局部组合重搜，并将现行最佳接触作为 `alternate_contacts` 传入宏区替换以支持跨候选窗口移植。
5. **修复II（`portfolio-causal-repair`）**：仅当“多策略重搜I”严格优于原最佳时执行，复用新基准草稿再做一轮定向因果修补。
6. **多策略重搜II（`alternate-release-portfolio`）**：若仍未通过，在蛇简化与蛇保持之间取反，用另一套音弧释放策略执行第二轮局部组合重搜，同样携带当前最佳接触供跨候选窗口移植。
7. **修复III（`alternate-causal-repair`）**：仅当“多策略重搜II”严格优于原最佳时执行，复用新基准草稿做最后一轮定向因果修补。

**候选比较与预算规则**：
- 多路线之间的优劣按严格字典序元组比较：`(未通过终审, 红区未清零, 规则错误数 + 漏判数, 辅指越权未合规, 黄区数量)`；若平局则保留现行最佳。
- 每条路线各自拥有独立的操作计数预算 `WorkLimits`（`maximumReplayChecks`、`maximumStageReplayChecks`、`maximumProbeChecks`、`maximumCheckpoints`，可由 `workScale` 在 `1..16` 倍之间缩放）。原生搜索不以墙钟秒数强行截断，保证不同负载下结果可复现。
- 结果中的 `routePreservation` 记录终选路线 `selectedProfile` 以及每条已尝试路线的阶段快照、耗时与预算消耗。

---

## 三、前置准备：设计展开、几何识别与宏切分

### 3.1 设计展开、三轨手指授权与 4 种排指策略

`elaborate()` 构建 `DesignSpec`，整理离散/长条激活义务（`InputDuty`）和音弧手别约束（`ArcResponsibilityFact`），并结合以下两类授权决定策略路由：

1. **三轨多指证书（`derive_finger_grants` in `finger_grants.cpp`）**：
   - **Track 0（数学必要下界）**：涵盖无滑键多押包（`2ms` 内需独立按下的离散键）、单调矩形二分证明无法触发灰蛇释放且无多余保护的连续染色锁包（`contiguous-color-control-and-downs`）、以及多次离散按下迫使染色抬手超过保护 Token 上界的保护预算下界（`protection-budget-excursion-bound`），证明在特定时间窗内至少需要 3~5 指。
   - **Track 1（人体工学并发占用，主要限拇指，特定 4 长条支持中指）**：包括持续重叠 ≥ `150ms` 的空间分离连续物件（`ergonomic-sustained-overlap`，最多 4 指）、`25ms` 离散包内并发连续加离散占用（`ergonomic-concurrent-occupancy`），以及已认证辅助指沿同色后继音弧无中断续持的闭环授权（`carrierClosure`）。对于 4 条持续重叠长条构成的特定区间，会进一步提取共享中指长条及其有效窗口（`shared_middle_hold_sources` / `shared_middle_hold_windows`）。
   - **Track 2（人体工学时间竞争，仅限拇指）**：包括紧密双押跨中线交替链（`ergonomic-chord-alternation`）和同手高速轮指消除双指纵连或反手红线（`ergonomic-fast-roll`）。仅当所有双指方案均触发红线且同手食/拇指轮指代价显著更低时签发。
   - 单手双蛇局部特例（`dual_arc_certificates`）只记录候选信息，**实际豁免 `E007` 必须依赖显式工具声明**。
2. **显式工具绑定（`validated_technique_invocations`）**：
   - 支持 `single-hand-dual-arc`（在有限归一化时间窗内，将指定蓝/红音弧显式绑定到同手食指和拇指，仅在有实际重叠见证时豁免 `E007`）和 `fixed-hold-arc-hands`（将指定长条与对应区间内的得分音弧分别固定到左右食指）。任何工具绑定都不会从曲名或几何证书中自动触发。

**4 种排指策略路由**：
- 存在必要性多指证书（`minimumDistinctFingers > 2`）→ **AFF多指分区（`aff-required-segmented`）**，`mode = 1`；
- 否则若存在显式工具绑定 → **工具授权多指（`tool-scoped`）**，`mode = 1`；
- 否则若存在合法的额外指作用域（`eligible_extra_sources` 非空）→ **乐句多指配额（`phrase-scoped-capacity`）**，`mode = 1`；
- 其余情况 → **双指（`two-index`）**，`mode = 0`。

### 3.2 AFF 前置几何识别

`identify_aff_constraints()`（`src/arcaea/execution/aff_identify.cpp`）在不查看任何规划结果的前提下，从源几何提取两类可共享操作：

- **固定点联合覆盖（`stationary_cover`）**：对有时间重叠的长条和单调缓动音弧（支持同色多物件组合），在其判定盒向内收缩 `1 - spatialRadiusFraction = 0.90` 后求空间交集。交集非空说明单根手指静止在该点即可同时覆盖多个物件。混色组合可记为几何事实，但不会绕开 `E007`。
- **音弧顺带覆盖长条后缀（`detect_arc_hold_covers`）**：检查非辅助音弧在经过某个长条的 tick 判定窗时，其自身轨迹是否已落在该长条判定盒内。若是，则记下被覆盖的长条后缀 tick 列表与校验时间边界，供全局布局构造“激活长条后转由音弧顺带完成”的候选。

### 3.3 动作原语与乐句宏切分

进入搜索前，求解器将底层物件编排为两层结构：

1. **动作原语图（`synthesize_macros` in `action_synthesis.cpp`）**：拆解为 `Down`（离散按下或长条激活）、`Corridor`（连续通道及中途离散键前后缀碎片）、`Dwell`（固定点驻留）与 `Handoff`（重叠或断口交接）四类 `RegionMacro`，并通过 `requires`、`excludes` 与 `state_dependencies` 约束。
2. **乐句宏切分（`partition_phrases` in `phrase_macros.cpp`）**：按主时间组拍号与 BPM 构建 `MusicalGrid`（零速或负速停顿段暂停推进规划小节），用动态规划切分为互不重叠、长度为 2 的倍数小节（默认目标 4 小节，最多 16 小节）的 `PhraseMacro` 序列，折叠纯空白区间，记录跨界携带 `incoming_carry / outgoing_carry`，并通过 `associate_closed_phrases` 登记严格原生等价（`native_equivalent`）的封闭乐句平移或水平镜像复用关系。
3. **乐句内投影（`project_phrase_actions` in `phrase_actions.cpp`）**：将跨乐句复合 `Dwell` 投影到单个乐句自管子集，并为同起手时刻的长条 + 音弧组合预先合成共点按下的联合 `Dwell` 候选。

---

## 四、全局布局（`global-pnr`）

`run_global_pnr()` 调用 `search_phrase_layout()`（`phrase_pnr.cpp`）与 `search_with_proposals()`（`pnr_beam.cpp`），沿乐句顺序从头到尾推进一条连续的状态前沿。

### 4.1 跨乐句的单一连续前沿

`PhraseFrontier` 携带着一组 `PhraseAlternative` 状态从第 0 个乐句向后推进：

- 穿过乐句边界时，完整保留未抬起触点 `active`、已结束触点链表 `Trace`、长条激活记录、跨窗口携带的 `HoldTail`、以及增量原生时间轴检查点 `replay_checkpoint`（包含真实染色持有者、冷却到期时间与保护 Token）。
- 已进入边界之前冻结时刻（`seam`）的进行中触点锁定前缀几何（`frozen_route` / `frozen_through`），后续乐句只能延续未冻结尾部或按规则结束。
- 若某乐句未把红区清零，前沿不会丢弃，而是带着实际物理轨迹和未解决缺陷继续向后推进，交由后续乐句或合法性修复处理。

### 4.2 拥塞索引、配额索引与双池剪枝

- **拥塞与配额索引（`PnrContext` in `pnr_context.cpp`）**：单谱初始化时一次性建立 `CongestionIndex`（覆盖异色音弧近距、同色冷却窗内后继音弧、非辅助长条、额外指证书区间与显式工具区间）以及 `down_quotas` / `continuous_quotas`（离散与连续多指配额区间）。在分区模式（`mode = 1`）下，无风险简单数据包自动缩小束宽（离散包 4、连续包 6）以节省算力，进入风险包立即恢复完整束宽（默认 12）与全部联合偏移构造。
- **联合数据包与约束收紧**：
  - 按 `coupled_packet` 聚拢间隔 $\le 2\text{ms}$ 的物件、邻近起手连续物件与**点锁**（`point_lock_arcs`）物件。
  - 收紧布局冷却与无名指约束；限制 `HiddenHoldCover` 的激活前提并严格校验长条激活时刻，避免非法提前释放。
  - 引入 `HoldTail` 机制，允许长条尾部安全跨越证书边界延续，避免边界截断造成漏判或越权。
  - 开启多策略重搜（`_localPortfolio`）时，同步启用 `_multiMotionFirst`（在多指区域优先考虑运动质量）与 `_replayContinuousQuota`（将连续配额候选送入原生前缀 Scope 检查）。
- **双池剪枝（`BeamPool::Exchange` vs `Conservative`）**：在必要性多指区间或检测到 `HiddenHoldCover` 时，同步维护动作交换池（鼓励换手与顺带覆盖的紧凑解）与保守稳定池（额外保留至少 1/4 槽位，优先低错手获取、少任务交换、食指主导的历史）。剪枝时按物理拓扑签名限制同类变体数量，并强制保留至少一半常规（非复合 `Dwell`）历史。

### 4.3 前缀重放、因果反馈重搜与乐句重试

- **原生前缀重放（`NativePrefixReplay`）**：在跨异色空档重入点与异色起手盒重叠点调用 `replay_timeline_checkpoint` 做增量原生重放，将真实前缀错误与错手事件直接写回状态评分。
- **乐句内因果反馈重搜与多策略重试**：若乐句末尾仍有原生错误或新漏判，首先基于 `causalEvents`（未得分的 `actual-dye-acquisition`、同刻音弧优先歧义、冷却清零后蛇尾漏判等）在当前乐句入口原地重搜；对含长条的乐句额外对比原生框边界窗口起手（`native-box-window`）。在多策略重搜模式下，出现新漏判或缺陷的乐句还可从真实入口切换释放位置、连续预裁剪和获取优先级进行重试。
- **封闭乐句模板复用（`replay_phrase_template`）**：对标记 `reuse` 的封闭乐句，按平移或水平镜像变换前驱乐句内部接触并接到当前真实入口执行完整边界重放，校验无新增红/黄区才直接采纳，否则回退常规搜索。

全局布局结束时，用实际重放出的 `physicalInputConsumptions` 重写每条接触的 `pressSource`，确保草稿不带过时的规划预测标签。

---

## 五、草稿耦合预修补（`draft-coupling`）与合法性修复（`legality-eco`）

### 5.1 草稿耦合预修补（`draft-coupling`）

在多策略重搜（`_localPortfolio`）下，如果初版草稿黄区已清但存在 `E006红弧/错色` 且谱面包含长条激活，`flow_driver` 会在进入合法性修复之前先执行一次轻量的**草稿耦合预修补**（`macro_replace_layout`，设置 `_draftAcquisitionOnly = true`、`_directedOnly = true`、`maximumMacroReplacements = 4`）：当某个静止长条抢占了同色音弧的染色权、导致物理在场的辅助触点拿不到原生判定信用时，先联合回放长条与音弧姿态，避免后续合法性修复把“暂无见证职责”的辅助触点过早删掉。

### 5.2 缺陷提取、因果归并与回放预算控制

进入 `legalize_layout_seed`（`src/arcaea/execution/eda/eco_pnr.cpp`）前，先由 `remove_unused_auxiliary` 清除既无离散输入/长条激活、也无有效得分或染色获取的空辅助触点。随后基于独立 DRC 报告建立优先修复队列（`eco_pnr_targets.cpp`）：

- `辅指越权(Scope)`（`finger-authorization`，最高优先级，并记录配额违规的最早观测时刻以便定向裁剪或交接）；
- `E006红弧/错色` / `E007换手违规` / `染色连锁`（`dye-cascade`：逆向追踪 `timelineAudit.dye` 找到 `acquire` 或 `cooldown-start` 根源事件，合并同源触发的 `E007` 与 `E006`）；
- `染色歧义`（`dye-ambiguity`）；
- `缺按下事件`（`missing-down`） / `missing-hold-activation` / `E001漏判` / `T001`。

在多策略重搜模式下，合法性修复会约束单目标和单次扩窗的回放开销；一旦某次提交把剩余缺陷数降到历史最低之下，动态补回部分阶段回放额度（上限为额外 1 个阶段额度或 `1024` 次回放取较小者），确保有进展的修复不被过早截断。

### 5.3 两阶段修复：定向修补与局部窗口重排(PnR)

每个缺陷在最多 3 档扩窗幅度（基础边距 `120ms` 逐倍扩大，总跨度受 `maximumLegalityWindowMs` 限制，默认 `5000ms`）下按序尝试：

1. **定向修补（Directed Candidates）**：
   - **授权、配额边界与角色回收**：将未授权辅助指承载的音弧或长条归还食指（`restore_base_arc_roles`、`graft_unauthorized_arc`、`transfer_unauthorized_hold`）；拆分或重配多押辅助键（`separate_auxiliary_down`、`redistribute_excess_downs`、`offer_four_down_base_carriers`）；针对配额边界掉出，执行前缀释放、见证长条延展或边界交接（`repair_scope_edge`、`extend_witnessed_hold`）——例如激活中的长条在配额边界掉出时，保留原拇指至边界，再把剩余原生 tick 窗拟合进同手食指（含正在追踪音弧的同手食指）的现有职责间隙。
   - **漏按、长条激活与音弧顺访恢复**：在空闲间隙或职责空档中恢复离散按下（`recover_discrete_down`、`recover_down_between_duties`）；从同手音弧延续或空闲段恢复长条激活（`activate_hold_with_arc_continuation`、`activate_hold_from_idle_gap`、`recover_hold_activations`）；为已激活漏 tick 长条或漏判音弧构造食指顺访路径（`cover_activated_hold_gap`、`cover_missing_arc`、`visit_open_arc_window`）；支持承担长条的基准食指顺访离散短音弧，并在恢复音弧访问时同步修复同手长条跨度（`repair_hold_arc_visits`），在观测到的命中、输入、激活与染色时刻之间拟合连续路径后整谱重放。
   - **染色、重入与多指接管修复**：提前地键下落或提前手指入场（`advance_ground_down_to_arc`、`advance_required_entry`）；误触前临时抬手重入（`reset_opposite_dye_before_arc`）；空闲段避让异色盒（`avoid_dye_on_idle_span`）；避免长条占色或终端多余染色（`avoid_hold_acquisition`、`avoid_terminal_acquisition`、`prevent_causal_tail_acquisition`）；灰蛇释放后若发生同指重入抢色，合并同指两段并把重入点移入目标色专属盒内（`bridge_same_finger_release`）；桥接至下一次保护/消染、转移音弧获取或双拇指连续接管（`bridge_causal_dye_release`、`transfer_arc_acquisition`、`continue_thumb_pair`）；以及微调染色歧义入场（`ambiguity_placements`、`propose_acquisition_eco`）。
2. **局部窗口重排(PnR)（`replan_pnr_window`）**：
   定向修补未果时，向右封闭跨右边界连续义务（`close_pnr_window_right`，必要时 `split_crossing_index` 切分跨窗食指），调用与全局布局同一套 `search_notes_pipeline` 内核重搜。候选按 `(窗内缺陷数, 接合点染色/冷却/保护失配数 dye_mismatches)` 排序，并在多策略重搜下保留原接触同刻先后序；染色类缺陷还可向右寻找自然空闲点（`next_idle_join`）执行后缀接缝搜索，要求接合点活跃触点、冷却、保护和长条激活状态完全一致（`compatible_suffix_state`）。

### 5.4 读写锥与原子提交门禁（`EcoCone` & `commit_eco_components`）

任何修改均须经 `legality_cone` 划分写权限（`PhysicalEdit` / `PathOnly` / `ReleaseOnly` / `RemoveOnly`），并由 `commit_eco_components` 在整谱完整原生重放（含 `EcoCommitCache` 去重）下校验不可回退不变量：保留全部已有命中、离散消费与长条激活；不新增规则错误或染色歧义；辅指策略与同手几何不恶化，增量过渡峰速不升高；染色局部窗修复满足 `zipper_dye_progress` 时允许分步推进；若清除了红区但增加了黄区，先暂存为 `deferred`，仅在无更干净方案时提交。合法性修复结束后若存在超过 5 指容量的 6 键无滑键包，由 `preserve_unsupported_six_packet_inputs` 诊断性补入第 6 键。

---

## 六、运动优化（`motion-eco`）、宏区替换（`macro-eco`）与宏区后运动精修（`macro-motion-polish`）

### 6.1 连续时间运动黄区检查（`review_route_motion`）

位于 `src/arcaea/execution/motion.cpp`。在 `MotionFrame` 固定屏幕投影下，将每根手指的接触段与接触间直线自由转移拼成连续分段线性路径并合并共线节点。基于公开参考尺度 $r_x = 1.9 / 8.5 \approx 0.2235$、参考相位 $\phi = 20\text{ms}$、触发峰速 $v_{\text{trig}} = r_x / \phi \approx 11.1765\text{ coord/s}$，解析求解三项指标：

1. **瞬时峰速**：真实速度 $v > v_{\text{trig}}$ 触发 `peak-speed`；
2. **时间窗位移**：$w \in \{20\text{ms}, 100\text{ms}\}$ 下 $|p(t+w) - p(t)| > v_{\text{trig}} \cdot w$ 触发 `window-displacement`；
3. **短窗急折返**：仅在 $w \in \{20\text{ms}, 40\text{ms}\}$ 下检查折返距离 $R(t, w) = \frac{L(t, t+w) - |p(t+w) - p(t)|}{2} > 0.90 \cdot v_{\text{trig}} \cdot \frac{w}{2}$ 触发 `acute-reversal`。

将相邻触发区间合并并向前后各扩 $\phi$ 构成 `yellowRegions`（黄区）。若红区已清且黄区为 0，直接 `early-accept` 跳过运动优化。

### 6.2 运动优化：区域轨迹精修（`refine_layout_seed`）

仅当红区已清零时进入 `eco_motion.cpp` 与 `macro_eco.cpp`，综合使用定向运动算子与宏窗口平滑：

1. **定向运动算子**（附遥测中文名）：
   - **长条尾部移交主指**（`macro-hold-tail-release-to-base`）：将导致高速峰速的辅助指长条后段平稳转给同手基准食指并提前释放辅助指；
   - **交叉蛇原生带重排**（`macro-crossing-arc-native-band`）：针对水平持续交叉双蛇导致的短窗急折返，提前预备纵坐标并在各自色盒不重叠侧收窄横幅；
   - **职责时窗拟合 / 区域轨迹简化**（`native-duty-window-fit` / `native-region-trajectory-simplification`）：围绕黄区利用实得命中时刻重新拟合或简化连续路径；
   - **主指超速修补 / 借用空闲段缓速逼近**（`native-base-speed-repair` / `native-speed-repair-idle-approach`）：收缩接触起点至静止尾段的快速接近段，或借用接触后空闲时间延展离开段；
   - **离散空中移指优化 / 离散打击重定时**（`native-discrete-air-transfer` / `motion-discrete-retiming`）：在原生时间窗与盒内微调单个离散按下，或将连续一串离散打击联合重定时；
   - **接触内跳变平滑 / 急折返拐点圆滑**（`native-motion-jump-smooth` / `round-native-reversals`）：平滑接触内部尖锐折返与跳转；
   - **自由移指换手/截短 / 自由移指职责重配 / 自由移指端点微调**（`native-free-transfer-swap-or-trim` / `free-transfer-duty-reassignment` / `motion-free-transfer-endpoint`）：将职责转给空闲合规手指、裁剪多余空闲首尾、或微调自由转移与得分转移端点；
   - **约束运动收缩**（`constrained-motion-contraction` / `contract_motion_witness`）：在实得命中交集约束内收缩局部路径；
   - **同手跨度长条挪位 / 长条空中入指调整 / 运动断口切分**（`hold-position-within-same-hand-span` / `native-hold-air-entry` / `native-motion-gap-split`）：在允许盒内挪动静止长条、延迟无前序点击的长条入场时刻，或在无原生义务间隔处将长食指接触拆分为提前释放再重入。
2. **基于动作宏的局部窗口平滑（`repair_layout_seed` in `macro_eco.cpp`）**：
   围绕 `yellowRegions` 构造 `EcoCone`（冻结窗外路径与正常区域 `frozen_exterior`），通过 `window_recipe` 按序尝试共同静置（`Stationary`）、盒约束最小运动能量平滑（`Smooth`）、利用源可用窗展宽时长（`Widen`）以及 `MacroKind::Handoff` 切分/重定交接时刻。每次提交经 `commit_eco_components` 原子校验，并要求综合质量元组（红线错误与歧义、漏判、黄区数、峰速、运动能量）严格改善且双视图职责不退化。

### 6.3 宏区替换（`macro-eco`）与宏区后运动精修（`macro-motion-polish`）

若合法性修复未能清零红区，或运动优化后仍残留黄区，进入 `macro_replace_layout`（`eco_pnr.cpp`，独立隔离回放预算）：

- **跨候选窗口移植（`live-alternate-window`）**：在多策略重搜传入了早先候选路线 `alternate_contacts` 时，若两条路线在某组连续接触的两端均处于空闲边界，可直接整组移植早先路线片段，并在原谱与镜像双视图上重放后缀校验。
- **宏区集群重排**：将剩余红线缺陷（`红线集群`）或剩余黄区（`运动黄区`）聚簇为更大时间窗（外扩 `400ms / 900ms` 衬垫，单窗上限 `8000ms`，最多尝试 8 个宏窗口），临时关闭拥塞降宽并将束宽提高到至少 `24`，调用 `replan_pnr_window` 或定向接触/长条-音弧共享修补（含允许盒内挪动静止长条以与音弧共享触点）做局部重排。
- **双视图准入与二次精修**：宏区替换提交前即执行完整 `signoff` 验证双镜像一致性（即使其他配额违规仍未清零，也保护双视图既有的同手几何指标不退化）。若宏区替换成功清零红区但仍残留黄区，`flow_driver` 会紧接着进入 **宏区后运动精修（`macro-motion-polish`）**，再运行一轮深度 `refine_trajectory` 消除剩余黄区。

---

## 七、双视图终审（`signoff`）、需求测量与全库并发运行

### 7.1 独立双视图终审（`signoff`）

位于 `src/arcaea/execution/eda/signoff.cpp`，是唯一决定 `softwareAccepted` 的终审模块：

1. 将输出裁剪为纯物理手序（仅保留接触起止时间、手指名称、路径节点和经独立校验的 `techniqueInvocations`），去掉所有上游附加报告；
2. 分别独立构建**原始谱面视图（`original`）**和**水平镜像视图（`mirror`：`x -> 1 - x`、`lane -> 5 - lane`、`color 0 <-> 1`、`L <-> R`）**；
3. 在两个视图上各自重新执行 `elaborate`、`DrcOracle` 完整时间轴重放、`SupportTrace` 实际消费重建（重新绑定 `pressSource`）、`E007` 手别归属核验、`assess_finger_scope` 授权检查、以及 `review_route_motion` 运动黄区检查；
4. 只有原谱和镜像两个视图同时满足 `coverage == 1`、红线与染色歧义为 `0`、所有离散输入与长条激活无丢失、手指作用域合规且 `yellowLineClear == true` 时，`softwareAccepted` 才为 `true`。

若显式开启 `includeRobustnessDiagnostics: true`，终审后额外运行 `robustness_diagnostics`（6 方向时空平移与 TA 稳定度），其结果严格隔离，不改写主验收结论。

### 7.2 八项负荷基础量与人体工学测量（`demands`）

最终通过或终止后，`pnr_cost.cpp` 中的 `measure_demands` 在固定屏幕投影下提取执行计划的物理成本与压力特征：

- **公开做功 $W$**：按每个接触事件累加激活基础分 `1.0`、同指连打频率项 $(0.13 / \max(0.035, \Delta t))^2$、移动连打惩罚项、跨中线伸展惩罚项 $0.5 \max(0, s_f(x - 0.5))^2$、辅助指附加分 `1.0`、空中自由转移代价以及接触内路径总长。
- **2 秒滑动窗口压力**：以 `100ms` 步长统计左右手各自 2 秒窗口内的负荷均值取较大者，输出全局峰值 `peak2s` 以及排序后前 10% 窗口的均值 `tail2s`。
- **人体工学附加统计（`execution-ergonomics/1`）**：单独报告各手指移动时间与能量、同手双指重叠时长 `sameHandPairSeconds`、平方跨度暴露 `squaredSpanCoordinateSeconds`、峰值跨度以及食指跨中线暴露面积分，不混入公开 $W$ 公式或合法性门槛。

### 7.3 全库并发调度与部件级实时遥测（`solve_all.py` & `live_telemetry`）

全库批量求解入口为 `src/arcaea/app/solve_all.py`，配合原生层 `src/arcaea/execution/eda/live_telemetry.cpp`（协议 `live-solver-status/1`）提供中文部件级实时仪表盘：

- **自动展开与排序**：扫描清单时自动识别含 `designant` 音弧的谱面，将其物化为 `[正常]` 与 `[异象]` 两张独立任务（当前全库为 `724 普通 + 4×2(正常/异象) = 732`）；默认依据历史耗时或文件大小将重谱排在前面以减少长尾等待。
- **核亲和与 WSL 内存保护**：优先选取间隔 CPU 核（减少 SMT 争用）并单核绑定每个 worker 及其原生子进程；派发前结合历史内存估算与 `/proc/meminfo` 可用内存做准入保护，内存余量不足时进入 `等待内存` 状态并提示预计所需 MiB，避免 WSL OOM。
- **实时遥测与完成榜**：原生层以不低于 `150ms` 节流原子刷新 `status.json`，仪表盘按连续网格展示每核的 `路线`、`当前阶段:子阶段`、`策略`、`目标`、`回放计数`、细粒度部件级尝试操作、`正运行 xx/xx 乐句，起止秒数`、`总缺陷：红区 / 黄区` 与最近一次`已提交`操作；底部完成榜汇总最近 10 张谱面的总耗时（含全部候选尝试）、终选路线以及终选路线的 `生成 / 合法性 / 运动优化 / 终审` 四段耗时。

---

## 八、架构演进摘要

对比早期的分阶段布局布线草案，当前架构的核心演进集中在五个方面：

1. **从“分阶段粗/精布局”演进为“连续单一前沿全局布局 + 分层 ECO + 宏区替换”**
   以 `PhraseFrontier` 携带同一条原生时间轴检查点连续穿过所有乐句，在关键步做原生前缀重放与乐句内因果反馈重搜；初版未解决的局部问题再由保留完整读写锥的草稿耦合预修补、合法性修复、运动优化、宏区替换与宏区后运动精修逐层收口。
2. **引入 7 档多路线保通升级链与跨候选窗口移植**
   在不牺牲默认“蛇简化”速度的前提下，失败谱面按“蛇简化 → 蛇保持 → 修复 I → 多策略重搜I → 修复II → 多策略重搜II → 修复III”逐级升级，并允许宏区替换在空闲边界直接移植早先候选路线的局部片段，显著提升极端复杂谱面的闭环率。
3. **打通配额边界、长条/音弧复合访问与染色重入修补**
   在保持严格原生重放与 Scope 合规的前提下，新增配额边界长条交接、同手食指承接长条顺访短音弧（含跨度同步修复）、灰蛇释放后同指重入专属盒、以及基于实得命中交集的运动收缩与整组离散重定时。
4. **明确分离“双视图主验收”与“可选鲁棒性诊断”，对齐屏幕投影黄区判据**
   主验收统一为原谱与镜像两个未扰动场景的独立重放（`eda-signoff/2`），将 TA 与 6 方向时空扰动剥离为可选诊断；运动审查统一采用 `MotionFrame` 屏幕投影并聚焦 `20ms / 40ms` 短窗急折返解析极值。
5. **全库正常/异象自动展开与部件级中文实时遥测**
   通过 `solve_all.py` 与 `live-solver-status/1` 打通从单核亲和、WSL 内存上限保护到乐句/触点/回放级别细粒度可观测性的全链路，便于实时定位长尾谱面瓶颈与验证回归结果。
