# 手序求解器新架构阅读笔记

这份笔记根据当前代码库中的实现（主要位于 `src/arcaea/execution/eda/`、`src/arcaea/execution/`、`rules/` 及相关说明文档），梳理当前手序求解器从读取 AFF 谱面到完成独立验收与需求测量的完整结构。

与早期按“粗布局 / 精细布局 / 轨迹布线”串行推进的草案相比，当前实现已经整合为一条围绕同一条原生时间轴执行的连续流程：**设计展开与几何识别 → 连续全局布局布线（Continuous Global PnR） → 合法性局部修改（Legality ECO） → 运动优化与宏窗口重规划（Motion ECO） → 独立双名义终审（Dual-Nominal Signoff） → 负荷与人体工学测量**。

为便于阅读，先说明代码中借用的几组工程术语在本项目里的具体含义：

- **Elaboration（设计展开）**：把原始谱面转换为带有判定义务、手别要求、手指证书和投影视图的只读规格对象（`DesignSpec`）。
- **PnR（布局布线）**：同时确定每个物件由哪根手指接触、何时按下抬起，以及触点在时间轴上的连续移动路径。
- **DRC（设计规则检查）**：由 `DrcOracle` 执行的独立规则与时间轴重放检查，用来核验命中、消费、染色和物理连贯性。
- **ECO（工程变更）**：在全局初版手序已经生成之后，仅针对发现问题的局部时间窗和有写权限的触点做增量修改与重验。
- **Signoff（终审签核）**：完全不依赖求解过程中间报告的独立最终验收阶段。

---

## 一、问题边界与核心原则

### 1.1 手指集合与硬件容量上限

求解器面向平板多指环境（配置位于 `rules/execution.json` 的 `profile` 字段）：

- **基准双指**：左手食指 `L.index`、右手食指 `R.index`。
- **辅助手指**（按生成与同代价排序优先级排列）：拇指 `L.thumb / R.thumb`、中指 `L.middle / R.middle`、无名指 `L.ring / R.ring`。
- **并发上限**：任意时刻同时接触屏幕的物理触点数上限为 `maximumSimultaneousContacts = 5`。

辅助手指不能因为“两指搜索没找到解”就自动启用。除了基准双指外，任何额外手指都必须有前置条件支持：要么来自 AFF 原生推导的必要性或人体工学证书（`finger_grants.cpp`），要么来自用户随请求显式传入的局部执行工具声明（`supplement.tools`）。如果在真实谱面中遇到 6 键同时按下的无滑键多押包，求解器会在 5 指合法方案的基础上保留第 6 个按键的物理需求并输出容量超限诊断（`E004`），不会通过删除按键来凑出合法结果。

### 1.2 三项核心设计约束

1. **上游声明不作为合法依据**
   接触记录中的 `sources`、`pressSource` 或局部预测标记只用于辅助搜索和候选排序。任何阶段要确认某个计划是否成立，都必须把实际接触路径和起止时间交给独立重放器（`DrcOracle` / `timeline`）重新计算消费与命中。
2. **游戏合法性与运动审查分开**
   - **红线（`redLineClear`）**：涵盖 `E001–E007`（漏判、非法手指、非连续路径、超容量、同指时间重叠、全局染色与冷却冲突、有色 Arc 错手）、`J001–J010`（判定与输入规则）、`T001`（多押拆成未授权滑键）以及逐事件染色歧义（`ambiguities`）。红线全部归零才算游戏物理合法。
   - **黄线（`yellowLineClear`）**：由 `review_route_motion` 按公开固定尺度检查连续运动峰速、时间窗位移与短窗折返距离。黄线用于筛选高速或急折返动作，本身不属于游戏判定规则。
3. **当前主验收协议不捆绑扰动阈值**
   最终验收采用 `eda-signoff/2`，只检查原谱与水平镜像两个未施加人为扰动的完整重放结果。触摸区稳定度（TA ≥ 0.995）和 6 方向局部时空扰动现在仅作为可选的离线诊断项（`includeRobustnessDiagnostics: true`），不参与否决主验收。

### 1.3 底层物理与判定公理摘要

- **坐标与相机投影**：判定采用归一化平面坐标（`affXScale = 850`、`affYScale = 450`、`affYOffset = 100`）。地键轨道中心位于 `0.5 * lane - 0.75`，半宽 `0.25`，纵坐标上限 `(1 + 4.5 * 0.4) / 8.5`；Arc 与天键半宽 `rx = 1.9 / 8.5`、半高 `ry = 2.5 / 8.5`，低空物件（`y <= 5.5 / 8.5`）允许上方更高触点覆盖。在含 `enwidencamera` 等场景变化的谱面上，`MotionFrame` 会通过 `rates::project` 将触点坐标投影到固定屏幕空间后再计算运动速度与能量。
- **连接图与长条可用窗（`J001–J005`）**：BPM ≥ 256 时按折半规则计算物量并乘以密度系数；负/零密度或零 BPM 直接标记为未建模（`J008`）。同类型 Arc 满足横向差 `< 0.1`、纵向精确相等、时间差 `< 10ms` 即构成判定连接，同色连通分量构成颜色组（Color Group）。含变速、停顿或倒流时，连续物件可用窗口由滚动原函数 `primitive` 与判定窗求交得出，保留合法的尾后窗口；`noinput` 非黑线 Arc 作为辅助几何体保留，参与灰蛇释放判断。
- **离散消费与 Hold 激活（`J006 / J007`）**：离散按键目标窗口为大 Pure $\pm 25\text{ms}$（游戏消费窗口为 $[-120\text{ms}, +100\text{ms}]$），单次真实按下（最小驻留 `8ms`）至多消费 1 个离散物件（包含 Designant 模式下的零分输入）。消费优先级为：时间更早优先；同刻时天键优先于地键；但未激活的 Hold 会阻塞同刻及更晚的天键。Hold 必须由落点位于当前判定盒内的真实按下激活；激活状态在抬手后保持，允许后续其他手指接管或拖入覆盖；单 tick 的 Hold 同样保持长条判定窗口，不转化为 Tap。
- **全局染色状态机与 `E007`（`J010 / E006 / E007`）**：每张谱面中每个颜色同时最多绑定 1 个持有触点。多触点竞争时按先起手 Arc 优先、最老触点优先分配；同一步内出现同龄触点竞争或异色共用最老触点竞争时，记录逐事件染色歧义（仅在单步内去重，不跨灰蛇区间合并）。当任意两段在场异色 Arc（含 `noinput` 辅助蛇）欧氏距离严格小于 `200 / 850` 时，解除对应颜色绑定。非灰蛇状态下同色颜色组正常结束时，若处于冷却则清除冷却，否则授予 1 枚全局保护 Token；有色触点抬手时若存在保护 Token 则消耗之，否则触发 `1000ms` 冷却。`E007` 在每个实际消费到的 Arc 判定瞬间检查 `nativeColorReleased`：未消染时，color 0（蓝）归左手、color 1（红）归右手；已消染时允许任意手指；一旦分离立即恢复固定手别约束。未产生得分判定的误触获取同样进入染色账本，用于追溯后续 `E006` 阻塞。

---

## 二、求解器流水线

整个求解过程由 `src/arcaea/execution/eda/flow_driver.cpp` 中的 `run_eda_flow` 统一调度：

```mermaid
flowchart TD
  AFF["AFF 谱面与可选 supplement.tools"] --> ELAB["1. 设计展开 elaborate 与 AFF 几何识别 identify_aff_constraints"]
  ELAB --> PNR["2. 宏抽象、乐句切分与连续全局 PnR run_global_pnr"]
  PNR --> DRAFT["初版物理草稿 nativeInitialDraft"]
  DRAFT -->|"红线未清零"| LECO["3. 合法性 ECO legalize_layout_seed"]
  DRAFT -->|"红线已清零"| MECO_CHECK{"黄线是否清零?"}
  LECO -->|"红线已清零"| MECO_CHECK
  LECO -->|"红线未清零"| MACRO_ECO["5. 宏窗口重规划 macro_replace_layout"]
  MECO_CHECK -->|"是"| EARLY["直接跳过精修 early-accept"]
  MECO_CHECK -->|"否"| MECO["4. 轨迹精修 refine_trajectory"]
  MECO -->|"仍有红/黄线"| MACRO_ECO
  MECO -->|"均已清零"| SIGNOFF["6. 独立双名义终审 signoff 与需求测量 demands"]
  EARLY --> SIGNOFF
  MACRO_ECO --> SIGNOFF
```

所有阶段共用 `WorkLimits` 操作计数预算（回放次数 `maximumReplayChecks`、阶段回放次数 `maximumStageReplayChecks`、探测步数 `maximumProbeChecks`、检查点次数 `maximumCheckpoints`，可由 `workScale` 在 `1..16` 倍之间缩放）。除外部传入的显式超时参数外，原生搜索本身不以墙钟秒数强行截断结果，确保不同负载下的结果可复现。

---

## 三、前置准备：设计展开、几何识别与宏切分

### 3.1 设计展开与三轨手指授权

`elaborate()` 构建 `DesignSpec`，将谱面事件整理为离散/Hold 激活义务列表（`InputDuty`）和 Arc 手别约束列表（`ArcResponsibilityFact`），并完成两项权限校验：

1. **三轨多指证书（`derive_finger_grants` in `finger_grants.cpp`）**：
   - **Track 0（数学必要下界）**：涵盖无滑键多押包（`2ms` 内需独立按下的离散键）、利用单调矩形二分证明无法触发灰蛇释放且无多余保护的连续染色锁包（`contiguous-color-control-and-downs`）、以及多次离散按下迫使染色抬手超过保护 Token 上界的保护预算下界（`protection-budget-excursion-bound`）。这些证书证明在特定时间窗内至少需要 3~5 指。
   - **Track 1（人体工学并发占用，仅限拇指）**：包括持续重叠 ≥ `150ms` 的空间分离连续物件（`ergonomic-sustained-overlap`，最多 4 指）、`25ms` 离散包内并发连续加离散占用（`ergonomic-concurrent-occupancy`），以及已认证辅助指沿同色后继 Arc 无中断续持的闭环授权（`carrierClosure`）。
   - **Track 2（人体工学时间竞争，仅限拇指）**：包括紧密双押跨中线交替链（`ergonomic-chord-alternation`）和同手高速轮指消除双指纵连或反手红线（`ergonomic-fast-roll`）。只有当所有双指方案都触发红线且同手食/拇指轮指代价显著更低时才签发。
   - 此外，单手双蛇局部特例（`dual_arc_certificates`）只记录候选信息，**实际豁免 `E007` 必须依赖显式工具声明**。
2. **显式工具绑定（`validated_technique_invocations`）**：
   - 目前支持 `single-hand-dual-arc`（在有限归一化时间窗内，将指定蓝/红 Arc 显式绑定到同一只手的食指和拇指，仅豁免绑定集合在有实际重叠见证时的 `E007`）和 `fixed-hold-arc-hands`（将指定 Hold 与对应区间内的得分 Arc 分别固定到左右食指）。任何工具绑定都不会从曲名或几何证书中自动触发。

### 3.2 AFF 前置几何识别

`identify_aff_constraints()`（`src/arcaea/execution/aff_identify.cpp`）在不查看任何规划结果的前提下，先从源几何提取两类可共享操作：

- **固定点联合覆盖（`stationary_cover`）**：对有时间重叠的 Hold 和单调缓动 Arc（支持同色多物件组合），在其判定盒向内收缩 `1 - spatialRadiusFraction = 0.90` 后求空间交集。交集非空说明单根手指静止在该点即可同时覆盖多个物件。混色组合可以记录为几何事实，但不会绕开 `E007`。
- **Arc 顺带覆盖 Hold 后缀（`detect_arc_hold_covers`）**：检查不带 `auxiliary` 标记的 Arc 在经过某个 Hold 的 tick 判定窗时，其自身轨迹是否已经落在该 Hold 的判定盒内。若是，则记下被覆盖的 Hold 后缀 tick 列表和校验时间边界，供全局 PnR 直接构造“激活 Hold 后转由 Arc 顺带完成”的候选。

### 3.3 动作原语与乐句宏切分

进入搜索前，求解器先把底层物件编排为两层结构：

1. **动作原语图（`synthesize_macros` in `action_synthesis.cpp`）**
   将所有物件的可能执行方式拆解为四类 `RegionMacro`：
   - `Down`：离散 Tap/Sky 的按下，或 Hold 的激活按下；
   - `Corridor`：连续 Arc/Hold 的轨迹通道，并按中途穿插的离散键自动生成前后缀碎片（`add_packet_fragments`），使中途释放再重新接入在搜索前就成为可选动作；
   - `Dwell`：单物件或同色连续 Arc 序列的固定点驻留候选；
   - `Handoff`：前后继连续物件之间的重叠交接（`Overlap`）或断口交接（`Gap`）。
   各原语之间通过 `requires`（如 Hold 通道必须先激活）、`excludes`（同一 tick 的互斥实现）和 `state_dependencies` 约束。
2. **乐句宏切分（`partition_phrases` in `phrase_macros.cpp`）**
   根据主时间组的拍号和 BPM 构建 `MusicalGrid`（遇到零速或负速停顿段时暂停推进规划小节），再用动态规划把整张谱面切分为若干互不重叠、长度为 2 的倍数小节（默认目标 4 小节，最多 16 小节）的 `PhraseMacro` 序列，并把纯空白区间折叠进相邻乐句。
   每个非空乐句明确拥有起手落在该区间内的所有 `notes` 和 `ticks`，跨过区间边界的连续物件则记为 `incoming_carry` / `outgoing_carry`。最后，`associate_closed_phrases` 扫描没有跨界携带的封闭乐句，通过 `native_equivalent` 逐一核验时间平移、前驱/后继连接图和 `primitive` 曲线完全一致后，登记平移重复或水平镜像复用关系。
3. **乐句内投影（`project_phrase_actions` in `phrase_actions.cpp`）**
   把跨乐句的复合 `Dwell` 投影到单个乐句自管子集上，并为同起手时刻的 Hold + Arc 组合预先合成共点按下的联合 `Dwell` 候选，防止搜索先选中单侧提前进入而错失共同激活时机。

---

## 四、连续全局布局布线（Continuous Global PnR）

`run_global_pnr()` 调用 `search_phrase_layout()`（`phrase_pnr.cpp`）和 `search_with_proposals()`（`pnr_beam.cpp`），沿乐句顺序从头到尾推进一条连续的状态前沿。

### 4.1 跨乐句的单一连续前沿

旧方案在“粗布局”与“细布局”之间是断开的，在衔接处容易出现状态丢失。现在的全局 PnR 直接以 `PhraseFrontier`（一组保留的 `PhraseAlternative` 状态）从第 0 个乐句向后推进：

- 穿过乐句边界时，保留全部未抬起触点 `active`、已结束触点的历史链表 `Trace`、Hold 激活记录、以及增量原生时间轴检查点 `replay_checkpoint`（包含真实的染色持有者、冷却到期时间、保护 Token）。
- 已经进入边界之前冻结时刻（`seam`）的进行中触点会被锁定其前缀几何（`frozen_route` 与 `frozen_through`），后续乐句只能延续其尚未冻结的尾部或按规则结束它。
- 若某个乐句没能把错误清零，前缀不会丢弃，而是带着已发生的物理轨迹和未解决缺陷记录继续往后搜，交由后续乐句或合法性 ECO 处理。

### 4.2 拥塞索引与策略路由

在单谱初始化时，`PnrContext`（`pnr_context.cpp`）会一次性建立 `CongestionIndex`，统计 5 类潜在风险区间：

1. 异色 Arc 在空间上接近（横纵间隔各自在 3 倍判定半径以内）；
2. 同色颜色组结束后的 `1000ms` 冷却窗内存在后续同色 Arc；
3. 存在非辅助 Hold；
4. 存在额外手指授权或证书区间；
5. 存在显式工具绑定区间。

在分区模式下（存在必要性多指证书、显式工具或合法额外指作用域时启用 `mode = 1`），如果开启拥塞开关，束搜索会对不含上述风险的简单数据包自动缩小束宽（离散包 4、连续包 6）并跳过昂贵的联合偏移构造；一旦进入风险包则立即恢复完整束宽（默认 12）与全部联合动作候选。

### 4.3 联合数据包、双池保留与动作构造

在单个乐句内部，搜索按规范拓扑序遍历所有物件，每一步处理一个决策包（`coupled_packet`）：

- **数据包聚拢**：将间隔 $\le 2\text{ms}$ 的离散与连续物件、邻近起手的连续物件、以及存在**点锁**（`point_lock_arcs`：离散按键的推荐落点同时落入紧随其后的 Arc 起手盒内，可直接不抬手延续成蛇）的物件合并到同一个展开步中统一分配手指，避免按单物件贪心造成误占。
- **同手与染色前瞻约束**：
  - 支持在同点双蛇或重叠盒场景下，将同时间隔的双方连续控制与“天键接蛇”同时展开，在安全盒内生成相互错开的偏移点位（含 64 步二分灰蛇交点及正交避让偏移）。
  - 通过 `HiddenHoldCover`（对应 `detect_arc_hold_covers`）：允许负责某 Hold 激活的接触仅覆盖其前段不被 Arc 顺带命中的 tick 后提前释放，待后续 Arc 经过时再由 `verify_hidden_holds` 校验被隐藏的后缀 tick 是否确实命中。
  - 若开启 `futureReservation`，在排序阶段对束中靠前的状态向前看至多 2 个时间戳组（至多 8 个物件），计算手指从当前任务转移到未来任务的预计延迟及落点错色接触风险。
- **双池剪枝（`BeamPool::Exchange` vs `Conservative`）**：
  当进入必要性多指区间或检测到 `HiddenHoldCover` 时，束会被拆分为两个独立的候选池共同推进：
  - **动作交换池（Exchange）**：使用标准束宽，按前缀缺陷、覆盖度、黄线超速积分和做功排序，鼓励包括 `HiddenHoldCover` 和换手在内的紧凑解。
  - **保守稳定池（Conservative）**：额外保留原束宽 1/4（至少 1 个槽位）的独立容量，优先保留低错手获取、少任务交换、食指主导且少用辅助指的历史，防止激进策略在后续遇到复杂约束失败时没有稳妥分支可退。
  - 剪枝时按物理拓扑签名（手指、是否带按下、是否静置、相对于关键事件的时间区段、承担的物件与 tick）控制同类时钟变体数量（最多 2 个），并强制保留至少一半常规（未使用复合 `Dwell`）历史。

### 4.4 前缀重放、因果反馈重搜与模板复用

- **原生前缀重放（`NativePrefixReplay`）**：束搜索不是盲目靠启发式评分走完整个乐句，而是在关键节点（尤其是跨过异色空档后的重新接入点、以及异色起手盒重叠点）调用 `replay_timeline_checkpoint` 做增量原生重放，把真实前缀错误、实际错手事件和保留判定情况直接写回状态评分。
- **乐句内因果反馈重搜（`nativeAcquisitionFeedback`）**：如果一个乐句搜到末尾发现仍有原生错误或闭环漏判，`search_notes_pipeline` 会检查重放账本里的 `causalEvents`（例如具体哪一次触碰产生了未得分的 `actual-dye-acquisition`、哪一对同刻 Arc 触发了颜色优先歧义、或哪条已闭合的蛇尾在冷却清零后漏判）。随后它会把这些责任物件和对应时刻传回同一乐句的入口检查点，仅在当前乐句内原地重搜一次（不推翻前序已确定乐句）。如果乐句内包含 Hold，且按中心日历策略出现了新的未解决缺陷，还会额外对比一次使用原生框边界窗口起手（`native-box-window`）的束搜结果，取缺失与错误更少者。
- **封闭乐句模板复用（`replay_phrase_template`）**：对于已标记 `reuse` 的封闭乐句，在进入搜索之前先从缓存取回前驱乐句的内部接触记录，按平移或水平镜像变换坐标、时间与左右手别，然后接到当前乐句真实入口状态上执行完整边界重放，并校验不引入新的无法清除的运动黄线。只有完整重放通过才直接采纳该模板；否则直接回退到常规乐句搜索。

全局 PnR 结束时会利用实际重放出来的 `physicalInputConsumptions` 重写每条接触的 `pressSource`，确保草稿输出不带过时的规划预测标签。

---

## 五、局部合法性修复（Legality ECO）

如果全局 PnR 产出的初版草稿 `redLineClear` 为 `false`，流程进入 `legalize_layout_seed`（`src/arcaea/execution/eda/eco_pnr.cpp`）。

### 5.1 缺陷提取与因果归并

进入循环前先调用 `remove_unused_auxiliary`，清除既没有承担任何实际离散输入/Hold 激活、也没有产生任何有效得分或染色获取的空辅助触点。

随后由 `legality_defects` 和 `enqueue_scope_targets`（`eco_pnr_targets.cpp`）基于独立 DRC 报告建立优先修复队列，主要包括：

- `finger-authorization`：存在未经合法证书或工具覆盖的辅助指接触（优先级排在最前）；
- `E006 / E007 / dye-cascade`：对于 Arc 导致的 `E006` 阻塞或 `E007` 错手，逆向追踪 `timelineAudit.dye` 找到触发该局面的实际 `acquire` 或 `cooldown-start` 根源事件；若同一根源获取和随后抬手冷却同时引发 `E007` 和 `E006`，合并为同一个 `dye-cascade` 目标；
- `dye-ambiguity`：同一步内的获取优先顺序冲突；
- `missing-down / missing-hold-activation / E001 / T001`：漏按、Hold 未激活、连续判定缺失或同押被拆成滑键。

### 5.2 两阶段修复策略：先定向修补，再局部窗重规划

为了控制重放次数，合法性 ECO 对每个缺陷在最多 3 档扩窗幅度（基础边距 `120ms` 逐倍扩大，总跨度受 `maximumLegalityWindowMs` 限制，默认 `5000ms`）下按顺序尝试两类手段：

1. **定向局部候选生成器（Directed Candidates）**：针对具体病因直接构造物理修正，不盲目重搜整窗：
   - **授权与角色回收**：将未授权辅助指承载的 Arc 尾段或连续段还给同手或对侧基础食指（`restore_base_arc_roles`、`graft_unauthorized_arc`），将未授权 Hold 转移给空闲食指（`transfer_unauthorized_hold`），将多押中的辅助指按键拆分出单独通道或重新分配到空闲手指（`separate_auxiliary_down`、`redistribute_excess_downs`、`offer_four_down_base_carriers`）。
   - **漏按与 Hold 激活恢复**：在真实空闲间隙插入离散按下（`recover_discrete_down`），在既有连续职责的空档中切出短按再接回（`recover_down_between_duties`），从同一只手的 Arc 延续中顺带或拆出 Hold 激活（`activate_hold_with_arc_continuation`、`activate_hold_from_idle_gap`、`recover_hold_activations`），为已激活但中段漏 tick 的 Hold 或漏判 Arc 安排食指顺访路径（`cover_activated_hold_gap`、`cover_missing_arc`），以及按证书补全缺失的多押按键（`complete_necessary_packets`）。
   - **染色与手别修复**：提前地键下落时刻使其在接蛇前完成消费或避免抢判（`advance_ground_down_to_arc`）、提前所需手指入场（`advance_required_entry`）、在发生误触前临时抬手再重入（`reset_opposite_dye_before_arc`）、在空闲时间段内绕开异色判定盒（`avoid_dye_on_idle_span`）、裁去末端引起多余染色的尾部或桥接至下一次保护/消染（`prevent_causal_tail_acquisition`、`bridge_causal_dye_release`、`transfer_arc_acquisition`），以及针对染色歧义的微调入场方案（`ambiguity_placements`、`propose_acquisition_eco`）。
2. **局部 PnR 窗口重规划（`replan_pnr_window`）**：
   如果定向修补未能解决，则围绕缺陷构造一个本地化时间窗（向右封闭所有跨右边界且未超跨度上限的连续义务 `close_pnr_window_right`；必要时调用 `split_crossing_index` 预先切分跨窗食指），把窗口内有写权限的触点交给与全局 PnR 同一套 `search_notes_pipeline` 内核重新搜索。
   对于染色类缺陷，如果新方案解决了当前窗口内的缺陷但会在紧邻后缀产生碰撞，允许继续向右寻找自然空闲点（`next_idle_join`）并启动后缀接缝搜索，要求接合点处活跃触点、冷却、保护和已激活 Hold 状态完全一致（`compatible_suffix_state`），且接入后序不产生空中转移黄线。

### 5.3 读写锥与原子提交门禁（`EcoCone` & `commit_eco_components`）

任何修改都不能直接覆盖结果，必须先经过 `legality_cone` 划分读写范围（`EcoCone`）并由 `commit_eco_components` 原子提交：

- **写权限分级（`EditPermission`）**：基准双指可做常规 `PhysicalEdit`；辅助指接触只有在窗口内存在对应授权证书或工具声明时才允许编辑，否则降级为 `PathOnly`（只能微调路径躲避碰撞，不得改变起止时钟、按下来源或手指）、`ReleaseOnly`（只能提前裁剪尾部，前缀轨迹与按下必须逐点一致）或 `RemoveOnly`（仅允许移除未授权片段）。
- **不可回退不变量**：提交时对整张谱面执行完整原生重放（由 `EcoCommitCache` 对相同物理布局去重），必须同时满足：
  1. 全部已有判定命中、真实离散输入消费与 Hold 激活完整保留；
  2. 不新增任何其他规则错误或染色歧义；
  3. 额外手指策略与同手几何不恶化，增量过渡峰速不升高；
  4. 对于染色类局部窗口修复，若窗内缺陷已清空且窗外未产生新问题、全局缺陷总数下降或首个剩余缺陷向后推移（`zipper_dye_progress`），允许分步提交逐步推进清理。
- **黄线暂缓机制**：如果某个合法性修复方案清除了红线但增加了黄线区域数量，先暂存为 `deferred`，继续寻找不增加黄线的合法方案；只有当本轮没有其他更干净方案时才提交该方案。

如果合法性修复结束后，独立评估发现谱面含有超过 5 指硬件容量的 6 键无滑键包，`preserve_unsupported_six_packet_inputs` 会把该第 6 键诊断性补入输出（保持 5 指基础轨迹不变），用于完整呈现物理需求。

---

## 六、运动优化与宏窗口后备（Motion ECO）

### 6.1 连续时间运动黄线检查（`review_route_motion`）

位于 `src/arcaea/execution/motion.cpp`。首先在 `MotionFrame` 固定屏幕投影下，把每根手指的所有接触段与接触间的直线自由转移按时间拼成连续分段线性路径，并合并同速共线节点以保证结果不随人为加密节点而变化。

基于公开参考尺度 $r_x = 1.9 / 8.5 \approx 0.2235$、参考相位 $\phi = 20\text{ms}$、触发峰速 $v_{\text{trig}} = r_x / \phi \approx 11.1765\text{ coord/s}$，检查三项独立指标：

1. **瞬时峰速**：任意路径段的真实速度 $v > v_{\text{trig}}$ 触发 `peak-speed`；
2. **时间窗位移**：对 $w \in \{20\text{ms}, 100\text{ms}\}$，检查 $|p(t+w) - p(t)| > v_{\text{trig}} \cdot w$，触发 `window-displacement`；
3. **短窗急折返**：仅在短窗 $w \in \{20\text{ms}, 40\text{ms}\}$ 下检查折返距离 $R(t, w) = \frac{L(t, t+w) - |p(t+w) - p(t)|}{2} > 0.90 \cdot v_{\text{trig}} \cdot \frac{w}{2}$，触发 `acute-reversal`（已取消 `100ms` 窗口的折返检查，避免正常宽幅摆动误报）。每个时间分区内部的极值点均通过解析方程求解，不依赖离散采样。

将相邻触发区间合并并向前后各扩展 $\phi$，构成需要修改的局部支持域 `yellowRegions`。如果全谱 `yellowLineClear == true`，主流程直接跳过精修（`early-accept`）。

### 6.2 轨迹精修（`refine_layout_seed`）

仅当红线已经全部清零时，进入 `refine_layout_seed`（`eco_motion.cpp` 与 `macro_eco.cpp`）：

1. **定向运动修复算子（在常规模式下优先尝试）**：
   - `propose_hold_tail_release_for_motion`：若辅助指因承担后段 Hold 产生高速峰速且满足条件，把该 Hold 后缀平稳转给空闲或可用的同手基准食指，提前释放辅助指；
   - `propose_crossing_arc_motion`：针对水平持续交叉双蛇导致的短窗急折返，提前预备纵坐标并在各自色盒不重叠的侧边收窄横幅；
   - `propose_base_speed_repair`：收缩接触起点到静止尾段之间的直线快速接近段；
   - `propose_discrete_air_transfer`：针对独立离散按下前后的空中高速转移，将静置短按在原生时间窗与盒内向目标方向微调；
   - `propose_in_contact_jump_smooth` 与 `round_native_reversals`：平滑接触内部的尖锐折返与跳转；
   - `propose_free_transfer_hand_swap_or_trim`：对于自由转移引发的高速段，在允许前提下尝试换到空闲对侧食指，或裁剪多余的空闲首尾时间。
2. **基于动作宏的局部窗口平滑（`repair_layout_seed` in `macro_eco.cpp`）**：
   从当前 `yellowRegions` 出发（同时把同押包内的基础食指一起纳入读写域），构造局部 `EcoCone`，通过 `window_recipe`（`pnr_constraints.cpp`）在原生判定盒内按序尝试：共同静置位置（`Stationary`）、盒约束下的最小运动能量平滑（`Smooth`）、以及利用源可用时间窗宽展宽移动时长（`Widen`）。此外还支持在允许改变拓扑时，按 `MacroKind::Handoff` 切分无连续义务的中途间隙或调整交接时刻。
   该阶段严格冻结读写窗外路径与正常区域的原有时钟和坐标（`frozen_exterior`）；每次提交由 `commit_eco_components` 原子校验并经 `repair_layout_seed` 的综合质量元组（红线错误与歧义数、漏判数、黄线区域数、峰速、运动能量 `motionDemand`）严格比较：目标方案必须严格改善综合指标，同时保持已有命中、真实离散消费、Hold 激活、额外手指授权和同手几何指标均不退化。
3. **补充移动方案**：若仍有黄线未清，进一步尝试延迟无前序点击的 Hold 空中入场时刻（`propose_hold_air_entry`）、借用接触后空闲时间延展离开段（`propose_speed_repair_using_idle_time`）、以及在无原生义务间隔处将长食指接触拆分为提前释放再空中转移重入（`propose_base_contact_split`）。

### 6.3 宏窗口重规划后备（`macro_replace_layout`）

如果合法性 ECO 未能彻底清除红线，或者精修后仍残留黄线，`flow_driver` 会执行最后的宏窗口重规划（`macro_replace_layout` in `eco_pnr.cpp`）：

- 把剩余红线缺陷或剩余 `yellowRegions` 按邻近关系聚簇为更大的区间（外扩 `400ms / 900ms` 衬垫，单窗上限 `8000ms`，最多尝试 8 个宏窗口）；
- 临时关闭拥塞降宽并把束宽提高到至少 `24`，再次调用 `replan_pnr_window` 做全局一致的局部重排；
- 与前面阶段不同的是，这里在提交前就会立刻跑一次完整 `signoff` 验证双镜像一致性（黄线模式下要求镜像也保持红线零错误，红线模式下要求镜像错误数不恶化）；如果红线已清但仍有黄线，提交后再调用一轮 `refine_trajectory` 做微调。

---

## 七、独立双名义终审与需求测量

### 7.1 独立双名义终审（`signoff`）

位于 `src/arcaea/execution/eda/signoff.cpp`，是唯一决定 `softwareAccepted` 的终审模块：

1. 将输出裁剪为纯物理手序（仅保留接触起止时间、手指名称、路径节点和经独立校验的 `techniqueInvocations`），去掉所有上游附加报告；
2. 分别独立构建**原始谱面视图（`original`）**和**水平镜像视图（`mirror`：`x -> 1 - x`、`lane -> 5 - lane`、`color 0 <-> 1`、`L <-> R`）**；
3. 在两个视图上各自重新执行 `elaborate`、`DrcOracle` 完整时间轴重放、`SupportTrace` 实际消费重建（重新绑定每条接触的 `pressSource`）、`E007` 手别归属核验、`assess_finger_scope` 授权检查、以及 `review_route_motion` 运动黄线检查；
4. 只有原谱和镜像两个视图的 `coverage == 1`、所有红线和染色歧义为 `0`、所有离散输入与 Hold 激活无丢失、手指作用域合规且 `yellowLineClear == true` 时，`softwareAccepted` 才为 `true`。

若用户显式开启 `includeRobustnessDiagnostics: true`，`signoff` 会在主结论确定之后额外运行 `robustness_diagnostics`（在各状态依赖域上施加 6 方向固定时空平移并检查 TA 稳定度），但代码中明确隔离了这部分结果，即使诊断失败或超时也绝对不会改写主验收结果。

### 7.2 八项负荷基础量与人体工学测量（`demands`）

最终通过或终止后，`pnr_cost.cpp` 中的 `measure_demands` 在固定屏幕投影下提取执行计划的物理成本与压力特征：

- **公开做功 $W$**：按每个接触事件累加激活基础分 `1.0`、同指连打频率项 $(0.13 / \max(0.035, \Delta t))^2$、移动连打惩罚项、跨中线伸展惩罚项 $0.5 \max(0, s_f(x - 0.5))^2$、辅助指附加分 `1.0`、空中自由转移代价以及接触内路径总长。
- **2 秒滑动窗口压力**：以 `100ms` 步长统计左右手各自 2 秒窗口内的负荷均值取较大者，输出全局峰值 `peak2s` 以及排序后前 10% 窗口的均值 `tail2s`。
- **人体工学附加统计（`execution-ergonomics/1`）**：单独报告各手指移动时间与能量、同手双指重叠时长 `sameHandPairSeconds`、平方跨度暴露 `squaredSpanCoordinateSeconds`、峰值跨度以及食指跨中线暴露面积分，不混入公开 $W$ 公式或合法性门槛。

---

## 八、对照早期设想的架构演进记录

把当前实现和早期的 v1.1.1 设计方案对比，可以看出架构上几处最实质性的调整：

1. **从“分阶段粗/精布局”改为“连续单一前沿 PnR + 双重 ECO”**
   早期设想把布局拆成先允许重合的 Coarse、再解耦重排的 Detailed、最后做 Routing，结果中间边界容易积累无法传递的染色和时钟状态。当前架构直接让 `search_phrase_layout` 带着同一条原生时间轴检查点连续穿过所有乐句，并在关键步执行前缀重放和同乐句因果反馈重搜；初版未彻底解决的少数局部问题，再交由保留完整读写边界的 Legality ECO、Motion ECO 和宏窗口重规划去局部重排。
2. **明确分离“主验收”与“鲁棒性诊断”**
   早期把 `TA >= 99.5%`、`T003` 以及 6 方向时空扰动都作为最终 Signoff 的必过条件，容易导致合法动作（尤其是边界紧凑的换手或重叠控制）被额外裕度门槛拒绝。现在已经彻底移除 `T003`，主验收统一为原谱与镜像两个未扰动场景的完整独立重放（`dual-nominal-native/1`），把 TA 与 6 方向扰动改为可选诊断报告。
3. **黄线判据与投影坐标对齐**
   运动审查正式引入 `MotionFrame` 相机投影，确保 `enwidencamera` 下的速度和位移按玩家实际屏幕移动距离计算；同时取消了 `100ms` 窗口的急折返检测，只保留 `20ms / 40ms` 短窗折返解析极值检查，减少正常宽幅摆动的误报。
4. **多指机制与工具授权的严格边界**
   引入基于 AFF 几何的 `stationary_cover` 和 `detect_arc_hold_covers` 顺带覆盖识别，配合 `pnr_beam` 中的双池（动作交换池 + 保守稳定池）策略，既能自动发掘多物件共享与顺带覆盖方案，又防止激进策略排挤稳妥双指路线；同时把 `single-hand-dual-arc` 和 `fixed-hold-arc-hands` 严格限定为由显式输入触发、按实际见证事件授权的可选工具。
