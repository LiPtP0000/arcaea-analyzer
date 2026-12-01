# 手序求解器设计方案（Place & Route 架构 · v1.1）

> **版本状态**：v1.1.1 修订版计划（在 v1.1 基础上进一步澄清 Hitbox 引入时机与 Coarse/Detailed/Routing 职责边界：Hitbox 从 Coarse 即引入用于判定可达与冲突标定，Coarse 允许双手触点暂时重合且仅签核声明分工与冲突登记，双手同步入场/重叠盒内落点分开/天键接蛇及实际 `E007 == 0` 硬签核统归 Detailed Placement，Routing 严守合法落点与时序边界，必要时通过 ECO 退回 Detailed）。

---

## 0. 问题定义、符号体系与底层物理/判定公理

### 0.1 手指集合与设备配置
定义可选物理手指集合 $F$（默认平板 5 指并发上限 `maximumSimultaneousContacts = 5`）：
- **基准双指（Base Indices）**：$L$（左手食指 `L.index`）、$R$（右手食指 `R.index`）
- **辅助手指（Auxiliary Fingers，按生成与分配优先级排序）**：
  1. $LT, RT$（左/右手拇指 `L.thumb`, `R.thumb`）——默认首选辅助指，人体工学位置必然位于同手食指的**下方/内侧**
  2. $LM, RM$（左/右手中指 `L.middle`, `R.middle`）——次选辅助指（仅在必要第 5 指或高跨度多指包启用），位于同手食指的**上方/外侧**
  3. $LR, RR$（左/右手无名指 `L.ring`, `R.ring`）——仅作为历史兼容与极限多押兜底，正常策略不主动启用

完整集合记为 $F = \{L, R, LT, RT, LM, RM\} \cup \{LR, RR\}$。任意时刻实际活跃触点数受设备容量上限约束（$\le 5$；若出现数学证明必用 $\ge 6$ 指的段落，须保留全部物理输入并输出超容量诊断，严禁靠丢键伪造合法解）。

### 0.2 不可违背的游戏判定公理（独立于手序架构的唯一真值）
所有阶段的候选构造与签核，均以**独立完整时间轴重放引擎**为唯一裁判（忽略任何上游声称的命中列表或报告）：
1. **坐标系与判定盒**：采用游戏平面归一化分析坐标（`affXScale = 850`, `affYScale = 450`, `affYOffset = 100`）：
   - Ground Tap / Hold：轨道 $l \in \{0..5\}$ 映射为 $x = 0.5l - 0.75$，判定盒为开区间 $|x - x_0| < 0.25$ 且 $y \le y_{\text{ground}} = (1 + 4.5 \times 0.4)/8.5$。
   - Arc / Sky（ArcTap）：半宽 $r_x = 1.9/8.5 \approx 0.2235$（`color=3` 宽天键按 $\max(1, |x_1 - x_0|/(2r_x))$ 缩放）、半高 $r_y = 2.5/8.5 \approx 0.2941$；当目标 $y \le y_{\text{sky}} = 5.5/8.5$ 时，上方纵坐标钳制至 $y_{\text{sky}}$（高处触碰可覆盖低空判定）。
2. **物量与长条判定点（`J001–J005`）**：
   - `BPM >= 256` 折半计算，并乘以 `TimingPointDensityFactor`；负/零密度与零 BPM 显式报错（`J008`）而不静默替换。
   - Arc 判定连接图（`J004`）：同类型 Arc 满足 $|\Delta x| < 0.1$、$y$ 精确相等、$|\Delta t| < 10\text{ms}$ 即构成判定连接（不依赖颜色）；同色连接分量构成**颜色组（Color Group）**。
   - 在含变速/倒流/停顿（signed scroll）的 TimingGroup 下，所有连续物件的可用窗口由滚动原函数 `primitive(group, t)` 与判定截止时间求交得到，**保留合法的尾后窗口（post-tail window）**，不以名义尾端强行截断。
3. **离散消费与优先级（`J006 / J007`）**：
   - 目标执行窗为大 Pure $\pm 25\text{ms}$（游戏消费窗口为早失 $-120\text{ms}$ 至晚判 $+100\text{ms}$）；单次真实按下（最小驻留 `dwell = 8ms`）至多消费 1 个离散物件（含零分 Designant 输入）。
   - 消费优先级：时间戳更早优先 $\succ$ 同刻天键优先于地键 $\succ$ **未启动 Hold 阻塞同刻及更晚天键**；同刻多按下与多离散键通过反射协变矩形匈牙利算法匹配。
4. **全局染色状态机（`J010 / E006`）**：
   - 每种颜色同时至多有 1 个合法持有触点（`ownerLimitPerColor = 1`）。
   - 获取优先级：按 Arc 起手时间最早优先（`source-unit-onset-first`），触点按按下时间最老优先（`oldest-contact-first`）；同一重放步内出现同龄触点竞争或共享最老触点的异色竞争，记录为**逐事件染色歧义（Ambiguity）**（仅单步去重，不跨灰蛇隐藏）。
   - 灰蛇释放（Proximity Release）：任意两个在场异色 Arc（**含 `noinput` 辅助蛇**）欧氏距离严格小于 $200/850$ 游戏平面单位时，对应颜色全部解除绑定。
   - 保护与冷却：非灰蛇状态下同色颜色组结束时，若该色在冷却则立即清除冷却（`group-cooldown-clear`），否则授予 1 枚全局保护 Token（`group-protection`）；有色触点抬手若有保护 Token 则消耗之（`protected-up`），否则触发全局 $1000\text{ms}$ 红蛇冷却（`cooldown-start`）。
5. **固定手别约束（`E007`）**：
   - 默认全局硬约束：蓝蛇（`color 0`）的所有真实染色获取与 Arc 判定命中必须归属左手系（`L*`），红蛇（`color 1`）必须归属右手系（`R*`），包括附带染色与灰蛇后的判定。
   - 仅当多指区经显式证书认定为**单手双蛇特例**（见 1.2 节）时，允许在该局部证书范围内豁免 `E007`。

### 0.3 Place & Route 总体架构与受控 ECO 闭环
手序求解遵循 EDA **Place & Route（布局布线）** 三阶段主干流程，每一阶段经 **Signoff（签核）** 锁定核心不变量；同时保留**至多 1–2 次定向局部 ECO（Rip-up & Reroute）安全阀**，仅当 Stage 3 数学证明当前锁定的局部拓扑/时钟不可布线时触发局部回退：

#### Hitbox 引入时机与三阶段职责边界（v1.1.1 澄清）
**Hitbox 从 Coarse Placement 阶段即开始使用**，用于判断“哪些位置与时间窗能够接住物件”并识别冲突窗，但**不要求在 Coarse 阶段就把最终分开的落点与精确入场时钟定死**：

| 阶段 | 应承担的核心任务 | 出口要求（Signoff） |
|---|---|---|
| **Stage 1: Coarse Placement（粗布局）** | 分配蓝左红右、连续色链责任及多指资源（Track 0/1/2 证书）；使用 hitbox 和时间窗识别冲突窗；**允许双手触点在同点/重叠区暂时重合**（不因“必须完全避开异色框”或“偏移不能按天键”而提前排除合法动作组合） | **声明分工正确**（无 `E002`/`E005`/`T001`），冲突与未决实际 `E007` 完整记录为待解决输入（不得记作通过） |
| **Stage 2: Detailed Placement（精细布局与合法化）** | **联合安排双手在重叠盒内的分开落点、同步入场与抬手时刻**，统一处理**天键接蛇（`press + arc`）**、多段连续蛇联合入场、灰蛇释放与染色竞争、多指精细布局及全局角色/软镜像优化 | **独立完整回放下实际 `E007`、漏判（`E001`）、染色失灵（`E006`）、`T003` 与染色歧义（`J010`）全部清零**，锁定触点拓扑、手别与真实 `down/up` 时钟 |
| **Stage 3: Routing（轨迹布线与微调）** | 在 Detailed 已锁定的合法落点与时序约束内平滑路径、化简局部高密度折线蛇、降低峰速、改善衔接并执行 TA 稳定度微调 | 完整回放保持判定零回归且通过运动黄线检查；**凡需改变手别或入场时序的冲突必须通过受控 ECO 退回 Detailed** |

> **关键设计决断**：触点分开与同步入场属于**执行合法性**（落点与入场时刻直接决定谁先染色、谁消费判定），因此必须在 **Detailed Placement** 解决，绝不能拖到 Routing 再改，也不能在 Coarse 阶段用“单手强行避开异色框”的过严约束提前剪死正常动作组合（如“同点双蛇 + 天键”）。

```text
AFF 谱面
  │
  ▼
[Stage 1: Coarse Placement 粗布局]
  预处理与标准网表构建 → 多指段落鉴别与证书切分 → Arc 声明分工与耦合冲突窗预标（允许暂时重合）
  → 单键初始分工 → 镜像段落只读标注（symmetryPairs）→ Coarse Signoff（声明合规 + 冲突完整登记）
  │
  ▼
[Stage 2: Detailed Placement 精细布局与合法化]
  双指主求解：状态感知联合冲突规划（含双手同步入场/重叠盒内落点分开/天键接蛇）+ 4 组轻量正交基础原语 + 角色/软镜像优化
  多指求解：证书多押补全 + 拇指卸载/降阶 + 同手几何约束
  → Detailed Signoff（实际 E007/E001/E006/T003/J010 全清零，锁定触点拓扑、手别与真实 down/up 时钟）
  │                                          ▲
  ▼                                          │ 受控 ECO（≤ 1–2 次定向局部回退）
[Stage 3: Routing 轨迹布线、化简与物件微调]    │ 仅当 3.2.2 精确下界证明局部不可布线，或微调须改动
  连续轨迹建网与短窗黄线审校 ─────────────────┘ 手别/入场时序时触发
  → 局部黄线区高密度折线蛇化简（仅区外保形）→ TA 稳定度物件微调（r_TA = f = 0.10, ≥ 99.5%）
  → Final Signoff（单层连贯时空扰动 + 双镜像 ≤ 8 ULP 签核，绝不嵌套 T002）
  │
  ▼
最终人类可执行手序与连续运动轨迹
```

---

## 1. Coarse Placement（粗布局）

**目标**：在不进行局部轨迹化简（保留 Arc/Hold 原始中心判定点）的前提下，完成谱面网表标准化、多指区切分、全部 Arc 的手别归属与耦合冲突窗预标、全部单键的初始分工以及镜像段落元数据标注。

### 1.1 预处理（Preprocessing & Canonical Netlist）
1. **规范化与时间归零**：
   - 对所有谱面事件按时间与内容键值规范排序（`canonical_events`），并将首个可玩物件平移至 $t = 0$（`rebase_events`），消除 AFF 语句顺序与前导静音偏移影响。
   - **标准反射坐标系（Canonical Reflected Frame）**：以整张谱面的源几何内容比较原谱与水平镜像谱（$x \mapsto 1 - x,\; \text{lane} \mapsto 5 - \text{lane},\; \text{color } 0 \leftrightarrow 1$）字典序，选定唯一规范朝向用于提案排序与同代价破平（`1e-9` 量化仅用于排序，真实判定与物理永远基于原始 RAW 坐标）。
2. **特殊物件与段落分离**：
   - **Designant 天键**：按 `DesignantMode`（`authored / normal / anomaly`）区分零分物理输入义务；黑线轨道不产生追踪义务。
   - **`noinput` 段落与辅助几何**：剔除 `noinput` 普通击打义务，但**完整保留 `noinput` 非黑线 Arc 作为辅助几何体（`auxiliary_arcs`）**，参与真实灰蛇释放与不可释放证明。
   - **`enwidencamera` / 6 轨与特殊物件标注**：标注 4 轨/6 轨切换区间（`lane 0..5`）、宽天键（`color=3` 零时长 Arc）、未建模物件（`J009`）与特殊变速/停顿区间（`J008`），预计算精确 `contact_windows` 与颜色组尾端时刻。
3. **事件规范序**：
   - 按 `(时间, 连续优先于离散, 天键优先于地键, Hold 优先于 Arc, 标准反射几何键)` 建立唯一拓扑序。

### 1.2 多指段落鉴别（Multi-Finger Region Identification）
将多指判定前置到粗布局阶段，划定双指区与多指区并签发带精确作用域与并发配额的证书（**搜索失败绝不作为多指必要性证明**）：

1. **敷配置（Stable Shared Control）前置过滤**：
   - 典型如 *Singularity VVVIP BYD*、*False Embellishment BYD* 中长条与上方蛇紧邻贴合的配置。
   - 若某连续 Hold 与同手 Arc（或相邻同色蛇）在完整重叠区间内，其**裕度内缩判定框**（与 3.3 TA 安全核心完全同源：$1 - f = 0.90$）交集非空且能以单指连续路径稳定覆盖全部判定点（满足 `T003`），则合并为**共享控制宏单元（Shared Macro-Cell）**，按 1 个有效连续占用计数。
2. **三轨多指证书体系（Three-Track Certification）**：
   - **Track 0 — 数学必要下界（Necessary Bounds）**：
     - *无滑键多押包（`distinct-down-no-roll`）*：$\le 2\text{ms}$ 内存在 $\ge 3$ 个必须独立按下的离散键，最低指需求 $= N_{\text{down}}$。
     - *连续染色锁 + 离散键（`contiguous-color-control-and-downs`）*：利用单调矩形递归二分下界（`no_release_bound`）严格证明颜色组在 $[t_a, t_b]$ 内不可触发 $< 200/850$ 灰蛇释放且无前置未消耗保护 Token；若其强制跨度严格包住离散键的完整 $\pm 25\text{ms}$ 大 Pure 窗（或存在 3 色交集锁），则产生必要额外指需求。
     - *保护预算下界（`protection-budget-excursion-bound`）*：单/双锁色区间内无补给、无灰蛇释放且无冷却空洞，各被强制判定窗分隔的离散包所迫使的染色抬手次数总和 $\sum \max(0, \min(K, m_i - (2 - K)))$ 严格大于进入时的保护 Token 上界时，证明必用第 3 指（额外指配额 $= 1$）。
     - *超容量诊断（6 键包）*：当无滑键多押包达到 6 键时，标注超 5 指硬件容量诊断区，保留全部 6 键物理需求。
   - **Track 1 — 人体工学并发占用（Ergonomic Concurrent Occupancy，仅限拇指）**：
     - *持续重叠（`ergonomic-sustained-overlap`）*：$\ge 3$ 个经 `ergonomic_separate` 确认空间分离的非辅助连续物件持续重叠 $\ge 150\text{ms}$（异色蛇天然独立），允许至多 4 指。
     - *连续 + 离散并发（`ergonomic-concurrent-occupancy`）*：$25\text{ms}$ 离散包窗内，合并同色蛇与空间分离 Hold 得连续数 $C$，剔除可与新起手连续物件合并（$|\Delta t| \le 2\text{ms}$ 且落在判定盒内）的离散键得独立按下数 $D$；当 $(C \ge 1 \land D \ge 2 \land C + D > 2) \lor (C \ge 2 \land D \ge 1)$ 时授予并发配额 $\min(3, C + D - 2)$。
     - *同色续持闭环（`carrierClosure`）*：已认证辅助指可沿同色后继 Arc 无中断续持，但不可开启新辅助触点或承接无关离散键。
   - **Track 2 — 人体工学时间竞争（Ergonomic Temporal Contention，仅限拇指）**：
     - *双押交互链（`ergonomic-chord-alternation`）*：$\le 15\text{ms}$ 紧凑双押（宽 $\le 0.65$，或异类天地宽 $\le 1.0$ 且间隔 $\le 115\text{ms}$）形成 $\ge 3$ 组、间隔 $\le 240\text{ms}$ 的跨中线跳动链，4 指食/拇指代价（含同手跨度平方协调惩罚）$\le 0.65 \times$ 最优双指代价。
     - *高速同手轮指（`ergonomic-fast-roll`）*：连续间隔 $\le 70\text{ms}$ 的极大单键串（长度 $\ge 3$），若**所有双指方案都必然触发红线**（纵连距离 $\ge 0.4$ 或 $140\text{ms}$ 内跨度 $\ge 1.25$ 且分离 $\ge 0.35$ 的真反手——存在任一无红线双指方案即一票否决），且同手食/拇指轮指（跨度 $\le 1.0$）消红线且代价 $\le 0.60 \times$ 双指代价，则签发 4 指轮指证书。
3. **单手双蛇特例鉴别（Single-Hand Dual-Arc Certificate）**：
   - 典型如 *Pragmatism BYD* 中间段：仅在已鉴定的多指区内，若蓝蛇与红蛇间距持续位于同手食/拇指舒适跨度 $\le 1.0$ 内，且另一侧存在密集 Tap/ArcTap 群导致单手无法兼顾，签发**局部单手双蛇特例证书**：允许同手食指与拇指分别持有两色独立触点（严格满足 `ownerLimitPerColor = 1`），仅在该证书时间窗内局部豁免 `E007`。非多指区严禁触发。

### 1.3 Arc 分工与耦合冲突窗预标（Arc Assignment & Conflict Window Tagging）
1. **双指区规则**：
   - 蓝蛇（`color 0`）全部分配至 $L$，红蛇（`color 1`）全部分配至 $R$；Tap/Hold/ArcTap 仅在 $\{L, R\}$ 内分配。
   - 保持同色连接链（Color Group）连续归属；常数蛇可静置，**运动蛇禁止在粗布局生成整段静置候选**，保留中心轨迹作为基准。
2. **多指区规则**：
   - 满足 `E007`（或局部单手双蛇证书）前提下，食指承担主干蛇/高机动路径，按**拇指 $\succ$ 中指**分配辅助指（拇指位于食指下方/内侧，中指位于食指上方/外侧）；敷配置宏单元优先由单食指承接。
3. **耦合冲突窗预标（Joint Conflict Window Tagging，供 Stage 2.2 主求解器直接消费）**：
   - 使用 hitbox 几何与时间窗预扫描所有异色 Arc 对在起手、$25\%/50\%/75\%/100\%$ 及前探 $-\phi$ 时刻的距离，凡满足 $|dx| \le 2r_x \land |dy| \le 2r_y$ 且起手差 $\le 2\phi$ 者，以及同点双蛇起手、天键接蛇（`press + arc`）与连续染色/离散交织的密集段，通过并查集聚为**耦合冲突窗清单（`conflictWindows`）**。
   - **Coarse 阶段允许暂时重合**：当双蛇同点起手（本色安全偏移 $\le 0.90 r$ 与完全避开异色框 $> 1.10 r$ 数学互斥）或一侧需同时承担天键按下与蛇追踪（`press + arc`）及多段连续蛇时，Coarse 阶段**不强求单指完全站出异色框**，也不因 `c.press` 或多物件携带而排除合法组合，而是保留声明分工并把冲突完整登记进 `conflictWindows`，交由 Stage 2.2 联合决定双手同步入场时钟与重叠盒内分开落点。
   - 为每个冲突窗预计算：正交刚性互斥偏置方向（当两框存在互斥解时落在 $1-f = 0.90$ 安全内缩框内）、同点/重叠盒内双手分开落点候选项、精确 64 步二分灰蛇释放交点、以及窗内相关色组尾端保护时刻，直接喂给 Stage 2.2 状态感知联合主求解器。

### 1.4 单键分工与镜像段落只读标注（Discrete Assignment & Symmetry Tagging）
1. **物理代价驱动的交互优先模型（Execution Effort $W$ + 超速积分先验）**：
   - 优先将 Tap 与 ArcTap 排布为左右交替（交互 / 天地交互），避免无必要单手硬抗。
   - 固定公开物理做功模型 $W$：激活 $1.0$、辅助指 $+1.0$、连打 $r = \big(\frac{0.13}{\max(0.035, \Delta t)}\big)^2$、移动连打 $4.5\max(0, r-1)\max(0, d-0.2)$、跨中线够键 $0.5\max(0, s_f(x-0.5))^2$、自由转移 $\frac{d}{\sqrt{\max(0.035, \Delta t_{\text{gap}})+0.05}}$ 及接触内路程 $\sum \|p_i - p_{i-1}\|$。
   - 结合未来 2 个时间戳（$\le 8$ 物件）的**前瞻预约风险（`futureReservation`）**与真实路径**超速积分** $\int \max(0, v - v_{\text{trig}})^2 dt$ 排序候选；孤立离散携带（`entryCarry`）若中间路径穿过异色 Arc 盒则保守拒绝。
2. **起手偏好与孤立纵连规则**：
   - 无前置约束的孤立起手或纵连段落：$x \ge 0.5$ 优先右手（$R$），$x < 0.5$ 优先左手（$L$）；标准反射坐标系下破平严格镜像对称。
3. **镜像配置段落只读检测（Read-Only `symmetryPairs` Tagging — 不做硬绑定）**：
   - 按小节/空闲间隔切分候选段落，提取相对时间、物件类型、颜色与坐标指纹，识别三类等价段落对：**平移重复对**、**左右镜像对**（$x \mapsto 1-x,\; \text{color } 0 \leftrightarrow 1$）、**上下/天地对偶对**。
   - **重要约束（v1.1 修订）**：Stage 1 **仅检测并冻结只读元数据 `symmetryPairs`，严禁在粗布局阶段强制两段共享手序模板**——防止几何对称但入口染色、保护 Token 或前序手指位置不同的两段被硬绑出非法冲突或别扭衔接。实际对称优选统一延迟至 Stage 2.2.3 做状态兼容的**软对齐**。

### 1.5 Coarse Placement 验证（Coarse DRC Signoff · v1.1.1 修订）
1. **声明分工合规（蓝左红右）与未决冲突登记**：
   - 除局部单手双蛇证书窗外，全谱**声明分工**严格满足蓝蛇归左手系（`L*`）、红蛇归右手系（`R*`）。
   - Coarse 出口允许双手触点在同点/重叠区暂时重合；独立回放若检出尚未解决的实际 `E007`（如附带错染、同点双蛇加天键抢判、灰蛇后抢染等），**必须显式标记为待解决冲突并传入 Detailed Placement，严禁记作通过**。
   - **实际回放 `E007 == 0` 属于 Detailed Placement（2.4 节）的硬验收条件，而非 Coarse 出口硬门槛**。
2. **全物件无漏标**：`J001` 重建的得分物件与零分物理输入义务全部分配至 $F$ 内合法手指（无 `E002`），单指时间线无重叠（`E005`），同押包未拆分为未注册滑键（`T001`）。
3. **元数据冻结完备**：全部 Track 0/1/2 证书（含并发配额、单手双蛇窗、6 键诊断）、`conflictWindows` 清单、待决实际冲突清单与只读 `symmetryPairs` 标注完备。

---

## 2. Detailed Placement（精细布局与合法化）

**目标**：以**独立完整时间轴重放**为唯一裁判，通过「状态感知联合规划为主 + 轻量正交原语为辅」消除全部红线与染色歧义，并在合法前提下完成角色/拓扑优化与多指合法化。本阶段签核后锁定触点集合、手指归属及真实 `down/up` 时钟（仅保留 Stage 3 → Stage 2 的受控 ECO 通道）。

### 2.1 精细布局的统一准入不变量（v1.1 校准）
1. **稳定事件多重集进度判据**：剥离易漂移时间戳，以 `(规则/歧义类型, 实际控制器, 源物件身份, 判定 ID)` 构建稳定多重集（`E007` 按 `arcHandActualEvents` 展开）；每步提交必须严格缩小错误+歧义多重集，严禁新增红线、歧义、丢失命中或改变离散消费。
2. **增量/过渡峰速硬门控（v1.1 解除原谱高密蛇误杀）**：
   - 门控仅针对**求解器新引入或修改的过渡/桥接/自由转移段**：任何修改不得在这些段上新引入超限峰速（$v > v_{\text{trig}}$），且原有超限过渡峰速不得升高。
   - **显式豁免原谱高密度折线蛇内部原始中心跟随段（`authored-fast-following`）**：在进入 Stage 3 化简之前，原谱自带的高密折线蛇原始跟随尖峰不阻塞 Stage 2 的合法红线修复，防止误杀合法解。
3. **单层鲁棒性准入契约（v1.1 取消 81 组组合过载与嵌套 `T002`）**：
   - 在线合法化与窗口规划仅执行**单层验证**：（a）无外层扰动的名义路径通过完整 `check`（含单层 `T002` 与 `T003`）；（b）对修改区施加单层连贯局部移时/移位探针（至多 6 方向，不独立拆扯单边端点制造非物理时间压缩），**外层扰动内部强制启用 `OuterNominalReplay`（只验名义命中/消费/染色/`E007`/连续性，严禁二次嵌套内层 `T002`）**。
   - 原先的 9/27/81 组独立多时钟压力测试降级为**可选离线诊断模式**（`legacyEndpointDiagnostics = false`），不作为在线硬拒门槛。
4. **冻结认证额外指边界**：双指规划与角色优化期间，冻结已认证辅助指触点的路径、真实命中、消费、染色事件及同手几何指标。

### 2.2 Normal Optimization（双指精细布局：主次倒置后的精简架构）
彻底抛弃现有求解器「30+ 历史特判补丁堆叠 + 局部重规划垫底」的低效结构，采用 **「状态感知联合主求解器 → 4 组轻量正交基础原语 → 全局角色与软镜像优化」** 的三层结构：

#### 第一层（主求解器）：基于 1.3.3 耦合冲突窗的状态感知联合规划（State-Aware Joint Conflict Planner）
面向 1.3.3 预标的 `conflictWindows` 及粗布局红线聚类窗（间隔 $\le 600\text{ms}$ 聚类，`E006` 沿染色因果链最多前溯 $2500\text{ms}$，自适应窗宽 $2400/4800/10500\text{ms}$，接缝避开判定名义时刻 $\pm 3\phi$），作为双指红线消除的**第一主引擎**：
1. **显式状态编码与去重键**：
   - 在窗口内束搜索（默认 `beamWidth = 12`）的状态向量与状态签名中，原生编码全部影响下游合法性的真实物理与染色状态：
     $$S = \big(\text{active}[L, R],\; \text{colorOwner}[0,1],\; \text{cooldownUntil}[0,1],\; \text{protectionToken}[0,1],\; \text{holdStarted},\; \text{futureDutyReservation}\big)$$
   - 从入口读取真实全局重放边界状态，并强制**出口状态守恒契约**（窗后 $1000\text{ms}$ 内将命中颜色的持有手、保护位与冷却截止时间均不恶化）。
2. **内建正交联合动作空间**：
   - **意图职责与附带错染解耦**：窗口内束搜索过滤手别合法性时，只针对触点的**真实意图职责**（声明同色职责 + 真实离散消费，剔除旧回放中的附带异色误触 `E007`），避免合法手变体与偏移变体被过早剪死。
   - **双手同步入场、重叠盒内分开落点与天键接蛇（v1.1.1 明确纳入）**：面向同点双蛇、重叠盒起手及“天键接蛇（`press + arc`）”/多段连续蛇耦合场景，允许**带按键任务（`c.press`）与多段连续蛇的双手同时到场**，并在各自本色判定盒容差内分别选择左右/上下分开的落点与同步入场时钟——区分于“必须站到异色框外”（同点时 $0.90r$ 与 $1.10r$ 矛盾），并消除对侧手因独立选中窗口中点延迟（如晚到 42ms）引发的先手抢判 `E007`。
   - 同步支持：正确手别颜色归属（`E007` 硬验收）、双指正交刚性互斥偏置（当异色框可分离时落在 $1-f=0.90$ 内缩框内）、灰蛇后无冷却龄期重置（`post-gray-age-reset`）、交叉避让平滑偏移（`crossing-avoidance-bump`）、受保护断口缝合（`legal-owner-bridge`）、颜色错峰接入（$40/60\text{ms}$）、受保护安全抬手借指（严格依赖状态位 `protectionToken == true` 或无色 Hold）、冷却贯穿续持 + 短阻挡键迁至对侧空指、双路有界窗口/后缀互换、以及 Hold/Arc 周期性交替访问（遇离散键自动安全切分前后缀）。
3. **两级风险准入与高效排序**：
   - Tier 1（零新增单层 `T002`）严格优先于 Tier 2（仅允许在**新恢复的命中**上存在 `T002`，严禁在旧命中上新增 `T002`，且须严格减少 `E001+E006` 与总错误数）；按 `(tier, stableErrors + ambiguities, 增量超速积分, W)` 择优。

#### 第二层（轻量前置/收尾）：4 组正交通用基础原语
仅保留以下 4 组互不重叠、低开销的通用原语，用于快速处理无需整窗重规划的孤立单点缺陷（前置快修或主求解器收尾）：
1. **原语 A — 保形源窗口互斥曲线（`SourceWindowExclusiveCurve`）**：面向孤立 `J010` 染色歧义或 `E007` 附带错染，64 步二分精确求解异色灰蛇释放交点，在 $1-f=0.90$ 相位安全框内沿 X/Y 正交投影出最小常量偏置（支持局部空闲段接入与整触点常量平移），保留原始蛇形。
2. **原语 B — 原子接触时间表变换（`AtomicContactCalendarOp`）**：统一收编单触点的源窗口提前接入（`source_window_early_entry`）、同指无按下缝合（`source_window_stitch`）、判定后安全早抬（`post-score-tail-release`）、无连续职责误染携带裁回 `8ms`、以及无命中空档/受保护抬手处的单键切分补键。
3. **原语 C — 空闲窗恢复（`IdleGapRecovery`）**：在真实空闲食指间隙内插入孤立静态控制（`recover_idle_index`）或同色链跟踪控制（`recover_idle_following`）。
4. **原语 D — `T003` 裕度交集与擦边排斥（`SharedMarginCore`）**：对孤立 `T003` 求解并发物件 $1-f=0.90$ 交集中心、或将擦边触点推离非负责源，以及天键同刻分叉头部偏置（`BifurcatedSkyHeadEntry`）与静态捷径转源跟踪。

#### 附：《旧算子合并与退役映射表》（算子瘦身与迁移清单）

| 旧代码模块 / 算子群 | 当前数量/规模 | v1.1 处置方式 | 归并目标 / 退役理由 |
|---|---|---|---|
| `source_window_exclusive_acquisition`、`J010LocalAcquisitionDisplacement`、`J010MovingExclusiveAcquisition`、`J010ReleaseAwareRetreat`、`exclusive_acquisition`、`pocket_repair`、`wrong-acquire-avoidance`、`Stage2T003ExclusiveCorridor`、`Stage2SimultaneousColorPriorityPair`、`Stage2TouchPriorityExclusive`、`Stage2WidePairWithTargetReturn` | 11 套重叠偏置算子 | **合并为 1 组** | 全部由**原语 A（`SourceWindowExclusiveCurve`）** + 主求解器内建正交互斥网格统一替代；删除固定硬编码偏移（`0.18/0.22/0.32/0.60`）重复试探 |
| `stage2_transactions.cpp`（Wave 1）、`stage2_wave2.cpp`、`stage2_wave3.cpp`、`calendar_transactions.hpp` 中的 25+ 硬编码日历特判（如 `PairedChainClosure`、`AncestorPacketClosure`、`TailTrajectoryDownTransfer`、`FusedColorCalendarClosure`、`BifurcatedRouteCalendarClosure`、`AsymmetricRouteHandoffAndSuffixPermutation`、`Stage2DualHoldAlternatingSplit`、`Stage2RouteBothColorsBeforeOffload` 等） | 25+ 特判事务（>4,800 行） | **合并入主求解器后分批退役** | 其本质均为「染色冷却贯穿 + 阻挡迁移 + 双路后缀互换 + Hold/Arc 交替」，统一由 **Stage 2.2 第一层状态感知联合主求解器**按真实状态机自动搜索生成，消除硬编码魔数（如 `-158ms/+81ms/-131ms`） |
| `causal_repair`（`repair.cpp:855–2571` 中的 38 个串联特判分支）及 legacy 循环内联修补（`reacquisition-spread`、`released-control-reentry`、`existing-contact-suffix-exchange`、`continuous-track-stitch`、`continuity_repair`、`presence_repair`、`occupied_continuous`） | ~45 个特判分支（>2,600 行） | **拆解归并 + 退役** | 通用单点动作收敛入**原语 B / D**；多触点耦合逻辑并入**状态感知联合主求解器**；深度递归嵌套修补彻底退役 |
| `stage2_historical_integration.cpp`（6 个历史整合算子）与 `stage2_t003.cpp`（12 个 T003 子算子） | 18 个子算子（~1,250 行） | **精简合并** | 仅保留 `T003SharedIntersectionCenter`、`T003IncidentalGrazingExclusion`、`BifurcatedSkyHeadEntry` 作为**原语 D**，其余卸载/走廊/合并算子并入主求解器与原语 B |
| `reentry.cpp`（`ordered_color_reentry` 81 变体、`protected_owner_refresh`）与 `delayed_exclusive` | 3 个重入算子 | **降级 + 轻量化** | 受保护刷新与错峰重入由主求解器原生状态机表达；81 组独立四时钟压力校验降级为**离线诊断模式**（默认关闭） |
| `route_windows.cpp`（`optimize_route_windows`）与 `legalize.cpp`（`legalize_local_path`） | 2 个默认关闭实验分支 | **归并 / 退役** | 窗口/后缀互换由主求解器覆盖；孤立补判由原语 C 与 Stage 3.3 桥接展宽覆盖 |
| `recovery.cpp`（`recover_idle_index` / `recover_idle_following` / `recover_discrete_inputs`） | 3 个恢复算子 | **保留并精简为原语 B/C** | 移除 9 组独立端点组合过载，统一接入单层连贯移时与增量峰速门 |
| `stage2_wave3.cpp` 中的 `Stage2SameHandDualArcOffload`、`Stage2AtomicFourDownPacket`、`Stage2SeparateDownFromCertifiedCarrier` | 3 个多指算子 | **保留迁移至 Stage 2.3** | 归入多指精细布局阶段，受前置 Track 0/1/2 证书与同手几何门控统一调度 |

#### 第三层：拓扑与角色全局优化（含镜像段落软对齐）
在全谱红线清零后，于固定总做功预算（$\le 1.03 W_0$）与入口一次性固定的 `tail2s` 容许带（`nearTieFraction = 0.001`）内执行：
1. **公共空闲分量角色 DP（`optimize_index_roles`）**：仅在双指公共空闲缝隙切分连通分量（保持 $\le 2\text{ms}$ 同押包完整，不改运动 Arc 路径与时钟），在硬 `E007` 约束下依次优化：估计空中交叉暴露 $\int \max(0, x_L - x_R)^2 dt$ $\succ$ 跨中线反手暴露 $\sum \int \max(0, s_f(x_f - 0.5))^2 dt$ $\succ$ 水平交叉押数 $\succ$ 总做功 $W$。
2. **延迟接入与紧凑携带切分（`optimize_deferred_entry` / `optimize_compact_carry`）**：将长携带触点安全切分为「短按下前缀 + 延迟连续控制后缀」（严禁触发未受保护冷却），暴露新空闲分量供角色 DP 重优。
3. **三键换手优化（`optimize_role_handoff`）**：利用对侧受保护或无色 Hold 食指代打孤立极大 3 纵连中间键（单层连贯移时验证通过且改善 `(tail2s, W)` 后采纳）。
4. **镜像段落软对齐（v1.1 修订：Soft Symmetry Alignment）**：
   - 读取 Stage 1.4.3 产出的只读 `symmetryPairs`，仅在以下条件**全部满足**时对齐对称角色映射：
     1. 两段落的入口与出口染色归属、保护 Token 及相邻衔接手指状态兼容；
     2. 对齐后零新增红线/歧义/增量峰速超限；
     3. 代价严格留在既定 $(1.03 W_0,\; 0.1\%\,\text{tail2s})$ 容许带内。
   - 若入口状态不兼容则优雅跳过并记录 `symmetry-alignment-skipped` 诊断，绝不硬拗非法或别扭手序。

### 2.3 Multiple-Finger Optimization（多指精细布局与合法化）
面向 Stage 1.2 切分出的多指区，严格在 Track 0/1/2 证书与单手双蛇特例配额内求解：
1. **证书驱动多押包补全（`complete_necessary_packets`）**：优先使用空闲食指与无色 Hold 借指，再按 `thumb > middle > ring` 分配辅助指（Track 1/2 严格仅限拇指）；碰撞时在离散判定盒 $1-f = 0.90$ 内做空间微偏扫掠；$\le 8\text{ms}$ 必要静置短按下允许附带命中连续判定但不扩展为长控。
2. **外科手术式辅助指卸载与续持闭环**：将阻塞食指的并发 Hold 或长链同色蛇卸载至同手拇指（`certified-same-color-carrier`），剥离食指路径中的多余下探折返；对含天地键的 4 押包执行原子重组（地键交拇指、天键交食指、左右有序）。
3. **同手几何门控与冗余降阶**：监控 `sameHandPairSeconds`、平方跨度暴露 $\int \|p_a - p_b\|^2 dt$ 与峰值跨度 `peakSpanCoordinates`（快轮 $\le 1.0$，严禁拇指越位食指上方或中指越位食指下方）；双蛇间距 $\le 1.0$ 且出现冗余中指/无名指时自动降阶回「食+拇指」（`SameHandDualArcOffload`）；单手双蛇证书窗内保持两色独立触点互斥距离与跨度安全。
4. **超容量 6 押诊断保留**：在 5 指基础解上无侵入保留第 6 键物理输入并标记 `E004` 容量越界。

### 2.4 Detailed Placement 验证（Detailed DRC Signoff）
1. **红线与实际 `E007` 全清零（硬验收条件）**：在独立完整时间轴重放下标定 `status == "valid"`，实际 `E007`（含附带错染、同点抢判与灰蛇后抢染，仅豁免已认证局部单手双蛇窗）、`E001–E006`、`J001–J010`、`T001`、`T003` 与染色歧义数全为 `0`。
2. **多指合规与同手几何守恒**：实际并发触点峰值 $\le 5$，辅助指全具生效证书与配额合规。
3. **单层鲁棒与增量峰速通过**：名义单层 `T002`、单层连贯移时探针（内层仅名义重放，不嵌套 `T002`）及增量过渡峰速门全部通过。
4. **默认拓扑锁定（Topology Lock）**：冻结触点 ID、手指归属及真实 `down/up` 时钟进入 Routing（仅保留 3.2.4 定义的受控 ECO 通道）。

---

## 3. Routing（轨迹布线、化简与物件微调）

**目标**：在锁定合法触点拓扑之上构建连续平滑轨迹，精准化简高密度折线蛇并消除真实物理黄线，基于校准版 TA 稳定度模型微调落点以最小化运动能量 $M$，并通过单层连贯扰动与双镜像签核。

### 3.1 Connection（运动轨迹建网与校准版连续时间黄线审校）
1. **逐手指连续轨迹建网**：
   - 将同指触点按时间串联（触点内分段线性 + 触点间直线自由转移下界，自动合并共线同速冗余节点确保细分不变性）；连续接入与过渡使用 `source_control_clocks`，真实按下 `8ms` 驻留段严格静止。
   - **平滑度主目标（狄利克雷运动能量）**：
     $$M = \sum_{i} \frac{\|p_i - p_{i-1}\|^2}{\Delta t_i} \quad (\text{coord}^2/\text{s})$$
2. **校准版连续时间黄线触发器（v1.1 解耦 100ms 位移与短窗急折返）**：
   - 基础公开标尺：参考半径 $r_x = 1.9/8.5 \approx 0.2235$，参考相位 $\phi = 20\text{ms}$，峰速阈值 $v_{\text{trig}} = r_x / \phi \approx 11.1765\text{ coord/s}$。
   - 对每根手指的连续轨迹，解析检测三类黄线异常（职责严格分离）：
     1. **瞬时峰速超限**：$v(t) > v_{\text{trig}} \approx 11.1765\text{ coord/s}$；
     2. **时间窗位移超限**（保留短窗与中长窗 $w_{\text{disp}} \in \{20\text{ms}, 100\text{ms}\}$）：
        $$|p(t + w) - p(t)| > v_{\text{trig}} \cdot w$$
     3. **短窗急折返超限**（v1.1 修订：**仅在短时间窗 $w_{\text{rev}} \in \{20\text{ms}, 40\text{ms}\}$ 检测，彻底取消 $w = 100\text{ms}$ 的折返触发**）：
        定义窗内折返距离 $R(t, w) = \frac{L(t, t+w) - |p(t+w) - p(t)|}{2}$ 与**窗内有效折返速度** $v_{\text{rev}}(t, w) = \frac{2 R(t, w)}{w}$，触发条件为：
        $$v_{\text{rev}}(t, w) > \alpha_{\text{rev}}\, v_{\text{trig}} \quad (\alpha_{\text{rev}} = 0.90,\; \text{即 } v_{\text{rev}} > 10.0588\text{ coord/s})$$
        等价于折返距离门槛：
        - $w = 20\text{ms}$：$R(t, 20\text{ms}) > 0.45\, r_x \approx 0.1006$；
        - $w = 40\text{ms}$：$R(t, 40\text{ms}) > 0.90\, r_x \approx 0.2012$。
        仍沿用分段仿射减范数凸性的解析内部驻点求解，无采样漏检。
        - *物理一致性验算*：温和 16 分小幅摆动（$v = 5.0$，$v_{\text{rev}} = 5.0$）、50ms+50ms 振幅 $0.46$ 大折返（$v = 9.2$，$v_{\text{rev}} = 9.2$）、以及 `gloryroad:future`（峰速 $9.61$，$v_{\text{rev}} \le 9.61$）均**严格安全通过**；90° 正常弯折在 $v < v_{\text{trig}}$ 下永不误报；而 20ms+20ms 高速 180° 急甩（$v > 10.06$，折返加速度 $> 1000\text{ coord/s}^2$）与 *Aegleseeker* 折线蛇仍被精准捕获。
3. **默认保形与无死锁豁免优先级（v1.1 显式规则）**：
   - 全谱 `yellowLineClear == true` 时直接 **early-accept** 并冻结全部原始坐标。
   - 存在黄线时，合并相连触发区间并向两侧扩展 $\pm \phi$ 形成初始**黄线豁免编辑区（`yellowRegions`）**，豁免区不可逐轮外扩。
   - **大振幅回缩保护优先级铁律**：大振幅连贯蛇转向极值（$|\Delta x| > 2r_x$ 或 $|\Delta y| > 2r_y$）的 $\le 5\%$ 回缩保护**仅作用于 `yellowRegions` 之外的正常段**；凡已划入初始 `yellowRegions` 的局部异常窗，自动解除窗内极值回缩锁，彻底杜绝「既报黄线又锁死振幅」的数学无解死锁。

### 3.2 High-density Arc Simplification（高密度折线蛇化简与受控 ECO）
在 `yellowRegions` 内（提案边界向内对齐至 `1e-7 ms` 网格防镜像 ULP 外溢）执行源窗口驱动的局部化简：
1. **受控窗口节点图与空间盒**：将区内连续判定点映射到真实 `Source` 可用窗 $[w_0+\phi, w_1-\phi]$，联合 $\{t-\phi, t, t+\phi\}$ 构造安全内缩盒 `source_box`（$f = 0.10$，对应 3.3 TA 100% 稳定核心）；每个真实 `8ms` 按下共享单一位置变量，区外端点与未授权触点固定。
2. **精确物理下界剪枝**：计算任意两空间盒组 $(i, j)$ 间最小欧氏间隔除以扣除 `8ms` 驻留后的可用移动时长，得到必要峰速下界 `minimumRequiredPeakSpeed`；若下界 $> v_{\text{trig}} + \epsilon$，直接剪枝该时钟子问题。
3. **三级递进局部化简算子（保留多候选供完整回放择优）**：
   - **共同静置放置（`stationary-placement`）**：求非固定受约束判定盒公共交集，取距两端固定点中点最近点静置（直接化简 *Aegleseeker*/*Far Away Light* 高密单点折线蛇）。
   - **盒约束振幅平滑（`amplitude-smoothing`）**：在判定盒与 `8ms` 变量约束下，迭代求解凸狄利克雷能量最小化 $\min_{\{q_i \in B_i\}} \sum \frac{\|q_i - q_{i-1}\|^2}{\Delta t_i}$。
   - **源窗口移动时钟展宽（`transition-widening`）**：对区内连续判定点尝试推向可用窗口最早/最晚安全时刻（`clockVariant ∈ {-1, +1}`）后重解平滑路径。
   - **互不重叠热点组合**：组合多个独立可清除黄线区，恢复区外 RAW 坐标后统一完整重放验收。
4. **受控 ECO 回退通道（Rip-up & Reroute，v1.1.1 明确边界）**：
   - **唯一触发条件**：当某黄线区遍历全部合法 `Source` 判定时钟组合后，3.2.2 的精确物理下界仍数学证明 `minimumRequiredPeakSpeed > v_trig + eps`（即当前锁定的手序分配或 `down/up` 时钟在 $v_{\text{trig}}$ 下不可布线），或者任何轨迹微调必须改变手别归属或入场时序才能保持完整回放合法。
   - **严格界限**：每谱累计最多触发 **1–2 次定向局部 ECO**；仅将该不可布线小窗（含上下游衔接缓冲）退回 Stage 2，允许在窗内重选换手/借指或松动 `down/up` 时钟（窗外触点与多指证书边界全部冻结），随后重新执行 Detailed Signoff → Routing → Final Signoff。若 2 次 ECO 后仍不可布线，诚实标记 `completed = false` 并保留最近已验合法检查点。

### 3.3 Cell Adjustment（物件触点微调与校准版 TA 稳定度模型）
在拓扑锁定（除 ECO 外）与正常段冻结前提下，允许微调 Tap、ArcTap、桥接端点及连续控制触点落点以降低位移与 $M$，并受**校准版 Touch Area（TA）稳定度模型**统一约束：

1. **校准版归一化 TA 稳定度模型（v1.1 彻底消除 8.9% 冲突与各向异性）**：
   - 将触点 $p = (x, y)$ 映射至物件判定盒 $B$ 的**各轴归一化坐标** $(u, v) \in [-1, 1]^2$：
     - **标准 Arc**：$u = \frac{x - x_c}{r_x},\; v = \frac{y - y_c}{r_y}$（$r_x = 1.9/8.5 \approx 0.2235,\; r_y = 2.5/8.5 \approx 0.2941$；若 $y_c \le y_{\text{sky}}$ 且 $y_c + r_y \ge y_{\text{sky}}$ 则上方无界，仅计下边界 $v \ge -1$）。
     - **Sky（ArcTap）**：$u = \frac{x - x_c}{r_x \cdot \text{width}},\; v = \frac{y - y_c}{r_y}$（同低空上无界规则）。
     - **Ground Tap / Hold**：$u = \frac{x - x_c}{0.25}$，下方无界，仅计上边界归一化距离 $1 - v = \frac{y_{\text{ground}} - y}{r_y}$。
   - **标定 TA 半径**：在归一化判定盒空间中，将人手落点/追踪散布圆盘 $D((u, v), r_{\text{TA}})$ 的半径直接标定为与规则同源的空间余量比例：
     $$r_{\text{TA}} = f = \mathbf{0.10}$$
     （物理上对应标准 Arc 上半轴 $(0.10\, r_x, 0.10\, r_y) \approx (0.0224, 0.0294)$ 的落点散布椭圆、Ground Tap 上横向 $0.025$ 坐标散布，各轴等比归一化，彻底消除旧公式 $8.9\%$ vs $31\%$ 的各向异性失真）。
   - **稳定度定义与阈值**：
     $$\text{Stability}(p, B) = \frac{\text{Area}\big(D((u, v), r_{\text{TA}}) \cap B_{\text{norm}}\big)}{\pi r_{\text{TA}}^2} \ge \mathbf{99.5\%}$$
   - **校准后的精确最大允许偏离比例（数学解析核验值）**：
     | 位置 / 物件类型 | 精确归一化上限 | 对应物理最大偏离 | 与上游模块的数学自洽性 |
     |---|---|---|---|
     | **零溢出核心（$\text{Stability} = 100.0\%$）** | $|u|, |v| \le \mathbf{90.00\%}$ | Arc: $0.2012 \times 0.2647$；Tap: $0.2250$ | **与 1.2 敷配置交集、2.2 `SourceWindowExclusiveCurve`、3.2 `source_box`（$1-f=0.90$）100% 重合** |
     | **单边极限（$\text{Stability} = 99.5\%$，弓形深度比 $t_{0.995} = 0.041265$）** | $|u|_{\max}$ 或 $|v|_{\max} = \mathbf{90.41\%}$ | Arc: $\Delta x_{\max} = 0.2021,\; \Delta y_{\max} = 0.2659$；Tap: $\Delta x_{\max} = 0.2260$ | 宽松容纳常规互斥偏置（$0.18 = 80.5\%\,r_x,\; 0.22 = 74.8\%\,r_y$）、*Aegleseeker*/*Far Away Light* 折线蛇静置及离散微调（$0.18 = 72\%$） |
     | **双边角点极限（$|u| = |v|$，每边溢出 $0.25\%$，深度比 $t_{0.9975} = 0.025955$）** | $|u|_{\max} = |v|_{\max} = \mathbf{90.26\%}$ | Arc: $(0.2018, 0.2655)$ | 提供平滑角点惩罚（较单边多内缩 $0.15\%$ 半宽），且**仍严格包住 $90.00\%$ 的 `source_box` 角点（稳定度 $= 100\%$）**，绝不与上游打架 |

2. **时空联合稳定度、防误染与桥接展宽**：
   - 移动 Arc 在其相位安全窗 $t \in [t_{\text{hit}} - \phi, t_{\text{hit}} + \phi]$ 内每个时刻均满足 $\text{Stability}(p(t), B(t)) \ge 99.5\%$；
   - 离散按下微调（保持 `8ms` 驻留静止）须确保相位邻域内无未释放异色 Arc / 辅助几何误染（若采用更保守的离散内缩 `input_inset = 2`，对应 $82.1\%$ 半宽，天然满足 $100\%$ TA 稳定度）；
   - **桥接展宽精修（Bridge Polish）**：对绕路/衔接桥接尝试 $2\times, 4\times, 8\times$ 外接展宽以压低桥接峰速。
3. **局部改善与外围单调契约**：
   - 目标黄线区清零且区内 $M$ 严格下降；编辑区外任意时间切片的瞬时速度与累计 $M$（含自由转移下界）不得增加；全局 $W$、峰速、$M$、最大黄线严重度均不增加，`tail2s` 与 `sideExposure` 守恒于入口一次性固定的 `0.1%` 容许带内（删节点不算物理改善）。

### 3.4 Routing 验证（Final Signoff — 单层扰动 + 双镜像完备签核）
最终输出必须完整通过以下四维独立签核，任一维未通过则回滚未完成事务并如实报告 `completed = false`：
1. **红线全清零**：从 RAW `Source` 独立重放，确认 `status == "valid"`、`E001–E007` / `J001–J010` / `T001` / `T003` / 染色歧义全零、得分与零分物理输入无丢失、辅助指证书与同手几何冻结。
2. **校准版 TA 稳定度 $\ge 99.5\%$ 与单层连贯时空扰动通过（v1.1 严禁嵌套 `T002`）**：
   - 全部判定触点满足 3.3 定义的 $\text{Stability}(p, B) \ge 99.5\%$（移动 Arc 在 $\pm\phi$ 窗内全程满足），且无外层扰动的名义路径通过单层 `T002` 校验。
   - **6 方向局部连贯时空扰动（`coherent_local_perturb`）**：仅作用于累计发生改动的路径窗口，施加 $(\pm 0.1 r_x, \pm 0.1 r_y, \pm 20\text{ms})$ 扰动，内部边界梯形平滑过渡（斜率变化 $|\Delta\text{slope}| \le 0.5$、坡长 $\ge 40\text{ms}$，保持时间严格单调）。
   - **单层不嵌套铁律**：上述 6 组外层扰动重放**必须运行于 `OuterNominalReplay` 模式——只检验名义命中、物理消费、染色、E007 与路径连续性，严禁二次嵌套检查内层 `T002`**，彻底根除 $\pm 40\text{ms}$ 双重叠加误拒。
3. **校准版连续时间黄线清零与区外保形**：全谱满足 3.1 校准后的 `yellowLineClear == true`，`yellowRegions` 外正常轨迹与大振幅极值（$\le 5\%$）严格守恒。
4. **严格双镜像签核**：独立构建水平反射谱面（`x -> 1-x, lane -> 5-lane, color 0 <-> 1, L <-> R`）并建立双射物件/判定映射，双向同步通过名义完整重放及 6 方向单层连贯扰动；核验节点拓扑、事务决策完全一致，浮点数值差异控制在 `≤ 8 ULP` 内。

---

## 4. 工程执行、多核并行与分阶段交付路线

### 4.1 实施分工与不可违背的工程红线
1. **角色与工具分工**：
   - **架构主控（主代理）**：负责方案设计、公式核验、原子任务拆解、代码 diff 审核、回归指标核对与阶段签核决策。
   - **代码执行与批跑验证（`codex` MCP）**：待用户确认 v1.1 方案并下达开工指令后，统一调度 `codex` MCP 执行具体 C++/Python 代码修改、CMake 编译、单元测试、42 谱代表集消融与 728 全量批跑。
2. **硬工程红线（所有 Sprint 强制执行）**：
   - 严禁读取历史手序或回退冻结输出（`historicalContacts: false`、`frozenOutputFallback: false`）；
   - 严禁按谱面 ID、曲名或时间戳编写特判规则；
   - 严禁引入官方定数或 A 模型残差作为 B 求解/精修目标（官方定数仅用于固定代表集分层抽样）；
   - 严禁修改 `models/`、冻结 P13 产物及前端代码；
   - 严禁执行任何 `git` 写操作（commit/reset/checkout 等）。

### 4.2 多 CPU 核并行执行工程规格
为彻底消除单进程串行批跑瓶颈，在 `corpus_runner.py`、42 谱代表集回归、728 全量回归及离线校验工具（如 `ruler_validation.py`）中统一提供显式多核并行能力：

1. **统一 CLI 参数规范**：
   - `--jobs <N|auto>`（保留 `--workers` 作为等价别名）：
     - `--jobs 1`：严格串行模式（用于单谱调试与确定性基准对照）；
     - `--jobs N`：显式指定并发 worker 进程数（校验 `1 <= N <= available_cpus`）；
     - `--jobs auto`：按可用物理核数与内存预算自动留余量设定（例如 `max(1, min(physical_cores - 1, mem_safe_jobs))`），避免打满宿主机导致调度抖动。
   - `--threads-per-job <K>`（默认 `1`）：当 `--jobs > 1` 时强制约束单个 worker 进程内部的原生线程数，并显式注入 `OMP_NUM_THREADS=1`、`OPENBLAS_NUM_THREADS=1`、`MKL_NUM_THREADS=1` 等环境变量，**彻底杜绝外层多进程 × 内层多线程的 CPU 超卖**。
2. **无竞态隔离与确定性汇总**：
   - **目录与文件隔离**：每个谱面 worker 使用独立的临时子目录（`out/processes/<slug>/`），所有产物（`plans/<slug>.json.gz`、`judgment/<slug>.json.gz`、`stages/<slug>.before-refine.json.gz`）先写入带 PID 的私有临时文件，再通过原子 `replace` 落盘，零共享写冲突。
   - **确定性结果序与原子汇总**：主进程维护按 `chart_id` 升序排列的槽位表；无论 worker 完成先后顺序如何，最终 `summary.json` 中的 `rows` 始终按确定性谱面序排列并以原子写更新；`protocol.json` 将并发度记为运行时元数据而不影响谱面结果。
   - **并行确定性硬验收**：同一清单下，`--jobs 1` 与 `--jobs N` 产出的每个谱面手序计划、统计指标及双镜像检验结果必须**比特级/拓扑完全一致**。
3. **并发 Fail-Fast 与 Watchdog 公平性**：
   - **确定性 Fail-Fast**：`--fail-fast` 在并发模式下一旦检测到任一谱面运行出错或软件验收失败，立即停止派发新任务并干净终止/取消在途子任务；若多个在途谱面几乎同时失败，主进程按确定性谱面索引排序选取**首个失败谱面**写入 `failure.json` 并返回非零退出码。
   - **Watchdog 公平性**：由于每个谱面内部自带 `maximumSeconds` / `repairSeconds` 预算，多核并发必须留出 CPU 余量（`auto` 至少留 1 核给调度与 IO）并监控每谱实际 wall-time 与 CPU-time 比例；严禁因过度并发导致 CPU 饿死而触发随机 watchdog 误杀（若检测到某谱触发 watchdog 且 `wall_time >> cpu_time`，在日志中显式标记 `scheduler-contention` 诊断）。

### 4.3 三阶段渐进实施路线（严禁大爆炸重写）

| 阶段 | 核心改造范围 | 关键工程交付物 | 强制签核验收门（Gate） |
|---|---|---|---|
| **Sprint 0**<br>修尺子 + 并行基建 | 1. 校准版 TA 稳定度（$r_{\text{TA}} = f = 0.10$，$\ge 99.5\%$）接入检查/精修；<br>2. 短窗急折返黄线（$w_{\text{rev}} \in \{20, 40\}\text{ms},\; v_{\text{rev}} > 0.90\, v_{\text{trig}}$）+ 确认 `yellowRegions` 内无极值回缩锁；<br>3. 清理全部外层扰动路径中的嵌套 `T002` 检查；<br>4. 打通 `corpus_runner.py` / `ruler_validation.py` 的 `--jobs <N\|auto>` 与 `--threads-per-job 1` 多核并行。 | - 尺子与鲁棒性规则/代码更新（`rules/*.json`、`motion.cpp`、`robustness.hpp/.cpp`、`refine.cpp`）<br>- 单元测试覆盖 TA 边界（90.00% / 90.41% / 90.26%）、短窗急折返与无嵌套 `T002`<br>- 并行版批跑与校验脚本 | 1. C++ 全量单元测试通过；<br>2. 固定 42 谱代表集上 `gloryroad:future` 等 100ms 急折返卡点清零，无合法解因 $\pm 40\text{ms}$ 被误拒；<br>3. 42 谱子集验证 `--jobs 1` 与 `--jobs N` 产物**拓扑与指标完全一致**，双镜像检验通过。 |
| **Sprint 1**<br>主攻红线通过率与耗时 | 1. 升级 1.3.3 耦合冲突窗预标（含 64 步灰蛇交点与正交互斥偏置）；<br>2. 落地 Stage 2.2 **状态感知联合冲突主求解器**（显式染色/冷却/保护/预留状态编码）；<br>3. 落地 2.1 **增量/过渡峰速门**（豁免原谱高密蛇内部段）；<br>4. 按《旧算子合并与退役映射表》完成首批重叠修补算子合并与退役，81 变体降级为离线诊断。 | - 状态感知联合规划核心与 4 组轻量正交原语<br>- 旧特判代码首批瘦身清理<br>- 42 谱消融对比报告（vs r72 基线） | 1. 42 谱**原生草稿质量**（修复前 `E007`、漏判、过渡峰速）显著优于 r72；<br>2. 42 谱最终红线通过数严格提升且零回退；<br>3. 单谱平均耗时较 r72（28.5s）显著下降；<br>4. 双镜像一致性与单层扰动全部通过。 |
| **Sprint 2**<br>布线闭环 + 多指/镜像收口 → 728 全量 | 1. 完善 Stage 3 凸能量化简 + 校准版 TA 落点微调 + 桥接展宽；<br>2. 落地 Stage 3 → Stage 2 **受控 ECO（≤1–2 次定向局部回退）**；<br>3. 前置 1.2 三轨多指证书（含敷配置宏单元与单手双蛇局部特例）并迁入多指算子；<br>4. 落地 1.4.3 只读 `symmetryPairs` + 2.2.3 **镜像软对齐**；<br>5. 清理剩余已退役旧算子。 | - 完整 Place & Route 闭环实现<br>- 42 谱最终签核报告 + 双镜像 `≤ 8 ULP` 校验<br>- `--jobs auto` 728 全量回归报告 | 1. 42 谱代表集红线、黄线、TA 稳定度（$\ge 99.5\%$）与双镜像全达标；<br>2. `--jobs auto` 完成 728 全量新鲜 AFF 回归，无运行错误、无回退、硬件/工程红线 100% 遵守。 |
