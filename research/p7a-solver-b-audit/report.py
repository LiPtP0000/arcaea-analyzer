"""Render P7A results from frozen measurements; no fitting or solver execution."""
from audit import *
def fmt(x,n=3):return '—' if x is None else f'{x:.{n}f}'
def pct(x):return '—' if x is None else f'{100*x:.2f}%'
def table(headers,rows):
    return ['| '+' | '.join(headers)+' |','|'+'|'.join(['---']*len(headers))+'|']+['| '+' | '.join(str(v).replace('|','/').replace('\n',' ') for v in row)+' |' for row in rows]
def main():
    summary=read(OUT/'audit_summary.json');charts=read(OUT/'chart_summary.json');by={q['id']:q for q in charts};rates=read(OUT/'all_rate_reconciliation.json');rb={q['id']:q for q in rates};rapid=list(csv.DictReader((OUT/'rapid_events.csv').open()));tech=read(OUT/'technique_rate_audit.json')['charts'];p5=read(ROOT/'runs/p5-pruned-candidate/unregularized.json');b2=read(ROOT/'runs/p6-systematic/B2-rate.json');ref={q['id']:q for q in read(ROOT/'runs/parta-v4-studies/structure/reference-inputs/inputs.json')['rows']}
    diff=dict(future='FTR',beyond='BYD',eternal='ETR',inscribed='INS',present='PRS',past='PST')
    def title(cid):return by[cid]['title']+' '+diff[cid.split(':')[1]]
    def tr(q):return [title(q['id']),q['rapid_count'],f"{q['alternating_fast_stream']} ({pct(q['alternating_fast_stream_fraction'])})",f"{q['forced_same_finger_proxy']} ({pct(q['forced_same_finger_proxy_fraction'])})",f"{q['suspicious_false_jack']} ({pct(q['suspicious_false_jack_fraction'])})"]
    lines=['# 求解器 B 正攻手序物理体检（P7A，只读审计）','',
      '**范围：冻结610谱，610份现存 B 执行缓存及对应原始 AFF 全部对账；未调用求解器、未训练/修改 A、未改 B 主代码。**谱单逐项等于 P5 protocol 的610个ID；不混入冻结范围之外的谱。缓存来自 `runs/a-deployment-728-parta-v2/inputs/<id>/`，每谱读取 `execution.json.gz/source.json.gz/chart.aff`。原始AFF独立语法扫描与冻结Source的物件类型、时刻和规范化sourceIndex逐一相等。','',
      '## 先看结论','',
      f"- 全库13,792个 `2ms < same-finger IOI <130ms`：中间有他手真实离散点击4,771个（{pct(4771/13792)}）；按既定B姿态受限/不满足轻松可达判据7,589个（{pct(7589/13792)}）；空闲且可达疑点1,432个（{pct(1432/13792)}）。**第二桶不是不可避免性的证明；第一桶也只是符合交互条件，不宣称玩家难度为零。**",
      f"- 提取高速单音流95,667音、84,695个相邻转移，左右交替82,474次，总交替率{pct(82474/84695)}；64谱没有满足本探针长度/速度条件的流，记未定义，不填0。",
      '- Designant. FTR 精确复现190次和57ms极值。自动三桶是28 / 151 / 11；**用户随后指出该段实际按交互处理，RLRL可避免同手硬抗；因此不能把151个“按B姿态受限”称为151个真实被迫纵连。57ms段必须作为整段重分手的重点反例，见第2节。**',
      '- Testify BYD的2221是计分判点物量，不是2221次下压。原始10s最大判点率31.70/s高于Designant FTR的23.30/s；但真实离散Tap/Sky峰值分别10.40/s与14.60/s。Phase 0动作峰值10.60/s与14.40/s确实反映不同段的真实下压密度，持续控制/分段头不能全当新点击。',
      '- B2-rate的技巧贡献增量+0.260190/+0.303123/+0.182059均精确复现，但三个原始技巧量均下降。rate门控≤1，贡献上升来自重拟合/尺度与权重变化，不是原始物理量被直接乘大。静态持蛇只解释部分几何尾部，不能把三谱统一归因于静态持蛇或“真实高速反手”。','',
      '## 1. 探针口径、坐标与边界','',
      '所有阈值见 `audit_summary.json parameters` 和 `research/p7a-solver-b-audit/audit.py`；全部为固定物理诊断阈值，不由官方定数、残差、曲名、模型输出或全库分位设定。OOF贡献只在最后的解释表读取，不进入分手分类或片段选择。','',
      '实际动作A精确复用 `runs/p2-xray-joint/features.py canonical`：被真实判点/物理消费绑定的contact开始，与物理消费时刻的 `(finger,time)` 集合并集。连续判点和路径结点不造新动作；同刻不同手指不合并。精度：时间整数微秒、位置1e−9分析坐标。动作中包含少量持续控制的入场/重入，本轮13,792个短同指间隔中13,668个第二击是Tap/Sky，另124个不是离散点击，机器表保留 `is_discrete_click`。','',
      '三桶按顺序互斥：','',
      '1. **高速正常交互条件**：同指a→b之间，另一手有真实Tap/Sky物理消费，主口径排除a/b两端±2ms同包点击；不按BPM推断。',
      '2. **按B轨迹受限的同指纵连候选**：无中间他手点击，且他手index在b时仍接触屏幕（细分实际染色Arc/Hold/普通接触），或释放不足35ms，或到目标的二维距离>.75、按释放余时所需均速>8单位/s、或目标反侧深度>.35。三类要求中的“被迫”只能作为这个固定姿态下的条件判断，源码与单条缓存不能证明所有手序都被迫。',
      '3. **空闲手伪纵连疑点**：无中间他手点击；他手index无接触、已释放≥35ms；从最近实际释放位置到B目标位置距离≤.75、所需均速≤8、反侧深度≤.35。该条件只给出局部换手候选，还未验证后续日历、同手其他指/人体姿态和完整染色判定。','',
      'Arc占用根据真实dye acquire/release序列还原；Hold占用要求当前contact真实命中过该Hold且名义持续区间覆盖目标时刻。`contact-present`常是另一手正在按同一双押包，不能误写成持蛇。释放时间从最近真实contact.end算；空闲手位置用最近真实释放点，**不利用未来接触位置反推一条更“方便”的路径**。颜色冷却是全局每色状态，只记录 `other_color_cooldown`，不据此禁止空闲手接普通Tap。','',
      '同时提供保守(.5距离/50ms/6速度)、主(.75/35ms/8)、宽松(1/25ms/10)三组可达性敏感性；反侧深度均≤.35。空闲可达疑点数分别812 / 1432 / 2359，说明这个诊断依赖阈值，不能当人工手序标签。105个事件对“严格开区间”和“排除2ms同包”判据敏感，两个中间点击计数都保留。2个事件没有另一手初始位置观测（MEGALOVANIA FTR/ETR首125ms）；它们落第二桶但标 `other_position_observed=false`，**不给强迫性结论**。18个第三桶疑点的他手下一次真实点击在35ms以内，需整段复核。','',
      '**时间原点：**所有 `t_ms`、片段起止是与Phase 0一致的motor时钟，零点=最早实际contact.start。B源时钟需加每谱origin_ms，原AFF时刻再加source_time_origin_ms；每条动作同时输出 source_clock_ms/aff_ms。原始物件峰值允许完整源时域（包括motor零点前的源头）；动作峰值使用完整实际接触时域。','',
      '## 2. 探针①：Designant专项、190次与57ms','',
      '### 2.1 人工正攻解释：不能用B的位置证明B的分手是必需的','',
      '**用户在本次审计中补充：**“那一段实际就是打的交互，手打 190 BPM 的三连硬抗有点太难了。这里如果拆成RLRL 就是两只手压力都很低。”本报告将其记录为该段的人工正攻解释，原文及作用范围见 `human_observation.json`。190 BPM在这里是用户描述的节奏理解，本轮没有把它替换为由视觉SV/timing数量推断的BPM，也没有拿它改任何标签或模型。','',
      '这指出自动第二桶的关键局限：57ms目标处“另一手距目标1.5、余49ms”是**沿用B此前手序**得到的状态。如果此前几音就按交互/RLRL分配，后续两手位置和释放日历也会改变，不能固定B造成的远距离，再据此宣布同指硬抗是谱面强迫。该段应写成“固定B姿态下可达性不足，但人工正攻解释指出可整段交互”，不是“证实纵连无可避免”。','',
      '用户解释支持下一轮检查整段的交互替代轨迹；本轮没有伪造逐音替代contact、把未回放的RLRL称为模拟器已验证，或把全谱190次都改成已确认错误。自动桶值保留便于复算，同时该段另加人工复核标记。只换第二击的单点检验不足，应连同之前分手、同步输入、后续动作及全部Arc/Hold义务一起对比。','',
      '### 2.2 五张指定谱三桶占比','']
    lines+=table(['谱面','短同指总数','交互条件①','B姿态受限②','空闲可达疑点③'],[tr(by[cid]) for cid in ['designant:future','designant:beyond','testify:beyond','gengaozo:future','abstrusedilemma:future']])
    lines+=['','Designant FTR 的11个第三桶疑点在保守阈值下为1、宽松下为26。190次的burst超额总质量为'+fmt(by['designant:future']['rapid_excess_sum'],6)+'，第三桶质量为'+fmt(by['designant:future']['suspicious_excess_sum'],6)+f"（{pct(by['designant:future']['suspicious_excess_sum']/by['designant:future']['rapid_excess_sum'])}）。这不是把11个事件从模型删掉后的分数，也不是已证可避免部分的完整上界：人工指出第二桶也可能由B此前手序造成。",'',
      '### 2.3 最短事件及±2秒原始谱面还原','',
      '最短IOI=57.000ms，L.index在motor134624.25→134681.25ms两次激活；第二击AFF136068ms，地键x=−.25。此前134624.25ms是Sky+Tap双押，L.index在Sky x=1，R.index在地键x=1.25。按B原轨迹，R.index在134632.25ms抬起，至第二击49ms，需从1.25移到−.25（1.5单位，平均30.61单位/s）；L.index自身也从Sky x=1跳到地键x=−.25，跨度1.25。**这解释固定B姿态的分类，不否定用户提出的整段RLRL正攻。**','',
      '完整±2秒动作见 `designant_57ms_actions_pm2s.csv`；原始AFF语句、来源对象与对应contacts见 `designant_57ms_raw_pm2s.csv`，两者联合JSON为 `designant_57ms_pm2s.json`。以下保留峰点周围双押和后续事件，不把同刻双押排序当左右交替：','']
    near=read(OUT/'designant_57ms_pm2s.json')['actions'];excerpt=[r for r in near if 134400<r['t_ms']<134950]
    lines+=table(['t_ms','dt前事件ms','类型','x / y','B指','同指IOI ms','他手状态','他手释放余时ms'],[[fmt(r['t_ms'],2),fmt(r['dt_prev_ms'],2),r['event_type'],fmt(r['x'],3)+' / '+fmt(r['y'],3),r['finger_id'],fmt(r['same_finger_ioi_ms'],2),r['other_hand_state'],fmt(r['other_release_ms'],2)] for r in excerpt])
    lines+=['','`is_alternating` 只在前后两个实际输入包都是单音时给真假；双押边界记null。57ms极值之前是双押，所以该字段为null。P5的burst按每指实际下压IOI计，会计入这类边界；它既没有识别整段RLRL正攻，也不是只挑同手单音纵连。','',
      '### 2.4 全库空闲可达疑点 Top20','']
    lines+=table(['谱面','短同指总数','交互条件①','B姿态受限②','空闲可达疑点③'],[tr(by[cid]) for cid in summary['false_jack_top20']])
    lines+=['','排行按第三桶计数，不以谱面残差、定数或标题挑选；同数按ID。完整逐事件证据在 `rapid_events.csv`（13,792行），包括IOI/超额值、他手最近释放、位置/距离/均速、下一点击、当前接触、冷却与敏感性。Top20另见 `false_jack_top20.csv`。','',
      '## 3. 探针②：高速单音流交互率','',
      '从原始Source的Tap/Sky按名义时刻≤2ms成包，任何多音包都会打断单音流；不能把双押错开的实际±Pure时相当单音。相邻名义间隔≤120ms、连续≥4音才纳入，左右手从真实消费账本回填。含Arc/Hold的时段也可纳入流，但单列锁定状态；不删除锁定段后再虚高交替率。交替率=相邻不同hand的转移数/流内所有相邻转移。连续同指≥3连按最大run计次数，事件占比=这些run内的音数/所有流音数；不能和三音滑窗次数混称。','',
      '无Arc/Hold锁定时的非自然侧分配：该采样时两index均无实际Arc tracking/Hold接触锁，名义x<.45用R或x>.55用L；.45–.55为中心死区。侧向用手不等于解剖学反手或错误手序；此数用于人工抽检。','',
      '### 3.1 交替率最低 Top25（保留小样本数）','']
    low=[by[cid] for cid in summary['alternation_lowest_top25']]
    lines+=table(['谱面','流音/转移','交替率','同指≥3run次数 / 音占比','无锁非自然侧 音/分母 / 比率'],[[title(q['id']),f"{q['stream_notes']}/{q['stream_transitions']}",pct(q['alternation_rate']),str(q['same_finger_runs_ge3'])+' / '+pct(q['same_finger_run_event_fraction']),f"{q['unnatural_side_notes']}/{q['unlocked_stream_notes']} / {pct(q['unnatural_side_fraction'])}"] for q in low])
    lines+=['','这是严格按率排序的Top25；小样本不能据此比大量流片段的谱更“非正攻”。另提供至少30个流转移的稳健支持筛选版 `alternation_lowest_support30_top25.csv`，原版为 `alternation_lowest_top25.csv`。每段起止、源对象、实际finger序列见 `stream_segments.csv`，共'+str(sum(q['stream_segments'] for q in charts))+'段。','',
      '### 3.2 指定代表谱与既有极端残差谱','']
    cases=list(dict.fromkeys(SLICES+read(ROOT/'runs/p6-systematic/phase0_forensic_audit.json')['negative11']+['designant:beyond','abstrusedilemma:future']))
    def residual(cid):
        i=p5['ids'].index(cid);q=ref[cid];return p5['pred'][i]-(q['community'] if q['community'] is not None else q['official'])
    lines+=table(['谱面','P5 OOF残差','流音/转移','交替率','同指≥3run','无锁非自然侧比例','第三桶疑点'],[[title(cid),f'{residual(cid):+.3f}',str(by[cid]['stream_notes'])+'/'+str(by[cid]['stream_transitions']),pct(by[cid]['alternation_rate']),by[cid]['same_finger_runs_ge3'],pct(by[cid]['unnatural_side_fraction']),by[cid]['suspicious_false_jack']] for cid in cases])
    lines+=['','残差是已存OOF预测−既有点标签，仅用于按题目展示，未修改官方/社区标签。Designant FTR、Medusa FTR、Lament Rain FTR的纯单音流交替率分别'+', '.join(pct(by[cid]['alternation_rate']) for cid in ['designant:future','medusa:future','lamentrain:future'])+'；这不排除双押边界或持续控制段的非正攻分配。单音流指标不能代替全部输入的正攻有效性验证。','',
      '## 4. 探针③：物量、输入与多指逐项对账','',
      '### 4.1 四种计数不能互换','',
      '- **原始物件头**=Tap+SkyTap+HoldStart+ArcStart；此处ArcStart含每个有效实色Arc分段，故不是物理新down数。noinput/黑线本身不加动作，承载的有效Sky仍按Sky计；designant零分Sky仍算输入。',
      '- **计分物量**=Source所有judgment的scoreWeight之和；**判点数**=全部judgment条数，包含零分但有输入义务的Sky。Hold/Arc在这里可贡献多个持续判点。',
      '- **有效实际down**=真实消费与被绑定contact激活的 `(finger,time)` 去重并集；Tap/Sky一对一保留。同刻三/四指不截断为二。',
      '- **占用**是contact时间扫描。`min(fingers,2)`仅用于普通占用项，额外指另有bonus口径，不修改实际down事件列表。','',
      '表中的峰值是完整10s事件窗口 `(end−10s,end]` 的最大计数/10；Phase 0另用.25s网格、centered .5s速率的10s积分，完整复现但因边缘平滑可与精确事件窗差.1–.2/s。全610谱每项原始类型数、判点类型数、所有峰值起止和原始/动作峰窗内组成见 `all_rate_reconciliation.json`，简表见 `rate_reconciliation.csv` 和 `chart_summary.csv/json`。','',
      '### 4.2 指定13谱','']
    ratecases=['testify:beyond','designant:future','designant:beyond','pentiment:beyond','lamentrain:beyond','genocider:future','viciousheroism:beyond','tasogare:eternal','invertedworld:eternal','alterego:eternal','breachoffaith:beyond','medusa:future','lamentrain:future']
    lines+=table(['谱面','Tap/Sky/Hold/Arc头数','头总数 / 计分物量 / 判点数','10s头/s / 判点/s','10s实际/s / Phase0平滑/s'],[[title(cid),'/'.join(str(rb[cid]['raw_kind_counts'].get(k,0)) for k in ['tap','sky','hold','arc']),f"{rb[cid]['raw_starts']} / {rb[cid]['score_note_count']:.0f} / {rb[cid]['judgment_count']}",fmt(rb[cid]['peak10s_raw_starts']['value'],2)+' / '+fmt(rb[cid]['peak10s_judgments']['value'],2),fmt(rb[cid]['peak10s_actual']['value'],2)+' / '+fmt(rb[cid]['phase0_peak10s']['value'],2)] for cid in ratecases])
    lines+=['','### 4.3 并集去重及占用截断','']
    lines+=table(['谱面','contact数 / 消费TapSky数','并集展开前 / 去重后','峰同时指/截2后','3指秒(全曲比) / 4指秒(全曲比)','10s占用均值峰 原始/截2'],[[title(cid),f"{rb[cid]['contacts']} / {rb[cid]['consumed_discrete']}",f"{rb[cid]['event_union_before_dedup']} / {rb[cid]['effective_actual_downs']}",str(rb[cid]['occupation']['peak_fingers'])+'/2',fmt(rb[cid]['occupation']['three_seconds'])+' ('+pct(rb[cid]['occupation']['three_fraction'])+') / '+fmt(rb[cid]['occupation']['four_seconds'])+' ('+pct(rb[cid]['occupation']['four_fraction'])+')',fmt(rb[cid]['occupation']['peak10s']['raw']['value'])+'/'+fmt(rb[cid]['occupation']['peak10s']['cap2']['value'])] for cid in ratecases])
    lines+=['','“并集展开前”特指有效contact激活列表与真实消费列表拼接后的条数；一按键通常在两账都出现，所以可能接近两倍。被删的是同一finger/time的重复记账，不是独立真实按键；连续tick不曾加入这个列表。完整数据也提供展开前的10s峰值，便于发现误把两份账相加造成的翻倍。占用分母为实际contact时域（含空闲），3/4指是**恰好**3/4，5指另列在JSON/CSV。','',
      '### 4.4 为何2221物量Testify动作率低于Designant','',
      '**直接答案：是计数对象及峰值段实际差异，不是downs除以两只手，也不是把四押截成双押。**','',
      '1. Testify BYD：627 Tap+514 Sky=1141个离散输入；126 Hold/460 Arc头在持续控制中共有1080个持续判点。最终计分2221、实际有效down1176。Designant FTR：682 Tap+469 Sky=1151个离散输入；86 Hold/340 Arc头对应733个持续判点，其中总判点1884、score1767（117个零分Sky义务）。两谱全曲离散输入量相近，Testify更大的计分物量主要来自持续判点。',
      '2. Testify的**原始头数**最高10s在motor49.452933–59.452933s：148个头=92 Arc段+30 Sky+26 Tap，但只有56次新实际down。这是接蛇分段不能逐头当新按压的直接账证。其判点峰31.7/s是另一窗口；各峰不能混拼成一个片段。',
      '3. Testify Phase0窗口157–167s有103个离散消费（59 Sky+44 Tap），实际108 down（另有5持续入场/重入），centered平滑后10.60/s，精确事件最大10.80/s。Designant Phase0窗口125–135s有144个实际down，均离散点击（98 Tap+46 Sky），平滑14.40/s；精确事件窗最大146个=14.60/s。Designant这一段新按压更密。',
      '4. `features.py input_rate`的 `/2` 是2秒计数转成每秒；Phase0 `rate` 的 `/.5` 是.5秒计数转每秒。若再按两手除2，精确峰会变5.40和7.30/s，均不是被引用的10.60与14.40。3/4指down在A集合保留，occupation cap2对这两个动作峰没有作用。Arc的20ms路径采样也不计新down。','',
      '### 4.5 B2-rate技巧增量的拆解','',
      'P6读取同一B轨迹，在tech_side/tech_crowd时间曲线及tech_event动作分数上乘 `g=.2+.8·clip(centered .5s actual downs/s /8,0,1)` 后取原上尾。g≤1，输入量不可能被乘大。以下是既存P5与B2-rate OOF的技巧绝对贡献及总估计变化，不是局部动作因果效应：','']
    lines+=table(['谱面','P5技巧贡献→B2','技巧增量','总预测差','原始side→gate后','crowd→gate后','event→gate后'],[[title(cid),fmt(tech[cid]['scores']['p5_technique'],6)+'→'+fmt(tech[cid]['scores']['b2_technique'],6),f"{tech[cid]['scores']['technique_delta']:+.6f}",f"{tech[cid]['scores']['total_prediction_delta']:+.6f}"]+[fmt(tech[cid]['partitions'][k]['baseline']['value'],6)+'→'+fmt(tech[cid]['partitions'][k]['b2_rate']['value'],6) for k in ['tech_side','tech_crowd','tech_event']] for cid in ['medusa:future','designant:future','lamentrain:future']])
    lines+=['','因此“+0.303技巧”不等于“总分+0.303”；Designant FTR总预测仅+0.003890。原始量都缩小而贡献变大，必须经过各折训练尺度、节点和系数的变化；本轮只读并复现现存结果，没有重新拟合。','',
      '对gate后被保留的最高20%时间（至少4s）或动作（至少8）**质量**做分区；以下比例不是全曲时间百分比，也不是拟合分值的因果归因。“静态持蛇”阈值=实际dye-owned contact路径±50ms局部速度≤.1分析单位/s，持续蛇动态由路径测量，不按蛇颜色或标题判。','']
    partrows=[]
    for cid in ['medusa:future','designant:future','lamentrain:future']:
        for k in ['tech_side','tech_crowd','tech_event']:
            p=tech[cid]['partitions'][k]['b2_rate']['mass_fraction'];partrows.append([title(cid),k,pct(p['static_arc_owned']),pct(p['moving_arc_only']),pct(p['no_arc']),pct(p['high_rate']),pct(p['air_proxy_used'])])
    lines+=table(['谱面','量','静态持蛇','移动蛇且无静态蛇','无持蛇','局部rate≥8/s','至少一手空气proxy'],partrows)
    lines+=['','这些掩码中静态/移动且无静态/无蛇三栏互斥合计100%；高速和空气proxy与它们交叠，不能横向再相加。两手同有蛇时优先记“存在静态蛇”，不是声称另一蛇也静止。','',
      '**解释边界：**Medusa的side尾部有约15.11%静态持蛇质量，但event近88.60%来自无蛇；Designant的side有约25.44%静态持蛇质量，但event约78.85%无蛇；Lament Rain event约99.56%无蛇，静态持蛇几乎不贡献该event尾部。故“这三张都被静态持蛇rate放大”与实测不符。另一方面，空气转移proxy在部分量中占比很高、全局姿态/原始手序未经过人工正攻验证，也不能把这些量统称为“真实高速反手”。最准确的说法是：**B所选轨迹的侧向/交叉与拥挤几何，在门控和重拟合后重新分配了贡献；其中有静态持蛇、普通高密几何和空气proxy的混合，真实必要性尚未证实。**','',
      '逐量精确复现误差均≤1e−8（P3缓存的整数中点与P6实数中点几何比较另记录≤1e−6）；8张对照谱完整分区见 `technique_rate_audit.json`、`technique_tail_partitions.csv`、`technique_high_side_frames.csv`。使用的上下文判据不读A标签。','',
      '## 5. 探针④：15张可读5秒切片','',
      '每谱优先取完整5s内第三桶疑点最多的窗口；无第三桶时取实际down数最多的5s。这个选择不代表全曲最难段；每份JSON记录selection/start/end/两个时钟原点。每行就是一个有效实际下压，字段包括 `t_ms, dt_prev_ms, event_type, x, y, assigned_hand, finger_id, same_finger_ioi_ms, is_alternating, other_hand_state`，并额外给source/contact、AFF时刻、可达性和当前包数。','',
      '同名 `__source_events.csv` 为**同一5s的原始Tap/Sky/Hold/Arc源表**，带入窗口前已开始且仍持续的Arc/Hold（carry_in），给出raw_aff、sourceIndex、实际消费/支持contacts、是否新down；持续头若沿用旧接触不伪造下压。原始源表中的同指IOI/交替标志仅在能对应实际动作时填写。Designant另有固定134.68125s±2s全量双表，不受自动选窗是否选中影响。','']
    index=list(csv.DictReader((OUT/'slice_index.csv').open()));sr={q['id']:q for q in read(OUT/'source_slice_index.json')}
    lines+=table(['谱面','motor窗口(s)','实际动作/原始源行','选窗','动作表'],[[title(q['id']),fmt(float(q['start_ms'])/1000)+'–'+fmt(float(q['end_ms'])/1000),str(q['events'])+'/'+str(sr[q['id']]['source_events']),q['selection'],'[CSV](slices/'+q['id'].replace(':','--')+'.csv)'] for q in index])
    lines+=['','关键切片摘录（每谱取窗口中的前6行；全量见CSV/JSON，不能按摘录估全窗交替）：','']
    for cid in ['designant:future','testify:beyond','medusa:future','lamentrain:future','gengaozo:future']:
        obj=read(OUT/'slices'/(cid.replace(':','--')+'.json'));lines+=['','### '+title(cid),'']
        lines+=table(['t_ms','类型','x,y','指','同指IOI','交替','他手状态'],[[fmt(r['t_ms'],2),r['event_type'],fmt(r['x'],2)+','+fmt(r['y'],2),r['finger_id'],fmt(r['same_finger_ioi_ms'],2),'—' if r['is_alternating'] is None else str(r['is_alternating']),r['other_hand_state']] for r in obj['rows'][:6]])
    lines+=['','## 6. 文件、复现与质量检查','',
      '| 文件 | 内容 |','|---|---|',
      '| `SOLVER_B_ARCHITECTURE.md` | 主状态/beam/全部工作量项、约束、后处理、字段与瓶颈 |',
      '| `chart_summary.csv/json` | 610谱三桶、单音流、物量/率、多指摘要 |',
      '| `rapid_events.csv` | 全13,792个短同指事件及固定B条件证据 |',
      '| `stream_segments.csv` | 每个高速单音流段的源ID与实际finger序列 |',
      '| `all_rate_reconciliation.json` / `rate_reconciliation.csv` | 610谱完整类型/判点/窗口/去重/多指对账 |',
      '| `false_jack_top20.csv` / `alternation_lowest*_top25.csv` | 三桶及交替排名；另有支持量≥30版本 |',
      '| `special_charts.csv` / `special_rate_reconciliation.json` / `charts/` | 指定代表谱详表与全部rapid/stream证据 |',
      '| `designant_57ms_*` / `human_observation.json` | 极值±2s原始AFF与B分手；本次用户人工正攻解释 |',
      '| `technique_rate_audit.json` / `technique_tail_partitions.csv` | B2实际门控输入、OOF贡献及几何质量分区 |',
      '| `slices/` / `slice_index.csv` / `source_slice_index.json` | 15份动作CSV+JSON，15份同窗原始源CSV |',
      '| `source_rules_snapshot.json` / `source_index.json` / `solver_scoring_expressions.txt` | 当前规则内容与66个源码文件位置；无内容哈希 |',
      '| `raw_aff_revalidation.json` / `aff_read_write_audit.json` | 610份原AFF目标语义复验及元数据，包含仓库外符号链接目标 |',
      '| `definition_checks.log` / `verification.json` / `workspace_before.json` / `workspace_after.json` | 定义测试、全库对账及并发只读检查；不把别人改动归给P7A |','',
      '复现命令（在仓库根目录，全部输出仅P7A目录，串行；audit.py内置每20谱资源检查和100MiB产出上限）：','',
      '```sh',
      'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B research/p7a-solver-b-audit/test_audit.py',
      'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B research/p7a-solver-b-audit/audit.py',
      'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B research/p7a-solver-b-audit/technique_audit.py',
      'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B research/p7a-solver-b-audit/export_source_slices.py',
      'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B research/p7a-solver-b-audit/source_index.py',
      'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B research/p7a-solver-b-audit/verify_aff.py',
      'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B research/p7a-solver-b-audit/report.py',
      'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B research/p7a-solver-b-audit/verify.py',
      '```','',
      '已通过7项定义检查：独立AFF扫描不吞双押/零分输入、同刻不同finger守恒、事件峰单位、负motor源原点、8ms第三指精确占用、三桶/同包边界、Designant已知190/57ms回归。全610缓存均通过现存accepted/coverage=1/无issues/sourceIssues/ambiguities检查；610原AFF物件与Source一一对账；已有Phase0的30谱rapid计数和10s平滑峰全部复现。8谱×3技巧量的baseline/B2门控值与既有研究结果一致。','',
      '没有运行训练、B重求解、构建、全库共享缓存提取或产品npm测试：本轮不改生产算法，使用P7A定义测试及冻结数据对账完成验证，避免触发其他阶段的公共产物写入。审计脚本的Python文件写入审计钩子拒绝P7A两目录以外写打开，禁用字节码缓存；已读取既有文件的size/mtime及所有tracked文件起止元数据另行核验，**不建立内容哈希/发布回执/门禁**。','',
      '并发安全的最终判断见 `workspace_after.json`：起始已存在config/formulas.json、formula-catalog.mjs等改动；git status的新增P7B文件不构成P7A修改证据。P7A只创建自身两目录，没有checkout/reset/clean、没有改既有数据，也没有声称凭软件测试证明模型或人体正攻有效。']
    (OUT/'SOLVER_B_ORTHODOX_AUDIT.md').write_text('\n'.join(lines)+'\n')
    flat=[]
    for q in rates:
        o=q['occupation'];flat.append(dict(id=q['id'],title=title(q['id']),**{k:q['raw_kind_counts'].get(k,0) for k in ['tap','sky','hold','arc']},raw_starts=q['raw_starts'],score_note_count=q['score_note_count'],judgment_count=q['judgment_count'],raw_peak10s=q['peak10s_raw_starts']['value'],discrete_peak10s=q['peak10s_discrete']['value'],judgment_peak10s=q['peak10s_judgments']['value'],actual_peak10s=q['peak10s_actual']['value'],phase0_peak10s=q['phase0_peak10s']['value'],actual_div_two=q['peak10s_actual_div2'],union_before=q['event_union_before_dedup'],union_after=q['effective_actual_downs'],before_peak10s=q['peak10s_before_dedup']['value'],peak_fingers=o['peak_fingers'],cap2_peak_fingers=o['capped_peak_fingers'],three_seconds=o['three_seconds'],four_seconds=o['four_seconds'],five_seconds=o['five_seconds'],three_fraction=o['three_fraction'],four_fraction=o['four_fraction'],raw_finger_mean_peak10s=o['peak10s']['raw']['value'],cap2_finger_mean_peak10s=o['peak10s']['cap2']['value']))
    csvwrite('rate_reconciliation.csv',flat)
    write('human_observation.json',dict(source='User message during this P7A audit',verbatim='我知道 Designant FTR 那一段说的是什么了。那一段实际就是打的交互，手打 190 BPM 的三连硬抗有点太难了。这里如果拆成RLRL 就是两只手压力都很低。请你将这一段也写道报告里',chart_id='designant:future',scope='The discussed local passage around motor134.68125s; not a chart-wide correction or altered official label',orthodox_interpretation='Alternating RLRL, described by the user as reducing pressure on both hands compared with same-hand190BPM triplets',effect_on_audit='Retain measured B assignments and conditional three-bin counts, but explicitly reject inferring unavoidable jack from positions inherited from that same B assignment',counterfactual_replayed=False,model_modified=False))
    write('report_read_write_audit.json',dict(reads=READS,writes=sorted(set(WRITES))))
    print('reports rendered',len(charts),'charts')
if __name__=='__main__':main()
