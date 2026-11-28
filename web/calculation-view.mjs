import {COMPONENT_LABELS,FEATURE_NAMES,FEATURE_LABELS} from "./ui-constants.mjs";
const f=(v,n=4)=>Number.isFinite(v)?v.toFixed(n):'—';
const signed=v=>(v>=0?'+':'')+f(v);
const riskNumber=v=>Number.isFinite(v)?(Math.abs(v)>=1e5?v.toExponential(3):f(v)):'—';
function renderDirectCalculation(scored,root,c){
 const l=c.directLayer,line=(key,label,value)=>{const p=document.createElement('p');p.dataset.step=key;const b=document.createElement('b');b.textContent=label+'：';p.append(b,document.createTextNode(value));root.append(p);};
 if(l.method==='calibrated-risk'){
  line('direct-method','计算方式','同时发生的机制与基础密度形成局部难度，历史疲劳提高当前执行风险；按真实按压次数与持续控制时间累计。');
  line('risk','风险对账',`无疲劳基准风险 ${riskNumber(scored.freshRisk)} + 疲劳额外风险 ${riskNumber(scored.fatigueIncrement)} = ${riskNumber(scored.risk)}`);
  line('calibration','定数映射',`a × ln(1 + 风险 / b) = ${f(scored.estimate,2)}；a、b 为官方训练标签拟合后冻结的正数。`);
  line('fatigue','疲劳影响',`无疲劳基准定数 ${f(scored.freshEstimate)}，历史疲劳增加 ${f(scored.estimateIncrement)}。`);
  line('reconciliation','贡献对账',`基础项分配 ${f(scored.baseContribution)} + 八项分配 ${f(Object.values(scored.contributions).reduce((s,v)=>s+v,0))} = ${f(scored.estimate)}。`);
  line('axis-equivalents','单项等效','每项单独经过同一风险和定数映射，排除基础密度；单项等效定数不相加。');return;
 }
 if(l.method==='local-counterfactual'){
  line('direct-method','计算方式','先组合同时发生的困难，再汇总关键片段。七项基准贡献按明确约定分配；耐力单列为开关疲劳造成的差值。');
  line('fresh','无疲劳基准估计',f(scored.freshEstimate));line('fatigue','疲劳造成的原始增量',f(scored.fatigueIncrement));
  line('reconciliation','对账',`截距 ${f(l.intercept)} + 七项基准贡献 ${f(Object.entries(l.contributions).filter(([k])=>k!=='endurance').reduce((s,[,v])=>s+v,0))} + 耐力 ${f(l.contributions.endurance)} + 下界修正 ${f(l.scaleAdjustment)} = ${f(l.estimate)}`);
  line('units','尺度状态','各项按冻结参考单位换算；配比不是唯一的因果分摊。参数来源与人工验证状态见当前模型说明。');
  line('environment','背景修正',`读谱 ×${f(scored.readingFactor,2)}；估计差值 ${signed(scored.backgroundAdjustment)}。`);return;
 }
 const simple=l.method==='simple-additive',names=simple?[...new Set(l.segments.map(s=>s.feature))]:[...FEATURE_NAMES,...l.components];
 line('direct-method','计算方式',`${simple?`${names.length} 个测量项，各乘一个非负权重。`:`八项负荷及${l.components.length}个物理子项各有非负分段曲线。`}起点 ${f(l.intercept)} + 八维贡献 ${f(Object.values(l.contributions).reduce((s,v)=>s+v,0))}${simple?'':` + 基础偏科 ${f(l.bonus)}`} = ${f(l.raw)}；${l.lowerAnchor?`低端刻度修正 ${signed(l.scaleAdjustment)}，最终 ${f(l.estimate,2)}`:`最终 max(7,L)=${f(l.estimate,2)}`}。`);
 line('demand-index','AFF需求指数',`${f(l.demandIndex,2)}，${simple?'用作配比图横轴，不进入定数计算':'用于训练优先级及配比图横轴'}。`);
 const b=scored.highEvidence.burst,m=scored.highEvidence.multi;
 if(b.method==='windowed-execution/0.38'){line('burst-mechanics','爆发',`短段速度 ${f(b.components.speedPeak)} 次/秒（等效16分 ${f(b.peakBPM,1)} BPM），短段位移 ${f(b.components.movementPeak)}；4秒持续速度 ${f(b.components.speedSustain)}、持续位移 ${f(b.components.movementSustain)}；变速与前置负荷 ${f(b.components.mixed)}。五项分别拟合，速度峰在 ${f(b.windows.speed?.start/1000,2)}～${f(b.windows.speed?.end/1000,2)} 秒。`);const c=scored.highEvidence.coordination;line('coordination-control','协调控制',`规则交替三角 ${c.counts.regularTriangles} 段只保留定位负担；同手复用三角 ${c.counts.triangle} 段，天地控制 ${c.counts.layerComplexity} 段，空拍纵连 ${c.counts.gapped} 段。出张与异步保留，普通交互不另加稳定性奖励。`);}else line('burst-mechanics','爆发',`门槛${b.settings.burstThreshold} BPM，${b.settings.speedReference}处速度倍率1；以下惩罚、以上对数缓增。位移占基础强度${f(b.settings.movementShare*100,0)}%；${b.count}次参与动作，取最难${b.settings.supportActions}次，原始负荷 ${f(b.score)}。`);
 if(l.lowerAnchor)line('lower-scale','低端刻度',`7.x以[7,8]区间训练；冻结端点 ${f(l.lowerAnchor.input)} 映射到7.0，8及以上恒等。本谱原始估计 ${f(l.raw)}，刻度修正 ${signed(l.scaleAdjustment)}；这是刻度约定。`);
 line('multi-mechanics','多指',`加权额外按压 ${f(m.extraStartPeak.nps)} + 持续占用 ${f(m.heldScore)} + 独立运动 ${f(m.motionScore)} + 锚定下连续工作 ${f(m.anchoredScore)} = ${f(m.score)}；最多${m.maxHeldFingers}个持续触点，${m.anchoredActions}次锚定下连续动作。`);
 if(scored.highEvidence.holdSharing){const h=scored.highEvidence.holdSharing;line('hold-sharing','长条接续',`${h.sharedHolds}条长条由已有Arc触点接续，减少独立占用${f(h.sharedMs/1000,2)}秒；只接受同横向轨道且AFF y<0.4的接触，保留首次按下。`);}
 if(scored.highEvidence.execution){const e=scored.highEvidence.execution;line('execution-refinement','分手校验',`修正${e.swaps.length}段分手，未解转移 ${e.beforeUnresolved} → ${e.afterUnresolved}。`);}
 const details=document.createElement('details');details.dataset.step='direct-curves';const summary=document.createElement('summary');summary.textContent='展开各测量项的贡献';details.append(summary);const wrap=document.createElement('div');wrap.className='formula-scroll';const table=document.createElement('table');table.className='formula-table';
 for(const k of names){const row=document.createElement('tr'),amount=l.segments.filter(s=>s.feature===k).reduce((v,s)=>v+s.contribution,0);for(const value of [COMPONENT_LABELS[k]??FEATURE_LABELS[k],f(l.z[k]),f(amount)]){const td=document.createElement('td');td.textContent=value;row.append(td);}table.append(row);}wrap.append(table);details.append(wrap);root.append(details);
 if(!simple)line('direct-bonus','实际偏科增量',`${signed(c.specializationBonus)}；撤掉基础偏科后估计 ${f(l.baseEstimate)}。爆发和多指不参与基础偏科。`);line('environment','背景读谱修正',`修正前 ${f(scored.baseEstimate,3)}；读谱 ×${f(scored.readingFactor,2)}；差值 ${signed(scored.backgroundAdjustment)}。可调经验设置，幅度未经验证。`);line('estimate','最终估计定数',f(l.estimate,2));
}
export function renderCalculation(scored){
 const root=document.getElementById('score-calculation');if(!root)return;root.replaceChildren();
 const c=scored?.calculation;if(!c?.directLayer){root.textContent='当前模型的计算说明不可用。';return;}
 root.dataset.bonus='0';root.dataset.model=scored.modelVersion;root.dataset.estimate=scored.estimate;root.dataset.highLayer='direct-components';
 const h=document.createElement('h2');h.textContent='这张谱的定数怎么算';root.append(h);renderDirectCalculation(scored,root,c);
}
