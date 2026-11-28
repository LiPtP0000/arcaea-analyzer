import {FEATURE_NAMES,COMPONENT_LABELS} from './ui-constants.mjs';
import {FEATURE_LABELS} from './feature-labels.mjs';
const f=(v,n=2)=>Number.isFinite(v)?v.toFixed(n):'—';
function basis(key,d={}){
  if(d.method==='calibrated-risk')return key==='total'?`无疲劳基准风险 ${f(d.freshRisk,1)} · 历史疲劳增加 ${f(d.fatigueExtraRisk,1)} · 留出估计 ${f(d.heldOutEstimate)}`:`强度 ${f(d.intensity)} · 累计负担 ${f(d.burden)} · 单项等效 ${f(d.singleAxisEquivalent)}`;
  if(d.method==='invariant')return Object.entries(d.components??{}).map(([k,v])=>`${COMPONENT_LABELS[k]??k} ${f(v)}`).join(' · ')+(d.mirrorMean?' · 镜像平均':'');
  if(key==='burst'&&d.method==='windowed-execution/0.38')return `短段 ${f(d.peakBPM,1)} BPM · 持续 ${f(d.components.speedSustain)}次/秒 · 变速负荷 ${f(d.components.mixed)}`;
  if(key==='total')return `${d.interval?`80% 区间 ${f(d.interval.low,1)}–${f(d.interval.high,1)} · `:''}${d.extrapolated?'超出训练范围 · ':''}${d.burstRegime?`高档 ${f(d.burstRegime.blend*100,0)}%${d.burstRegime.monotonicCorrection>0?` · 过渡修正 +${f(d.burstRegime.monotonicCorrection,4)}`:''} · `:''}${d.specializationBonus>0?`偏科加分 ${f(d.specializationBonus,4)}（定数 +${f(d.specializationConstantBonus,4)}）· `:''}背景前 ${f(d.baseEstimate)}，修正 +${f(d.backgroundAdjustment,3)} · 主要贡献 ${Object.entries(d.contributions??{}).toSorted((a,b)=>b[1]-a[1]).slice(0,3).map(([k,v])=>`${FEATURE_LABELS[k]} ${f(v)}`).join(' / ')} · 留出估计 ${f(d.heldOutEstimate)}（误差${d.heldOutError>=0?'+':''}${f(d.heldOutError)}）`;
  if(key==='burst'&&d.method==='internal-edge-displacement-log-speed/0.36')return `${d.count} 次动作 · 200 BPM门槛 · 位移主项75% · 速度倍率 ${f(d.speed)}`;
  if(key==='multi'&&d.anchoredScore!==undefined)return `额外按压 ${f(d.extraStartPeak.nps)} / 持有 ${f(d.heldScore)} / 运动 ${f(d.motionScore)} / 按住+连续工作 ${f(d.anchoredScore)}`;
  if(key==='burst')return d.speed!==undefined?`${d.count} 次达标动作 · 短2/3连 ${d.shortActions} 次 · 速度 ${f(d.speed)} / 位移 ${f(d.movement)}`:`${d.count} 次达标动作 · 峰值 ${f(d.peak?.equivalentBPM,0)} BPM`;
  if(key==='endurance')return `持续／恢复状态 ${f(d.score)} · τ ${d.selectedTauSeconds??'—'} s`;
  if(key==='aim')return `最难 10% 平均 ${f(d.score??d.tail)} · P95 ${f(d.p95)}`;
  if(key==='arc')return d.effectiveTurn!==undefined?`移动 ${f(d.movement)} / 有效转向 ${f(d.effectiveTurn)} · 数量修正 ${f(d.volumeMultiplier)}`:`M ${f(d.movement)} / T ${f(d.turn)} · ${d.windows?.fullUnit??0} 个短音弧单元`;
  if(key==='rhythm')return d.metrical!==undefined?`节奏型 ${f(d.patternScore)} + 非均分节奏 ${f(d.metrical)}`:`H ${f(d.H)} / Hₚ ${f(d.H2)} / V ${f(d.V)}`;
  if(key==='coordination')return d.components?`交叉>${d.thresholdBPM} BPM · 三角 ${d.counts.triangle} · 天地 ${d.counts.layerComplexity} · 节奏异步 ${f(d.components.rhythm)} · 运动异步 ${f(d.components.motion)}`:`交叉目标 ${d.clickCross} 次（高速 ${d.fastCross}）· 画蛇反手 ${f(d.arcCross)}`;
  if(key==='reading')return `慢速 ${f(d.pressures?.slow)} · 变速 ${f(d.pressures?.sv)} · 遮挡 ${f(d.pressures?.occlusion)}${d.normalScrollMultiplier!==undefined?` · 正常流速 ${f(d.normalScrollMultiplier*100,0)}%`:` · 配置 ${d.distinct}/${d.units}`}`;
  return `${d.regions} 段 · 最多 ${d.held?.maxHeldFingers} 指 · 额外 ${f(d.held?.extraFingerSeconds,1)} 指·秒`;
}
try{
  const preview=new URLSearchParams(location.search).get('model');
  if(preview&&!/^[a-zA-Z0-9][a-zA-Z0-9._-]*$/.test(preview))throw Error('模型版本无效');
  const modelStatus=await fetch('/api/model-status').then(r=>r.ok?r.json():null);
  const candidatePreview=preview&&modelStatus?.modelVersion!==preview;
  const previewRoot='';
  const response=await fetch(candidatePreview?`/data/reference/model-rankings/${encodeURIComponent(preview)}.json`:'/data/reference/feature-rankings.json');if(!response.ok)throw Error(`HTTP ${response.status}`);
  if(candidatePreview)for(const link of document.querySelectorAll('.downloads a')){
    const path=link.getAttribute('href');
    if(path==='/build/error-classes.md')link.hidden=true;
    else link.href=previewRoot+path;
  }
  const report=await response.json(),selector=document.querySelector('#rank-feature'),root=document.querySelector('#rankings');
  const download=document.querySelector('#total-validation-download');if(download)download.href=preview?`/api/model?model=${encodeURIComponent(preview)}`:'/api/model';
  document.querySelector('#status').textContent=`${report.modelVersion} · ${report.cohort} 张 FTR / ETR / BYD / INS 谱面 · 更新于 ${new Date(report.generatedAt).toLocaleString('zh-CN')}`;
  const model=report.totalModel,summary=document.querySelector('#total-method'),weightKeys=model.weightPolicy?.order??FEATURE_NAMES;
  summary.textContent=`${candidatePreview?'未发布候选模型预览。':''}${report.version==='feature-rankings/0.28'?`每张谱面的估计定数由该谱 AFF 和固定模型 ${report.modelVersion} 单独计算；本页只排序，不参与计算。`:'当前为0.27已发布榜单，使用原参考规则。'}${model.burstRegime?'低档基础分':'总分'} = ${weightKeys.map(k=>`${f((model.weights?.[k]??0)*100,2)}% × ${FEATURE_LABELS[k]}`).join(' + ')}。显示分数封顶10，${report.version==='feature-rankings/0.28'?'预测负荷不封顶；':''}${model.burstRegime?'低档权重幅度':'权重幅度'}由非负岭回归拟合${model.consensusPairs?.length?`，并以 ${model.consensusPairs.length} 条社区共识难度顺序作为额外约束`:''}，总分再单调映射为定数。`;
  summary.textContent+=model.specialization?.method==='thresholded-basic-axes/2'?` 偏科仅比较耐力、定位、音弧、节奏、手序、读谱，爆发与多指保留正常贡献、不参与偏科。差值=六项最高负荷−六项加权均值；超过${f(model.specialization.threshold,1)}分才生效，加成=${f(model.specialization.strength*100,0)}%×六项合计权重×超阈值部分。`:model.specialization?` 偏科加成 = ${f(model.specialization.strength*100,1)}% ×（最高单项负荷 − 基础加权分），加成后再折算定数。`:' 此模型没有偏科加成。';
  if(model.burstRegime){const r=model.burstRegime;summary.textContent+=` 高负荷档：${r.method==='baseline-gated-burst/2'?'AFF的独立基础估计':'min(定位,耐力)'}≤${r.start}保留低档，≥${r.end}使用高档，中间连续切换。高档权重为 ${r.highOrder.map(k=>`${FEATURE_LABELS[k]} ${f(r.highWeights[k]*100,2)}%`).join(' > ')}；这是指定的策略权重。另作单调修正，避免要素变难反而降分；逐谱权重及修正见详情。`; }
  if(model.weightPolicy)summary.textContent+=` 低档基础权重严格按 ${model.weightPolicy.order.map(k=>`${FEATURE_LABELS[k]} ${f((model.weights?.[k]??0)*100,2)}%`).join(' > ')} 分配；幅度来自拟合，顺序按指定优先级，定数换算已重新校准。`;
  if(model.highModel)summary.textContent=`${candidatePreview?'未发布候选模型预览。':''}固定模型 ${report.modelVersion}：基础估计≤11时沿用此前评分；11以上使用新的速度/有效位移爆发、递减转向与数量收益、相对谱面起点的耐力，以及非负分段贡献曲线。10～11档仍作独立对照讨论。指定参考排序在最终评分器上验收，推理只读取本谱AFF。八项分榜保留基础口径，高档新指标和实际曲线见谱面详情。`;
  if(model.highModel?.scope==='all-loads')summary.textContent=`固定模型 ${report.modelVersion}：全难度使用新版协调，包含交叉、三角、出张、天地、节奏异步及运动异步；高速交叉门槛120 BPM。AFF基础需求指数决定配比，低档Arc > 协调 > 定位；协调始终占重要比重，耐力在上位参考谱附近达峰。各固定策略取连续单调包络，定数与谱库排名不参与分段。八项分榜与详情使用实际评分负荷。`;
  if(model.lowModel?.gate)summary.textContent=`固定模型 ${report.modelVersion}：低中档八项单调曲线直接以绝对误差拟合，不再指定一组固定百分比；基础偏科阈值2.5，爆发与多指不参与偏科。AFF需求指数S从${model.lowModel.gate.start}到${model.lowModel.gate.end}平滑启用原模型${model.teacherVersion}的评分分支；取两个分支较大值，低中档分支上限${model.lowModel.gate.cap}。${model.lowModel.upperCalibration?`中间分数从${model.lowModel.upperCalibration.start}到${model.lowModel.upperCalibration.end}平滑增加至${model.lowModel.upperCalibration.gain}，用于修正上位段低估。`:''}高需求且原估计高于该上限时，完整保留原高档评分。新增谱面只读取自身AFF与冻结模型，榜单只负责排序。`;
  if(model.lowModel?.components?.length&&!['direct-component/0.36','simple-additive'].includes(model.method)){const l=model.lowModel,a=l.gate.advancedGate;summary.textContent=`${candidatePreview?'未发布候选。':''}固定模型 ${report.modelVersion}：八维内部17个物理子项分别采用非负曲线，贡献仍按八维汇总。低需求S≤${l.policy.lowDemandAtMost}的训练样本约束耐力平均斜率份额≤${f(l.policy.meanDerivativeEnduranceShareAtMost*100,0)}%，Arc/协调/读谱合计≥${f(l.policy.meanDerivativeCoreShareAtLeast*100,0)}%；逐谱实际占比可不同。低档曲线上限${l.gate.cap}；S从${l.gate.start}到${l.gate.end}启用原${model.teacherVersion}中档；S从${a.start}到${a.end}启用新上位曲线。三个单调分支取最大值。偏科仍有阈值，爆发和多指不参与基础偏科；单谱只读取AFF和冻结模型。分段MAE<0.20尚未达到，完整分段验证见分析页的配比与公式。`;}
  if(model.method==='direct-component/0.36')summary.textContent=`${candidatePreview?'未发布候选。':''}固定模型 ${report.modelVersion}：爆发门槛200 BPM，225速度倍率为1，以上对数缓增，位移主项75%；多指分别计算额外按压、持续占用、所有触点运动和锚定下连续工作。八项与${model.lowModel.components.length}物理子项分别拟合非负曲线后直接计分；单谱只读取AFF与冻结参数。配比、公式与逐项贡献见分析页。`;
  if(model.method==='local-counterfactual')summary.textContent=`候选 ${report.modelVersion}：先计算局部困难和对应手的疲劳，再汇总关键段。耐力单列为疲劳开关差，参考尺度、参数来源与验证状态见公式报告。`;
  if(model.method==='calibrated-risk')summary.textContent=`模型 ${report.modelVersion}：基础密度单列，八项机制公式由已有标注校准。局部突出机制与复合代价进入全谱累计风险，再用共同对数映射得到定数。各轴榜单按原始强度排序，同时列出累计负担和单项等效定数。`;
  if(model.method==='simple-additive')summary.textContent=`${candidatePreview?'候选模型预览。':''}模型 ${report.modelVersion}：22 个测量项各乘一个非负权重，按八项相加后加截距，低于 7 记为 7。每张谱只用自身 AFF 计算。`;
  if(model.extraction==='invariant')summary.textContent+=' noinput 音符不计入；语句顺序、开头空白和等价 timing 组不改变结果；4k 谱取原谱与镜像谱的平均。'
  if(model.demands)summary.textContent+=' 爆发分别计短段/持续速度、位移和变速前置负荷；规则交替三角只保留定位，控制项检查同手复用与空拍纵连。8以下按训练7.x端点映射到7.0，7.x标签仍是区间。';
  const validation=model.validation.ranking.reference8Plus;
  const protocol=/nested|5x3/i.test(model.validation.method)?'嵌套五折（内层三折选正则）':/five.fold|5.fold/i.test(model.validation.method)?'五折（固定正则）':'歌曲留出';
  document.querySelector('#total-validation').textContent=`按歌曲分组的${protocol}验证（${validation.n} 张 8+）：MAE ${f(validation.mae,3)} · RMSE ${f(validation.rmse,3)} · Spearman ${f(model.validation.ranking.spearman,3)}。每行的“留出估计”来自训练时没有包含该歌曲的模型。`;
  function fill(feature,body,rows){
    const fragment=document.createDocumentFragment();
    for(const row of rows){
      const tr=document.createElement('tr');tr.dataset.song=row.song_id;
      const values=[row.rank,`${row.title} ${row.difficulty}${row.status==='review'?' ⚑':''}`,f(row.constant,1),feature.key==='total'?f(row.score):`${f(row.score)}${row.grade?` ${row.grade}`:''}`,feature.key==='total'?f(row.raw,report.version==='feature-rankings/0.28'?2:4):f(row.raw,4),basis(feature.key,row.evidence)];
      values.forEach((value,i)=>{const td=document.createElement('td');if(i===1){const link=document.createElement('a');link.href=row.url+(preview?`&model=${encodeURIComponent(preview)}`:'');link.textContent=value;td.append(link);}else td.textContent=value;if(i===3)td.className='rank-score';if(i===5)td.className='evidence';tr.append(td);});fragment.append(tr);
    }
    body.replaceChildren(fragment);
  }
  for(const feature of report.features){
    const option=document.createElement('option');option.value=feature.key;option.textContent=feature.label;selector.append(option);
  }
  const section=document.createElement('section');section.className='ranking-section';
  const heading=document.createElement('h2'),note=document.createElement('p');note.className='meta';section.append(heading,note);
  const wrap=document.createElement('div');wrap.className='table-wrap';const table=document.createElement('table'),head=document.createElement('thead'),header=document.createElement('tr');
  for(const label of ['排名','谱面','定数','分数 / 10','原始值','计算依据']){const th=document.createElement('th');th.textContent=label;header.append(th);}head.append(header);
  const body=document.createElement('tbody');table.append(head,body);wrap.append(table);section.append(wrap);root.replaceChildren(section);
  const search=document.querySelector('#rank-search');
  function render(){
    const feature=report.features.find(f=>f.key===selector.value),query=search.value.trim().toLocaleLowerCase();
    const rows=query?feature.rows.filter(r=>`${r.title} ${r.song_id}`.toLocaleLowerCase().includes(query)):feature.rows;
    section.dataset.feature=feature.key;heading.textContent=feature.label;
    header.children[4].textContent=feature.key==='total'?(report.version==='feature-rankings/0.28'?'估计定数':'总分折算定数'):'原始值';
    note.textContent=feature.key==='total'?`按估计定数排序 · ⚑ = 需复核（基准BPM推断、未解手序或超出训练范围） · ${rows.length} / ${feature.rows.length} 条 · ${report.version==='feature-rankings/0.28'?'贡献按未封顶负荷计算；显示分数封顶10':'各项贡献相加即为总分；0–10参考范围不要求已有谱面达到10'}`:`归一化参考上限 ${f(feature.referenceMaximum,4)} ${feature.unit} · ${rows.length} / ${feature.rows.length} 条${query?'搜索结果（保留完整榜单名次）':''}`;
    document.querySelector('#rank-search-status').textContent=query?`找到 ${rows.length} 张`:'';
    fill(feature,body,rows);
  }
  search.addEventListener('input',render);selector.addEventListener('change',render);render();
}catch(error){document.querySelector('#status').textContent=`排名读取失败：${error.message}`;}
