// Formula descriptions only. Runtime extraction, prediction and sensitivity live
// in the stage implementations; independent A uses the Python model pipeline.
// Eight measurement definitions live in config/formulas.json and must be
// reviewed together with native source before generating an explanation.
export const FORMULA_VERSION='aff-model-formulas/native-1';
export const ASPECT_COLORS={aim:'#c5a4ff',endurance:'#edb677',arc:'#70cdbf',coordination:'#ed94b8',reading:'#84b9f3',rhythm:'#e2ca72',burst:'#ef917e',multi:'#acb9c9'};
const tex=String.raw,n=x=>Number(x.toFixed(6)).toString();
function fastRepeatProfileCard(profile,note){
 if(!profile?.fastCurve)return null;
 if(profile.fastCurve!=='quad'||!(profile.tauOn>0&&profile.tauOff>profile.tauOn))throw Error('Review the selected fast-repeat parameters');
 return {id:'fast-repeat-profile',title:'局部高速重复的排指代价',equations:[tex`u_i=\operatorname{clip}\left(\frac{${n(profile.tauOff)}-\Delta t_i}{${n(profile.tauOff)}-${n(profile.tauOn)}},0,1\right)`,tex`\widetilde r_i=\left(1+${n(profile.repeatMultiplier-1)}u_i^2\right)r_i,\quad m_{moving}=${n(profile.movingRepeatMultiplier)}`],note};
}
export function simpleRelations(bundle,refitTemplate){
 const l=bundle.predictor.lowModel,a=l.lowerAnchor,refit=bundle.research?.kind==='global-weight-refit';
 if(refit&&(!refitTemplate?.normalizationNote||!refitTemplate?.fittingNote))throw Error('Review the frozen-refit formula context first');
 return [
 {id:'normalization',title:'独立测量项归一化',equations:[tex`z_j=\ln(1+v_j)/\ln(1+r_j)`,tex`a_k=\ln(1+\widetilde x_k)/\ln(1+R_k),\quad S=\max\left(100\sqrt{\frac18\sum_k a_k^2},85\max_{k\notin\{\mathrm{read},\mathrm{rhythm}\}}a_k\right)`],note:(refit?refitTemplate.normalizationNote:'每个测量项只进入一次；拆分后不再叠加该维度总项。r为训练子集最大负荷，最终拟合后冻结；R为图表沿用的需求参考值。S只作图表横轴。')+(bundle.demands?' S的爆发、协调沿用同一AFF的旧参考测量，保持横轴单位；新的速度BPM不直接替换旧参考负荷。':'')},
 {id:'component-curves',title:'单一非负加和模型',equations:[tex`f_j(z)=\beta_j z,\quad\beta_j\ge0`,tex`L=${n(l.parameters[0])}+\sum_j f_j(z_j)`],note:refit?refitTemplate.fittingNote:`训练歌曲内部验证选择测量项集合、损失函数与正则强度；本模型使用${l.loss==='mae'?'区间绝对误差':'区间平方误差'}拟合，每项只有一个非负斜率。所有贡献按八维汇总；没有指定配比、歌曲锚点、偏科加成或旧模型保底。`},
 {id:'final-map',title:'直接得到定数',equations:a?[tex`a=${n(a.input)},\quad \widehat c=\begin{cases}7,&L\le a\\7+\dfrac{L-a}{8-a},&a<L<8\\L,&L\ge8\end{cases}`]:[tex`\boxed{\widehat c=\max(7,L)}`],note:a?'7.x仍按[7,8]区间训练；a仅从每个训练子集的7.x最低前向估计求得，最终冻结。把该端点映射到用户约定的7.0，8及以上保持恒等；这不是7.x精确标签验证。原始贡献加截距及刻度修正等于最终估计。':'7为训练范围下界。原始贡献加截距及下界修正等于最终估计；不增加后校准或难度分支。'},
 {id:'sensitivity',title:'图表展示局部敏感度',equations:[...(bundle.demands?[tex`h_k=\ln(1+x_k)/\ln(1+r_k),\quad m_k=\partial\widehat c/\partial h_k`]:[tex`m_k=\partial\widehat c/\partial a_k`]),tex`p_k=m_k/\sum_jm_j,\quad v_c'=v_c\,x_k'/x_k\quad(c\in\mathcal C_k)`],note:'同维度子项随负荷同比例扰动，其余输入固定。全零导数时占比未定义；敏感度不能当作玩家能力权重。'+(bundle.demands?' h按本版本各维度冻结训练最大值r归一化，避免BPM与旧爆发单位混用；它与横轴S的旧参考坐标a分开。':'')}
 ];
}

export const TEMPLATE_PATH='config/formulas.json';
// Explicit research context only; the active model/router never calls this.
// Parameters are read from the selected fold candidate, not copied into cards.
export function tenDomainResearchFormulas(template,candidate){
 const spec=template.tenDomainResearch;
 if(!spec||candidate?.research!==spec.method||!candidate.groupMapping||!candidate.regularizer)throw Error('Select an explicit ten-domain research candidate');
 return {scope:spec.scope,cards:structuredClone(spec.cards),
  domains:structuredClone(spec.domains),features:[...candidate.features],
  mapping:structuredClone(candidate.groupMapping),scale:[...candidate.scale],
  knots:[...candidate.knots],parameters:[...candidate.parameters],
  regularizer:structuredClone(candidate.regularizer),
  featureSpecification:structuredClone(candidate.featureSpecification??null),
  regularizationSpecification:structuredClone(candidate.regularizationSpecification??null),
  transform:structuredClone(candidate.inputTransform??null),
  publicationEligible:false};
}
// Explicit offline selection protocol; these cards do not describe the active
// predictor unless that predictor later declares this execution layer.
export function executionOptimizationFormulas(template,protocol){
 const definition=template.executionOptimization;
 if(definition?.method!=='full-path-fatigue-tail'||protocol.format!=='execution-optimization-protocol/1')throw Error('Review the execution optimization protocol first');
 return {format:'execution-optimization-formulas/1',status:protocol.status,cards:[
  {id:'execution-pressure',title:'同一执行计划的物理压力',equations:[tex`S^0=1_{N^{\rm press}>0}r/${n(protocol.densityRateReference)}+${n(protocol.densityOccupationWeight)}n^{\rm held}+\sum_{k\in\{B,A,Arc,C,M\}}\log_2(1+x_k/r_k)`,tex`S^+=(1+${n(protocol.fatigueCoefficient)}H)S^0`],note:definition.pressure},
  {id:'execution-selection',title:'允许小幅累计代价增加的最难时段优化',equations:[tex`P^*=\arg\min_{P\in\mathcal F_{\rm stable}}\operatorname{CVaR}_{\rm upper\ ${n(protocol.tailFraction)}}(S^+(P))`,tex`\sum e^{\rm raw}S^0(P)\le${n(protocol.freshBurdenBudget)}\sum e^{\rm raw}S^0(P_0)`],note:definition.selection+` 相对尾部改善不足${n(100*protocol.tailTieRelativeTolerance)}%时，同时要求累计疲劳负担下降，否则保持原计划。`},
  {id:'execution-feasibility',title:'接触与手法约束',equations:[tex`\mathcal U(P)\subseteq\mathcal U(P_0),\quad \operatorname{coverage}(P)\ge\operatorname{coverage}(P_0)`],note:definition.safety}
 ]};
}
// Keep both the global and local multi-load cards on the same reviewed binary
// contact definition; scoring coefficients still come from the selected model.
// Unsupported six-input diagnostics retain actual requirements, capacity errors
// and unaccepted scope separately; this does not change load equations/weights.
// The verified physical identity ledger distinguishes a thumb from the same
// hand's index; generation preference does not establish extra-finger necessity.
// Executed auxiliary contacts count through E(S)=max((|S|-2)+,A(S)),
// including two-contact thumb/index alternation; registered geometry bounds
// remain distinct from the observed execution load.
export function multiContactDefinition(template){
 const definition=template.multiDetection;
 if(definition?.method!=='judgement-contact-cover/1'||!definition.note)throw Error('Review the multi-contact detection definition first');
 return definition;
}
export function densitySeparationFormulas(template,specification){
 if(!Array.isArray(template.densitySeparationStudy))throw Error('Review the density decomposition equations first');
 return {format:'density-separation-formulas/1',cards:structuredClone(template.densitySeparationStudy),taus:specification.taus,ridges:specification.ridges,axisPolicy:specification.axisPolicy};
}
export function enduranceAblationFormulas(template,specification){
 if(!Array.isArray(template.controlledEnduranceStudy))throw Error('Review the controlled endurance equations first');
 const cards=structuredClone(template.controlledEnduranceStudy);
 cards[0].equations.push(tex`\tau\in\{${specification.taus.join(',')}\}\,\mathrm{s}`);
 return {format:'controlled-endurance-formulas/1',cards,taus:specification.taus,ridges:specification.ridges};
}
export function modelFormulas(bundle,template){
 if(bundle.format==='independent-a-model/1')return independentAFormulas(bundle,template);
 if(bundle.format==='arcaea-selected-plan-model/1')return selectedPlanFormulas(bundle,template);
 multiContactDefinition(template);
 if(bundle.predictor?.method==='calibrated-risk')return riskFormulas(bundle,template);
 if(bundle.predictor?.method==='local-counterfactual')return localFormulas(bundle,template);
 if(bundle.predictor?.method!=='simple-additive'||bundle.demands)throw Error('No reviewed formula template for this native model');
 if(template?.version!==FORMULA_VERSION||template.aspects?.length!==8)throw Error('Review the eight native formulas first');
 if(template.extraction?.id!=='extraction')throw Error('Review the current extraction semantics card first');
 if(!template.coefficientRefit?.normalizationNote||!template.coefficientRefit?.fittingNote)throw Error('Review the current coefficient context first');
 const relation=simpleRelations({...bundle,research:{kind:'global-weight-refit'}},template.coefficientRefit);
 const aspects=structuredClone(template.aspects), environment=structuredClone(template.environment);
 if(!bundle.endurance)throw Error('Selected model predates the sustained-state formula definition; select the development model explicitly');
 aspects.find(c=>c.id==='endurance').equations.push(tex`\tau=${bundle.endurance.tauSeconds}\,\mathrm{s}`);
 environment.equations.push(tex`g_{\rm light}=${n(bundle.readingEnvironment.lightFactor)},\quad g_{\rm dark}=g_{\rm unknown}=1`);
 const cards=[template.extraction,...relation,environment,...aspects];
 for(const card of cards)for(const key of ['why','parameters','training'])if(typeof template.report?.[card.id]?.[key]!=='string'||!template.report[card.id][key])throw Error(`Formula report is missing ${key} for ${card.id}`);
 return {version:FORMULA_VERSION,modelVersion:bundle.modelVersion,extraction:bundle.extraction,relation:[template.extraction,...relation,environment],aspects,reference:bundle.predictor.lowModel.reference,report:template.report};
}

// A study templates contain both canonical and JS-escaped TeX. Keep existing
// single commands and TeX row breaks; decode doubled command escapes once.
const aTex=(parts,...values)=>String.raw(parts,...values)
 .replace(/\\{4,}/g,run=>'\\'.repeat(Math.ceil(run.length/2)))
 .replace(/(?<!\\)\\\\([A-Za-z|,;!{}])/g,'\\$1');

// The offline A family reads every fitted scale and coefficient from the
// explicit candidate. It neither consults nor changes models/active.json.
export function independentAFormulas(bundle,template){
 if(bundle.presentation?.method==='eight-loads-plus-bonus/1'){
  const result=eightLoadFormulas(bundle,template);
  if(template.designantInputPolicy){
   result.designantInputPolicy=structuredClone(template.designantInputPolicy);
   result.relation.push({id:'designant-input-policy',title:'Designant 天键普通与异象输入规则',equations:[],note:template.designantInputPolicy.normal+' '+template.designantInputPolicy.anomaly+' '+template.designantInputPolicy.training});
  }
  return result;
 }
 const spec=template.independentA;
 if(bundle.format!=='independent-a-model/1'||!(spec?.supportedFeatureVersions??[spec?.featureVersion]).includes(bundle.featureVersion))throw Error('Review the independent A input contract and formula version first');
 if(!Array.isArray(bundle.features)||bundle.parameters?.length!==(['spline','convex-spline','floored-spline'].includes(bundle.method)?1+2*bundle.features.length:bundle.method==='specialist'?2+bundle.features.length:1+bundle.features.length))throw Error('Independent A candidate parameter shape mismatch');
 const aspects=spec.demands.filter(d=>d.id!=='multi_geometry'||bundle.formulas.multiGeometry).map(d=>{
  if(d.id==='reading'&&bundle.formulas.readingStructural){
   const r=template.independentA.demands.find(x=>x.id==='reading');
   return {id:d.id,title:d.title,equations:r.equations,note:[r.definition,r.local,r.aggregation,r.boundary].join(' ')};
  }
  const roleContext=bundle.formulas.arcRoleContext;
  if(roleContext&&d.id==='trajectory'){
   const p=roleContext,definition=template.independentArcRoleContext;
   if(definition?.method!==p.method||!definition.variants[p.variant])throw Error('Review the explicit Arc role-context variant');
   const geometry=[aTex`V_a=\min_{q_{a,i}\in R_{a,i}}\sum_i|q_{a,i+1}-q_{a,i}|,\quad L^- =\sqrt{V_x^2+V_y^2}`,aTex`\Delta t_{sample}=${n(p.sampleMs)}\,ms,\quad W_{local}=${n(p.windowSeconds)}\,s`];
   const local=aTex`x_{local,i}=\max_{role}\rho_{role,i}\log_2(1+(L^-_{window}/T_{window})/${n(p.movementReference)})`;
   const whole=aTex`x_{role,i}=\max_{role}\rho_{role,i}\log_2(1+(L^-_{role}/T_{role})/${n(p.movementReference)})`;
   const equations=p.variant==='center-control'?[aTex`x_i=\sum_{o\ active}\log_2(1+\|c_o(t+\delta)-c_o(t-\delta)\|/(2\delta\,${n(p.centerControlReference)})),\quad\delta=${n(p.centerVelocityHalfMs)}\,ms`]:[...geometry,...(p.variant!=='role-mean-only'?[local]:[]),...(p.variant!=='local-only'?[whole]:[]),aTex`x_i=${p.variant==='local-only'?'x_{local,i}':p.variant==='role-mean-only'?'x_{role,i}':'\\max(x_{local,i},x_{role,i})'}`];
   equations.push(aTex`x_{chart}=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(x_i)`);
   return {id:d.id,title:'AFF参考轨迹的局部与整段约束',equations,note:definition.definition+' '+definition.variants[p.variant]+' '+definition.allocation+' '+definition.zero+' '+definition.scope};
  }
  const geometry=bundle.formulas.multiGeometry;
  if(geometry&&d.id==='multi_geometry'){
   const p=geometry,definition=template.independentMultiGeometry;
   if(definition?.method!==p.method||!definition.variants[p.variant])throw Error('Review the explicit registered multi-geometry method');
   const span=aTex`d_{ij}=dist(R_i,R_j),\quad S_\pi=\max_{h,i,j\in h}d_{ij}`;
   const precision=[aTex`P_i=\sum_{a\in\{x,y\}}[\log_2(W_{ref,a}/W_{i,a}^{max})]_+,\quad W_{ref,x}=${n(p.precisionReferenceX)},\ W_{ref,y}=${n(p.precisionReferenceY)}`,aTex`P_\pi=\sum_iP_i-\sum_h\max_{i\in h}P_i`];
   const joint=aTex`G=\min_\pi[\log_2(1+S_\pi/${n(p.distanceReference)})+P_\pi]`;
   const equations=p.variant==='count-only'?[aTex`G=0`]:p.variant==='acceptance-span'?[span,aTex`G=\min_\pi\log_2(1+S_\pi/${n(p.distanceReference)})`]:p.variant==='extra-precision'?[...precision,aTex`G=\min_\pi P_\pi`]:p.variant==='preferred-reference'?[aTex`R_i=\{q_{ref,i}\}`,span,aTex`G=\min_\pi\log_2(1+S_\pi/${n(p.distanceReference)})`]:[...(p.variant==='margin-sensitivity'?[aTex`R_i\leftarrow shrink(R_i,${n(p.marginFraction)}W_i),\quad W_i\leftarrow(1-${n(p.marginFraction)})W_i`]:[]),span,...precision,joint];
   equations.push(aTex`|h|\le${n(p.maximumPerHand)},\quad N\le${n(p.maximumContacts)},\quad G_{chart}=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(G_i)`);
   return {id:d.id,title:'AFF注册多指任务的几何松弛',equations,note:definition.definition+' '+definition.variants[p.variant]+' '+definition.units+' '+definition.zero+' '+definition.scope};
  }
  const multi=bundle.formulas.multiEvidence;
  if(multi&&d.id==='multi'){
   const p=multi,definition=template.independentMultiEvidence;
   if(definition?.method!==p.method||!definition.variants[p.variant])throw Error('Review the explicit local multi-evidence override');
   return {id:d.id,title:'注册必要多指家族的条件控制强度',equations:[aTex`M_i=e_i\left[\log_2(1+S_i/${n(p.targetWidth)})+\log_2(1+V_{rel,i})+P_i+${n(p.entryWeight)}\min(N_{boundary,i},${n(p.entryLimit)})\right]`,aTex`P_i=mean_s\left[\log_2\left(1/\max(${n(p.precisionFloorWidth)},w_s f_s)\right)\right]_+,\quad f_{sky,arc}=${n(p.skyWidthFactor)}`,aTex`M=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(\overline M_j)`],note:definition.definition+' '+definition.variants[p.variant]+' '+definition.units+' '+definition.zero+' '+definition.occupation+' '+definition.boundary};
  }
  const irregular=bundle.formulas.coordinationIrregular;
  if(irregular&&d.id==='coordination'){
   const definition=template.independentIrregularCoordination;
   const rendered=independentIrregularCoordinationFormulas(template,{version:irregular.method,parameters:irregular});
   return {id:d.id,title:'双手不均匀节奏配合',equations:rendered.cards.flatMap(c=>c.equations),note:definition.definition+' '+definition.zero+' '+definition.timing+' '+definition.boundary+' 新定义的尺度、节点与单调系数从本模型读取；空间交叉与交叉变化不进入本项。'};
  }
  const memory=bundle.formulas.coordinationMemory;
  if(memory&&d.id==='coordination'){
   const p=memory,definition=template.independentCoordinationMemory;
   if(definition?.method!==p.method||!definition.variants[p.variant])throw Error('Review the explicit joint-memory formula');
   const change=p.variant==='cross-only'?aTex`\Delta X=0`:p.variant==='episode-memory'?aTex`\Delta X=|X_k-X_{prev\ event\ in\ work\ episode}|`:aTex`\Delta X=\begin{cases}|X_k-X_{prev}|&\mathrm{joint\ context\ continuous}\\0&\mathrm{new\ joint\ context}\end{cases}`;
   return {id:d.id,title:'有双手上下文支持的空间协调与按键相位',equations:[aTex`X=[x_L-x_R]_+,\quad C_{event}=X+\Delta X`,change,aTex`t_{joint,end}=\min_h\max_{c\in h}t_{c,end}+${n(p.eventRecencyMs)}\,ms`,aTex`m_j=(t_j+t_{j+1})/2,\quad C_{mid,j}=I_{both}(m_j)[x_L(m_j)-x_R(m_j)]_+`,aTex`S_j=\max\{C_{mid,j},X_k+\Delta X_k\ (k\in j)\}`,aTex`\phi_i=(t_i-a_i)/(b_i-a_i),\quad I_i=4\phi_i(1-\phi_i)`,aTex`T(t)=mean_{cycles\ active}(mean_{presses\ in\ cycle}(I_i)),\quad P_j=\frac{1}{\Delta t_j}\int_{t_j}^{t_{j+1}}T(t)\,dt`,aTex`C_j=S_j+${n(p.temporalWeight)}P_j,\quad C=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(C_j)`],note:definition.definition+' '+definition.variants[p.variant]+' '+(definition.sampling||'')+' '+(definition.pose||'')+' '+(definition.phase||'')+' '+definition.zero+' '+definition.boundary+' '+(definition.knownFailure||'')};
  }
  const dependency=bundle.formulas.coordinationDependency;
  if(dependency&&d.id==='coordination'){
   const p=dependency,definition=template.independentCoordinationDependency;
   if(definition?.method!==p.method||!definition.variants[p.variant])throw Error('Review the explicit inter-hand coordination override');
   const oldRelative=['current-time','rest-reset'].includes(p.variant),phase=p.variant==='spatial-phase';
   const equations=[aTex`X=[x_L-x_R]_+,\quad C_{event}=X_k+|X_k-X_{k-1}|`,...(oldRelative?[aTex`C_{continuous}=I_{both}(X+${n(p.relativeVelocityWeight)}\frac{\|v_L-v_R\|}{\|v_L\|+\|v_R\|+${n(p.velocityDenominatorFloor)}}\min(${n(p.relativeVelocitySaturation)},\|v_L\|,\|v_R\|))`]:[aTex`C_{continuous}=I_{both}X`]),...(phase?[aTex`\phi=(t-a)/(b-a),\quad I=4\phi(1-\phi),\quad T(t)=mean_{c:t\in c}(mean_{i\in c}(I_i))`,aTex`C(t)=C_{spatial}(t)+${n(p.temporalWeight)}T(t)`]:[]),aTex`C=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(\overline C_j)`];
   return {id:d.id,title:phase?'双手空间约束与按键交错相位':'协调公式的逐项重建对照',equations,note:definition.variants[p.variant]+' '+(oldRelative?'此对照仍保留旧连续相对速度代理，不代表其需求有效。':definition.definition)+' '+(phase?definition.phase+' ':'')+definition.boundary};
  }
  const entry=bundle.formulas.entryControl;
  if(entry&&d.id==='aim'){
   const definition=template.independentEntryControl,p=entry;
   if(definition?.method!==p.method||!definition.variants[p.variant])throw Error('Review the explicit Source entry/control method');
   if(p.variant==='prior-source-consumption')return {id:d.id,title:'保留的旧Source最低位移试验',equations:[aTex`d_k=\|x_{k-1}-\operatorname{clip}_{R_k}(x_{k-1})\|`,aTex`W_k^{-2}=\sum_{a\in\{x,y\},W_a<\infty}(u_a/W_a)^2`,aTex`A_k=\frac{d_k/${n(p.movementReference)}+\log_2(1+d_k/W_k)}{\max(${n(p.timeFloor)},\Delta t_k)}`,aTex`A=Tail_{${n(p.tailFraction)},${n(p.minimumSupportActions)}\,actions}(A_k)`],note:definition.variants[p.variant]+' 此对照保留旧方向椭球宽度近似和移动Arc在谱面时间区间外未知的限制；不描述为本轮精确矩形几何。'};
   const preferred=p.variant.includes('preferred');
   return {id:d.id,title:preferred?'Source参考目标的定位与精度':'Source接受区的最低定位量',equations:[preferred?aTex`q_k=\operatorname{reference}(R_k),\quad d_k=\|q_k-q_{k-1}\|`:aTex`d_k=\|x_{k-1}-\operatorname{clip}_{R_k}(x_{k-1})\|`,aTex`A_k=\frac{d_k/${n(p.movementReference)}+\log_2(1+d_k/W_k)}{\max(${n(p.timeFloor)},\Delta t_k)}`,aTex`A=Tail_{${n(p.tailFraction)},${n(p.minimumSupportActions)}\,actions}(A_k)`],note:definition.definition+' '+definition.variants[p.variant]+' '+definition.boundary};
  }
  if(entry&&d.id==='arc'&&entry.variant.includes('partition')){
   const p=entry,definition=template.independentEntryControl;
   return {id:d.id,title:'与定位区间分离的Arc控制',equations:[aTex`I_{ctrl}=\bigcup_k[t_k,t_{k+1}]_{same\ Arc\ domain}`,aTex`C(t)=\log_2(1+\|v\|/${n(p.targetWidth)})+${n(p.normalAccelerationWeight)}\log_2(1+a_\perp)`,aTex`C=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(\overline C_i)`],note:definition.control+' '+definition.boundary};
  }
  const fatigue=bundle.formulas.enduranceBounded;
  if(d.id==='endurance'&&fatigue){
   const def=template.independentEnduranceWitness,p=fatigue;
   if(def?.method!==p.method||!def.variants[p.variant])throw Error('Review the explicit bounded endurance override');
   const local=p.variant==='activity-local-interaction';
   const power=p.variant==='legacy-bounded'?aTex`P_*=\max_h N_{contact,h}([t-2,t))/2+O_{Source}`:aTex`P_h=a_h+${n(p.controlEquivalentRate)}O_h+V_h/${n(p.movementReference)}`;
   const pool=p.variant==='activity-global'?[aTex`P_*=\max(P_L,P_R),\quad h\in\{*\}`]:p.variant==='legacy-bounded'?[aTex`h\in\{*\}`]:[];
   return {id:d.id,title:'逐手活动驱动的历史额外负担',equations:[power,...pool,aTex`u_h=P_h/(${n(p.referencePower)}+P_h)`,aTex`S_{h,i+1}=u_{h,i}+(S_{h,i}-u_{h,i})e^{-\Delta t_i/\tau_i},\quad \tau_i=\begin{cases}${n(p.loadSeconds)}&u_{h,i}\ge S_{h,i}\\${n(p.recoverySeconds)}&u_{h,i}<S_{h,i}\end{cases}`,aTex`H_h=[S_h-S_h^{cold(${n(p.freshSeconds)}s)}]_+`,local?aTex`E=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}\left(\max_h H_h P_h/${n(p.referencePower)}\right)`:aTex`E=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(\max_h H_h C_{legacy})`,aTex`u_{unknown}\in[0,1],\quad H_h\in[[S_h^- -S_{h,cold}^+]_+,[S_h^+-S_{h,cold}^-]_+]`],note:def.definition+' '+def.zero+' '+def.variants[p.variant]+' '+def.boundary+' '+(bundle.nonPredictiveAxes?.endurance??'')};
  }
  const p=bundle.formulas.burstSupported,definition=template.independentBurstWitness;
  if(d.id==='burst'&&p){
   if(p.method!==definition?.method||!definition.variants[p.variant])throw Error('Review the explicit burst formula override');
   const tail=p.variant.endsWith('-time')?aTex`B=Tail_{${n(bundle.formulas.tailFraction)},${n(bundle.formulas.minimumSupportSeconds)}\,s}(\operatorname{mean}_{events\ in\ frame}B_k)`:aTex`B=Tail_{${n(p.tailFraction)},${n(p.minimumSupportActions)}\,actions}(B_k)`;
   return {id:d.id,title:'有连续支持的单手按下爆发',equations:[aTex`r_{ij}=1000(j-i)/\max(${n(p.minimumSpanMs)},t_j-t_i)`,aTex`B_{ij}=\min(1,(j-i)/${n(p.fullSupportIntervals)})[r_{ij}-${n(p.rateThreshold)}]_+,\quad B_k=\max_{i\le k\le j}B_{ij}`,aTex`t_j-t_i\le ${n(p.maximumRunMs)}\,ms,\quad \Delta t\le ${n(p.maximumGapMs)}\,ms`,tail],note:definition.definition+' '+definition.variants[p.variant]+' '+definition.boundary};
  }
  return {id:d.id,title:d.title,equations:d.equations,note:[d.definition,`单位：${d.unit}；零点：${d.zero}。`,d.local,d.aggregation,d.boundary].join(' ')};
 });
 const knots=bundle.knots??bundle.features.map(()=>1),alpha=bundle.method==='convex-spline'?1:bundle.method==='floored-spline'?bundle.upperSlopeFloor:0;
 const spline=['spline','convex-spline','floored-spline'].includes(bundle.method);
 const basis=spline?aTex`\phi_{k,0}=\min(z_k,t_k)+\alpha[z_k-t_k]_+,\quad\phi_{k,1}=[z_k-t_k]_+,\quad s_{k,H}=\alpha w_{k,0}+w_{k,1}`:bundle.method==='specialist'?aTex`\phi_k=z_k,\quad\phi_{max}=\max_k z_k`:aTex`\phi_k=z_k`;
 const parameters=bundle.features.map((key,i)=>({key,scale:bundle.scale[i],fallback:bundle.median[i],knot:knots[i],lowSlope:bundle.parameters[i+1],upperSlope:spline?alpha*bundle.parameters[i+1]+bundle.parameters[1+bundle.features.length+i]:bundle.parameters[i+1],expectation:bundle.affExpectation?.axes?.[key]??null}));
 const explain=spec.explainability??{};
 const endpoint=(bundle.endpointConstraints??[]).map(b=>b.lowerPredictionBound!==undefined?`${b.label}: n=${b.n}, mean prediction in [${n(b.lowerPredictionBound)},${n(b.upperPredictionBound)}]`:`${b.label}: n=${b.n}, |bias|<=${n(b.tolerance)}`).join('；');
 return {version:bundle.featureVersion,modelVersion:bundle.modelVersion,aspects,parameters,intercept:bundle.parameters[0],
  relation:[{id:'independent-a-normalization',title:'训练数据与人工开发锚点给出的公共尺度',equations:[aTex`z_k=\ln(1+x_k)/\ln(1+r_k)`,...bundle.features.map((k,i)=>`${k}: r=${n(bundle.scale[i])}, missing=${n(bundle.median[i])}`)],note:bundle.missingPolicy??spec.missing},
   {id:'independent-a-combination',title:'受约束的需求组合',equations:[basis,...(spline?[aTex`\alpha=${n(alpha)},\quad(t_k)_k=(${knots.map(n).join(',')})`]:[]),aTex`\widehat c=b+\sum_j w_j\phi_j(z),\quad w_j\ge0`,...(bundle.residualStage?[aTex`\widehat c=${n(bundle.residualStage.offset)}+${n(bundle.residualStage.gain)}\widehat c_{base}+\sum_{k\in new}\Delta_k`,...(bundle.residualStage.linear?[aTex`w_{k,low}=w_{k,high}\ge0,\quad\Delta_k=w_k\ln(1+x_k)/\ln(1+r_k)`]:[])]:[]),...bundle.parameters.map((p,i)=>`${i===0?'intercept':`w[${i}]`}=${n(p)}`)],note:`组合：${bundle.method}；时间聚合：${bundle.aggregation}；ridge=${bundle.ridge}；官方辅助权重=${bundle.auxiliaryWeight}。${endpoint?'训练端点约束：'+endpoint+'；只限制训练分组平均偏差，推理不读取标签。':''}${spec.training}${bundle.residualStage?spec.residualCombination??'':''}${bundle.stageTraining??''} ${explain.training??''} ${bundle.officialIntervalLoss?'7.x: distance to [7,8].':''} ${bundle.affExpectation?'AFF-conditioned expectation enabled; training observed features only.':''}`},
   ...(bundle.officialIntervalLoss?[{id:'independent-a-interval-loss',title:'粗粒度 7.x 的区间损失',equations:[aTex`e_i=\widehat c_i-\operatorname{clip}(\widehat c_i,7,8)\quad(\text{official-only coarse }7.x)`,aTex`L=\sum_i\omega_i e_i^2+\lambda\|w\|_2^2`],note:'仅当社区标签缺失且官方标签属于 7.x 时使用 [7,8] 区间；其余样本使用原始标签残差。训练质量权重和官方辅助权重从模型读取；验证标签不进入拟合。'}]:[]),
   ...(bundle.affExpectation?[{id:'independent-a-expectation',title:'仅在训练期学习的 AFF 条件期望',equations:[aTex`\widetilde x_k=a_k+\sum_{d\in D}b_{kd}u_d,\quad a_k,b_{kd}\ge0,\quad u_d=\ln(1+x_d)/\ln(1+q_d)`,...bundle.affExpectation.inputs.map((k,i)=>`${k}: q=${n(bundle.affExpectation.scale[i])}`),...Object.entries(bundle.affExpectation.axes).map(([k,v])=>`${k}: (a,b)=(${v.coefficients.map(n).join(',')})`)],note:explain.training}]:[]),
   {id:'independent-a-sensitivity',title:'AFF 独立横轴与逐谱局部敏感度',equations:[aTex`S=\frac{1}{|D|}\sum_{k\in D}\frac{\ln(1+x_k)}{\ln(1+r_k)},\quad m_k=\frac{\partial\widehat c}{\partial z_k},\quad p_k=\frac{m_k}{\sum_jm_j}`,...(spline?[aTex`m_k=\begin{cases}w_{k,0}&z_k<t_k\\\alpha w_{k,0}+w_{k,1}&z_k\ge t_k\end{cases}`]:[])],note:Object.values(explain).join(' ')}],
  explainability:structuredClone(explain),
  reference:Object.fromEntries(bundle.features.map((k,i)=>[k,bundle.scale[i]])),formulas:structuredClone(bundle.formulas),publicationEligible:false};
}

function eightLoadFormulas(bundle,template){
 const spec=template.eightLoadPresentation;
 if(spec?.method!==bundle.presentation.method||bundle.method!=='floored-spline'||bundle.p6Specification?.p!==1)throw Error('Unsupported eight-load presentation contract');
 const k=bundle.features.length,alpha=bundle.upperSlopeFloor,p=bundle.baseMeasurement.parameters,u=bundle.p6Specification.physicalParameters;
 const parameters=bundle.features.map((key,i)=>({key,scale:bundle.scale[i],fallback:bundle.median[i],knot:bundle.knots[i],lowSlope:bundle.parameters[1+i],upperSlope:alpha*bundle.parameters[1+i]+bundle.parameters[1+k+i],expectation:false}));
 const cards=spec.demands.map(card=>({...structuredClone(card),equations:[aTex`c_G=\sum_{k\in G}c_k`],note:card.note+' 子项：'+bundle.features.filter(key=>bundle.groupMapping[key]===card.id).join('、')}));
 cards.find(c=>c.id==='burst').equations=[aTex`x_{burst}=\sqrt{Tail\left(\sum_{i\in W}[${n(p.sameFingerReferenceSeconds)}/\Delta t_i-1]_+/${n(p.windowSeconds)}\right)}`];
 cards.find(c=>c.id==='technique').equations=[aTex`g(t)=${n(u.urgencyFloor)}+(1-${n(u.urgencyFloor)})\operatorname{clip}(r_{${n(u.localWindowSeconds)}s}(t)/${n(u.actionReferencePerSecond)},0,1)`];
 cards.find(c=>c.id==='bonus').equations=bundle.normalization==='log1-ratio'?[aTex`x_{bonus}=[x_{event}-${n(bundle.preprocessing.bonusGate)}]_+`]:[aTex`x_{bonus}=\frac{[\ln(1+x_{event})-\ln(1+${n(bundle.preprocessing.bonusComponentRawGates[0])})]_+}{\ln(1+${n(bundle.preprocessing.bonusComponentScales[0])})}`];
 const p8d=bundle.p8dSpecification??bundle.measurementSpecification;
 const log1=bundle.normalization==='log1-ratio',physical=bundle.physicalSpecification??{};
 const fastCard=fastRepeatProfileCard(physical.solver,template.potentialPresentation.solver);
 if(!bundle.features.includes('occupation_two'))cards.find(c=>c.id==='density').note=template.potentialPresentation.density;
 const outer=bundle.outerCalibration;
 const trainingEquation=outer
  ?aTex`L=\sum_i\omega_i\,2\delta^2(\sqrt{1+(e_i/\delta)^2}-1)+\frac{${n(bundle.ridge)}}{n}\|w\|^2+${n(bundle.regularizationSpecification.upperSlopePenalty)}s_{arc,H}^2+${n(bundle.regularizationSpecification.gammaRidge)}(\gamma_{lo}^2+\gamma_{hi}^2),\quad\delta=${n(bundle.p9Specification.delta)}`
  :log1
  ?aTex`L=\sum_i\omega_i\ell_i(e_i)+\frac{${n(bundle.ridge)}}{n}\|w\|^2+${n(bundle.regularizationSpecification.upperSlopePenalty)}s_{arc,H}^2,\quad\ell_{comm}(e)=2\delta^2(\sqrt{1+(e/\delta)^2}-1),\quad\ell_{official}(e)=e^2,\quad\delta=${n(bundle.p9Specification.delta)}`
  :p8d
  ?aTex`L=\sum_i\omega_i\,2\delta^2\left(\sqrt{1+(e_i/\delta)^2}-1\right)+\frac{${n(bundle.ridge)}}{n}\|w\|^2+${n(bundle.regularizationSpecification.upperSlopePenalty)}s_{arc,H}^2,\quad\delta=${n(p8d.delta)}`
  :aTex`L=\sum_i\omega_i e_i^2+\frac{${n(bundle.ridge)}}{n}\|w\|^2+${n(bundle.regularizationSpecification.upperSlopePenalty)}s_{arc,H}^2`;
 if(p8d){
  cards.find(c=>c.id==='technique').note=template.p8dPresentation.technique+` 指数时间常数 ${n(p8d.airTauSeconds)} 秒，截断 ${n(p8d.airCutoffSeconds)} 秒。`;
  cards.find(c=>c.id==='arc').note=template.p8dPresentation.arc;
  cards.find(c=>c.id==='arc').equations=[aTex`x_{arc}=x_{base}+Tail(rate_{2s}(moving)+${n(p8d.arcTurnImpulse)}rate_{2s}(turn))+${n(p8d.arcDualWeight)}Tail(rate_{2s}(dual))`];
 }
 if(physical.burstThresholdSeconds){
  cards.find(c=>c.id==='burst').equations=[aTex`x_{burst}=\sqrt{Tail\left(\frac1{${n(p.windowSeconds)}}\sum_{i\in W}[${n(physical.burstThresholdSeconds)}/\Delta t_i-1]_+^{${n(physical.burstPower)}}\right)}`];
  cards.find(c=>c.id==='burst').note=template.potentialPresentation.burst;
 }
 if(physical.aimGateNps){
  cards.find(c=>c.id==='aim').equations=[aTex`x_{aim}=Tail_{actions}\left(\frac{\log_2(1+d_i/0.5)}{\max(0.035,\Delta t_{free,i})}\frac{r_i^3}{r_i^3+${n(physical.aimGateNps)}^3}\right)`];
  cards.find(c=>c.id==='aim').note=template.potentialPresentation.aim;
 }
 if(physical.aimRelease){
  const a=physical.aimRelease;
  cards.find(c=>c.id==='aim').equations=[aTex`x_{aim}=Tail_{actions}\left(\frac{\log_2(1+d_i/${n(a.distanceReference)})}{\max(${n(a.minimumGapSeconds)},\Delta t_{free,i})}\right)`];
  cards.find(c=>c.id==='aim').note=template.potentialPresentation.actualReleaseAim+` 按动作取上 ${n(a.tailFraction*100)}%；少于 ${n(a.minimumActions)} 次取均值；按下驻留 ${n(a.pressDwellMs)} ms。`;
 }
 const calibration=outer?[{id:'outer-calibration',title:'冻结的非线性校准与贡献对账',equations:[aTex`h(x)=\tau\log(1+e^{x/\tau}),\quad\tau=${n(outer.tau)}`,aTex`F(U)=b+U+\gamma_{lo}[h(u_1-U)-h(u_1-u_{ref})]+\gamma_{hi}[h(U-u_2)-h(u_{ref}-u_2)]`,aTex`(u_1,u_2,u_{ref})=(${outer.anchors.map(n).join(',')}),\quad(\gamma_{lo},\gamma_{hi})=(${n(outer.gammaLo)},${n(outer.gammaHi)})`,aTex`c_k=q_k\frac{F(U)-F(0)}{U},\quad U=\sum_kq_k,\quad m_k=F'(U)\frac{\partial q_k}{\partial z_k}`,aTex`\widehat c=F(0)+\sum_kc_k`],note:template.potentialPresentation.outerCalibration}]:[];
 return {version:bundle.featureVersion,modelVersion:bundle.modelVersion,intercept:bundle.attributionIntercept??bundle.parameters[0],parameters,aspects:cards,
  relation:[...calibration,{id:'dual-load-presentation',title:'双轨负荷画像',equations:[],note:Object.values(template.dualLoadPresentation||{}).join(' ')},...(fastCard?[fastCard]:[]),{id:'combination',title:'八维、综合密度和独立多指 Bonus',equations:[log1?aTex`z_k=\log_2(1+x_k/r_k)`:aTex`z_k=\ln(1+x_k)/\ln(1+r_k)`,aTex`${outer?'q':'c'}_k=w_{k,0}\min(z_k,t_k)+(${n(alpha)}w_{k,0}+w_{k,1})[z_k-t_k]_+`,outer?aTex`q_k=w_{k,0}\min(z_k,t_k)+(${n(alpha)}w_{k,0}+w_{k,1})[z_k-t_k]_+,\quad U=\sum_kq_k`:aTex`\widehat c=b+c_{density}+c_{bonus}+\sum_{G\in radar}c_G,\quad c_G=\sum_{k\in G}c_k`],note:(outer?template.potentialPresentation.outerCalibration:spec.combination)+(log1?' '+template.potentialPresentation.normalization:'')},
   {id:'training',title:'固定候选的训练与开发评估',equations:[trainingEquation,aTex`\omega_{official}/${'\\omega_{community}'}=${n(bundle.auxiliaryWeight)}`],note:(outer?template.potentialPresentation.outerTraining:log1?template.potentialPresentation.training:p8d?template.p8dPresentation.training:spec.training)+' '+bundle.trainingScope},
   {id:'sensitivity',title:'独立 AFF 横轴与局部敏感度',equations:[aTex`m_k=\partial\widehat c/\partial z_k,\quad p_k=m_k/\sum_jm_j`],note:spec.sensitivity}],
  publicationEligible:false,reference:Object.fromEntries(bundle.features.map((key,i)=>[key,bundle.scale[i]]))};
}

export function independentAimStudyFormulas(template,study){
 const definition=template.independentAimWitness,p=study.parameters;
 if(definition?.method!=='source-required-aim-witness/1'||!p)throw Error('Review the explicit Source-required aim study and its parameters');
 return {version:definition.method,accepted:false,parameters:structuredClone(p),decisions:structuredClone(study.decisions??[]),cards:[
  {id:'aim-source-region',title:'Source 接受区中的必要位移',equations:[aTex`d_i=\|x_i-\operatorname{clip}_{R_i}(x_i)\|`,aTex`r_{ground}=${n(p.groundHalfWidth)},\quad r_{sky,x}=${n(p.skyHalfX)},\quad r_{sky,y}=${n(p.skyHalfY)}`],note:definition.definition+' '+definition.boundary},
  {id:'aim-required-motion',title:'位移、精度与有效时间分开',equations:[aTex`W_i^{-2}=\sum_{a\in\{x,y\},W_a<\infty}(u_a/W_a)^2`,aTex`A_i=\frac{d_i/${n(p.movementReference)}+\log_2(1+d_i/W_i)}{\max(${n(p.timeFloor)},\Delta t_i)}`],note:definition.zero+' '+definition.aggregation+' '+definition.status}
 ]};
}

export function independentCoordinationStudyFormulas(template,study){
 const definition=template.independentCoordinationWitness,p=study.parameters;
 if(definition?.method!==study.version||!p)throw Error('Review the explicit coordination geometry study and parameters');
 return {version:study.version,accepted:false,parameters:structuredClone(p),decision:structuredClone(study.decision),cards:[
  {id:'coordination-event-position',title:'事件时刻的双手几何',equations:[aTex`p_h(t)=\operatorname{interp}(path_h,\min(t,e_h))`,aTex`c(t)=[p_{L,x}(t)-p_{R,x}(t)]_+,\quad J(t)=c(t)+|c(t)-c_{previous}|`,aTex`t-e_{other}\le ${n(p.eventRecencyMs)}\,ms`],note:definition.definition+' '+definition.boundary},
  {id:'coordination-continuous-proxy',title:'未通过完整有效性验收的连续代理',equations:[aTex`C(t)=1_{both}\left([p_{L,x}-p_{R,x}]_++${n(p.relativeVelocityWeight)}\frac{\|v_L-v_R\|}{\|v_L\|+\|v_R\|+${n(p.velocityDenominatorFloor)}}\min(${n(p.relativeVelocitySaturation)},\|v_L\|,\|v_R\|)\right)`],note:definition.status}
 ]};
}

export function independentCoordinationDependencyFormulas(template,study){
 const d=template.independentCoordinationDependency,p=study.parameters;
 if(d?.method!==study.version||!p)throw Error('Review the explicit inter-hand dependency method and parameters');
 return {version:d.method,accepted:false,parameters:structuredClone(p),cards:[
  {id:'coordination-spatial-dependency',title:'双手次序与衔接',equations:[aTex`X(t)=[x_L(t)-x_R(t)]_+`,aTex`C_{event}=X_k+|X_k-X_{k-1}|`,aTex`T_{rest}>${n(p.eventRecencyMs)}\,ms\Rightarrow X_{previous}=0`],note:d.definition+' '+d.state},
  {id:'coordination-temporal-phase',title:'必要按键之间的交错相位',equations:[aTex`\phi_i=(t_i-a_i)/(b_i-a_i),\quad I_i=4\phi_i(1-\phi_i)`,aTex`b_i-a_i\le${n(p.maximumPeriodMs)}\,ms,\quad \epsilon_{packet}=${n(p.packetMs)}\,ms`,aTex`I_c=mean_{i\in c}(I_i),\quad T(t)=mean_{c:t\in c}(I_c)`],note:d.phase+' '+d.zero},
  {id:'coordination-dependency-aggregation',title:'局部积分与有支撑的难段聚合',equations:[aTex`C(t)=C_{spatial}(t)+${n(p.temporalWeight)}T(t)`,aTex`C=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(\overline C_j)`],note:d.units+' '+d.boundary}
 ]};
}

export function independentIrregularCoordinationFormulas(template,study){
 const d=template.independentIrregularCoordination,p=study.parameters;
 if(d?.method!==study.version||!p)throw Error('Review the explicit irregular inter-hand timing candidate');
 return {version:d.method,accepted:false,parameters:structuredClone(p),cards:[
  {id:'coordination-irregular-neutral',title:'扣除同步与均匀交互的节奏配合',equations:[aTex`\phi=(t-a)/(b-a),\quad d=\min(\phi,|\phi-1/2|,1-\phi)`,aTex`J=\begin{cases}0&d(b-a)\le${n(p.neutralToleranceMs)}\,ms\\4d&\mathrm{otherwise}\end{cases}`,aTex`J(0)=J(1/2)=J(1)=0,\quad b-a>${n(4*p.neutralToleranceMs)}\,ms\Rightarrow J(1/4)=J(3/4)=1`],note:d.definition+' '+d.zero+' '+d.timing},
  {id:'coordination-irregular-aggregation',title:'不规则节奏配合的局部积分与汇总',equations:[aTex`T(t)=mean_{cycles\ active}(mean_{presses\ in\ cycle}(J_i))`,aTex`R_j=\frac{1}{\Delta t_j}\int_{t_j}^{t_{j+1}}T(t)\,dt,\quad R=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(R_j)`],note:d.boundary+' '+d.status}
 ]};
}

export function independentArcRoleContextFormulas(template,study){
 const definition=template.independentArcRoleContext,p=study.parameters;
 if(definition?.method!==study.version||!p)throw Error('Review the explicit whole-role reference protocol');
 return {format:'independent-arc-role-context-formulas/1',parameters:structuredClone(p),cards:[
  {id:'arc-role-context',title:'整段参考角色的平均移动约束',equations:[aTex`V_a=\min_{q_{a,i}\in R_{a,i}}\sum_i|q_{a,i+1}-q_{a,i}|`,aTex`\overline v_{role}^- =\sqrt{V_x^2+V_y^2}/T_{role}`,aTex`G_{role,i}=\rho_{role,i}\log_2(1+\overline v_{role}^-/${n(p.movementReference)})`],note:definition.definition+' '+definition.allocation},
  {id:'arc-role-combination',title:'局部与整段上下文的单项组合',equations:[aTex`x_i=\max\left(x_{local,i},\max_{role}G_{role,i}\right)`,aTex`x_{chart}=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(x_i)`],note:definition.zero+' '+definition.scope}
 ]};
}

export function independentArcReferenceFormulas(template,study){
 const definition=template.independentArcReference,p=study.parameters;
 if(definition?.method!==study.version||!p)throw Error('Review the explicit Arc reference-region protocol');
 return {format:'independent-arc-reference-formulas/1',parameters:structuredClone(p),cards:[
  {id:'arc-reference-region',title:'采样接受区内的参考轨迹下界',equations:[aTex`V_a=\min_{q_{a,i}\in R_{a,i}}\sum_i|q_{a,i+1}-q_{a,i}|,\quad a\in\{x,y\}`,aTex`L_{ref}\ge\sqrt{V_x^2+V_y^2},\quad v_{ref}^-=\sqrt{V_x^2+V_y^2}/(t_b-t_a)`,aTex`W=${n(p.windowSeconds)}\,s,\quad\Delta t_{sample}=${n(p.sampleMs)}\,ms`],note:definition.definition+' '+definition.scope},
  {id:'arc-reference-pooling',title:'活动时长与持续支持',equations:[aTex`x_i=\max_{role}\rho_{role,i}\log_2(1+v_{ref,role}^-/${n(p.movementReference)})`,aTex`x_{chart}=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(x_i)`],note:definition.units+' '+definition.zero+' '+definition.controls}
 ]};
}

export function independentMultiEvidenceFormulas(template,study){
 const d=template.independentMultiEvidence,p=study.parameters;
 if(d?.method!==study.version||!p)throw Error('Review the explicit local-multi evidence method and parameters');
 return {version:d.method,accepted:false,parameters:structuredClone(p),cards:[
  {id:'multi-evidence-quality',title:'必要多指证据的局部范围',equations:[aTex`I_{local}=[a-${n(p.contextSeconds)}s,b+${n(p.contextSeconds)}s]`,aTex`N_{finger}=N_{down}+N_{locked},\quad e=[N_{finger}-2]_+`],note:d.definition+' '+d.source+' '+d.zero},
  {id:'multi-evidence-occupation',title:'证明区间与瞬时按下包',equations:[aTex`I_{required}=\bigcap_c I_{locked,c}`,aTex`N_{down}>0\Rightarrow I_{extra}=I_{packet},\quad |I_{packet}|\le${n(p.registeredPacketMs)}\,ms`],note:d.occupation+' '+d.boundary},
  {id:'multi-evidence-scope',title:'仅对额外任务自身计量',equations:[aTex`M_i=e_i\left[\log_2(1+S_i/${n(p.targetWidth)})+\log_2(1+V_{rel,i})+P_i+${n(p.entryWeight)}\min(N_{boundary,i},${n(p.entryLimit)})\right]`,aTex`M=Tail_{${n(p.tailFraction)},${n(p.minimumSupportSeconds)}s}(\overline M_j)`],note:d.units+' '+d.variants['packet-only']}
 ]};
}


function selectedPlanFormulas(bundle,template){
 const definition=template.selectedPlanMonotone,m=bundle.predictor,s=bundle.settings;
 if(!definition||![m.reference,m.powers,m.coefficients].every(values=>values.length===m.features.length)){
  throw Error('Review the selected-plan formula definition and coefficient shapes');
 }
 const parameters=m.features.map((key,i)=>({
  key,reference:m.reference[i],power:m.powers[i],coefficient:m.coefficients[i],note:definition.features[key]
 }));
 if(parameters.some(row=>!row.note||!(row.reference>0&&row.power>0&&row.coefficient>=0)))throw Error('Invalid selected-plan feature parameter');
 const relation=[
  {id:'final-map',title:'终审手序的定数换算',equations:[
   tex`z_j=\log_2\left(1+(x_j/r_j)^{p_j}\right),\quad C_k=\sum_{j\in k}\beta_j z_j`,
   tex`\widehat c=${n(m.intercept)}+\sum_k C_k,\quad\lambda=${n(m.ridge)}`,
   tex`w_i=1+${n(m.topWeight)}\,\mathbf{1}_{y_i\ge11}+${n(m.lowWeight)}\,\mathbf{1}_{y_i<9}`,
   tex`\min_{\beta\ge0,b}\ \sum_i w_i\rho(\widehat c_i-y_i)+\lambda\|\beta\|_2^2`,
   ...(m.pseudoHuberDelta?[tex`\rho(e)=2\delta^2\left(\sqrt{1+(e/\delta)^2}-1\right),\quad\delta=${n(m.pseudoHuberDelta)}`]:[])
  ],note:definition.training+' '+definition.scope},
  {id:'selected-plan-burst',title:'短时爆发与反复出现的高速段',equations:[
   tex`U_w=\frac{\sum_{i\in w}q_i}{${n(s.windowSeconds)}},\quad |w|=${n(s.windowSeconds)}\,\mathrm{s}`,
   tex`x_{\mathrm{peak}}=\max_w U_w,\qquad x_{\mathrm{sustained}}=Q_{${n(s.burstQuantile)}}(U_w)`,
   ...(m.features.includes('burstCapped')?[tex`x_{\mathrm{capped}}=\operatorname{mean}_w\big(1-e^{-U_w/${n(s.burstCappedWindowReference)}}\big)`]:[])
  ],note:definition.features.burstPeak+' '+definition.features.burstSustained},
  {id:'selected-plan-control',title:'同手双蛇的实际独立控制',equations:[
   tex`|I|\ge ${n(s.minimumArcOverlapMs)}\,\mathrm{ms},\quad \Delta t\le ${n(s.arcSampleMs)}\,\mathrm{ms}`,
   tex`x_{\mathrm{motion}}=\sum_I\int_I\log_2(1+\|v_i-v_j\|/${n(s.arcSpeedReference)})\,dt`
  ],note:definition.features.dualSeconds+' '+definition.features.dualMotion}
 ].filter(card=>card.id==='final-map'
  ||card.id==='selected-plan-burst'&&m.features.includes('burstSustained')
  ||card.id==='selected-plan-control'&&m.features.includes('dualMotion'));
 const axisNames={burst:'爆发',endurance:'耐力',aim:'定位',arc:'蛇控制',rhythm:'节奏',coordination:'协调',multi:'多指',reading:'读谱'};
 const aspects=parameters.map((row,i)=>({
  id:'selected-plan-term-'+i,title:axisNames[row.key]??row.key,
  equations:[tex`r_j=${n(row.reference)},\quad p_j=${n(row.power)},\quad \beta_j=${n(row.coefficient)}`],note:row.note
 }));
 return {version:FORMULA_VERSION,modelVersion:bundle.modelVersion,relation,aspects,parameters};
}

function riskFormulas(bundle,template){
 if(template.risk?.method!=='calibrated-risk')throw Error('Review the cumulative-risk formula definition first');
 const m=bundle.predictor.riskModel,f=m.formulas,p=m.parameters,t=m.total;
 const localLoad=t.fatigueCoupling==='local-load',hinge=t.mechanismResponse==='anchored-hinge',shifted=t.mechanismResponse==='shifted-power',tail=t.mechanismResponse==='linear-tail-power',spline=t.mechanismResponse==='anchor-spline',multiPresence=t.multiResponse==='presence-severity';
 const mean=t.riskAggregation==='exposure-mean',eta=t.exposureNormalizationPower??0,average=mean?tex`\frac{1}{\sum_{h,t}e_{h,t}}`:eta?tex`\frac{1}{(\sum_{h,t}e^{\rm raw}_{h,t})^{${n(eta)}}}`:'';
 const reserve=f.fatigueActivation==='state-reserve';
 const activation=f.fatigueDriver==='saturating-power'?tex`u=\left(\frac{P}{P+${n(f.fatigueThreshold*f.workReference)}}\right)^2`:f.fatigueDriver==='excess-fraction'?tex`u=\begin{cases}[1-${n(f.fatigueThreshold*f.workReference)}/P]_+&P>0\\0&P=0\end{cases}`:reserve?tex`u=(P/${n(f.workReference)})^${n(f.fatigueLoadExponent??2)}`:tex`u=[P/${n(f.workReference)}-${n(f.fatigueThreshold)}]_+^${n(f.fatigueLoadExponent??2)}`;
 const fatigueResponse=f.fatigueResponse==='relative'?(reserve?tex`H\leftarrow[H-${n(f.fatigueThreshold)}]_+/(H+u+${n(f.fatigueThreshold)}),\quad `:tex`H\leftarrow H/(H+u+${n(f.fatigueThreshold)}^${n(f.fatigueLoadExponent??2)}),\quad `):(reserve?tex`H\leftarrow[H-${n(f.fatigueThreshold)}]_+,\quad `:'');
 const fatigueReadout=fatigueResponse+(f.enduranceReadout==='state'?tex`x_E=H`:f.enduranceReadout==='physical'?tex`x_E=H\left(B+\max_{k\in\mathcal P}\frac{x_k}{r_k}\right)`:tex`x_E=H P/${n(f.workReference)}`);
 const fatigueState=activation+(f.fatigueDynamics==='asymmetric'?tex`,\quad\dot S=(u-S)/\tau_t,\quad\tau_t=\begin{cases}${n(f.fatigueTauSeconds)}&u\ge S\\${n(f.fatigueRecoverySeconds)}&u<S\end{cases}`:tex`,\quad\dot S=(u-S)/${n(f.fatigueTauSeconds)}`);
 const fatigueCoordinate=t.fatigueNormalization==='reference'?tex`H\leftarrow H/${n(m.reference.endurance)},\quad `:'';
 const equivalentCurve=t.curvatureMode==='per-axis'||t.cognitiveCurvature==='linear'?tex`\nu_k`:n(p[13]);
 const capacity=f.fatigueGraceMode==='capacity';
 const fatigueHistory=capacity?tex`S_0=1-e^{-${n(f.freshWindowSeconds)}/${n(f.fatigueTauSeconds)}},\quad H=[(S-S_0)/(1-S_0)]_+,\quad ${fatigueReadout}`:f.fatigueDynamics==='asymmetric'?tex`H(t)=S(t-${n(f.freshWindowSeconds)})\exp\left(-\int_{t-${n(f.freshWindowSeconds)}}^t\frac{ds}{\tau_s}\right),\quad ${fatigueReadout}`:tex`H(t)=e^{-${n(f.freshWindowSeconds)}/${n(f.fatigueTauSeconds)}}S(t-${n(f.freshWindowSeconds)}),\quad ${fatigueReadout}`;
 const finiteAxes=t.finiteSlopeAxes??[],finiteNames=finiteAxes.map(a=>({burst:'B',aim:'A',arc:'\\mathrm{arc}',rhythm:'R',coordination:'C',multi:'M',reading:'V'})[a]).join(',');
 const mechanismResponse=finiteAxes.length?tex`v_k=w_k\begin{cases}\dfrac{(1+z_k)^{\nu_k}-1}{2^{\nu_k}-1}&k\in\{${finiteNames}\}\\z_k^{\nu_k}&\mathrm{otherwise}\end{cases}`:spline?tex`v_k=w_k\frac{s_{k0}\min(z_k,0.05)+\min([z_k-0.05]_+,0.95)+s_{k2}\min([z_k-1]_+,1)+s_{k3}[z_k-2]_+}{0.05s_{k0}+0.95}`:hinge?tex`v_{k,h,t}=w_k\left(\min(z_{k,h,t},1)+\rho_k[z_{k,h,t}-1]_+\right)`:tail?tex`v_{k,h,t}=w_k\left(\min(z_{k,h,t},1)^{\nu_k}+\nu_k[z_{k,h,t}-1]_+\right)`:shifted?tex`v_{k,h,t}=w_k\frac{(1+z_{k,h,t})^{\nu_k}-1}{2^{\nu_k}-1}`:t.curvatureMode==='per-axis'?tex`v_{k,h,t}=w_kz_{k,h,t}^{\nu_k}`:t.cognitiveCurvature==='linear'?tex`\nu_k=\begin{cases}1&k\in\{R,V\}\\${n(p[13])}&\mathrm{otherwise}\end{cases},\quad v_{k,h,t}=w_kz_{k,h,t}^{\nu_k}`:tex`v_{k,h,t}=w_kz_{k,h,t}^{${equivalentCurve}}`;
 const multiCost=multiPresence?[tex`v_M=w_M\frac{1_{z_M>0}+${n(p[18])}z_M}{1+${n(p[18])}},\quad v_M(0)=0`]:[];
 const curveEquation=spline?['B','A','\\mathrm{arc}','R','C','M','V'].map((k,i)=>tex`(s_{${k},0},s_{${k},2},s_{${k},3})=(${p.slice(13+3*i,16+3*i).map(n).join(',')})`):hinge?[tex`(\rho_B,\rho_A,\rho_{\rm arc},\rho_R,\rho_C,\rho_M,\rho_V)=(${p.slice(13,20).map(n).join(',')})`]:t.curvatureMode==='per-axis'?[tex`(\nu_B,\nu_A,\nu_{\rm arc},\nu_R,\nu_C,${multiPresence?'\\rho_M':'\\nu_M'},\nu_V)=(${p.slice(13,20).map(n).join(',')})`]:[];
 const aimMargin=f.aimResponse==='deadline'?[tex`b_i\leftarrow[b_i-${n(f.aimCapacity??0)}\Delta t_i]_+`]:f.aimResponse==='capacity-ratio'?[tex`b_i\leftarrow\begin{cases}\dfrac{b_i^2}{b_i+${n(f.aimCapacity??0)}\Delta t_i}&b_i+${n(f.aimCapacity??0)}\Delta t_i>0\\0&\mathrm{otherwise}\end{cases}`]:[];
 const precisionFormula=f.aimPrecisionMode==='target-type'?tex`\pi_i=\pi_{\rm type}`:tex`\pi_i=\pi_{\rm type}/s_i`;
 const weightedBurst=f.burstRateMode==='weighted-support';
 const aimIntensity=f.aimTimeExponent===0?tex`x_A=\overline{b_i}`:tex`x_A=\overline{b_i(0.2/\Delta t_i)^{${n(f.aimTimeExponent)}}}`;
 const simpleLocal=localLoad&&p[8]===1;
 const compoundNote=simpleLocal?(t.compoundBounds?.[0]===1&&t.compoundBounds?.[1]===1?' 复合系数固定为1，局部公式为物理执行代价与认知代价之和；该系数不参与拟合。':' 当前拟合的复合系数为1，局部公式精确简化为物理执行代价与认知代价之和。'):` 最突出机制完整计入，其余机制按复合系数${n(p[8])}计入。`;
 const freshCombination=simpleLocal?tex`F=B+\sum_{k\in\mathcal P}v_k,\quad G=v_R+v_V,\quad L^0=F+G`:tex`L^0_{h,t}=B_{h,t}+\max_{k\ne E}v_{k,h,t}+${n(p[8])}\left(\sum_{k\ne E}v_{k,h,t}-\max_{k\ne E}v_{k,h,t}\right)`;
 const loadedCombination=simpleLocal?tex`L^+=F(1+${n(p[1])}H)+G`:localLoad?tex`L^+_{h,t}=L(B(1+${n(p[1])}H),v_{k\in\mathcal P}(1+${n(p[1])}H),v_{k\notin\mathcal P})`:tex`L^+_{h,t}=L(B(1+H),v_{k\in\mathcal P}(1+H),v_{k\notin\mathcal P})`;
 const jointTerm=f.coordJointWeight?tex`+${n(f.coordJointWeight)}J`:'';
 const workGate=f.workWindowMode==='continuous-estimate'?'':f.workWindowMode==='task-continuous'?tex`1_{e_L^{\rm raw}+e_R^{\rm raw}>0}`:tex`1_{e^{\rm raw}>0}`;
 const splitMulti=f.multiAnchoredWeight!==undefined,multiSymbol=splitMulti?tex`I_{\rm motion}`:tex`I_{\rm same\ hand}`;
 const multiTerms=[...[tex`n_{\rm extra}`,multiSymbol,tex`C_{\rm posture}`].flatMap((symbol,i)=>f.multiWeights[i]===0?[]:[`${n(f.multiWeights[i])}${symbol}`]),...(splitMulti&&f.multiAnchoredWeight>0?[tex`${n(f.multiAnchoredWeight)}r_{\rm anchored}`]:[])].join('+')||'0';
 const multiMotion=f.multiControlMode==='paired-independent-rate'?[tex`D_h=\max_{i,j\in h}\frac{\|v_i-v_j\|}{\|v_i\|+\|v_j\|+0.1}\log_2(1+\sqrt{(\|v_i\|^2+\|v_j\|^2)/2}/0.5)`,tex`${multiSymbol}=\overline{n_{\rm extra}\sum_h\omega_hD_h}${splitMulti?'':tex`+${n(f.multiActivationSeconds??.2)}r_{\rm anchored}`},\quad\omega_h=\frac{[n_h-1]_+}{\sum_g[n_g-1]_+}`]:f.multiControlMode==='independent-rate'?[tex`${multiSymbol}=\overline{n_{\rm extra}I_{\rm rel}\log_2(1+v_{\rm rms}/0.5)}${splitMulti?'':tex`+${n(f.multiActivationSeconds??.2)}r_{\rm anchored}`}`]:[];
 const recognitionEquations=f.readingLeadMode==='recognition-budget'?[tex`T_{\rm clear}=V_{\rm ms}(1-O),\quad T_{\rm eff}=T_{\rm tail}+${n(f.readingMemoryCredit??0)}[T_{\rm clear}-T_{\rm tail}]_+`,tex`D=[1-T_{\rm eff}/500]_+`]:f.readingLeadMode==='occlusion-union'?[tex`L=[1-T_{\rm clear}/500]_+,\quad D=1-(1-L)(1-O)`]:[tex`D=[1-T_{\rm clear}/500]_+`];
 const card=(id,title,equations,note)=>({id,title,equations,note});
 const relation=[
  card('extraction','统一执行计划与真实暴露量',[tex`J_{\rm repeat}=\sum_{i\in\mathrm{presses}}\left(\frac{0.13}{\max(0.035,\Delta t_i^{\rm same\ finger})}\right)^2`,tex`e^{\rm raw}_{h,t}=N_{h,t}^{\rm press}+\Delta t\min(1,n_{h,t}^{\rm held})`,tex`e_{h,t}=N_{h,t}^{\rm press}+${n(p[12])}\Delta t\min(1,n_{h,t}^{\rm held})`,tex`B_{h,t}=${t.basicTaskCost?n(t.basicTaskCost)+'+':''}1_{N^{\rm press}_{h,t}>0}r_{h,t}/${n(t.densityRateReference)}+${n(t.densityOccupationWeight)}n_{h,t}^{\rm held}`],(bundle.executionSemantics==='execution/2'?template.jointExecution.note:template.risk.extraction)+(t.basicTaskCost?' 每单位真实任务另有固定基础成本；空谱没有执行暴露，风险仍为零。':'')),
  card('normalization','固定机制单位与两种负担',[t.normalization==='log-unit'?tex`z_{k,h,t}=\log_2(1+x_{k,h,t}/r_k)`:tex`z_{k,h,t}=x_{k,h,t}/r_k`,tex`I_k=\sqrt{\frac{\sum o_{k,h,t}x_{k,h,t}^2}{\sum o_{k,h,t}}},\quad U_k=\sum_{h,t}e^{\rm raw}_{h,t}x_{k,h,t}`,...(f.enduranceSummary==='peak'?[tex`I_E=\max_{h,t:o_{E,h,t}>0}x_{E,h,t}`]:[])],template.risk.units+(f.enduranceSummary==='peak'?' 耐力强度单独取实际任务中的历史疲劳峰值。':'')),
  card('component-curves',simpleLocal?'局部物理与认知代价':'突出机制与复合代价',[...(t.densityCurvature==='independent'?[tex`B\leftarrow B^{${n(p[20])}}`]:t.densityCurvature==='shared'?[tex`B\leftarrow B^{${n(p[13])}}`]:[]),mechanismResponse+(multiPresence?tex`,\quad k\ne M`:''),...curveEquation,...multiCost,...(fatigueCoordinate?[fatigueCoordinate]:[]),freshCombination,loadedCombination],template.risk.combination+(t.densityCurvature==='independent'?' 密度指数独立学习并向1收缩；密度参考点1保持不变。':'')+(multiPresence?' 多指另用实际额外触点必要状态的基础代价与线性强度之和，ρ_M为参考强度下两者之比；原始分类和强度不变，参数总数不增加。ρ_M单独向1收缩。':'')+(spline?' 固定归一节点0、0.05、1、2；三个正斜率比控制各区间，代价单调且连续，零点为0、参考点为w。斜率比在log空间向共同形状及1收缩。':hinge?' 参考值1处连续，ρ表示参考外斜率与参考内斜率之比；ρ=1为线性。':tail?' 参考单位以内采用幂响应，以外按参考点切线继续增长；函数和一阶斜率连续，超过参考点后不继续压平。':shifted?' 平移幂响应在零点具有有限斜率；z=0时代价为0，z=1时代价为w，ν=1为线性。':'')),
  card('final-map',mean?'任务归一风险确定定数':'累计执行风险确定定数',[localLoad?tex`R_0=${average}\sum_{h,t}e_{h,t}(L^0_{h,t})^{${n(p[9])}},\quad R=${average}\sum_{h,t}e_{h,t}(L^+_{h,t})^{${n(p[9])}}`:tex`R_0=${average}\sum_{h,t}e_{h,t}(L^0_{h,t})^{${n(p[9])}},\quad\Delta R=${average}\sum_{h,t}e_{h,t}\left[(L^+_{h,t})^{${n(p[9])}}-(L^0_{h,t})^{${n(p[9])}}\right]`,localLoad?tex`\widehat c=${n(p[10])}\ln\left(1+\frac{R}{${n(p[11])}}\right)`:tex`R=R_0+${n(p[1])}\Delta R,\qquad\widehat c=${n(p[10])}\ln\left(1+\frac{R}{${n(p[11])}}\right)`],template.risk.calibration+(localLoad?' 先按历史状态放大当前局部执行需求，再累计风险；疲劳响应系数'+(t.enduranceWeightBounds?.[0]===1&&t.enduranceWeightBounds?.[1]===1?'固定为1，容量状态直接定义物理需求的相对增幅。':'由官方总分换算拟合。')+'':'')+(mean?' 风险除以真实任务暴露总量；没有疲劳时原样重复不改变无疲劳基准估计。':eta?' 风险除以原始任务量的'+n(eta)+'次幂，控制任务量带来的增长；持续控制的代价系数不改变分母。':'')),
  card('axis-equivalents','单项等效定数',[localLoad?tex`R_k=${average}\sum_{h,t}e_{h,t}(v_{k,h,t})^{${n(p[9])}},\quad R_E=R-R_0`:tex`R_k=${average}\sum_{h,t}e_{h,t}(v_{k,h,t})^{${n(p[9])}},\quad R_E=${n(p[1])}\Delta R`,tex`R_B=${average}\sum_{h,t}e_{h,t}B_{h,t}^{${n(p[9])}},\quad c_k=${n(p[10])}\ln(1+R_k/${n(p[11])}),\quad c_B=${n(p[10])}\ln(1+R_B/${n(p[11])})`],template.risk.equivalents),
  card('sensitivity','局部敏感度',[tex`a_k=\ln(1+I_k)/\ln(1+r_k),\quad m_k=\partial\widehat c/\partial a_k,\quad p_k=m_k/\sum_jm_j`],template.risk.sensitivity+(spline?' 分段节点采用右导数。':hinge?' 参考点处采用右导数。':''))
 ];
 if(t.taskExposureMode==='typed'){
  relation.splice(1,0,card('task-exposure','按实际任务分别累计',[tex`(e_{\rm press},e_{\rm arc},e_{\rm hold},e_{\rm aim})=(N_{\rm press},${n(p[12])}T_{\rm arc},${n(p[12])}[T_{\rm ctrl}-T_{\rm arc}]_+,N_{\rm aim})`,tex`v_{k,h,t,s}=v_{k,h,t}1_{k\in\mathcal S_s}`],'按压携带爆发、节奏、协调、多指、读谱；Arc控制携带Arc、协调、多指、读谱；其它持续控制携带协调、多指；实际落点转移携带定位。按压使用动作率与占用底座，持续控制只使用占用底座，定位转移不另加密度底座。各任务分别组合局部代价，疲劳状态沿原始时间轴只积分一次。Arc控制秒按同手时间并集计数。'));
 }
 if(t.taskExposureMode==='arc-control')relation.splice(1,0,card('task-exposure','Arc只随持续控制计价',[tex`e_{\rm press}=N_{\rm press},\quad e_{\rm control}=${n(p[12])}T_{\rm control}`,tex`v_{{\rm arc},{\rm press}}=0,\quad v_{{\rm arc},{\rm control}}=v_{\rm arc}`],'总任务量、密度、其它机制和疲劳状态保持原值。Arc代价只作用于持续控制任务，离散按压不再重复计入Arc代价；按压和持续控制的原始任务量之和保持不变，疲劳只计算一次。'));
 if(['typed','arc-control'].includes(t.taskExposureMode))for(const c of relation.filter(c=>['final-map','axis-equivalents'].includes(c.id)))c.equations=c.equations.map(e=>e.replaceAll('\\sum_{h,t}','\\sum_{h,t,s}').replaceAll('e_{h,t}','e_{h,t,s}').replaceAll('L^0_{h,t}','L^0_{h,t,s}').replaceAll('L^+_{h,t}','L^+_{h,t,s}').replaceAll('v_{k,h,t}','v_{k,h,t,s}').replaceAll('B_{h,t}','B_{h,t,s}'));
 const aspects=[
  card('burst','爆发',weightedBurst?[tex`x_B=\overline{\max_{J\ni i}\min(1,(|J|-1)/3)[r_J-${n(f.burstThreshold)}]_+^{${n(f.burstExponent)}}}`,tex`r_J=1000(|J|-1)/\max(150,t_{\rm last}-t_{\rm first})`]:[f.burstRateMode==='supported-press'?tex`x_B=\overline{[r_i^{\rm run}-${n(f.burstThreshold)}]_+^{${n(f.burstExponent)}}}`:tex`x_B=1_{N^{\rm press}>0}[r-${n(f.burstThreshold)}]_+^{${n(f.burstExponent)}}`],(weightedBurst?'两次、三次同手动作分别提供1/3、2/3的支持，四次起完整计入。每个动作选取同一真实连段的速度与支持，不拼接两个连段。连段不超过一秒、相邻间隔不超过500ms，速率跨度下限150ms；休息不稀释连段。':f.burstRateMode==='supported-press'?'每次按压使用至少四次同手真实动作支持的最高连段速率；连段不超过一秒、相邻间隔不超过500ms，速率跨度下限150ms。短连段不被前后的休息稀释。':'两秒窗口的单手真实接触动作率，只在当前有按压时计入。')+'低于起算率为零，定位距离不进入本项。'),
  card('endurance','历史疲劳增量',[tex`P=${workGate}\left(r+${n(f.workMovementWeight??1)}D/0.25+${n(f.workArcWeight??f.workMovementWeight??1)}V_{\rm arc}/0.25+${n(f.workConstraintWeight??1)}(C_{\rm cross}+n^{\rm held}+[n^{\rm held}-1]_+)\right)`,fatigueState,fatigueHistory],(f.workWindowMode==='task-continuous'?'两手仍有任务时保留各手两秒窗的做功估计，完整休息时输入立即归零；左右交替不制造虚假的逐帧恢复。':f.workWindowMode==='continuous-estimate'?'做功率按两秒窗连续估计；空采样帧不把仍在持续的击打节奏截成恢复，完整休息后输入自然归零。':'')+'按每手的按压、离散转移、连续弧线运动、跨手和手指占用累积与恢复；相对做功权重由已有耐力比较校准，没有逐谱峰值归一化。'+(capacity?'先扣除最初三秒的容量余量，独立三秒爆发为零；真实休息只降低状态。':'最近三秒不作为历史积累。')+'节奏结构与读谱不被放大。'+(f.enduranceReadout==='physical'?'做功决定历史状态，当前物理执行难度决定疲劳抬高了多少难度；七项公式与人工参考单位先冻结，再校准耐力。':f.enduranceReadout==='state'?'雷达显示历史积累状态，当前任务强度保留在其他轴；总分中的耐力贡献等于当前估计减无疲劳基准估计。':'雷达显示历史疲劳强度和负担，等效定数使用额外执行风险。')+(f.fatigueDynamics==='asymmetric'?'累积时间固定，学习恢复时间；负荷下降时恢复不慢于累积。':'')),
  card('aim','定位',[(f.aimWidthMode!=='shared'&&f.aimWidthMode)?tex`W_i=\begin{cases}0.2s_i&\mathrm{ground}\\0.5s_i&\mathrm{sky/arc}\end{cases},\quad${precisionFormula},\quad b_i=\pi_i\log_2(1+d_i/W_i)`:tex`W_i=0.5s_i,\quad${precisionFormula},\quad b_i=\pi_i\log_2(1+d_i/W_i)`,...(f.aimWidthMode==='precision-width'?[tex`b_i\leftarrow b_i\left(1+${n(f.aimPrecisionWeight??0)}[\log_2(0.5/W_i)]_+\right)`]:[]),...aimMargin,aimIntensity],'s为目标时刻的相机缩放。'+(f.aimPrecisionMode==='target-type'?'缩放已进入投影距离和目标宽度，精度只按目标类型取值，不再乘逆缩放倍率。':'')+(f.aimWidthMode==='centred-target'?'距离采用参考落点间距，目标容差由宽度表示；相同位置重复按压的距离为零。':'每次合法转移扣除来源与目标的实际投影容差；先优化同一次落点，再计算距离、精度和可用时间。')+((f.aimWidthMode!=='shared'&&f.aimWidthMode)?'地键宽度取现有横向容差的两倍，区分地键精确落点与较宽的弧线接入。':'')+(f.aimWidthMode==='precision-width'?'窄目标的额外精度权重由定位比较学习；无位移时仍为零。':'')+(f.aimResponse==='deadline'?'可用时间先抵消一部分空间信息量，剩余部分才构成定位需求；充足时间下自然为零。':'')+'强度只以实际转移为机会权重，多指段的正常转移也计入。'),
  card('arc','弧线控制',[f.arcControlMode==='geometric-turns'?tex`x_{\rm arc}=\overline{v(1+0.5P)}_{T_{\rm control}}+${n(f.arcTurnWeight)}\frac{\sum_{i\in\mathrm{last}\ 2s}(\theta_i/\pi)\sqrt{v_i^-v_i^+}}{2}1_{T_{\rm control}>0}`:f.arcTimeMode==='active-control'?(f.arcControlMode==='normal-acceleration'?tex`x_{\rm arc}=\frac{\int(\|v\|+${n(f.arcTurnWeight)}\|v\||\dot\theta|)\,dt}{T_{\rm control}}`:tex`x_{\rm arc}=\frac{\int(\|v\|+${n(f.arcTurnWeight)}|\dot\theta|)\,dt}{T_{\rm control}}`):(f.arcControlMode==='normal-acceleration'?tex`x_{\rm arc}=\overline{\|v\|}+${n(f.arcTurnWeight)}\overline{\|v\||\dot\theta|}`:tex`x_{\rm arc}=\overline{\|v\|}+${n(f.arcTurnWeight)}\overline{|\dot\theta|}`)],'在已验证合法的实际路径上积分速度和转向。'+(f.arcControlMode==='geometric-turns'?'先以现有0.015空间容差简化路径，再计速度加权的几何拐点；2秒窗内按真实拐点累计，当前没有接蛇时为零。P为六组空间及时间扰动损失判定请求的比例，按既有0.5倍率修正移动精度需求；不改变合法路径或接触分类。':'')+(f.arcTimeMode==='active-control'?'分母只取实际接蛇时长；同手重叠区间取并集，窗口中的空白不稀释短蛇强度。':'')+(f.arcControlMode==='normal-acceleration'?'转向项使用法向加速度；微小移动的角度跳变不会独立制造大负荷。':'')+'短蛇可合法简化时使用简化路径。没有最长段、判定量或重复支持乘数。'),
  card('rhythm','节奏结构',[f.rhythmWindowMode==='phrase-32'?tex`V=H(g_t\mid c_t)`:tex`V=\frac1N\sum_i H(g_i\mid c_i)`,tex`x_R=\overline{m}+${n(f.rhythmVariationWeight)}V`],'只使用真实离散起音与被接受的音乐拍长。'+(f.rhythmWindowMode==='phrase-32'?'取最近32个间隔；间隔达到此前32个间隔中位数的四倍时，清空旧乐句。当前间隔采用最长八阶、至少两次出现的上下文；支持不足时用整体分布。':(f.rhythmWindowMode==='notes-32'?'取最近32个离散间隔；间隔达到两拍时断句。速度变化不会仅因进入窗口的音符数改变而改写复杂度。':'使用四秒的局部窗口。')+'c优先采用至少三次支持的前两次间隔，支持不足时退回前一次间隔或整体分布。')+'规则可预测重复没有额外不确定性；非二分基线m的系数固定为1，始终保留。'),
  card('coordination','协调',[...(f.coordJointWeight?[tex`J=4q(1-q),\quad q=N_{\rm simultaneous}/N_{\rm distinct\ onsets}`]:[]),tex`I_{\rm motion}=\min(1,v_L/0.5)\min(1,v_R/0.5)\frac{|\omega_L-\omega_R|}{\omega_L+\omega_R+1}`,...(f.coordinationMode==='hand-patterns'?[tex`T=\frac{2\min(\mu_L,\mu_R)}{\mu_L+\mu_R}\left|\log_2\frac{\mu_L}{\mu_R}\right|`]:[]),f.coordinationMode==='hand-patterns'?tex`x_C=C_{\rm cross}+C_{\rm role}+I_{L,R}+T+${n(f.coordMotionWeight??0)}I_{\rm motion}${jointTerm}`:tex`x_C=C_{\rm cross}+C_{\rm role}+I_{L,R}+${n(f.coordMotionWeight??0)}I_{\rm motion}`],'计入实际交叉、角色变化、两手间隔变化和同时移动时的独立转向。'+(f.coordinationMode==='hand-patterns'?'μ为两秒内每手离散按压的平均间隔；每手至少两个有效间隔才计入不同节奏型的并行任务。':'')+(f.coordJointWeight?'J计两秒内双手同时起音与单手起音的交错；全部同步或全部单手起音时为零，权重由协调比较校准。':'')+'规则快速左右交替的独立性为零；简单弧线加按键不自动加协调。'),
  card('multi','额外触点控制',[...multiMotion,tex`x_M=${multiTerms}`],'沿用接触覆盖分类。同手独立性包含相对运动和保持锚点时独立启用另一指。'+(f.multiWeights[2]>0?'姿势包含同手跨度及真实角色交换。':'')+(f.multiControlMode==='paired-independent-rate'?'相对运动与速度只取自同一只手、同一对手指；按每手额外触点份额合并，另一手快速共同移动不增加本手独立控制。锚定启用仍按实际频率累计。':f.multiControlMode==='independent-rate'?'独立运动按实际运动强度加权，独立激活在两秒窗口计每秒次数，且只作用于当前确需额外接触的段落；相同方向的共同移动没有独立控制附加项。':'')+(splitMulti?'连续独立运动与锚定下的重复启用分别由单项比较校准，不再共享一个强度系数。':'')+'正常速度、定位和弧线运动进入各自机制；持续暴露统一积分。'),
  card('reading','识别与到达预测',[...recognitionEquations,f.readingThresholdMode==='event'&&f.readingThreshold?tex`x_V=\overline{[D\,1_{\rm discrete}+${n(f.readingArcWeight??1)}D\,1_{\rm arc}-${n(f.readingThreshold)}]_+}+${n(f.readingSVWeight)}\overline{E_{\rm arrival}}`:f.readingThreshold?tex`x_V=[\overline{D\,1_{\rm discrete}}+${n(f.readingArcWeight??1)}\overline{D\,1_{\rm arc}}-${n(f.readingThreshold)}]_++${n(f.readingSVWeight)}\overline{E_{\rm arrival}}`:tex`x_V=\overline{D\,1_{\rm discrete}}+${n(f.readingArcWeight??1)}\overline{D\,1_{\rm arc}}+${n(f.readingSVWeight)}\overline{E_{\rm arrival}}`,...(f.readingSpatialWeight?[tex`C_{\rm sp}=\frac14\sum_{d=1}^{4}H(s_{i+1}^{(d)}\mid s_i^{(d)}),\quad i\in\mathrm{last\ 32\ visual\ onsets}`,tex`x_V\leftarrow x_V+${n(f.readingSpatialWeight)}C_{\rm sp}1_{N^{\rm visual}_{2s}>0}`]:[])],'固定参考显示条件，分别处理离散目标与大面积弧线的识别提前量，再加滚动到达预测误差。'+(f.readingLeadMode==='recognition-budget'?'T_tail为命中前最后一段未被完全遮挡的时间；T_clear为累计可见时间扣除遮挡比例后的预算。较早清楚可见的时间按学习的保留权重计入，不因后来短暂遮挡全部作废。':f.readingLeadMode==='occlusion-union'?'O为可见时间内的遮挡比例，与迟识别损失取并集，避免重复相加。':'')+(f.readingSpatialWeight?'空间项分别使用横向中心、上下层、横向跨度和目标类型的预测熵；不输入动作率或时间间隔。':'')+'低流速本身不加固定分。')
 ];
 const report={};
 if(f.aimResponse==='capacity-ratio')aspects.find(c=>c.id==='aim').note+='容量与可用时间通过平滑比例降低空间需求，不设置整段归零的硬门槛；零位移仍为零，固定距离下时间越充足需求越低。';
 relation.find(c=>c.id==='component-curves').note+=compoundNote;
 const selectedPlanRefit=bundle.training?.method==='selected-plan-train-p90'?template.risk.selectedPlanRefit:null;
 if(selectedPlanRefit){
  relation.find(c=>c.id==='normalization').note=selectedPlanRefit.units;
  relation.push(card('selected-plan-accounting','最新手序的定数换算与贡献对账',
   [tex`\Delta_k=F(1{:}k)-F(1{:}k-1),\qquad \widehat c=F(0)+\sum_{k=1}^{8}\Delta_k`],
   selectedPlanRefit.accounting));
 }
 const bandTraining=t.trainingBandBiasTolerance==null?'':` 总分训练另约束8–9、9–10、10–11、11+四档的训练均值偏差不超过${n(t.trainingBandBiasTolerance)}；每折只使用训练歌曲，7.x仍用区间损失，推理仍为同一条连续公式。`;
 const fixedShapes=Object.entries(t.mechanismExponentBoundsByAxis??{}).filter(([,b])=>b[0]===b[1]).map(([axis,b])=>`${axis}=${n(b[0])}`).join('，');
 if(finiteAxes.length)relation.find(c=>c.id==='component-curves').note+=' 指定轴的响应在零点斜率有限，零需求仍为零，参考强度1仍对应权重w；保留高强度压缩，不把微小负荷抬成近似有无。不增加拟合参数。';
 if(fixedShapes)relation.find(c=>c.id==='component-curves').note+=` 固定响应指数：${fixedShapes}；这些参数不参与拟合。`;
 const validationTraining=bundle.validation?.method?.includes('nested-three-fold')?' 外层五折按歌曲留出，每个训练集内部再以三折选择正则。':bundle.validation?.method?.includes('fixed-ridge')?' 本轮总分对照使用冻结的每折正则计划。':'';
 for(const c of [...relation,...aspects]){
  const protocols=bundle.training?.formulaLearningProtocol;
  const protocol=protocols?.[c.id]??(protocols?.pairLoss?protocols:null);
  const headTraining=protocol?.pairLoss==='bounded-hinge'?` 本项使用有界间隔损失，排序间隔${n(protocol.rankingMargin)}、缩放${n(protocol.rankingTemperature)}；满足间隔后方向损失为0，单题方向损失上限1。`:protocol?.pairLoss==='bounded-ordinal'?' 本项沿用有界顺序损失训练。':'';
  report[c.id]={why:c.note,parameters:template.risk.parameters,
   training:(selectedPlanRefit?.training??template.risk.training)+headTraining+validationTraining+bandTraining};
 }
 return {version:FORMULA_VERSION,modelVersion:bundle.modelVersion,extraction:bundle.extraction,relation,aspects,reference:m.reference,report};
}

function localFormulas(bundle,template){
 const m=bundle.predictor.localModel,p=bundle.predictor.lowModel.parameters;
 const referenceState=bundle.research?.anchorsConfirmed?'高需求参考来源已获人工确认。七项基础需求单位在拟合前冻结，耐力单位按候选τ在同一确认锚点上重算；不是生理常数。':'参考单位待人工确认；不是生理常数。';
 const environment=structuredClone(template.environment);environment.equations.push(tex`g_{\rm light}=${n(bundle.readingEnvironment.lightFactor)},\quad g_{\rm dark}=g_{\rm unknown}=1`);
 const relation=[template.local.extraction,
 {id:'normalization',title:'冻结需求尺度',equations:[tex`z_{k,t}=\ln(1+x_{k,t})/\ln(1+r_k)`,tex`a_k=\ln(1+x_k)/\ln(1+r_k),\quad S=\max\left(100\sqrt{\frac18\sum_k a_k^2},85\max_{k\in\mathcal P\cup\{E\}}a_k\right)`],note:template.local.anchorPolicy+' 不按曲库低分位数强造零点。AFF需求指数仍独立于最终估计。'},
 {id:'component-curves',title:'先组合局部困难',equations:[tex`B_t=\left(\sum_{k\ne E}(w_k z_{k,t})^{${m.exponent}}\right)^{1/${m.exponent}}`,tex`z_{k,t}^{+}=z_{k,t}(1+\gamma\overline E_t)\quad(k\in\mathcal P)`,tex`\overline E_t=\frac{\sum_h P_h(t)E_h(t)}{\sum_h P_h(t)},\quad\gamma=${n(p[2])}`],note:'P 为执行轴集合，不含节奏结构与读谱。各轴不在不同时刻拼接峰值。零做功时加权疲劳为0。'},
 {id:'final-map',title:'无疲劳基准评分与疲劳增量',equations:[tex`A(B)=\tfrac12\max_tB_t+\tfrac12\operatorname{TailMean}_{10\%}(B)`,tex`\Delta_E=A(B^+)-A(B),\quad\widehat c=\max(7,${n(p[0])}+A(B)+\Delta_E)`,tex`\tau=${m.tauSeconds}\,\mathrm{s}`],note:'按有效时长取最难10%，休息不进入分母。七项基准贡献按Euler约定归因，耐力单列开关差，截距与下界修正单列；这不是唯一的因果分摊。'},
 {id:'sensitivity',title:'局部敏感度配比',equations:[tex`m_k=\partial\widehat c/\partial a_k,\quad p_k=m_k/\sum_jm_j`],note:'同比例扰动该轴的局部负荷，其余测量固定；耐力扰动对应局部疲劳比。零边际占比未定义。'},environment];
 const report=structuredClone(template.report);
 for(const c of relation)report[c.id]={why:c.note,parameters:'结构、时间常数和参数均来自当前候选。'+referenceState,training:'仅用内层歌曲验证选结构、时间常数及正则。官方7.x按[7,8]区间处理；社区标签只作诊断。'+template.local.fittingImplementation};
 return {version:FORMULA_VERSION,modelVersion:bundle.modelVersion,extraction:bundle.extraction,relation,aspects:structuredClone(template.local.aspects),reference:m.reference,report};
}

// Offline execution formulas are separate from the preserved deployed converter.
export function jointExecutionFormulas(template,execution,judgment,techniques){
 const definition=template.jointExecution;
 // Dye acquisition/cooldown is independently replayed on the shared clock;
 // exact event boundaries plus at most1ms samples while geometry is active.
 // Empty-geometry intervals may jump to the next exact event. No input,
 // presence, path knot, tick deadline or group ending is skipped.
 // Search retains colored unit tails and admits same-color gap bridges; legal
 // early release is evaluated by replay rather than a nominal-tail hard rule.
 // Partial search charges the same physical W and preserves distinct ownership
 // routes before phase duplicates; it does not claim a global optimum.
 // Within the declared tail tie and W budget, role selection can prefer
 // fewer crossed fresh packets. This is a public posture tie rule, not a
 // learned scalar cost or permission to change a busy component internally.
 // Finger admission is source-bound: two-index first, then scoped necessity
 // certificates. Failed search or high pressure cannot authorize extra fingers.
 // Bounded replay-directed track repairs preserve all old source hits and add
 // no structural, margin, peak or ambiguity regression before remeasuring W.
 // A source-free gap may split a carried old-color episode into an intact
 // prefix and a fresh entry; nine endpoint-phase replays preserve all hits.
 // Source-only lock spans and actual endpoint owners certify forced fresh
 // downs only inside the registered two-index contiguous-color family.
 // Necessity also covers the entire allowed Pure interval. Local post-gray
 // locks authorize only the corresponding down, never the whole Arc group.
 // Mid-episode route exchanges preserve both contact prefixes and actual
 // opening downs; independent replay still rejects new misses or instability.
 // Stable sharing refers to concurrent obligations. Sequential adjacent Arc
 // units remain ordinary following; a low-margin early release is a risk.
 // Finalist order includes source issues and acquisition-order ambiguities.
 // Unproved extra-finger diagnostics are retained separately from the default
 // unresolved fallback and cannot replace its finger-scope evidence.
 // Complete finalized history participates in capacity; extra quotas are
 // source-certified. Optional prefix replay ranks proposals, never proves
 // necessity, and is disabled by default after its registered pilot failed.
 if(definition?.method!=='joint-source-replay/2'||execution.semantics!=='execution/2'||judgment.semantics!=='judgment/2')throw Error('Review the joint execution definition first');
 const c=execution.cost,m=techniques.margin;
 const fastCard=fastRepeatProfileCard(execution.solverProfile,template.potentialPresentation.solver);
 return {version:'joint-execution-formulas/2',semantics:definition.semantics,cards:[
  {id:'source-replay',title:'同一源判定与接触计划',equations:[tex`\operatorname{coverage}(P)=1,\quad N_{\rm physical}(t)\le ${execution.profile.maximumSimultaneousContacts}`],note:definition.note},
  {id:'multi-finger-admission',title:'多指准入：必要性与两类人体工学',equations:[tex`K(t)=N_{cont}(t)+N_{disc}(t)`,tex`F_{extra}=\min(3,K(t)-2)`,tex`C_{ergonomic}\le ${n(execution.fingerPolicySchemeA['ergonomic-chord-alternation'].maximumCostRatio)}C_{two-index}`,tex`\Delta t_{overlap}\ge ${n(execution.fingerPolicySchemeA['ergonomic-sustained-overlap'].minimumOverlapMs)}\,\mathrm{ms}`],note:definition.fingerAdmission.proof+' '+definition.fingerAdmission.schemeA+' E3: C_roll ≤ '+n(execution.fingerPolicySchemeA['ergonomic-fast-roll'].maximumCostRatio)+' C_two-index；最大连续间隔 '+n(execution.fingerPolicySchemeA['ergonomic-fast-roll'].maximumGapMs)+'ms。'},
  {id:'physical-work',title:'可分解的执行代价',equations:[tex`W(P)=N_{\rm contact}+\sum_i\left[${fastCard?tex`\widetilde r_i`:'r_i'}+${n(c.movingRepeatWeight??0)}\max(0,r_i-1)\max(0,d_i-${n(c.movingRepeatDeadzone??0)})+\frac{d_i}{\sqrt{\max(${n(c.minimumTransferSeconds)},g_i)+${n(c.movementTimeOffsetSeconds)}}}+${n(c.extraPressCost)}I_i^{\rm extra}+\ell_i+\rho_{h_i}(x_i)\right]`,tex`r_i=\left(\frac{${n(c.repeatReferenceSeconds)}}{\max(${n(c.minimumTransferSeconds)},\Delta t_i)}\right)^2,\quad\rho_h(x)=${n(c.entryReachWeight)}\max(0,s_h(x-${n(c.handMidlineX)}))^2,\quad s_L=1,\ s_R=-1`],note:definition.cost+' '+(definition.placement||'')},
  ...(fastCard?[fastCard]:[]),
  {id:'joint-selection',title:'固定代价与压力带内比较运动',equations:[tex`W(P)\le ${n(c.burdenBudget)}\min_QW(Q),\quad T(P)\le T_{min}+${n(c.nearTieFraction)}\max(1,T_{min})`,tex`M(P)=\sum_j d_j^2/\Delta t_j,\quad v_{peak}(P)=\max_j d_j/\Delta t_j`,tex`P^*=\operatorname{lexmin}_{P\in\mathcal B_{\rm valid}}(\mathrm{fingerPreference},v_{peak},M,W)`],note:definition.selection+' '+(definition.trajectoryRefinement||'')+' '+(definition.roleOptimization||'')},
  {id:'stable-technique',title:'简化余量',equations:[tex`\delta t=\pm ${n(m.phaseMs)}\,\mathrm{ms},\quad \delta x=\pm ${n(m.spatialRadiusFraction)}r_x,\quad \delta y=\pm ${n(m.spatialRadiusFraction)}r_y`],note:definition.margin+' 解除染色的距离参数和坐标比例由 judgment 规则登记；30fps视频只支持结构性对照，不替代精确命中回放。'}
 ]};
}


export function temporalCooccurrenceFormulas(template){
 const d=template.independentTemporalCooccurrence;
 return {id:'aff-frame-cooccurrence',title:'AFF 帧级共同负荷（研究对照）',equations:[tex`u_{kt}=\ln(1+x_{kt})/\ln(1+r_k)`,tex`C=\operatorname{Tail}\left(\frac{1}{\binom{|D|}{2}}\sum_{i<j}\sqrt{u_{it}u_{jt}}\right)`],note:d.definition+' '+d.status};
}

// Explicit offline candidate; never called by the active formula route.
export function decouplingResearchFormulas(template,candidate){
 const spec=template.decouplingResearch;
 if(!spec||candidate?.decouplingSpecification?.method!==spec.method)throw Error('Select an explicit decoupling research candidate');
 return {scope:spec.scope,cards:structuredClone(spec.cards),
  specification:structuredClone(candidate.decouplingSpecification),
  features:[...candidate.features],mapping:structuredClone(candidate.groupMapping),
  scale:[...candidate.scale],knots:[...candidate.knots],parameters:[...candidate.parameters],
  regularizer:structuredClone(candidate.regularizer),publicationEligible:false};
}

// P5 is available only through an explicitly supplied offline fold model.
export function prunedCandidateResearchFormulas(template,candidate){
 const spec=template.prunedCandidateResearch;
 if(!spec||candidate?.prunedSpecification?.method!==spec.method)throw Error('Select an explicit pruned research candidate');
 return {scope:spec.scope,cards:structuredClone(spec.cards),specification:structuredClone(candidate.prunedSpecification),
 features:[...candidate.features],mapping:structuredClone(candidate.groupMapping),
 scale:[...candidate.scale],knots:[...candidate.knots],parameters:[...candidate.parameters],
 regularizer:structuredClone(candidate.regularizer),publicationEligible:false};
}

// P6 is an explicit offline adapter; production formula routes do not call it.
export function systematicResearchFormulas(template,candidate){
 const spec=template.systematicResearch;
 if(!spec||candidate?.p6Specification?.method!==spec.method)throw Error('Select an explicit P6 offline fold model');
 return {scope:spec.scope,cards:structuredClone(spec.cards),specification:structuredClone(candidate.p6Specification),
 features:[...candidate.features],mapping:structuredClone(candidate.groupMapping),scale:[...candidate.scale],
 knots:[...candidate.knots],parameters:[...candidate.parameters],regularizer:structuredClone(candidate.regularizer),publicationEligible:false};
}
