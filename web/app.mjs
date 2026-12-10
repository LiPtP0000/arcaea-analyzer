import {request,hydrate,demoAFF} from './ui-api.mjs';
import {FEATURE_NAMES} from './ui-constants.mjs';
const equivalentBPM=(nps,singleHand=false)=>nps*(singleHand?30:15);
const arcShortUnits=c=>(c.windowCounts.fullUnit??0)+.05*((c.windowCounts.strictHeads??0)+(c.windowCounts.approximateLong??0));
import {renderModelExplanation} from './model-explanation-view.mjs';
import {FEATURE_LABELS} from './feature-labels.mjs';
import {renderCalculation} from './calculation-view.mjs';
import {renderValidationTrend} from './validation-trend.mjs';

const $=id=>document.getElementById(id);
const f=(v,n=2)=>Number.isFinite(v)?v.toFixed(n):'—';
const precise=v=>!Number.isFinite(v)?'—':v===0?'0':Math.abs(v)<.001?v.toExponential(2):f(v,Math.abs(v)<.1?4:2);
const riskNumber=v=>Number.isFinite(v)&&Math.abs(v)>=1e6?v.toExponential(3):f(v,1);
const seconds=ms=>`${f(ms/1000,1)} s`;
const clock=ms=>{const s=Math.max(0,ms/1000);return `${Math.floor(s/60).toString().padStart(2,'0')}:${(s%60).toFixed(1).padStart(4,'0')}`;};
let currentText="",analysisGeneration=0,loadGeneration=0,refreshGeneration=0,sceneGeneration=0,analysisController;
const summaries=new Map();
async function nativeSummary(value,a,b){const key=value.nativeAnalysisId+":"+a+":"+b;if(!summaries.has(key))summaries.set(key,request("/api/v1/summaries",{analysisId:value.nativeAnalysisId,start:a,end:b,options:settings()}).then(r=>r.summary));return summaries.get(key);}
let chart,result,metadata={},charts=[],filter='',query='',selection=null,viewport=null,cursor=null,drag=null,loadId=0,referenceModel=null,extracted=null,scored=null,showAllRegions=false;
const canvas=$('timeline'),ctx=canvas.getContext('2d');let bounds,drawQueued=false;
const palette={ground:'#c3a6fa',sky:'#7acacc',arc:'#9f8dc7',hold:'#6fafa9',fatigue:'#d1b985',rest:'#83798a'};

function error(message) {$('error').hidden=!message;$('error').textContent=message;}
function settings() {return {restGap:Number($('rest-gap').value),windowMs:Number($('window').value),tau:Number($('tau').value)*1000,arcWeight:Number($('arc-weight').value),durationMs:Number($('duration').value)*1000};}
const rateText=(rate,count)=>rate.valid?f(rate.nps):count===0?'0.00':'—';
const rateEvidence=r=>r.evidence==='absent'?'无动作':!r.valid?'采样不足':`${r.evidence==='sparse'?'稀疏估计':r.method==='extended-event-intervals'?`${r.windowMs/1000}s 扩展观察`:'1s 观察'}，实测 ${f(r.spanMs/1000)}s / ${r.groups} 个时刻`;
function visualContext(){const kind=$('reading-background').value;return {...(metadata.visualContext||{}),...(kind==='auto'?{}:{readingClass:kind,source:'explicit'}),lightFactor:Number($('reading-factor').value)};}
async function recalculate() {
  if(!currentText)return false;
  const generation=++analysisGeneration;analysisController?.abort();analysisController=new AbortController();
  try {
    const payload=hydrate(await request('/api/v1/analyses',{aff:currentText,visualContext:visualContext(),options:settings(),modelVersion:referenceModel?.modelVersion},analysisController.signal));
    if(generation!==analysisGeneration)return false;
    ({chart,result,extracted,scored}=payload);summaries.clear();
    if(selection){selection=[Math.max(result.start,selection[0]),Math.min(result.end,selection[1])];if(selection[1]<=selection[0])selection=null;}
    if(viewport){viewport=[Math.max(result.start,viewport[0]),Math.min(result.end,viewport[1])];if(viewport[1]<=viewport[0])viewport=null;}
    $('rest-gap-value').textContent=`${f(result.restGap/1000,2)} 秒`;
    error('');await refresh();return true;
  }catch(e){if(e.name!=='AbortError'&&generation===analysisGeneration)error(e.message);return false;}
}
async function load(text,meta={}) {
  const generation=++loadGeneration;
  try {
    currentText=text;metadata=meta;$('reading-background').value='auto';$('reading-factor').value=referenceModel?.readingEnvironment?.lightFactor??1.10;selection=null;viewport=null;cursor=null;viewTime=null;
    $('duration').value=meta.durationMs?meta.durationMs/1000:'';
    if(!await recalculate()||generation!==loadGeneration)return false;
    showAllRegions=false;
    $('duration').value=meta.durationMs?meta.durationMs/1000:'';
    $('duration').min=f(chart.end/1000,3);
    $('duration').placeholder=f(chart.end/1000,1);
    $('chart-title').textContent=meta.title||'导入的谱面';
    $('difficulty').textContent=meta.difficulty?`${meta.difficulty} ${meta.level||''}`:'DEMO';
    $('difficulty').className=`badge ${meta.difficulty||'FTR'}`;
    $('chart-description').textContent=meta.artist||`${chart.clicks.length} 次点击 · 本地结构分析`;
    $('source-label').textContent=meta.key?'HARUMIENA / V7.0.255':meta.imported?'LOCAL AFF':'SYNTHETIC DEMONSTRATION';
    document.querySelectorAll('[data-demo]').forEach(b=>b.classList.toggle('selected',b.dataset.demo===meta.demo));
    $('parse-status').textContent=`${chart.parsed.events.length.toLocaleString()} 条事件 · ${chart.parsed.warnings.length} 项提示`;
    $('warnings').replaceChildren();
    const messages=chart.parsed.warnings.map(w=>`${w.message}（${w.count}）`);
    if(chart.skipped)messages.push(`排除 ${chart.skipped} 条 noinput 事件。`);
    if(chart.designant)messages.push(chart.designantMode==='anomaly'?'异象模式：Designant 天键需要击打。':chart.designantMode==='normal'?'普通模式：Designant 天键不参与排指及负荷计算。':'沿用谱面对 Designant 类型的原始输入规则。');
    if(chart.greenArcMode==='normal')messages.push('普通模式：绿蛇无需判定，不计入手序及负荷。');
    if(chart.greenArcMode==='anomaly')messages.push('异象模式：假设绿蛇需要判定。');
    for(const msg of messages){const li=document.createElement('li');li.textContent=msg;$('warnings').append(li);}
    const params=new URLSearchParams(location.search),a=Number(params.get('start')),b=Number(params.get('end'));
    if(meta.key&&(params.get('chart')===meta.key||params.get('chart')===meta.id)&&params.has('start')&&params.has('end')&&Number.isFinite(a)&&Number.isFinite(b)&&b>a&&result){
      const start=Math.max(result.start,a),end=Math.min(result.end,b);if(end>start){selection=[start,end];refresh();}
    }
    renderLibrary();
    return true;
  }catch(e){error(`未能读取谱面：${e.message}`);return false;}
}
async function refresh() {
  if(!result)return;const generation=++refreshGeneration,current=result;
  const [a,b]=selection||[result.start,result.end];
  let s;try{s=selection?await nativeSummary(current,a,b):result.summary;}catch(e){if(generation===refreshGeneration&&current===result)error(e.message);return;}
  if(generation!==refreshGeneration||current!==result)return;
  $('scope').textContent=selection?`所选片段 · ${clock(a)} — ${clock(b)}`:'全谱概览';
  $('clear-selection').hidden=!selection;$('zoom-selection').disabled=!selection;$('reset-zoom').hidden=!viewport;
  $('duration-label').textContent=`${seconds(s.duration)} / ${seconds(result.duration)} · ${s.count.toLocaleString()} 次点击`;
  const e=s.execution;
  $('mean').textContent=f(s.mean);$('active-mean').textContent=f(s.activeMean);$('peak').textContent=rateText(e.mainRate,e.mainCount);
  $('peak-label').textContent=`连续速率 · ≤${f(result.windowMs/1000,1).replace('.0','')} 秒`;
  $('peak-bpm').textContent=e.mainRate.valid?`速率等效 ${f(equivalentBPM(e.mainRate.nps),1)} BPM 16 分交互`:'连续采样不足，保留窗口计数供参考';
  $('peak-window').textContent=`窗口峰值 ${e.mainPeak.count} 次 / ${f((e.mainPeak.end-e.mainPeak.start)/1000,2)} s = ${f(e.mainPeak.nps)} 次/s`;
  $('peak-span').textContent=e.mainRate.valid?`${e.mainRate.count} 次点击 · 实际跨度 ${f(e.mainRate.spanMs/1000,3)} s`:'至少 4 个点击时刻，跨度达到观察窗的一半';
  $('peak-span').textContent+=` · 动作峰值 ${rateText(e.actionRate,e.mainCount)} 次/s`;
  $('left-peak').textContent=`${rateText(e.leftRate,e.leftCount)} 次/s`;$('right-peak').textContent=`${rateText(e.rightRate,e.rightCount)} 次/s`;
  $('left-bpm').textContent=e.leftRate.valid?`单手负荷 ≈ ${f(equivalentBPM(e.leftRate.nps,true),1)} BPM 16 分交互`:`窗口密度 ${f(e.leftPeak.nps)} 次/s · 连续采样不足`;
  $('right-bpm').textContent=e.rightRate.valid?`单手负荷 ≈ ${f(equivalentBPM(e.rightRate.nps,true),1)} BPM 16 分交互`:`窗口密度 ${f(e.rightPeak.nps)} 次/s · 连续采样不足`;
  $('single-peak').textContent=`${rateText(e.singleRate,e.forcedCount)} 次/s`;$('single-caption').textContent=`另一手接蛇时，${e.forcedCount} 次点击由空闲手处理`;
  $('main-counts').textContent=`${e.mainCount} / ${e.multiCount}`;
  $('hand-movement').textContent=`${f(s.execution.travelP95)} 单位/s / ${f(s.execution.travel,1)} 单位`;
  $('rest-percent').textContent=f(s.restRatio*100,1);
  $('active-caption').textContent=`点击活跃 ${seconds(s.activeMs)} · 不用休息稀释`;
  $('rest-caption').textContent=`休息 ${seconds(s.restMs)} · Arc / 长按不算休息`;
  $('arc-time').textContent=seconds(s.arcMs);$('arc-only').textContent=seconds(s.arcOnlyMs);$('longest').textContent=seconds(s.longestActive);
  $('note-counts').textContent=`${s.ground} / ${s.sky}`;$('hold-time').textContent=seconds(s.holdMs);$('arc-distance').textContent=`${f(s.motionDistance,1)} 单位`;
  const parts=[['点击活跃',s.activeMs,palette.ground],['无点击 Arc',s.arcOnlyMs,palette.sky],['仅长按',Math.max(0,s.duration-s.restMs-s.activeMs-s.arcOnlyMs),'#928696'],['完全休息',s.restMs,'#494350']];
  $('composition').replaceChildren();$('composition-labels').replaceChildren();
  for(const [name,ms,color] of parts) {
    const bar=document.createElement('span');bar.style.width=`${ms/s.duration*100}%`;bar.style.background=color;bar.title=`${name} ${seconds(ms)}`;$('composition').append(bar);
    const label=document.createElement('span'),dot=document.createElement('i');dot.style.background=color;label.append(dot,document.createTextNode(`${name} ${f(ms/s.duration*100,0)}%`));$('composition-labels').append(label);
  }
  renderRegions();renderHandwork(s);renderReference();renderReading();queueDraw();
}
function locateRow(root,start,end,label,detail){
  const row=document.createElement('div');row.className='strategy-row';
  const button=document.createElement('button');button.className='text-link';button.dataset.start=start;button.dataset.end=end;button.textContent=`${label??`${clock(start)} — ${clock(end)}`} ↗`;button.onclick=()=>{selection=[start,end];refresh();};
  const text=document.createElement('span');text.textContent=detail;row.append(button,text);root.append(row);return button;
}
function renderRegions() {
  const all=result.summary.execution.regions,root=$('special-regions');root.replaceChildren();
  const multi=all.filter(r=>r.type==='multi').length,unknown=all.length-multi;
  $('special-description').textContent=`${multi} 个多指段${unknown?` · ${unknown} 个未解手序区间（不计入多指）`:''}`;
  $('toggle-regions').hidden=all.length<=8;$('toggle-regions').textContent=showAllRegions?'收起':'展开全部';
  if(!all.length){const p=document.createElement('p');p.className='region-empty';p.textContent='没有多指段。';root.append(p);return;}
  const table=document.createElement('table');table.className='region-table';
  table.innerHTML='<thead><tr><th>时间段</th><th>类型</th><th class="region-count">点击</th><th class="region-density">均值 / 连续速率 · 次/s</th></tr></thead>';
  const body=document.createElement('tbody');table.append(body);
  for(const r of (showAllRegions?all:all.slice(0,8))) {
    const row=document.createElement('tr'),time=document.createElement('td'),type=document.createElement('td'),count=document.createElement('td'),density=document.createElement('td');
    const locate=document.createElement('button');locate.textContent=`${clock(r.start)} — ${clock(r.end)}`;locate.onclick=()=>{selection=[r.start,r.end];refresh();};time.append(locate);
    const badge=document.createElement('span');badge.className=`tag ${r.type==='multi'?'confirmed':'technique'}`;badge.textContent=r.type==='multi'?'多指段':'未解手序';type.append(badge);
    count.className='region-count';count.textContent=r.count;density.className='region-density';density.textContent=`${f(r.nps,1)} / ${rateText(r.rate,r.count)}`;
    row.append(time,type,count,density);body.append(row);
  }
  root.append(table);
}
function renderHandwork(scope) {
  const h=scope.handwork,d=extracted.details.handwork;
  $('handwork-summary').textContent=`${selection?'所选片段':'全谱'}：交叉目标 ${h.crossActions} 次（高速 ${h.fastCrossActions} 次）· 定位（最难 10% 平均）${f(h.aimTail)}`;
  if(referenceModel?.predictor.highModel?.scope==='all-loads'){
    const [a,b]=selection??[result.start,result.end],fast=result.handwork.events.filter(e=>e.time>=a&&e.time<=b&&e.crossed&&e.crossBpm>120).length;
    $('handwork-summary').textContent=`${selection?'所选片段':'全谱'}：交叉目标 ${h.crossActions} 次（>120 BPM ${fast} 次）· 定位（最难10%平均）${f(selection?h.aimTail:scored.features.aim)}；完整协调分另含三角、天地和左右手异步${scored.highEvidence.coordination.stability?'及长交互稳定性':''}。`;
  }
  const root=$('handwork-regions');root.replaceChildren();
  if(d.aimPeak.load>0){const p=d.aimPeak;locateRow(root,p.start,p.end,`定位最密集片段 ${clock(p.start)} — ${clock(p.end)}`,`${p.count} 次连续目标转移`).dataset.aimPeak='';}
  const regions=result.handwork.sections;
  if(!regions.length){const p=document.createElement('p');p.className='region-empty';p.textContent='没有连续交叉目标段。';root.append(p);return;}
  let extra=null;
  if(regions.length>8){extra=document.createElement('details');const summary=document.createElement('summary');summary.textContent=`其余 ${regions.length-8} 个区间`;extra.append(summary);}
  regions.forEach((r,i)=>{const modern=referenceModel?.predictor.highModel?.scope==='all-loads',fast=modern?result.handwork.events.filter(e=>e.time>=r.start&&e.time<=r.end&&e.crossed&&e.crossBpm>120).length:r.fastCrossActions;locateRow(i<8?root:extra,r.start,r.end,null,`${r.crossActions} 次交叉目标 · ${modern?'>120 BPM':'高速'} ${fast} 次`);});
  if(extra)root.append(extra);
}
// One short line of evidence per axis; definitions live in the formula table.
function evidence(k){
  const d=extracted.details;
  if(referenceModel?.predictor.highModel?.scope==='all-loads'){
    const e=scored.highEvidence;
    if(referenceModel.demands&&k==='burst')return `短段 ${f(e.burst.peakBPM,0)} BPM · 持续 ${f(e.burst.components.speedSustain)}次/秒`;
    if(referenceModel.mechanics&&k==='burst')return `门槛200 BPM · 位移主项75% · ${e.burst.count}次动作`;
    if(referenceModel.mechanics&&k==='multi')return `额外按压 ${f(e.multi.extraStartPeak.nps)} · 按住+连续工作 ${f(e.multi.anchoredScore)}`;
    if(k==='burst')return `${e.burst.count} 次达标动作 · 短2/3连 ${e.burst.shortActions} 次 · 速度/位移各50%`;
    if(k==='arc')return `移动 ${f(e.arc.movement)} · 有效转向 ${f(e.arc.effectiveTurn)} · 数量修正 ${f(e.arc.volumeMultiplier)}${e.arc.support!==undefined?` · 判定支持度 ${f(e.arc.support*100,0)}%`:''}`;
    if(k==='endurance')return `持续／恢复状态 ${f(e.endurance.score)} · τ ${e.endurance.selectedTauSeconds??referenceModel.endurance?.tauSeconds} s`;
    if(k==='aim'&&e.aim)return `最难10%平均 · P95 ${f(e.aim.p95)} · ${e.aim.count}次转移 · 未解 ${e.aim.unresolved}`;
    if(k==='reading'&&e.reading)return `持续慢速 ${f(e.reading.pressures.slow)} · 临近SV ${f(e.reading.pressures.sv)} · 遮挡 ${f(e.reading.pressures.occlusion)}`;
    if(k==='rhythm'&&e.rhythm)return `节奏型 ${f(e.rhythm.patternScore)} + 非均分节奏 ${f(e.rhythm.metrical)}`;
  }
  if(k==='burst'){const b=d.burst;return b.qualifies?`${b.count} 次达标动作 · 峰值 ${f(b.peak.equivalentBPM,0)} BPM`:`无 >${b.thresholdBPM} BPM 的同手连段`;}
  if(k==='endurance')return `${referenceModel?.predictor?.method==='local-counterfactual'?'前置疲劳反事实增量':'持续／恢复状态'} · τ ${referenceModel?.endurance?.tauSeconds??'—'} s`;
  if(k==='aim')return `最难 10% 平均 · P95 ${f(d.handwork.aimP95)} · ${d.handwork.aimCount} 次转移`;
  if(k==='arc'){const a=d.arcControl;return `强度 ${f(a.score)} · 音弧单元 ${f(arcShortUnits(a),1)}`;}
  if(k==='rhythm')return `H ${f(d.rhythm.intervalEntropy)} · Hₚ ${f(d.rhythm.conditionalEntropy)} · V ${f(d.rhythm.spacingChanges)}`;
  if(k==='coordination'){const c=scored?.highEvidence?.coordination;return c?`交叉>${c.thresholdBPM} BPM · 三角 ${c.counts.triangle} · 天地复杂段 ${c.counts.layerComplexity} · 节奏异步 ${f(c.components.rhythm)} · 运动异步 ${f(c.components.motion)}${c.stability?` · 长交互 ${f(c.stability.score)}`:''}`:`${d.handwork.crossActions} 次交叉目标`;}
  if(k==='reading'){const r=d.reading;return `慢速 ${f(r.pressures.slow)} · 变速 ${f(r.pressures.sv)} · 遮挡 ${f(r.pressures.occlusion)} · 配置 ${r.diversity.distinct}/${r.diversity.units}`;}
  const m=d.multifinger;return m.score?`最多 ${m.maxHeldFingers} 指 · 额外 ${f(m.extraFingerSeconds,1)} 指·秒`:'无多指负荷';
}
const ARC_COLORS=['#4fb3e8','#ec6fa5','#7fd38a','#c9c9c9'];
let viewTime=null;
async function drawPlayerView(now){
  const generation=++sceneGeneration;
  const rd=extracted?.details.reading,cv=$('player-view');if(!rd?.scene||!cv)return;
  let items;try{items=await rd.scene(now);}catch(e){if(generation===sceneGeneration)error(e.message);return;}if(generation!==sceneGeneration)return;
  const g=cv.getContext('2d'),W=cv.width,H=cv.height,X=x=>W/2+x*H/2,Y=y=>H/2-y*H/2;
  viewTime=now;$('view-time').value=now;$('view-time-label').textContent=clock(now);
  g.fillStyle='#0b0b12';g.fillRect(0,0,W,H);
  const covered=[];
  for(const it of items){
    if(it.type==='archead'){g.beginPath();g.arc(X(it.a[0]),Y(it.a[1]),Math.max(2,it.r*H/2*.6),0,2*Math.PI);g.fillStyle=ARC_COLORS[it.color]??'#ccc';g.fill();if(it.covered)covered.push(it);continue;}
    const [ax,ay]=it.a,[bx,by]=it.b;g.lineCap=it.type==='lane'||it.type==='judge'?'butt':'round';
    if(it.type==='lane'||it.type==='judge'){g.lineWidth=it.type==='judge'?2:1;g.strokeStyle=it.type==='judge'?'#c9b0ed':'#3a3448';g.beginPath();g.moveTo(X(ax),Y(ay));g.lineTo(X(bx),Y(by));g.stroke();continue;}
    if(it.type==='arc'||it.type==='trace'||it.type==='hold'){
      g.strokeStyle=it.type==='hold'?'#4f8f8a':it.type==='trace'?'#d8d8e0aa':(ARC_COLORS[it.color]??'#ccc');
      g.lineWidth=Math.max(1,(it.w[0]+it.w[1])*H/4*(it.type==='hold'?1:1.6));g.beginPath();g.moveTo(X(ax),Y(ay));g.lineTo(X(bx),Y(by));g.stroke();continue;}
    g.strokeStyle=it.type==='arctap'?'#e6d8a8':'#efe9ff';g.lineWidth=Math.max(2,(it.w[0]+it.w[1])*H/4*2.2);g.lineCap='butt';
    g.beginPath();g.moveTo(X(ax),Y(ay));g.lineTo(X(bx),Y(by));g.stroke();
    if(it.covered)covered.push(it);
  }
  // Hidden notes: outlined on top so the reader can see what the arc covers.
  g.strokeStyle='#ff9d3c';g.lineWidth=3;g.setLineDash([6,4]);
  for(const it of covered){if(it.type==='archead'){g.beginPath();g.arc(X(it.a[0]),Y(it.a[1]),Math.max(8,it.r*H/2*.8),0,2*Math.PI);g.stroke();continue;}
    const x0=Math.min(X(it.a[0]),X(it.b[0])),x1=Math.max(X(it.a[0]),X(it.b[0])),y=(Y(it.a[1])+Y(it.b[1]))/2,pad=Math.max(6,(x1-x0)*.15);g.strokeRect(x0-pad,y-pad,x1-x0+2*pad,2*pad);}
  g.setLineDash([]);
}
function renderReading(){
  const rd=extracted?.details.reading;if(!rd)return;
  const c=rd.components;
  $('reading-summary').textContent=`基准 BPM ${f(rd.sourceBaseBpm??rd.baseBpm,0)}${scored?.highEvidence?.reading?` · 正常流速 ${f(scored.highEvidence.reading.normalScrollMultiplier*100,0)}%`:''} · ${rd.timingGroups} 个 timing 组 · 慢速音符 ${f(rd.slowNoteFraction*100,0)}% · 变速误判 ${f(c.sv,3)} · 后到先显 ${rd.inversions} 对 · 遮挡 ${f(c.occlusion,3)} · 不重复配置 ${rd.diversity.distinct}/${rd.diversity.units}`;
  const slider=$('view-time');slider.min=Math.floor(result.start);slider.max=Math.ceil(result.end);
  const root=$('reading-jumps');root.replaceChildren();
  const notes=rd.perNote,add=(label,note)=>{if(!note)return;const b=document.createElement('button');b.className='text-link';b.textContent=`${label} ${clock(note.time)} ↗`;b.onclick=()=>drawPlayerView(Math.max(result.start,note.time-(note.occludedFraction>0&&note.clearLeadMs<note.visibleMs?note.clearLeadMs+40:Math.min(600,Math.max(150,note.visibleMs*.6)))));root.append(b);};
  const pick=(score)=>notes.reduce((best,n)=>score(n)>(best?score(best):0)?n:best,null);
  add('遮挡最严重',pick(n=>n.occludedFraction>0?(1-Math.min(1,n.clearLeadMs/500))+n.occludedFraction:0));
  add('最慢段',pick(n=>n.speed<1?1/n.speed:0));
  add('变速最强',pick(n=>n.svError));
  const first=root.querySelector('button');
  if(viewTime===null||viewTime<result.start||viewTime>result.end){if(first)first.click();else drawPlayerView(result.start);}else drawPlayerView(viewTime);
}
function renderReference() {
  if(!extracted)return;
  const root=$('attribute-bars');root.replaceChildren();
  const profile=scored?.profile??{scores:{},referenceMax:{},clipped:[],percentiles:{},grades:Object.fromEntries(FEATURE_NAMES.map(k=>[k,{grade:null,percentile:null}]))};
  const normalized=profile,grades=profile.grades;
  const risk=scored?.riskProfile;
  $('observation-history-controls').hidden=Boolean(risk);$('risk-history-policy').hidden=!risk;
  canvas.setAttribute('aria-label',risk?'点击密度、持续占用和模型耐力增量时间线；拖动选择区间':'点击密度、持续占用和累计观察负荷时间线；拖动选择区间');
  if(risk&&referenceModel?.predictor.riskModel){const formulas=referenceModel.predictor.riskModel.formulas;const recovery=formulas.fatigueDynamics==='asymmetric'?`累积 τ ${f(formulas.fatigueTauSeconds,1)} 秒、恢复 τ ${f(formulas.fatigueRecoverySeconds,1)} 秒`:`恢复 τ ${f(formulas.fatigueTauSeconds,1)} 秒`;$('risk-history-policy').textContent=`耐力曲线使用模型参数：${recovery}，${formulas.fatigueGraceMode==='capacity'?`保留最初 ${formulas.freshWindowSeconds} 秒的容量余量`:`排除最近 ${formulas.freshWindowSeconds} 秒的积累`}。曲线展示原始手序；整谱雷达平均原始与镜像。`;}
  $('reading-background').disabled=Boolean(risk);$('reading-factor').disabled=Boolean(risk);
  $('reading-background').closest('label').hidden=Boolean(risk);$('reading-factor').closest('label').hidden=Boolean(risk);
  $('reading-background').title=risk?'当前模型使用固定参考显示条件':'';
  $('reading-factor').title=risk?'当前模型直接计算识别提前量与到达预测，不使用背景倍率':'';
  $('equivalent-radar-panel').hidden=!risk;$('risk-radar-legend').hidden=!risk;$('risk-base').hidden=!risk;
  $('radar-caption').textContent=risk?'强度与累计负担 · 耐力强度为历史容量状态':'八项统一为 0–10';
  renderRadar(normalized.scores,grades,'attribute-radar',risk?.burden.scores);
  if(risk){
    renderRadar(risk.equivalent.scores,risk.equivalent.grades,'equivalent-radar',null,scored.singleAxisEquivalent);
    const base=$('risk-base');base.replaceChildren();
    for(const [label,value] of [['基础密度等效定数',f(scored.baseEquivalent)],['耐力使定数增加','+'+f(scored.estimateIncrement,3)]]){
      const line=document.createElement('div'),strong=document.createElement('strong');strong.textContent=value;line.append(document.createTextNode(label+' '),strong);base.append(line);
    }
    const details=document.createElement('details'),summary=document.createElement('summary'),values=document.createElement('p');summary.textContent='查看风险量';
    values.textContent=`基础密度 ${riskNumber(scored.baseRisk)}；无疲劳基准风险 ${riskNumber(scored.freshRisk)}；疲劳额外 ${riskNumber(scored.fatigueIncrement)}。`;details.append(summary,values);base.append(details);
  }
  for(const k of FEATURE_NAMES) {
    const row=document.createElement('div');row.className='attribute-row';
    const label=document.createElement('span');label.textContent=FEATURE_LABELS[k];const track=document.createElement('div');track.className='attribute-track';const fill=document.createElement('div');fill.className='attribute-fill';fill.style.width=`${(normalized.scores[k]??0)*10}%`;track.append(fill);
    row.dataset.feature=k;row.dataset.score=normalized.scores[k]??'';
    const value=document.createElement('span');value.className='percentile';value.textContent=`${f(normalized.scores[k])} / 10`;
    value.title=`原始强度 ${precise(scored.features[k])} / 冻结参考 ${precise(normalized.referenceMax[k])}`;
    const raw=document.createElement('small');raw.textContent=risk?`${k==='endurance'?'容量状态':'强度'} ${precise(scored.features[k])} · 累计负担 ${precise(scored.burden[k])} · ${k==='endurance'?`额外风险等效 ${f(scored.singleAxisEquivalent[k])} · 实际增量 +${f(scored.estimateIncrement,3)} CC`:`单项等效 ${f(scored.singleAxisEquivalent[k])}`}`:`评分负荷 ${f(scored.features[k])}${k==='reading'&&scored.readingFactor!==1?`（背景前 ${f(extracted.features[k])}）`:''} · ${evidence(k)}${grades[k].percentile>0?` · 排名 P${f(grades[k].percentile,0)}`:''}`;
    const grade=document.createElement('b');grade.className=`grade grade-${grades[k].grade??'none'}`;grade.textContent=grades[k].grade??'—';
    grade.title=Number.isFinite(grades[k].percentile)?`参考库排名 P${f(grades[k].percentile,0)}`:'';
    row.append(label,grade,track,value,raw);root.append(row);
  }
  renderFormulas();
  $('actual-constant').textContent=metadata.constant?f(metadata.constant,1):'—';
  if(!referenceModel)return;
  const total=scored;
  renderCalculation(scored);
  renderModelExplanation(referenceModel,scored);
  $('estimated-constant').textContent=f(total.estimate,2);
  const bg=total.visualContext, bgLabel={light:'光侧类',dark:'暗侧类',unknown:'未知'}[bg?.readingClass]||'未知';
  $('background-effect').textContent=risk?'读谱按固定显示条件下的识别提前量和到达预测误差计算。':`${bgLabel} · 读谱 ×${f(total.readingFactor,2)}。修正前 ${f(total.baseEstimate)} → 修正后 ${f(total.estimate)}，差值 +${f(total.backgroundAdjustment,3)}。经验设置，幅度未经验证；官方定数误差对应修正前结果。`;
  $('weighted-total').textContent=`${total.interval?`80% 历史误差区间 ${f(total.interval.low,1)}–${f(total.interval.high,1)} · `:''}${referenceModel.releaseStatus==='candidate'?'候选模型 · ':''}模型 ${total.modelVersion}`;
  const v=referenceModel.validation.ranking,primary=v.reference8Plus??v;$('validation-stats').className='validation-stats';
  $('validation-stats').textContent=`8+ 参考 ${primary.n} 张 · 按歌曲分组留出验证 · ρ ${f(primary.spearman,3)} · MAE ${f(primary.mae,3)} · RMSE ${f(primary.rmse,3)}`;
  const community=referenceModel.validation.community;if(risk&&community?.n)$('validation-stats').textContent+=` · 社区诊断 MAE ${f(community.mae,3)}（${community.n}张）`;
  const FLAGS={"base-bpm-uncertain": "基准BPM由AFF推断，可能与游戏不同", "unresolved-transfers": "有未解定位转移", "unknown-contact-owner": "有归属未解触点", "unresolved-hand-order": "有未解手序区间", "beyond-training-range": "超出训练范围", "beyond-calibration-knots": "在校准节点之外（线性外推）", "missing-axis": "有指标无法计算"};
  FLAGS['high-burst-movement-uncertain']='部分高速动作的有效位移尚未解出';
  FLAGS['burst-movement-uncertain']='部分高速动作的有效位移尚未解出';
  const flagText=[...new Set(total.flags.map(x=>x.code==='beyond-training-range'?`${FLAGS[x.code]}：${x.axis.startsWith('high:')?'高档 ':''}${FEATURE_LABELS[x.axis.replace(/^high:/,'')]}`:FLAGS[x.code]??x.code))];
  const review=flagText.length?`需复核：${flagText.join('；')}。`:'';
  if(referenceModel.predictor.method==='calibrated-risk'){
    $('model-note').textContent='基础密度与八项机制分开计算。局部困难由突出机制和同时发生的其他机制组成，再累计真实按压与持续控制的执行风险。已有人工标注校准各项公式；官方定数只拟合有限的总分换算参数。';
  }else if(referenceModel.predictor.method==='local-counterfactual'){
    $('model-note').textContent=(referenceModel.research?.publicationEligible?'本模型通过本轮试点验收，仍不宣称八项独立。':referenceModel.research?.anchorsConfirmed?'候选已冻结，保留人工验证尚未完成。':'研究候选：参考尺度与权重尚待人工验证。')+'局部困难先组合，疲劳只作用于当时对应的执行需求，再汇总关键段；七项基准贡献与耐力开关增量分开。';
  }else if(referenceModel.predictor.method==='simple-additive'){
    $('model-note').textContent=`${referenceModel.releaseStatus==='candidate'?'候选模型。':''}基础估计只由这张谱的 AFF 计算：${referenceModel.predictor.lowModel.definition.length} 个测量项各乘一个非负权重，按八项相加后加截距，结果低于 7 时记为 7。${referenceModel.extraction==='invariant'?'noinput 音符不计入；语句顺序、开头空白和等价的 timing 组不改变结果；4k 谱的八项数值取原谱与镜像谱的平均，下方逐段证据按原谱方向显示。':''}${review}背景按单独的经验设置修正读谱负荷。`;
  }else{
  $('model-note').textContent=`${referenceModel.releaseStatus==='candidate'?'候选模型。':''}估计定数只由这张谱的 AFF 和固定模型计算。${review}背景按单独的经验设置修正读谱负荷。`;
  if(referenceModel.predictor.highModel?.scope==='all-loads')$('model-note').textContent+=' 八项概览与总分使用同一套新版负荷。'+(['direct-component/0.36','simple-additive'].includes(referenceModel.predictor.method)?'':'分段由AFF基础需求指数决定；')+'交叉、三角、出张、天地及左右手异步均进入协调。';
  else if(referenceModel.predictor.highModel)$('model-note').textContent+=' 八项概览保留基础模型尺度；高档的新爆发、Arc、耐力及实际贡献曲线见下方“这张谱的定数怎么算”。';
  if(referenceModel.demands)$('model-note').textContent+=' 爆发速度、位移、持续输出与变速分别拟合；规则交替三角主要计定位，控制项检查同手复用和空拍纵连。低端7.0为区间标签上的刻度约定。';
  else if(referenceModel.predictor.method==='direct-component/0.36')$('model-note').textContent+=' 爆发采用200门槛与位移主项；多指区分额外按压、持续控制和锚定下连续工作，分项曲线直接计分。';
  else if(referenceModel.predictor.lowModel?.components?.length)$('model-note').textContent+=' 本模型分别拟合17个物理子项，并按八维汇总；低档约束、中档保留和上位分支见配比与公式。';
  }
  renderValidationTrend($('trend-chart'),primary.bands??v.bands??[]);
}
const GRADE_COLORS={S:'#e8c872',A:'#c3a6fa',B:'#7acacc',C:'#b8b2c4',D:'#9a93a6',F:'#7a7385'};
function renderRadar(scores,grades,target='attribute-radar',overlay=null,equivalents=null){
  const ns='http://www.w3.org/2000/svg',size=300,c=size/2,r=96,n=FEATURE_NAMES.length;
  const el=(tag,attrs,text)=>{const e=document.createElementNS(ns,tag);for(const [k,v] of Object.entries(attrs))e.setAttribute(k,v);if(text!==undefined)e.textContent=text;return e;};
  const point=(i,v)=>{const a=-Math.PI/2+i*2*Math.PI/n;return [c+Math.cos(a)*r*v/10,c+Math.sin(a)*r*v/10];};
  const svg=el('svg',{viewBox:`0 0 ${size} ${size}`,role:'img','aria-label':`${equivalents?'单项等效定数':overlay?'强度与累计负担':'八项要素'}雷达图：${FEATURE_NAMES.map(k=>`${FEATURE_LABELS[k]} ${grades[k].grade??'—'}`).join('，')}`});
  for(const ring of [2,4,6,8,10])svg.append(el('polygon',{points:FEATURE_NAMES.map((_,i)=>point(i,ring).join(',')).join(' '),fill:'none',stroke:ring===10?'#4a4258':'#302a3c','stroke-width':1}));
  FEATURE_NAMES.forEach((_,i)=>{const [x,y]=point(i,10);svg.append(el('line',{x1:c,y1:c,x2:x,y2:y,stroke:'#302a3c','stroke-width':1}));});
  const pts=FEATURE_NAMES.map((k,i)=>point(i,scores[k]??0));
  svg.append(el('polygon',{points:pts.map(p=>p.join(',')).join(' '),fill:'#c3a6fa33',stroke:'#c9b0ed','stroke-width':2,'stroke-linejoin':'round'}));
  if(overlay)svg.append(el('polygon',{points:FEATURE_NAMES.map((k,i)=>point(i,overlay[k]??0).join(',')).join(' '),fill:'#79cbbd11',stroke:'#79cbbd','stroke-width':2,'stroke-dasharray':'4 3','stroke-linejoin':'round'}));
  FEATURE_NAMES.forEach((k,i)=>{
    const dot=el('circle',{cx:pts[i][0],cy:pts[i][1],r:3.5,fill:GRADE_COLORS[grades[k].grade]??'#5f5968',stroke:'#191922','stroke-width':1.5,tabindex:0});
    const description=equivalents?(k==='endurance'?`耐力：额外风险等效 ${f(equivalents[k])}；使最终定数增加 ${f(scored.estimateIncrement,3)} CC`:`${FEATURE_LABELS[k]}：等效定数 ${f(equivalents[k])}`):`${FEATURE_LABELS[k]}：强度 ${f(scored.features[k])}${overlay?`，累计负担 ${f(scored.burden[k])}`:''}`;
    dot.setAttribute('aria-label',description);dot.append(el('title',{},description));svg.append(dot);
    const [x,y]=point(i,12.4),anchor=Math.abs(x-c)<8?'middle':x>c?'start':'end';
    const g=el('text',{x,y:y-2,'text-anchor':anchor,'font-size':11,fill:'#baacc8'});g.append(el('tspan',{},FEATURE_LABELS[k]));
    svg.append(g,el('text',{x,y:y+13,'text-anchor':anchor,'font-size':14,'font-weight':700,fill:GRADE_COLORS[grades[k].grade]??'#8d8698'},equivalents?`${f(equivalents[k],1)} ${grades[k].grade??'—'}`:grades[k].grade??'—'));
  });
  $(target).replaceChildren(svg);
}
function renderFormulas() {
  if(referenceModel?.predictor.method==='calibrated-risk'){
    const root=$('feature-formulas');root.replaceChildren();
    const formulas=referenceModel.predictor.riskModel.formulas;
    const descriptions={burst:'超过起算动作率的单手速率，按幂增长；不混入定位距离。',endurance:`单手做功累积，休息时恢复；${formulas.fatigueGraceMode==='capacity'?`保留最初 ${formulas.freshWindowSeconds} 秒的容量余量`:`排除最近 ${formulas.freshWindowSeconds} 秒`}。历史响应只放大当前执行需求。`,aim:formulas.aimResponse==='deadline'?'有效距离与实际目标容差决定空间需求；可用时间先抵消一部分，剩余部分构成定位压力。':'每次转移的有效距离、实际目标容差与可用时间决定定位压力。',arc:'合法轨迹的移动速度与转向修正；持续时间进入风险积分。',rhythm:'离散起音的非二分节奏与拍长间隔变化；规律重复保留分音难度。',coordination:'双手任务独立、角色切换和实际干扰；规则快速交互由爆发承担。',multi:`接触覆盖分类识别额外手指；强度计算额外接触与同手独立控制${formulas.multiWeights[2]>0?'，再计姿势约束':''}。`,reading:'实际清晰识别提前量与到达预测误差；低流速本身不加分。'};
    for(const k of FEATURE_NAMES){const tr=document.createElement('tr'),a=document.createElement('td'),b=document.createElement('td');a.textContent=FEATURE_LABELS[k];b.textContent=descriptions[k];tr.append(a,b);root.append(tr);}return;
  }
  const d=extracted.details,v=extracted.features,r=d.rhythm,a=d.arcControl,h=d.handwork,e=d.endurance;
  const weights=referenceModel?.predictor?.weights;
  const weightOrder=referenceModel?.predictor?.weightPolicy?.order??FEATURE_NAMES;
  const specialization=referenceModel?.predictor?.specialization;
  const specializationText=specialization?.method==='thresholded-basic-axes/2'?`；仅比较六项基础能力，爆发和多指不参与。偏科加成=${f(specialization.strength*100,0)}%×六项合计权重×max(0,六项最高负荷−六项加权均值−${f(specialization.threshold,1)})`:specialization?`，另加 ${f(specialization.strength*100,1)}%×（最高单项负荷−基础加权分）`:'；此模型没有偏科加成';
  const rows=[
    ['瞬时爆发',`同手等效 16 分 BPM >${d.burst.thresholdBPM} 的动作累计 Σ(BPM/${d.burst.thresholdBPM})² × 位移系数；位移系数 = 0.7 + 0.3×log₂(1+同手跳距/0.25)，原地连打 0.7、跳 0.25 为 1、跨越越远越高（不封顶）= ${f(v.burst)}`],
    ['耐力',`每手接触动作率与持续占用的指数累积／恢复，τ=${referenceModel?.endurance?.tauSeconds} 秒。原始负荷 ${f(scored.features.endurance)}；未知接触归属单独报告。`],
    ['定位难度',`同指转移负荷 log₂(1+距离/0.5) ÷ 可用时间；慢速滚动时目标在屏幕上更挤，负荷 ×(1+0.2×ln(0.75/滚动速度))；取最难 10% 可用移动时间内的平均负荷（不是单一分位数：既看得到成片的高难转移，又不被个别尖峰主导）= ${f(v.aim)}；作为对照，时长加权 P95 = ${f(h.aimP95)}`],
    ['音弧控制',`每手轨迹强度 M+0.35T 的较大值 × log₂(1+音弧单元/100)；音弧单元 = 短于判定间隔的短蛇段 + 0.05×长蛇判定 = ${f(a.score)} × log₂(1+${f(arcShortUnits(a),1)}/100) = ${f(v.arc)}`],
    ['复杂节奏',`0.35H + 0.85Hₚ + 0.5V（拍长间隔熵、上下文熵、变化量）= ${f(v.rhythm)}`],
    ['手序协调',`手序代价 Q + 0.2×同手换层率 + 0.5×画蛇反手 + 0.2×ln(1+交叉目标数) = ${f(h.score)}+${f(.2*h.layerSwitchRate)}+${f(.5*a.tracking.crossScore)}+${f(.2*Math.log1p(h.crossActions))} = ${f(v.coordination)}`],
    ['多指处理',`额外触点起点 1s 峰值 + 额外持有占用 = ${f(v.multi)}`],
    ['读谱',`(慢速 + 变速 + 遮挡) × 配置多样性加成。慢速 = 音符视觉速度低于基准 0.75 倍的程度；变速 = 按当前滚动速度预判的剩余时间与实际的偏差（含后到先显）；遮挡 = 被更近的音弧挡住、直到判定前 500ms 内才露出的程度。三项各以参考库 P95 为 1、最高 2。配置 = 每半小节的音符配置，镜像与重复只计一次；加成 = 1+0.25×(配置量/参考−0.5)。${f(d.reading.pressures.slow)} + ${f(d.reading.pressures.sv)} + ${f(d.reading.pressures.occlusion)}，× ${f(d.reading.diversityBonus,3)} = ${f(v.reading)}`],
    ['评级',`按参考库排名：S ≥P95、A ≥P80、B ≥P60、C ≥P40、D ≥P20，其余为 F；该项为 0 时为 F，非零值只与同样非零的参考谱面比较`],
    ['总分',`预测负荷 = 10×ln(1+原始值)/ln(1+固定参考上限)，不封顶；显示分数封顶10。预测负荷按权重相加${weights?`（${weightOrder.map(k=>`${FEATURE_LABELS[k]} ${f(weights[k]*100,2)}%`).join('、')}）`:''}${specializationText}，再单调映射为定数`],
  ];
  const root=$('feature-formulas');root.replaceChildren();
  if(referenceModel?.predictor.highModel?.scope==='all-loads'){
    const c=scored.highEvidence.coordination;
    rows.find(r=>r[0]==='手序协调').splice(0,2,'协调',`交叉（实际节奏>${c.thresholdBPM} BPM）、三角交互、跨中线出张、天地配置变化、左右手节奏差异、双手运动形状差异六项相加：${Object.entries(c.contributions).map(([k,v])=>`${k} ${f(v)}`).join(' + ')} = ${f(c.score)}。反手是空间代理，不推断真实手掌姿态。`);
    rows[0]=['瞬时爆发',`实际同手速度与有效位移各占50%，取最难40次达标动作，重复收益最多15%；短2/3连也参与。原始负荷 ${f(v.burst)}。`];
    rows[1]=['耐力',`每手动作率与持续占用进入单一累积／恢复状态，时间常数 ${referenceModel.endurance?.tauSeconds} 秒，取最难一手的峰值 ${f(scored.features.endurance)}。位移、转向和整谱时长不再额外放大。`];
    rows[3]=['音弧控制',`每手移动与递减转向负荷，音弧数量收益最多15%${scored.highEvidence.arc.support!==undefined?`；乘有效判定量支持度 ${f(scored.highEvidence.arc.support*100,0)}%，避免少量宽松长蛇拿到满强度`:``}，原始负荷 ${f(v.arc)}。`];
    if(c.stability)rows.find(r=>r[0]==='协调')[1]+=` 另计实际节奏≥130 BPM、超过8个音符的普通交互稳定性；原始贡献 ${f(c.stability.score)}。`;
    const rd=scored.highEvidence.reading,rh=scored.highEvidence.rhythm;
    const aim=scored.highEvidence.aim;if(aim)rows[2]=['定位难度',`修正后同指转移的 log₂(1+有效距离/0.5) ÷ 可用时间，计入慢速目标拥挤修正；取最难10%移动时间的平均负荷 ${f(aim.score)}，时长加权P95 ${f(aim.p95)}。${aim.count}次转移，${aim.unresolved}处仍未解。`];
    if(rd)rows[7]=['读谱',`持续慢速、判定前${rd.lateWindowMs}ms的SV干扰与遮挡，乘配置修正。${Object.values(rd.pressures).map(x=>f(x)).join(' + ')}，× ${f(rd.diversityBonus)} = ${f(v.reading)}。谱面基准BPM<${rd.settings.lowBpmBelow}时流速固定为正常的${f(rd.settings.lowBpmSpeed*100,0)}%，本谱基础倍率 ${f(rd.normalScrollMultiplier*100,0)}%；局部SV按相对比例叠加。`];
    if(rh)rows[4]=['复杂节奏',`节奏型 ${f(rh.patternScore)} + 有支持量的非均分节奏 ${f(rh.metrical)} = ${f(v.rhythm)}。重复节奏型仍保留非均分击打的要求。`];
    rows[rows.length-1]=['总分','由AFF独立算出基础需求指数，再选择固定分段配比；各固定策略取连续单调包络，再加非负进阶余量，保证负荷增大不降分。实际配比、贡献与最终映射见下方。'];
    if(scored.calculation.learnedLowLayer)rows[rows.length-1]=['总分','低中档使用按绝对误差拟合的八项单调曲线，保留有阈值的基础偏科加成；与原评分分支按AFF需求指数构成连续单调包络。详细公式、分段斜率与本谱实际选择见下方。'];
  }else if(referenceModel?.predictor.highModel){rows[rows.length-1][0]='基础模型总分';rows.unshift(['高档模型','以上八项概览保留基础尺度。基础估计超过11时，使用速度与有效位移各50%的爆发强度、有限累计收益、相对起点耐力与单调分段曲线；本谱的实际高档负荷、斜率和贡献见“这张谱的定数怎么算”。']);}
  if(referenceModel?.mechanics){const b=scored.highEvidence.burst,m=scored.highEvidence.multi;rows[0]=['瞬时爆发',`同手≥${b.settings.burstThreshold} BPM；${b.settings.speedReference}处速度倍率1，以下惩罚、以上对数缓增，位移占基础强度75%。慢速入段位移不计入快间隔。原始值 ${f(v.burst)}。`];rows[6]=['多指处理',`额外按压 ${f(m.extraStartPeak.nps)}、持续占用 ${f(m.heldScore)}、全部触点独立运动 ${f(m.motionScore)}、锚定下连续工作 ${f(m.anchoredScore)}；原始值 ${f(v.multi)}。`];rows[rows.length-1]=['估计定数',`八项与${referenceModel.predictor.lowModel.components.length}子项的冻结非负曲线，按维度汇总加基础偏科，直接得到估计；AFF需求S用于训练约束与图表，不读取官方定数或排名。`];}
  if(referenceModel?.predictor.method==='simple-additive')rows[rows.length-1]=['估计定数','各测量项贡献按八项相加，再加截距；结果低于 7 时记为 7。AFF 需求指数 S 只用作配比图横轴。'];
  if(referenceModel?.demands){const b=scored.highEvidence.burst,c=scored.highEvidence.coordination;rows[0]=['瞬时爆发',`短段速度 ${f(b.components.speedPeak)}、位移 ${f(b.components.movementPeak)}；4秒持续速度 ${f(b.components.speedSustain)}、位移 ${f(b.components.movementSustain)}；变速与前置负荷 ${f(b.components.mixed)}，分别拟合。总览等效16分 ${f(b.peakBPM,1)} BPM。`];rows.find(r=>r[0]==='协调')[1]=`交叉、出张、异步保留；规则交替三角 ${c.counts.regularTriangles} 段不另加三角控制，保留其定位位移。同手复用三角 ${c.counts.triangle}、天地控制 ${c.counts.layerComplexity}、空拍纵连 ${c.counts.gapped} 段；删除普通长交互稳定性奖励。`;rows[1][1]=`短时与长时负荷分别拟合，原始负荷 ${f(v.endurance)}。`;rows[rows.length-1][1]='冻结非负贡献按八维相加并加截距；8以下按训练7.x端点映射到7.0，8及以上恒等。7.x仍是区间标签；AFF需求S只作图表横轴。';}
  for(const [name,formula] of rows){const tr=document.createElement('tr'),a=document.createElement('td'),b=document.createElement('td');a.textContent=name;b.textContent=formula;tr.append(a,b);root.append(tr);}
}
function queueDraw(){if(!drawQueued){drawQueued=true;requestAnimationFrame(()=>{drawQueued=false;draw();});}}
function draw() {
  if(!result)return;
  const rect=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1,w=rect.width,h=rect.height;
  if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)){canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);}
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
  const [a,b]=viewport||[result.start,result.end],left=53,right=w-17,scale=(right-left)/(b-a),x=t=>left+(t-a)*scale;
  const clickTop=32,clickBottom=h*.40,contactTop=h*.53,contactBottom=h*.69,fatigueTop=h*.79,fatigueBottom=h-29;
  bounds={left,right,a,b,x,clickTop,clickBottom};
  for(const [s,e] of result.rests) {const lo=Math.max(a,s),hi=Math.min(b,e);if(hi>lo){ctx.fillStyle='#aba0b70a';ctx.fillRect(x(lo),19,(hi-lo)*scale,h-45);}}
  for(const region of result.execution.regions){const lo=Math.max(a,region.start),hi=Math.min(b,region.end);if(hi>lo){ctx.fillStyle=region.type==='unresolved'?'#7acacc15':'#d4a96d18';ctx.fillRect(x(lo),19,(hi-lo)*scale,h-45);ctx.fillStyle=region.type==='multi'?'#c7a8ef':'#d4a96d';ctx.fillRect(x(lo),20,Math.max(2,(hi-lo)*scale),2);}}
  const rows=result.series.filter(r=>r.time>=a&&r.time<=b);
  const riskRows=scored?.riskSeries?.filter(r=>r.time>=a&&r.time<=b);
  const densityMax=Math.max(2,Math.ceil(Math.max(...rows.map(r=>r.nps),0)/2)*2);
  const contactMax=Math.max(2,...rows.map(r=>r.arc+r.hold)),fatigueMax=riskRows?(Math.max(0,...riskRows.map(r=>r.intensity))||1):Math.max(1,...rows.map(r=>r.fatigue));
  const y=(v,top,bottom,max)=>bottom-v/max*(bottom-top);
  ctx.font='9px "Segoe UI","Microsoft YaHei",sans-serif';ctx.textBaseline='middle';
  function label(s,yy,color='#96899f',xx=left){ctx.fillStyle=color;ctx.fillText(s,xx,yy);}
  label(`${$('curve-mode').value==='hands'?'窗口密度（左右手，特殊段已分离）':'窗口密度（点击类型）'}  /  次·秒⁻¹`,13,'#c4b2d8');label('持续占用  /  音弧与长按数量',contactTop-15,'#b7b3d5');
  label(riskRows?'历史疲劳响应  /  当前手序':'累计观察负荷  /  非耐力评分',fatigueTop-13,'#b7a386');
  for(let i=0;i<=3;i++) {
    const v=densityMax*i/3,yy=y(v,clickTop,clickBottom,densityMax);
    ctx.strokeStyle='#5b51652b';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(left,yy);ctx.lineTo(right,yy);ctx.stroke();
    label(v.toFixed(v%1?1:0),yy,'#7e728b',left-31);
  }
  for(const [top,bottom,max] of [[contactTop,contactBottom,contactMax],[fatigueTop,fatigueBottom,fatigueMax]]) {
    ctx.strokeStyle='#5b51652b';ctx.beginPath();ctx.moveTo(left,bottom);ctx.lineTo(right,bottom);ctx.stroke();
    label(precise(max),top,'#7e728b',left-43);label('0',bottom,'#7e728b',left-31);
  }
  function path(values,top,bottom,max,color,fill=false,data=rows) {
    if(!data.length)return;
    ctx.beginPath();ctx.moveTo(x(data[0].time),y(values(data[0]),top,bottom,max));
    for(const r of data)ctx.lineTo(x(r.time),y(values(r),top,bottom,max));
    if(fill){ctx.lineTo(x(data.at(-1).time),bottom);ctx.lineTo(x(data[0].time),bottom);ctx.closePath();ctx.fillStyle=color;ctx.fill();}
    else{ctx.strokeStyle=color;ctx.lineWidth=1.6;ctx.lineJoin='round';ctx.stroke();}
  }
  path(r=>r.nps,clickTop,clickBottom,densityMax,'#baa1f027',true);
  path(r=>r.nps,clickTop,clickBottom,densityMax,'#bfb6ca88');
  const hands=$('curve-mode').value==='hands';
  path(r=>hands?r.left:r.ground,clickTop,clickBottom,densityMax,palette.ground);
  path(r=>hands?r.right:r.sky,clickTop,clickBottom,densityMax,palette.sky);
  path(r=>r.arc+r.hold,contactTop,contactBottom,contactMax,'#7acacc27',true);
  path(r=>r.arc,contactTop,contactBottom,contactMax,'#b6a0e369',true);
  path(r=>r.arc+r.hold,contactTop,contactBottom,contactMax,'#7acacc88');
  const fatigueValue=r=>riskRows?r.intensity:r.fatigue;
  path(fatigueValue,fatigueTop,fatigueBottom,fatigueMax,'#d1b98514',true,riskRows??rows);
  path(fatigueValue,fatigueTop,fatigueBottom,fatigueMax,palette.fatigue,false,riskRows??rows);
  const tickCount=w<550?4:7;
  for(let i=0;i<=tickCount;i++) {
    const t=a+(b-a)*i/tickCount,xx=x(t);
    ctx.strokeStyle='#5b51651d';ctx.beginPath();ctx.moveTo(xx,22);ctx.lineTo(xx,h-28);ctx.stroke();
    ctx.textAlign=i===tickCount?'right':i===0?'left':'center';label(clock(t),h-12,'#8c7d98',xx);
  }ctx.textAlign='left';
  const selected=drag&&Math.abs(drag.current-drag.start)>3?[Math.min(drag.start,drag.current),Math.max(drag.start,drag.current)]:selection;
  if(selected) {
    const lo=Math.max(a,selected[0]),hi=Math.min(b,selected[1]);
    if(hi>lo){ctx.fillStyle='#c3a6fa18';ctx.fillRect(x(lo),20,x(hi)-x(lo),h-46);ctx.strokeStyle='#c5a6f2aa';ctx.lineWidth=1;for(const t of [lo,hi]){ctx.beginPath();ctx.moveTo(x(t),20);ctx.lineTo(x(t),h-27);ctx.stroke();}}
  }
  if(cursor!==null&&cursor>=a&&cursor<=b) {
    ctx.setLineDash([3,4]);ctx.strokeStyle='#d5c0e7aa';ctx.beginPath();ctx.moveTo(x(cursor),22);ctx.lineTo(x(cursor),h-28);ctx.stroke();ctx.setLineDash([]);
  }
}
function timeAt(event) {if(!bounds)return 0;const px=event.clientX-canvas.getBoundingClientRect().left;return Math.max(bounds.a,Math.min(bounds.b,bounds.a+(px-bounds.left)/(bounds.right-bounds.left)*(bounds.b-bounds.a)));}
function nearest(t,data=result.series) {let l=0,r=data.length-1;while(l<r){const m=(l+r)>>1;if(data[m].time<t)l=m+1;else r=m;}return data[l];}
function updateTooltip(e,t) {
  const r=nearest(t),tip=$('tooltip'),rect=canvas.getBoundingClientRect();
  tip.replaceChildren();
  const history=scored?.riskSeries?.length?nearest(t,scored.riskSeries):null;
  const fatigueLines=history?[`疲劳响应 ${precise(history.intensity)}`,`单手功率 L ${precise(history.power[0])} / R ${precise(history.power[1])}`,`历史状态 L ${precise(history.history[0])} / R ${precise(history.history[1])}`,...(Number.isFinite(history.riskIncrement)?[`该窗风险增量 ${riskNumber(history.riskIncrement)}`]:[])]:[`累计观察负荷 ${f(r.fatigue,1)}（非耐力评分）`];
  for(const text of [`${clock(t)} · ${f(r.nps)} 次/秒`,`左手 ${f(r.left,1)} / 右手 ${f(r.right,1)} 次/s`,`蛇占手单手 ${f(r.single,1)} 次/s`,`地键 ${f(r.ground,1)} / 天键 ${f(r.sky,1)}`,`Arc ${r.arc} 条 / 长按 ${r.hold} 条`,...fatigueLines]){const line=document.createElement('div');line.textContent=text;tip.append(line);}
  tip.hidden=false;tip.style.left=`${Math.max(5,Math.min(rect.width-230,e.clientX-rect.left+14))}px`;tip.style.top='38px';
}
canvas.addEventListener('pointerdown',e=>{if(e.button!==0||!result)return;const t=timeAt(e);drag={start:t,current:t,px:e.clientX};canvas.setPointerCapture(e.pointerId);cursor=t;$('tooltip').hidden=true;queueDraw();});
canvas.addEventListener('pointermove',e=>{if(!result)return;const t=timeAt(e);cursor=t;if(drag){drag.current=t;}else updateTooltip(e,t);queueDraw();});
function endDrag(e,cancel=false){if(!drag)return;const moved=Math.abs(e.clientX-drag.px)>6;if(!cancel&&moved){selection=[Math.min(drag.start,drag.current),Math.max(drag.start,drag.current)];}drag=null;if(!cancel&&!moved)updateTooltip(e,cursor);refresh();}
canvas.addEventListener('pointerup',e=>endDrag(e));canvas.addEventListener('pointercancel',e=>endDrag(e,true));
canvas.addEventListener('pointerleave',()=>{if(!drag){cursor=null;$('tooltip').hidden=true;queueDraw();}});
canvas.addEventListener('dblclick',()=>{selection=null;viewport=null;refresh();});
canvas.addEventListener('keydown',e=>{if(!result)return;if(e.key==='Escape'){selection=null;viewport=null;cursor=null;refresh();}else if(['ArrowLeft','ArrowRight'].includes(e.key)){e.preventDefault();cursor=Math.max(result.start,Math.min(result.end,(cursor??result.start)+(e.key==='ArrowLeft'?-1000:1000)));queueDraw();}});
$('clear-selection').onclick=()=>{selection=null;refresh();};
$('zoom-selection').onclick=()=>{if(selection){viewport=[...selection];queueDraw();$('reset-zoom').hidden=false;}};
$('reset-zoom').onclick=()=>{viewport=null;refresh();};
$('peak-jump').onclick=async()=>{const s=selection?await nativeSummary(result,...selection):result.summary,p=s.execution.mainRate.valid?s.execution.mainRate:s.execution.mainPeak;selection=[p.start,p.end];if(viewport&&(selection[0]<viewport[0]||selection[1]>viewport[1]))viewport=null;refresh();canvas.focus({preventScroll:true});};
$('toggle-regions').onclick=()=>{showAllRegions=!showAllRegions;renderRegions();};
$('curve-mode').onchange=()=>{const hands=$('curve-mode').value==='hands';const labels=$('curve-legend').querySelectorAll('span');labels[1].lastChild.textContent=hands?'左手':'地键';labels[2].lastChild.textContent=hands?'右手':'天键';queueDraw();};

function renderLibrary() {
  const matches=charts.filter(c=>(!filter||c.difficulty===filter)&&(!query||`${c.title} ${c.song_id}`.toLocaleLowerCase().includes(query)));
  $('library-count').textContent=`${matches.length} 张`;$('library').replaceChildren();
  if(!matches.length){const p=document.createElement('p');p.className='library-empty';p.textContent=charts.length?'没有匹配的谱面。':'未找到本地曲库。可使用示例或导入 AFF。';$('library').append(p);return;}
  for(const c of matches.slice(0,120)) {
    const b=document.createElement('button');b.className=`library-item${metadata.key===c.key?' active':''}`;b.dataset.key=c.key;
    const title=document.createElement('span');title.className='library-title';title.textContent=c.title;b.title=c.title;
    const meta=document.createElement('span');meta.className='library-meta';const badge=document.createElement('span');badge.className=c.difficulty??'';badge.textContent=[c.difficulty,c.level].filter(v=>v!==undefined&&v!==null&&v!=='').join(' ');badge.style.background='transparent';meta.append(badge);if(c.artist)meta.append(document.createTextNode(c.artist));
    b.append(title,meta);b.onclick=()=>loadLibrary(c);$('library').append(b);
  }
  if(matches.length>120){const p=document.createElement('p');p.className='library-empty';p.textContent=`显示前 120 张，搜索可缩小范围。`;$('library').append(p);}
}
async function loadLibrary(meta) {
  const id=++loadId;
  try {const response=await fetch(`/api/chart?key=${encodeURIComponent(meta.key)}`);if(!response.ok)throw new Error('文件暂不可用');const text=await response.text();if(id===loadId)await load(text,meta);}
  catch(e){if(id===loadId)error(`读取失败：${e.message}`);}
}
$('search').addEventListener('input',()=>{query=$('search').value.trim().toLocaleLowerCase();renderLibrary();});
$('filters').addEventListener('click',e=>{const b=e.target.closest('[data-diff]');if(!b)return;filter=b.dataset.diff;document.querySelectorAll('[data-diff]').forEach(x=>x.classList.toggle('active',x===b));renderLibrary();});
document.querySelectorAll('[data-demo]').forEach(b=>b.onclick=()=>{loadId++;const demo=demoAFF(b.dataset.demo);load(demo.text,{...demo,demo:b.dataset.demo});});
$('import-button').onclick=()=>$('file').click();
$('file').onchange=async()=>{const file=$('file').files[0];if(!file)return;const id=++loadId;try{const text=await file.text();if(id===loadId)load(text,{title:file.name.replace(/\.(aff|txt)$/i,''),difficulty:'AFF',imported:true});}catch(e){if(id===loadId)error(e.message);}$('file').value='';};
document.addEventListener('dragover',e=>{e.preventDefault();});
document.addEventListener('drop',async e=>{e.preventDefault();const file=e.dataTransfer.files[0];if(file){const id=++loadId;try{const text=await file.text();if(id===loadId)load(text,{title:file.name,difficulty:'AFF',imported:true});}catch(e){if(id===loadId)error(e.message);}}});
let timer;
$('view-time').addEventListener('input',e=>drawPlayerView(Number(e.target.value)));
for(const id of ['window','rest-gap','duration','arc-weight','tau','reading-background','reading-factor'])$(id).addEventListener('input',()=>{clearTimeout(timer);timer=setTimeout(recalculate,100);});
$('reset-options').onclick=()=>{$('window').value=1000;$('rest-gap').value=1000;$('arc-weight').value=1;$('tau').value=12;$('duration').value=metadata.durationMs?metadata.durationMs/1000:'';recalculate();};
$('export').onclick=async()=>{
  const {summary,series}=result;
  const report={format:'arcaea-analyzer/0.28',chart:{title:metadata.title,song_id:metadata.song_id,difficulty:metadata.difficulty,constant:metadata.constant,header:chart.parsed.header},parameters:settings(),summary,selected:selection?await nativeSummary(result,...selection):null,
    intervals:{click_active:result.clickActive,arc_active:result.arcActive,hold_active:result.holdActive,rests:result.rests},contact_starts:{arcs:chart.heads.map(e=>e.time),holds:chart.holds.map(e=>e.time)},series,warnings:chart.parsed.warnings,
    execution:result.execution,handwork:result.handwork,
    // Same object the CLI `score` command returns for this AFF and model.
    score:scored,details:extracted.details,fixedSettings:extracted.fixedSettings,
    scope:referenceModel?.predictor.method==='calibrated-risk'?'Fixed high-score stable execution reference; saved annotations calibrate mechanism formulas; official labels calibrate total conversion.':'Structural execution estimate; formula parameters are included in the selected model.'};
  const url=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download=`${(metadata.title||'chart').replace(/[\\/:*?"<>|]/g,'_')}-analysis.json`;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
new ResizeObserver(queueDraw).observe(canvas);
const demo=demoAFF('rests');await load(demo.text,{...demo,demo:'rests'});
try{const response=await fetch('/api/charts');if(response.ok){const data=await response.json();charts=data.charts;renderLibrary();const key=new URLSearchParams(location.search).get('chart');if(key){const meta=charts.find(c=>c.id===key||c.key===key);if(meta)await loadLibrary(meta);else error('链接中的谱面在当前曲库不可用');}}}catch{renderLibrary();}
try{const preview=new URLSearchParams(location.search).get('model');const response=await fetch(`/api/model${preview?`?model=${encodeURIComponent(preview)}`:''}`);if(!response.ok)throw new Error(`HTTP ${response.status}`);referenceModel=await response.json();if(chart)recalculate();else renderReference();}catch(e){$('model-note').textContent=`参考模型暂不可用（${e.message}）。结构分析仍可使用。`;}
