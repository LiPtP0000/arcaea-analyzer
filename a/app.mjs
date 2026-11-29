import {createAnomalyEffects,anomalyPresentation} from './anomaly-effects.mjs?v=a-p10-clean-20261129-1795980280655265740';
const pagesMode=typeof document!=='undefined'&&Boolean(document.querySelector('meta[name="arcaea-pages"]'));
const {apiUrl,assetUrl,pageUrl,preparePages}=pagesMode?await import('./transport.mjs?v=a-p10-clean-20261129-1795980280655265740'):{apiUrl:path=>path,assetUrl:path=>path,pageUrl:path=>path,preparePages:()=>{}};
const $=id=>document.getElementById(id);
const names={density:'密度',occupation:'持续对象暴露',trajectory:'AFF 参考轨迹',rhythm:'节奏组织',reading:'读谱',multi_required:'必要多指',burst:'爆发',aim:'定位',arc:'Arc 控制',coordination:'协调',multi:'实际多指',multi_geometry:'多指参考几何',endurance:'耐力',input_rate:'实际动作率',occupation_two:'双指持续占用',burst_same_finger:'同指爆发',aim_pure:'纯定位',tech_side:'技巧·越界',tech_crowd:'技巧·近距离',tech_event:'技巧·事件几何',bonus_instant:'多指 Bonus',visual_scroll:'视觉·变速',visual_occlusion:'视觉·遮挡',arc_fixed:'Arc 控制',coord_async_switch:'协调·异步切换',rhythm_entropy:'节奏·条件熵'};
const direct=new Set(['visual_scroll','visual_occlusion']);
export const qualityNames={'replay-only':'已验证手序','explained':'有解释依据','unreliable':'待完善手序',trusted:'可信',usable:'可用',incomplete:'未完整'};
const qualityDetails={
 'replay-only':'代码状态 replay-only：物理手序已通过 0 错 0 歧义完整回放，实测手序指标已全部启用（尚未附加额外人工逐段解释背书）。',
 'explained':'代码状态 explained：物理手序已完全合法通过回放，且已完成完整逐段解释追踪。',
 'unreliable':'代码状态 unreliable：手序尚有未解约束，系统不采用未实测手序特征，改用训练集总体期望插补。'
};
const ASPECT_META=[
 {key:'endurance',label:'耐力',color:'#edb677',hint:'历史负荷与当前操作的叠加'},
 {key:'burst',label:'爆发',color:'#ef917e',hint:'实际同指快速重复超额'},
 {key:'aim',label:'定位',color:'#c5a4ff',hint:'实际接触间的距离与可用时间'},
 {key:'technique',label:'技巧',color:'#ed94b8',hint:'越界、反转与近距离操作几何'},
 {key:'arc',label:'Arc 控制',color:'#70cdbf',hint:'实际染色控制与重入'},
 {key:'coordination',label:'协调',color:'#c9a3da',hint:'不均匀双手相位与角色切换'},
 {key:'rhythm',label:'节奏',color:'#e2ca72',hint:'局部 IOI 转移条件熵'},
 {key:'visual',label:'视觉',color:'#84b9f3',hint:'投影中的变速、可见时间与遮挡'}
];
const f=(value,digits=4)=>value===null||value===undefined||Number.isNaN(Number(value))?'未定义':Number(value).toFixed(digits);
const fmtTime=ms=>{const s=Math.max(0,Number(ms)||0)/1000;const m=Math.floor(s/60);const r=(s-m*60).toFixed(1).padStart(4,'0');return `${m}:${r}`;};
export const findChart=(charts,key)=>charts.find(c=>c.id===key||c.key===key);
export function previewPoint(payload,mode='normal'){
 if(!['normal','anomaly'].includes(mode))throw Error('未知的预览模式');
 return payload.previews?.[mode]||payload;
}
export function matchesChart(c,{query='',coverage='all',difficulty='',quality=''}={}){
 return `${c.title} ${c.id} ${c.key||''} ${c.difficulty} ${c.level}`.toLowerCase().includes(query.trim().toLowerCase())&&
  (coverage==='all'||(coverage==='covered'?c.available:!c.available))&&(!difficulty||String(c.difficulty)===difficulty)&&(!quality||c.qualityTier===quality);
}
export function debounce(callback,delay=150){let timer;return(...args)=>{clearTimeout(timer);timer=setTimeout(()=>callback(...args),delay);};}
async function api(url,options){
 const target=apiUrl(url);
 const response=await fetch(target,{...options,credentials:'omit',cache:'no-store',referrerPolicy:'no-referrer'});
 let data;
 if(target.endsWith('.json.gz')&&response.ok){
  const bytes=new Uint8Array(await response.arrayBuffer());
  // Hosts may serve the gzip file verbatim or decode it through Content-Encoding.
  data=bytes[0]===0x1f&&bytes[1]===0x8b
   ?await new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).json()
   :JSON.parse(new TextDecoder().decode(bytes));
 }else data=await response.json();
 if(!response.ok){const error=Error(data.error||`HTTP ${response.status}`);error.status=response.status;error.data=data;throw error;}
 return data;
}
function node(tag,text,className){const el=document.createElement(tag);if(text!==undefined)el.textContent=text;if(className)el.className=className;return el;}
const PROFILE_POLICY='实线填充：模型分组定数贡献在610训练参考库正贡献样本（>1e-12）中的分位，0–10对应P0–P100，原分位节点及插值不变。贡献≤1e-12记为近零，显示 —，不计入正贡献分母。实线半径由14%内圈映射到外圈；虚线为底层物理特征全库分位，按0–10线性半径。网格对应D 2.0、B 6.0、S 9.5及近零内圈。物理分位=round(10×严格小于该值的谱数/全库谱数,1)；并列同分，排名=1+严格大于该值的谱数。技巧、视觉为原始特征除以模型既有尺度后的等权均值，其余为单特征原值；同指爆发还原平方根变换。等级：S≥9.5、A≥8、B≥6、C≥4、D≥2、F<2。物理分位仅表示相对特征位置，不是绝对难度。定数贡献保持原值，可与截距、密度和独立多指Bonus精确对账；缺失手序输入的贡献包含训练期望。';
function attachProfileTooltip(target,text){
 target.dataset.tooltip=text;
 let tip,hideTimer;
 const hide=()=>{if(tip){tip.remove();tip=null;target.removeAttribute('aria-describedby');}};
 const later=()=>{if(document.activeElement!==target)hideTimer=setTimeout(hide,160);};
 const show=event=>{
  clearTimeout(hideTimer);
  document.querySelectorAll('.profile-tooltip').forEach(el=>el.remove());
  tip=node('div',text.replaceAll('。','。\n'),'profile-tooltip');tip.id='profile-tooltip';tip.setAttribute('role','tooltip');
  tip.addEventListener('pointerenter',()=>clearTimeout(hideTimer));tip.addEventListener('pointerleave',later);
  document.body.append(tip);target.setAttribute('aria-describedby',tip.id);
  const box=target.getBoundingClientRect(),width=tip.offsetWidth;
  tip.style.left=`${Math.max(12,Math.min(innerWidth-width-12,box.left))}px`;
  const height=tip.offsetHeight;
  tip.style.top=`${Math.max(12,Math.min(innerHeight-height-12,box.bottom+8))}px`;
 };
 target.addEventListener('pointerenter',show);target.addEventListener('pointerleave',later);
 target.addEventListener('focus',show);target.addEventListener('blur',hide);
 target.addEventListener('click',show);
 target.addEventListener('keydown',e=>{if(e.key==='Escape'){hide();e.stopPropagation();}});
}
function error(message,legacyUrl){$('error').textContent=message;$('error').hidden=!message;if(legacyUrl&&!pagesMode){const link=node('a','打开原分析页');link.href=legacyUrl;$('error').append(node('br'),link);}}
function formulaLink(key){const link=node('a',names[key]||key);link.href=pageUrl('/formulas.html#f-'+key);return link;}
function equation(text){const el=node('div',undefined,'equation');try{if(!globalThis.katex)throw Error('Renderer unavailable');katex.render(text,el,{displayMode:true,throwOnError:true,strict:'error',trust:false});}catch(e){el.textContent=text;el.dataset.renderError=e.message;}return el;}

function cssVar(name,fallback=''){
 if(typeof getComputedStyle==='undefined')return fallback;
 const result=document.getElementById('result');
 return getComputedStyle(result?.classList.contains('anomaly-skin')?result:document.documentElement).getPropertyValue(name).trim()||fallback;
}
function percentileFromKnots(raw,knots,percentiles){
 if(raw===null||raw===undefined||Number.isNaN(Number(raw))||!knots||knots.length!==percentiles.length)return null;
 const v=Number(raw);
 if(v<=0)return 0;
 if(v<=knots[0])return Math.max(0,percentiles[0]*v/Math.max(1e-9,knots[0]));
 if(v>=knots[knots.length-1])return 100;
 for(let i=1;i<knots.length;i++){
  if(v<=knots[i]){
   const span=knots[i]-knots[i-1];
   const frac=span>1e-12?(v-knots[i-1])/span:1;
   return percentiles[i-1]+frac*(percentiles[i]-percentiles[i-1]);
  }
 }
 return 100;
}
function gradeFromPercentile(p){
 if(p===null||p===undefined||Number.isNaN(p))return null;
 if(p>=95)return 'S';
 if(p>=80)return 'A';
 if(p>=60)return 'B';
 if(p>=40)return 'C';
 if(p>=20)return 'D';
 return 'F';
}
function gradeColor(grade){
 const map={S:'--grade-s',A:'--grade-a',B:'--grade-b',C:'--grade-c',D:'--grade-d',F:'--grade-f'};
 return cssVar(map[grade]||'--muted','#92909f');
}
function initTheme(onThemeChange){
 const btn=$('theme-toggle');if(!btn)return;
 const sync=()=>{
  const dark=document.documentElement.dataset.theme!=='light';
  btn.textContent=dark?'☀ 亮色':'☾ 暗色';
  btn.setAttribute('aria-pressed',String(!dark));
 };
 sync();
 btn.addEventListener('click',()=>{
  const next=document.documentElement.dataset.theme==='light'?'dark':'light';
  document.documentElement.dataset.theme=next;
  try{localStorage.setItem('arcaea-a-theme',next);}catch{}
  sync();
  if(onThemeChange)onThemeChange();
 });
}

function modelSlopes(model,i){
 const k=model.features.length,p=model.parameters||[];
 const b0=Number(p[i+1]||0),b1=Number(p[k+i+1]||0);
 const floor=Number(model.upperSlopeFloor||0);
 if(model.method==='additive')return [b0,b0];
 if(model.method==='convex-spline')return [b0,b0+b1];
 if(model.method==='floored-spline')return [b0,floor*b0+b1];
 return [b0,b1];
}

function modelParametersFromBundle(model){
 const knots=model.knots||model.features.map(()=>1);
 const affAxes=model.affExpectation?.axes||{};
 return model.features.map((key,i)=>{
  const [lowSlope,upperSlope]=modelSlopes(model,i);
  return {key,scale:model.scale[i],fallback:model.median[i],knot:knots[i]??1,lowSlope,upperSlope,expectation:Boolean(affAxes[key])};
 });
}

export function evaluateClient(features,model){
 const k=model.features.length,knots=model.knots||model.features.map(()=>1),obs=model.observed||model.features.map(()=>true);
 const aff=model.affExpectation;
 const expected=key=>{
  if(!aff?.axes?.[key])return null;
  const inputs=aff.inputs||[],scales=aff.scale||[],coefs=aff.axes[key].coefficients||[];
  let sum=Number(coefs[0]||0);
  for(let j=0;j<inputs.length;j++){const v=features[inputs[j]];if(v===null||v===undefined)return null;sum+=Number(coefs[j+1]||0)*Math.log1p(Math.max(0,Number(v)))/Math.log1p(Number(scales[j]||1));}
  return Math.max(0,sum);
 };
 const normalizedDemands={},activeSlopes={},axisContributions={},localSensitivity={},imputed=[];
 let observedSum=0,imputedSum=0,sSum=0,sCount=0,sComplete=true;
 const directKeys=model.features.filter(key=>direct.has(key));
 for(let i=0;i<k;i++){
  const key=model.features[i],raw=features[key],missing=raw===null||raw===undefined;
  const fill=missing?(expected(key)??Number(model.median[i])):Number(raw);
  const z=obs[i]?(model.normalization==='log1-ratio'?Math.log1p(Math.max(0,fill)/Number(model.scale[i]))/Math.LN2:Math.log1p(Math.max(0,fill))/Math.log1p(Number(model.scale[i]))):0;
  const knot=Number(knots[i]??1);
  const [lo,hi]=modelSlopes(model,i);
  const contrib=obs[i]?(lo*Math.min(z,knot)+hi*Math.max(0,z-knot)):0;
  const slope=obs[i]?(z>=knot?hi:lo):0;
  normalizedDemands[key]=z;activeSlopes[key]=slope;axisContributions[key]=contrib;localSensitivity[key]=slope;
  if(missing){imputed.push(key);imputedSum+=contrib;}else observedSum+=contrib;
  if(direct.has(key)){if(missing)sComplete=false;else{sSum+=z;sCount++;}}
 }
 const totalM=Object.values(localSensitivity).reduce((a,b)=>a+b,0);
 const marginalShareDefined=totalM>0;
 const marginalShares={};
 for(const key of model.features)marginalShares[key]=marginalShareDefined?localSensitivity[key]/totalM:null;
 const intercept=Number(model.parameters[0]||0);
 return {
  intercept,estimate:intercept+observedSum+imputedSum,normalizedDemands,activeSlopes,axisContributions,localSensitivity,marginalShares,
  marginalShareDefined,affIndependentDemandIndex:null,
  observedDemandContributionSum:observedSum,imputedPopulationContributionSum:imputedSum,imputedPopulationAxes:imputed
 };
}

function enrichPoint(result,model){
 if(result.normalizedDemands&&result.localSensitivity&&result.marginalShares&&result.observedDemandContributionSum!==undefined)return result;
 const calc=evaluateClient(result.features||{},model);
 const imputedSet=new Set(result.imputedPopulationAxes||calc.imputedPopulationAxes);
 let obsSum=0,impSum=0;
 for(const key of model.features){const c=Number((result.axisContributions||calc.axisContributions)[key]||0);if(imputedSet.has(key))impSum+=c;else obsSum+=c;}
 return {
  ...calc,...result,
  normalizedDemands:result.normalizedDemands||calc.normalizedDemands,
  activeSlopes:result.activeSlopes||calc.activeSlopes,
  localSensitivity:result.localSensitivity||calc.localSensitivity,
  marginalShares:result.marginalShares||calc.marginalShares,
  marginalShareDefined:result.marginalShareDefined??calc.marginalShareDefined,
  affIndependentDemandIndex:result.affIndependentDemandIndex!==undefined?result.affIndependentDemandIndex:calc.affIndependentDemandIndex,
  observedDemandContributionSum:result.observedDemandContributionSum??obsSum,
  imputedPopulationContributionSum:result.imputedPopulationContributionSum??impSum,
  imputedPopulationAxes:result.imputedPopulationAxes||calc.imputedPopulationAxes
 };
}

function buildCapabilityProfile(result,model){
 return ASPECT_META.map(meta=>{
  const raw=result.radarRaw?.[meta.key]??null;
  const near=raw!==null&&raw<=1e-12;
  const pct=near?null:percentileFromKnots(raw,model.presentation.quantiles[meta.key],model.presentation.percentileKnots);
  const physical=result.loadProfile?.[meta.key]||{};
  const members=model.features.filter(k=>model.groupMapping[k]===meta.key);
  const imputed=members.some(k=>result.imputedPopulationAxes.includes(k));
  return {...meta,...physical,is_near_zero:near,raw,pct,score:pct===null?null:pct/10,grade:near?'—':gradeFromPercentile(pct),imputed,
   sourceLabel:imputed?'分组贡献（包含训练期望）':'分组贡献（定数增量）'};
 });
}

async function formulas(){
 initTheme();
 const {default:katexModule}=await import(assetUrl('/vendor/katex/katex.mjs'));globalThis.katex=katexModule;
 const [catalog,model]=await Promise.all([api('/api/a/formulas'),api('/api/a/model')]);
 $('model-version').textContent=catalog.modelVersion||model.modelVersion;
 const intercept=catalog.intercept!==undefined?catalog.intercept:model.parameters[0];
 $('intercept').textContent=`截距 b = ${f(intercept,8)} · 参数、尺度与节点均读取自${pagesMode?'发布快照中的':'当前选中'}模型。`;
 for(const item of catalog.relation||[]){const card=node('section',undefined,'fcard');card.id=`f-${item.id}`;card.append(node('h2',item.title));for(const text of item.equations||[])card.append(equation(text));card.append(node('p',item.note));$('combination').append(card);}
 const params=Array.isArray(catalog.parameters)&&catalog.parameters.length?catalog.parameters:modelParametersFromBundle(model);
 for(const p of params){const tr=node('tr');for(const value of [names[p.key]||p.key,f(p.scale,6),f(p.fallback,6),f(p.knot,6),f(p.lowSlope,6),f(p.upperSlope,6),p.expectation?'AFF 条件期望':'训练总体回退'])tr.append(node('td',value));$('parameters').append(tr);}
 for(const item of catalog.aspects||[]){const card=node('section',undefined,'fcard');card.id=`f-${item.id}`;card.append(node('h2',item.title));for(const text of item.equations||[])card.append(equation(text));card.append(node('p',item.note));$('formula-cards').append(card);}
 $('formula-page').dataset.ready='true';
}

const ns='http://www.w3.org/2000/svg';
function svgNode(tag,attrs={},text){const el=document.createElementNS(ns,tag);for(const [key,value] of Object.entries(attrs))el.setAttribute(key,String(value));if(text!==undefined)el.textContent=text;return el;}

// Shared vector artwork keeps the inline badge and radar medal consistent.
export function goldMedal(){
 const svg=svgNode('svg',{viewBox:'0 0 40 46',class:'gold-medal','aria-hidden':'true',focusable:'false'});
 svg.append(svgNode('path',{d:'M9 22 6 43l9-4 5 6 3-22',fill:'#e7a844',stroke:'#a96322','stroke-width':1.2}),svgNode('path',{d:'m21 23 4 22 5-6 9 4-8-24',fill:'#f3c361',stroke:'#a96322','stroke-width':1.2}));
 svg.append(svgNode('circle',{cx:20,cy:18,r:16,fill:'#f5c953',stroke:'#bc8227','stroke-width':2}),svgNode('circle',{cx:20,cy:18,r:12.5,fill:'#ffe596',stroke:'#fff3bc','stroke-width':1.5}));
 svg.append(svgNode('path',{d:'m20 7 2.5 5 5.5.8-4 3.9.9 5.5-4.9-2.6-4.9 2.6.9-5.5-4-3.9 5.5-.8Z',fill:'#efb52c'}));
 for(const x of [16,24])svg.append(svgNode('circle',{cx:x,cy:22,r:1.1,fill:'#785124'}));
 svg.append(svgNode('path',{d:'M18 25q2 2 4 0',fill:'none',stroke:'#785124','stroke-width':1.2,'stroke-linecap':'round'}));
 for(const x of [12,28])svg.append(svgNode('ellipse',{cx:x,cy:24,rx:2.3,ry:1.4,fill:'#edaa80',opacity:.8}));
 return svg;
}
export function multiEvidence(point){
 // Unknown values must not turn into an award or an invented bonus.
 const bonus=point.bonusContribution??point.externalRaw?.bonus??point.axisContributions?.bonus_instant;
 const active=Number.isFinite(bonus)?bonus>0:[point.features?.multi,point.features?.multi_required].some(v=>Number.isFinite(v)&&v>0);
 return {active,bonus:Number.isFinite(bonus)?bonus:null};
}

async function analysis(){
 const [model,library]=await Promise.all([api('/api/a/model'),api('/api/a/charts')]);
 $('model-version').textContent=model.modelVersion;
 $('coverage').textContent=`覆盖 ${library.supported}/${library.total} 张谱面`;
 const charts=library.charts,buttons=new Map();
 const anomalyEffects=createAnomalyEffects($('result'));
 let selected='',sequence=0,point=null,trends=null,trendsUnavailable=false,currentSegments=[],activeSegmentIndex=-1,trendAxisTouched=false,previewEnvelope=null;
 for(const mode of ['normal','anomaly'])$('designant-'+mode).addEventListener('click',()=>{
  if(previewEnvelope)select(findChart(charts,selected),previewEnvelope,mode);
 });

 initTheme(()=>{
  if(point){renderProfile();renderTrend();if(currentSegments.length)renderTimelineSvg(currentSegments);}
 });

 for(const [id,values] of [['difficulty-filter',[...new Set(charts.map(c=>String(c.difficulty)))]],['quality-filter',[...new Set(charts.map(c=>c.qualityTier).filter(Boolean))]]]){
  for(const value of values.sort())$(id).append(new Option(qualityNames[value]||value,value));
 }
 const fragment=document.createDocumentFragment();
 for(const chart of charts){
  const button=node('button',undefined,`chart${chart.available?'':' unavailable'}`);
  button.type='button';button.dataset.id=chart.id;button.setAttribute('aria-current','false');
  const tierText=chart.qualityTier?` · ${qualityNames[chart.qualityTier]||chart.qualityTier}`:'';
  button.append(node('strong',chart.title),node('small',`${chart.difficulty} ${chart.level} · ${chart.available?'模型 A':(pagesMode?'暂无分析结果':'原分析页')}${tierText}`));
  button.addEventListener('click',()=>select(chart));
  buttons.set(chart.id,button);fragment.append(button);
 }
 $('library').append(fragment);

 function filterLibrary(){
  let count=0;const filters={query:$('search').value,coverage:$('coverage-filter').value,difficulty:$('difficulty-filter').value,quality:$('quality-filter').value};
  for(const chart of charts){const show=matchesChart(chart,filters);buttons.get(chart.id).hidden=!show;count+=show;}
  $('library-count').textContent=`显示 ${count} / ${charts.length} 张谱面`;
 }
 function markSelection(id){
  const old=buttons.get(selected);if(old){old.classList.remove('selected');old.setAttribute('aria-current','false');}
  selected=id;
  const current=buttons.get(id);if(current){current.classList.add('selected');current.setAttribute('aria-current','true');}
 }

 async function select(chart,payload,mode='normal'){
  if(!payload)anomalyEffects.setTheme(null);
  if(!chart){$('result').hidden=true;$('empty').hidden=true;error('匹配结果缺少谱面资料，请打开原分析页。','/legacy.html');return;}
  const token=++sequence;markSelection(chart.id);error('');$('empty').hidden=true;$('result').hidden=true;
  history.replaceState(null,'',pageUrl('/')+'?chart='+encodeURIComponent(selected));
  if(!chart.available){error('此谱面不在模型 A 的冻结输入中。',pagesMode?undefined:'/legacy.html?chart='+encodeURIComponent(selected));return;}
  $('empty').hidden=false;$('empty').textContent='正在读取预测…';
  try{
   const rawResult=payload||await api('/api/a/predict?id='+encodeURIComponent(selected));
   if(token!==sequence)return;
   previewEnvelope=rawResult;
   if(!anomalyPresentation(chart.id,mode,Boolean(rawResult.previews)).canSwitch)mode='normal';
   const chosen=previewPoint(rawResult,mode);
   history.replaceState(null,'',pageUrl('/')+'?chart='+encodeURIComponent(selected)+(rawResult.previews?'&mode='+mode:''));
   const enriched=enrichPoint(chosen,model);
   renderPoint(enriched,chart);
   await trace(enriched,token);
  }catch(e){if(token===sequence){$('empty').hidden=true;error(e.message,e.data?.legacyUrl);}}
 }

 window.addEventListener('resize',debounce(()=>{if(point)renderRadar(buildCapabilityProfile(point,model));},100));
 const hiddenProfileLayers=new Set();
 document.querySelectorAll('[data-toggle-layer]').forEach(button=>button.addEventListener('click',()=>{
  const layer=button.dataset.toggleLayer;
  hiddenProfileLayers.has(layer)?hiddenProfileLayers.delete(layer):hiddenProfileLayers.add(layer);
  button.setAttribute('aria-pressed',String(!hiddenProfileLayers.has(layer)));
  if(point)renderRadar(buildCapabilityProfile(point,model));
 }));
 function highlightProfile(key){
  const panel=$('attribute-bars').closest('.profile-panel');
  panel.classList.toggle('has-active-axis',Boolean(key));
  panel.querySelectorAll('[data-profile-axis]').forEach(el=>el.classList.toggle('is-active',el.dataset.profileAxis===key));
 }
 function bindProfileAxis(target,it){
  target.dataset.profileAxis=it.key;
  target.addEventListener('pointerenter',()=>highlightProfile(it.key));
  target.addEventListener('pointerleave',()=>highlightProfile(null));
  target.addEventListener('focus',()=>highlightProfile(it.key));
  target.addEventListener('blur',()=>highlightProfile(null));
 }
 function profileDetail(it){
  const rank=`#${it.raw_feature_rank??'—'}/${it.raw_feature_total??'—'}`;
  const value=`${it.key==='rhythm'?'原始节奏熵':'值'} ${f(it.raw_feature_value,4)}`;
  const top=it.raw_feature_total?` (前 ${f(100*it.raw_feature_rank/it.raw_feature_total,1)}%)`:'';
  return `物理 ${f(it.raw_feature_score,1)} (${it.raw_feature_grade??'—'}) · ${value} · ${rank}${it.key==='rhythm'?top:''}`;
 }
 function profileTooltip(it){
  return `${it.label}：${it.hint}。贡献 +${f(it.raw,3)} · ${it.is_near_zero?'当前区间未触发额外加分':`${f(it.score,1)}/10 (${it.grade??'—'})`}${it.imputed?' · 包含训练期望':''}。${profileDetail(it)}。`;
 }
 function renderRadar(items){
  const size=480,c=size/2,r=157,n=items.length,minRadiusRatio=.14;
  const displayWidth=Math.min(size,$('attribute-radar').clientWidth||size),labelScale=size/displayWidth;
  const pt=(i,ratio)=>{const a=-Math.PI/2+i*2*Math.PI/n;return [c+Math.cos(a)*r*ratio,c+Math.sin(a)*r*ratio];};
  const radius=score=>minRadiusRatio+(1-minRadiusRatio)*(score??0)/10;
  const svg=svgNode('svg',{viewBox:`0 0 ${size} ${size}`,role:'group','aria-label':'八维双层画像：实线为模型贡献分位，虚线为物理特征分位；内圈代表近零模型贡献'});
  const defs=svgNode('defs'),gradient=svgNode('radialGradient',{id:'load-gradient'});
  gradient.append(svgNode('stop',{offset:'0%','stop-color':'var(--radar-contrib-fill)','stop-opacity':.06}),svgNode('stop',{offset:'100%','stop-color':'var(--radar-contrib-fill)','stop-opacity':.32}));defs.append(gradient);svg.append(defs);
  const layer=(name)=>{const g=svgNode('g',{'data-layer-group':name});if(hiddenProfileLayers.has(name))g.style.display='none';svg.append(g);return g;};
  const zero=layer('zero');
  zero.append(svgNode('circle',{cx:c,cy:c,r:r*minRadiusRatio,fill:'var(--radar-zero-zone)',stroke:'var(--radar-outer)','stroke-dasharray':'2 3'}));
  for(const score of [null,2,6,9.5]){
   const ratio=score===null?minRadiusRatio:radius(score);
   (score===null?zero:svg).append(svgNode('polygon',{points:items.map((_,i)=>pt(i,ratio).join(',')).join(' '),fill:'none',stroke:'var(--radar-ring)','stroke-width':1,'data-grid':score===null?'near-zero':score}));
  }
  items.forEach((it,i)=>{const [x,y]=pt(i,1);const axis=svgNode('line',{x1:c,y1:c,x2:x,y2:y,stroke:'var(--radar-ring)','stroke-width':1,class:'radar-axis'});bindProfileAxis(axis,it);svg.append(axis);});
  const physical=items.map((it,i)=>pt(i,(it.raw_feature_score??0)/10));
  const pts=items.map((it,i)=>pt(i,radius(it.score)));
  const contrib=layer('contribution'),phys=layer('physical');
  contrib.append(svgNode('polygon',{points:pts.map(p=>p.join(',')).join(' '),fill:'url(#load-gradient)',stroke:'var(--radar-contrib-stroke)','stroke-width':2,'stroke-linejoin':'round','data-layer':'contribution'}));
  phys.append(svgNode('polygon',{points:physical.map(p=>p.join(',')).join(' '),fill:'none',stroke:'var(--radar-phys-stroke)','stroke-dasharray':'4 3','stroke-width':1.5,'stroke-linejoin':'round','data-layer':'physical'}));
  items.forEach((it,i)=>{
   const addTarget=(target,parent)=>{target.tabIndex=0;target.setAttribute('role','img');target.setAttribute('aria-label',profileTooltip(it));bindProfileAxis(target,it);attachProfileTooltip(target,profileTooltip(it));parent.append(target);};
   addTarget(svgNode('circle',{cx:physical[i][0],cy:physical[i][1],r:2.7,fill:'var(--radar-dot-ring)',stroke:'var(--radar-phys-stroke)','stroke-width':1.5,class:'radar-point physical-point'}),phys);
   addTarget(svgNode('circle',{cx:pts[i][0],cy:pts[i][1],r:4,fill:it.is_near_zero?'var(--radar-dot-ring)':'var(--radar-contrib-stroke)',stroke:'var(--radar-contrib-stroke)','stroke-width':1.5,'stroke-dasharray':it.is_near_zero?'2 2':'none',class:'radar-point contribution-point'}),contrib);
   const [labelX,labelY]=pt(i,1.2),x=Math.max(60*labelScale,Math.min(size-60*labelScale,labelX)),y=labelY-(i===2||i===6?22*labelScale:0),anchor='middle';
   const label=svgNode('g',{class:'radar-label'});
   label.append(svgNode('text',{x,y:y-3*labelScale,'text-anchor':anchor,'font-size':13*labelScale,'font-weight':800,fill:'var(--radar-label)'},`${it.label} ${it.grade??'—'}`),svgNode('text',{x,y:y+14*labelScale,'text-anchor':anchor,'font-size':12*labelScale,class:'radar-values',fill:'var(--muted)'},`${it.score===null?'—':f(it.score,1)} · 物 ${f(it.raw_feature_score,1)}`));
   addTarget(label,svg);
  });
  $('attribute-radar').replaceChildren(svg);
  highlightProfile(null);
  const award=multiEvidence(point);
  if(award.active){const medal=goldMedal();medal.setAttribute('x','435');medal.setAttribute('y','8');medal.setAttribute('width','32');medal.setAttribute('height','38');medal.prepend(svgNode('title',{},award.bonus===null?'多指谱面':`多指 Bonus +${f(award.bonus,4)}`));svg.append(medal);}
  const help=$('profile-help');if(!help.dataset.tooltip)attachProfileTooltip(help,PROFILE_POLICY);
 }

 function renderProfile(){
  if(!point)return;
  document.querySelectorAll('.profile-tooltip').forEach(el=>el.remove());
  const items=buildCapabilityProfile(point,model);
  renderRadar(items);
  const award=multiEvidence(point),badge=$('multi-bonus');badge.replaceChildren();badge.hidden=!award.active;
  if(award.active){badge.append(goldMedal(),node('span',award.bonus===null?'多指谱面':`多指 Bonus +${f(award.bonus,4)}`));badge.title=award.bonus===null?'此模型尚未提供独立多指 Bonus；奖章仅标示已有多指需求。':'已计入预测定数的多指增量';}
  const rank={S:6,A:5,B:4,C:3,D:2,F:1};
  const top=items.filter(it=>it.score!==null&&!it.imputed&&it.score>0).sort((a,b)=>((rank[b.grade]||0)-(rank[a.grade]||0))||(b.score-a.score)).slice(0,3);
  const tags=$('profile-tags');tags.replaceChildren();
  for(const it of top){
   const tag=node('span',undefined,'profile-tag');
   const dot=node('i');dot.style.background='var(--radar-contrib-stroke)';
   const grade=node('b',it.grade,'profile-tag-grade');grade.style.color=gradeColor(it.grade);
   tag.append(dot,document.createTextNode(it.label+' '),grade,document.createTextNode(` (${f(it.score,1)})`));
   tags.append(tag);
  }
  const bars=$('attribute-bars');bars.replaceChildren();
  for(const it of items){
   const row=node('div',undefined,'attribute-row');row.tabIndex=0;row.setAttribute('role','group');row.setAttribute('aria-label',it.label+'负荷');
   const name=node('span',undefined,'attribute-name');
   name.append(document.createTextNode(it.label));
   const grade=node('b',it.grade??'—',`attribute-grade grade-${it.grade??'none'}`);
   const track=node('div',undefined,'attribute-track');
   const fill=node('div',undefined,`attribute-fill${it.imputed?' imputed':''}`);
   fill.style.width=`${it.is_near_zero||it.score===null?0:it.score*10}%`;
   const marker=node('i',undefined,'physical-marker');
   marker.style.left=`${(it.raw_feature_score??0)*10}%`;
   marker.title=`物理 ${f(it.raw_feature_score,1)}/10`;
   track.append(fill,marker);
   const score=node('span',undefined,'attribute-score');score.append(node('strong',it.score===null?'—':f(it.score,1)));if(it.score!==null)score.append(node('small','/10'));
   const sub=node('div',undefined,'attribute-sub');
   const ledger=node('span',it.is_near_zero?'当前区间未触发额外加分':`贡献 +${f(it.raw,3)}${it.imputed?' · 含训练期望':''}`,'contribution-ledger');
   sub.append(ledger,node('span',profileDetail(it),'physical-detail'));
   attachProfileTooltip(row,profileTooltip(it));
   bindProfileAxis(row,it);
   row.append(name,grade,track,score,sub);
   bars.append(row);
  }
 }

const AXIS_COLORS={
 density:'#7acacc',occupation:'#64a8d1',trajectory:'#5ec4b6',rhythm:'#e2ca72',
 reading:'#84b9f3',multi_required:'#acb9c9',burst:'#ef917e',aim:'#c5a4ff',
 arc:'#70cdbf',coordination:'#ed94b8',multi:'#9aa8bd',multi_geometry:'#8fa2be',endurance:'#edb677'
};

function renderTerms(){
  if(!point)return;
  const sortByContrib=$('sort-by-contrib').checked,showZero=$('show-zero').checked;
  const params=modelParametersFromBundle(model);
  const paramMap=new Map(params.map(p=>[p.key,p]));
  const allRows=model.features.map(key=>{
   const missing=point.features[key]===null||point.features[key]===undefined;
   const contrib=Number(point.axisContributions[key]||0);
   const z=Number(point.normalizedDemands[key]||0);
   const sens=Number(point.localSensitivity[key]||0);
   const share=point.marginalShares[key];
   const p=paramMap.get(key)||{scale:1,fallback:0,knot:1,lowSlope:0,upperSlope:0};
   return {key,missing,contrib,z,sens,share,p,color:AXIS_COLORS[key]||'#c3a6fa'};
  });

  // 1) Render human-readable equation chips & stacked breakdown bar
  const posRows=[...allRows].filter(r=>r.contrib>1e-5).sort((a,b)=>b.contrib-a.contrib);
  const eq=$('calc-equation');eq.replaceChildren();
  const baseChip=node('span',undefined,'eq-chip eq-base');
  baseChip.append(document.createTextNode('基础起点 '),node('b',f(point.intercept,3)));
  eq.append(baseChip);
  const topChips=posRows.slice(0,5),restChips=posRows.slice(5);
  for(const r of topChips){
   eq.append(node('span','+','eq-op'));
   const chip=node('span',undefined,'eq-chip');
   const dot=node('i');dot.style.background=r.color;
   chip.append(dot,document.createTextNode(`${names[r.key]||r.key} `),node('b',`+${f(r.contrib,3)}`));
   eq.append(chip);
  }
  if(restChips.length){
   const restSum=restChips.reduce((s,r)=>s+r.contrib,0);
   eq.append(node('span','+','eq-op'));
   const chip=node('span',undefined,'eq-chip');
   chip.append(document.createTextNode(`其余 ${restChips.length} 项 `),node('b',`+${f(restSum,3)}`));
   eq.append(chip);
  }
  eq.append(node('span','=','eq-op'));
  const resChip=node('span',undefined,'eq-chip eq-result');
  resChip.append(document.createTextNode('预测定数 '),node('b',f(point.estimate,3)));
  eq.append(resChip);

  const posTotal=posRows.reduce((s,r)=>s+r.contrib,0)||1;
  const stack=$('calc-stack'),legend=$('calc-legend');
  stack.replaceChildren();legend.replaceChildren();
  for(const r of posRows){
   const pct=100*r.contrib/posTotal;
   const seg=node('div',undefined,'calc-seg');
   seg.style.width=`${pct.toFixed(2)}%`;
   seg.style.background=r.color;
   seg.title=`${names[r.key]||r.key}：+${f(r.contrib,3)}（占总加分 ${pct.toFixed(1)}%）`;
   stack.append(seg);
   const item=node('span',undefined,'calc-legend-item');
   const dot=node('i');dot.style.background=r.color;
   item.append(dot,document.createTextNode(`${names[r.key]||r.key} +${f(r.contrib,2)} (${pct.toFixed(0)}%)`));
   legend.append(item);
  }
  const top1=posRows[0];
  const normalizationText=model.normalization==='log1-ratio'?'log₂(1+x/尺度)':'ln(1+x)/ln(1+尺度)';
  $('calc-subtitle').textContent=top1
   ?`计算方式：先将各物理指标按对数刻度压缩为 z = ${normalizationText}，再按分段斜率累加加分。本谱最大加分项为「${names[top1.key]||top1.key}」（+${f(top1.contrib,2)}，占正加分 ${(100*top1.contrib/posTotal).toFixed(0)}%）。`
   :'由基础起点与各项难度加分直接累加得到最终预测定数。';

  // 2) Render detailed per-axis calculation table
  let rows=[...allRows];
  if(sortByContrib)rows.sort((a,b)=>b.contrib-a.contrib);
  if(!showZero)rows=rows.filter(r=>Math.abs(r.contrib)>=1e-5||r.missing);
  const maxC=Math.max(...allRows.map(r=>Math.abs(r.contrib)),1e-9);
  $('terms').replaceChildren();
  for(const r of rows){
   const tr=node('tr');tr.dataset.axis=r.key;
   if(Math.abs(r.contrib)<1e-5&&!r.missing)tr.classList.add('zero-row');
   const nameCell=node('td');
   const nameWrap=node('span',undefined,'axis-label-cell');
   const dot=node('i');dot.style.background=r.color;
   nameWrap.append(dot,formulaLink(r.key));
   nameCell.append(nameWrap);tr.append(nameCell);

   const rawCell=node('td');
   rawCell.append(
    document.createTextNode(r.missing?'未实测（按估算）':`原始 ${f(point.features[r.key],3)}`),
    node('span',`压缩刻度 z = ${f(r.z,3)}（基准 ${f(r.p.scale,2)}）`,'sub-num')
   );
   tr.append(rawCell);

   const exprCell=node('td',undefined,'formula-expr');
   const knot=Number(r.p.knot??1),lo=Number(r.p.lowSlope||0),hi=Number(r.p.upperSlope||0);
   if(Math.abs(lo)<1e-6&&Math.abs(hi)<1e-6){
    exprCell.textContent='当前模型该项权重为 0';
   }else if(r.z<=knot+1e-9){
    exprCell.append(document.createTextNode(`${f(lo,2)} × ${f(r.z,3)} = `),node('b',`+${f(r.contrib,3)}`));
   }else{
    const hiPart=Math.max(0,r.z-knot);
    exprCell.append(
     document.createTextNode(`低段 ${f(lo,2)}×${f(knot,2)} + 高段 ${f(hi,2)}×${f(hiPart,3)} = `),
     node('b',`+${f(r.contrib,3)}`)
    );
   }
   tr.append(exprCell);

   const cCell=node('td');const wrap=node('span',undefined,'contrib-cell');
   wrap.append(node('span',r.contrib>=0?`+${f(r.contrib,3)}`:f(r.contrib,3)));
   const bar=node('span',undefined,`contrib-bar${r.missing?' imputed':''}`);
   bar.style.width=`${Math.min(86,Math.max(0,86*Math.abs(r.contrib)/maxC))}px`;
   if(!r.missing)bar.style.background=r.color;
   wrap.append(bar);cCell.append(wrap);tr.append(cCell);

   const sensCell=node('td');
   const shareText=r.share===null?'边际占比：未定义':`边际占比 ${(100*r.share).toFixed(1)}%`;
   sensCell.append(document.createTextNode(`+${f(r.sens,3)} / 刻度`),node('span',shareText,'sub-num'));
   tr.append(sensCell);

   const srcCell=node('td');
   const badge=node('span',r.missing?'期望估算':direct.has(r.key)?'谱面直接':'实测手序',`badge ${r.missing?'badge-imputed':direct.has(r.key)?'badge-aff':'badge-hand'}`);
   srcCell.append(badge);tr.append(srcCell);
   $('terms').append(tr);
  }
 }

 function renderPoint(result,chart){
  point=result;$('empty').hidden=true;$('result').hidden=false;
  const presentation=anomalyPresentation(chart.id,result.previewMode,Boolean(previewEnvelope?.previews));
  const anomaly=presentation.modeAnomaly,hasPreviews=presentation.canSwitch;
  $('result').dataset.previewMode=result.previewMode||'normal';
  $('designant-panel').hidden=!hasPreviews;
  anomalyEffects.setTheme(presentation.themeKey);
  $('designant-mode-title').textContent=anomaly?'异象预览':'普通预览';
  $('designant-mode-note').textContent=anomaly?'本谱的 Designant 天键全部需要击打。':'本谱的 Designant 天键无需击打，不计入负荷。';
  for(const mode of ['normal','anomaly'])$('designant-'+mode).setAttribute('aria-pressed',String((result.previewMode||'normal')===mode));
  $('estimate-label').textContent=anomaly?'模型估计（无定数对照）':'预测定数';
  const badge=$('diff-badge');
  badge.textContent=`${chart.difficulty} ${chart.level}`;
  badge.className=`diff-badge ${chart.difficulty}`;
  $('chart-title').textContent=chart.title;
  $('chart-meta').textContent=chart.id;
  $('estimate').textContent=f(result.estimate,3);
  if(!presentation.officialComparable)$('official').textContent='异象预览 · 不对齐官方定数';
  else if(chart.official!=null){
   const diff=result.estimate-Number(chart.official);
   $('official').textContent=`官方 ${f(chart.official,1)}（差值 ${diff>=0?'+':''}${f(diff,2)}）`;
  }else $('official').textContent='';
  const q=result.quality,qEl=$('quality');
  qEl.className=`quality-line${q.usable?'':' quality-unreliable'}`;
  qEl.title=qualityDetails[q.tier]||'';
  qEl.textContent=`手序状态：${qualityNames[q.tier]||q.tier} · 覆盖 ${f(100*q.coverage,1)}% · ${q.usable?'实测手序指标已生效':'部分指标暂用期望插补'}`;
  const dens=result.groupedContributions?.density;
  $('density-kpi').textContent=dens!=null?`+${f(dens,3)} 定数`:'—';
  $('s-kpi').textContent=f(result.affIndependentDemandIndex,3);
  const obsPos=Math.max(0,Number(result.observedDemandContributionSum||0)),impPos=Math.max(0,Number(result.imputedPopulationContributionSum||0));
  const denom=obsPos+impPos||1;
  const obsPct=(100*obsPos/denom),impPct=(100*impPos/denom);
  $('split-bar').replaceChildren(
   Object.assign(node('div',undefined,'split-obs'),{style:`width:${obsPct.toFixed(1)}%`}),
   Object.assign(node('div',undefined,'split-imp'),{style:`width:${impPct.toFixed(1)}%`})
  );
  $('split-caption').textContent=`实测 ${obsPct.toFixed(0)}%（+${f(obsPos,2)}） · 插补 ${impPct.toFixed(0)}%（+${f(impPos,2)}）`;
  $('legacy-link').href='/legacy.html?chart='+encodeURIComponent(chart.key||selected);
  $('aff-link').href=result.affUrl;$('aff-link').download=selected.replaceAll(':','-')+'.aff';
  $('json-link').href=apiUrl('/api/a/predict?id='+encodeURIComponent(selected));$('json-link').download='prediction.json';
  $('trace-link').href=pagesMode?apiUrl('/api/a/explain?id='+encodeURIComponent(selected)):result.explanationUrl;$('trace-link').download=pagesMode?'explanation.json.gz':'explanation.json';
  renderProfile();
  renderTerms();
  if(!trendAxisTouched){
   const activeAxis=model.features.find(k=>Number(result.localSensitivity?.[k]||0)>1e-6);
   if(activeAxis)$('trend-axis').value=activeAxis;
  }
  $('accounting').textContent=`完整对账：基础起点 ${f(result.intercept,4)} + 实测指标加分 ${f(result.observedDemandContributionSum,4)} + 估算指标加分 ${f(result.imputedPopulationContributionSum,4)} = 预测定数 ${f(result.estimate,4)}`;
  $('unused').textContent=model.features.includes('endurance')?'耐力已按当前模型参数纳入定数回归。':'说明：耐力已在上方雷达图展示；默认仅展开产生加分的维度，可勾选右上角查看权重为 0 的维度。';
  $('s-index').textContent=`横轴 S = ${f(result.affIndependentDemandIndex,3)}（由谱面本身计算，不依赖最终预测定数）。${result.marginalShareDefined?'':'此谱当前总斜率为零，边际占比保持未定义。'}`;
  renderTrend();
  $('timeline').replaceChildren();$('segments').replaceChildren();$('segment-detail').hidden=true;$('trace-status').textContent='正在读取谱段…';
 }

 function renderTrend(){
  $('s-trend').replaceChildren();if(!point)return;
  const key=$('trend-axis').value,share=$('trend-metric').value==='share',field=share?'marginalShares':'localSensitivity';
  const barColor=cssVar('--accent','#c3a6fa'),hiColor=cssVar('--chart-highlight','#e8c872');
  const axisLine=cssVar('--line','#30303d'),scatter=cssVar('--chart-scatter','#5d6c7a'),cyan=cssVar('--cyan','#7acacc');
  if(trendsUnavailable){
   const rows=model.features.map(k=>({k,v:point[field][k]})).filter(r=>r.v!=null).sort((a,b)=>b.v-a.v);
   const ymax=Math.max(...rows.map(r=>r.v),1e-6);
   const svg=svgNode('svg',{viewBox:`0 0 900 ${Math.max(190,rows.length*22+30)}`,role:'img','aria-label':'当前谱面各轴局部敏感度'});
   rows.forEach((r,idx)=>{
    const y=18+idx*22,w=560*r.v/ymax;
    svg.append(svgNode('text',{x:8,y:y+12},names[r.k]||r.k),svgNode('rect',{x:150,y:y+2,width:Math.max(2,w),height:13,rx:4,fill:r.k===key?hiColor:barColor}),svgNode('text',{x:725,y:y+12},share?`${(100*r.v).toFixed(1)}%`:f(r.v,4)));
   });
   $('s-trend').append(svg);
   $('trend-note').textContent='当前运行进程未开启 /api/a/trends 分组接口，已自动展示本谱各轴局部敏感度。';
   return;
  }
  if(!trends)return;
  if(!trends.points.length){$('trend-note').textContent='没有完整 AFF 直接需求可用于 S 横轴。';return;}
  const valid=trends.points.filter(p=>p[field][key]!=null);
  const allX=trends.points.map(p=>p.S);
  const min=Math.min(...allX,point.affIndependentDemandIndex??Infinity),max=Math.max(...allX,point.affIndependentDemandIndex??0);
  const ymax=Math.max(...valid.map(p=>p[field][key]),...trends.groups.map(g=>g[field][key]??0),point[field][key]??0,1e-6);
  const x=s=>55+800*(s-min)/(max-min||1),y=v=>235-205*v/ymax;
  const svg=svgNode('svg',{viewBox:'0 0 900 272',role:'img','aria-label':`AFF 独立 S 横轴上的${names[key]||key}${share?'边际占比':'局部敏感度'}`});
  svg.append(svgNode('path',{d:'M55 15V235H865',fill:'none',stroke:axisLine}));
  for(const p of valid){const dot=svgNode('circle',{cx:x(p.S),cy:y(p[field][key]),r:2.5,fill:scatter,opacity:.65});dot.append(svgNode('title',{},`${p.chartId} · S ${f(p.S)} · ${f(p[field][key])}`));svg.append(dot);}
  const groups=trends.groups.filter(g=>g[field][key]!=null);
  svg.append(svgNode('polyline',{points:groups.map(g=>`${x(g.meanS)},${y(g[field][key])}`).join(' '),fill:'none',stroke:cyan,'stroke-width':3}));
  for(const g of groups){const dot=svgNode('circle',{cx:x(g.meanS),cy:y(g[field][key]),r:5,fill:cyan});dot.append(svgNode('title',{},`S ${f(g.lower)}–${f(g.upper)} · n=${g.count} · 均值 ${f(g[field][key])}`));svg.append(dot);}
  if(point.affIndependentDemandIndex!=null&&point[field][key]!=null)svg.append(svgNode('circle',{cx:x(point.affIndependentDemandIndex),cy:y(point[field][key]),r:7,fill:hiColor,stroke:cssVar('--card','#191922'),'stroke-width':2}));
  svg.append(svgNode('text',{x:55,y:252},f(min,2)),svgNode('text',{x:820,y:252},f(max,2)),svgNode('text',{x:385,y:266},'AFF 独立需求指数 S'),svgNode('text',{x:62,y:14},`${share?'边际占比':'局部敏感度 m'} · 上界 ${f(ymax,3)}`));
  $('s-trend').append(svg);
  $('trend-note').textContent=`青线为 S 分位组均值，金点为当前谱面，浅点为快照逐谱值。${share?'总边际为零的谱面不计入占比均值。':''}`;
 }

 function renderTimelineSvg(all){
  $('timeline').replaceChildren();
  const hasAllocation=all.some(s=>s.totalContribution!==null);
  const maximum=Math.max(...all.map(s=>s.totalContribution??0),1e-12);
  const start=Math.min(...all.map(s=>s.startMs)),end=Math.max(...all.map(s=>s.endMs)),span=end-start||1;
  const bar=cssVar('--chart-bar','#7acacc'),hi=cssVar('--chart-highlight','#e8c872'),line=cssVar('--line','#30303d');
  const svg=svgNode('svg',{viewBox:'0 0 900 118',role:'img','aria-label':hasAllocation?'按谱段分配的模型贡献':'冻结 Source 与接触证据时间线；逐段贡献未分配'});
  svg.append(svgNode('line',{x1:0,y1:98,x2:900,y2:98,stroke:line}));
  all.forEach((segment,idx)=>{
   const height=segment.totalContribution===null?16:84*segment.totalContribution/maximum;
   const rect=svgNode('rect',{x:900*(segment.startMs-start)/span,y:98-height,width:Math.max(1,900*(segment.endMs-segment.startMs)/span),height:Math.max(.5,height),fill:idx===activeSegmentIndex?hi:bar,'data-idx':idx});
   rect.append(svgNode('title',{},`${fmtTime(segment.startMs)}–${fmtTime(segment.endMs)} · ${segment.totalContribution===null?'Source / 接触证据，贡献未分配':`贡献 ${f(segment.totalContribution,4)}`}`));
   svg.append(rect);
  });
  svg.append(svgNode('text',{x:4,y:113},fmtTime(start)),svgNode('text',{x:432,y:113},fmtTime((start+end)/2)),svgNode('text',{x:852,y:113},fmtTime(end)));
  svg.addEventListener('click',e=>{const idx=e.target?.dataset?.idx;if(idx!==undefined)detail(all[Number(idx)],Number(idx));});
  $('timeline').append(svg);
 }

 for(const key of model.features)$('trend-axis').append(new Option(names[key]||key,key));
 $('trend-axis').addEventListener('change',()=>{trendAxisTouched=true;renderTrend();});
 $('trend-metric').addEventListener('change',renderTrend);
 $('sort-by-contrib').addEventListener('change',renderTerms);
 $('show-zero').addEventListener('change',renderTerms);
 api('/api/a/trends').then(data=>{trends=data;renderTrend();}).catch(()=>{trendsUnavailable=true;renderTrend();});

 async function trace(result,token){
  try{
   const envelope=await api(result.explanationUrl);if(token!==sequence)return;
   const explanation=previewPoint(envelope,result.previewMode||'normal');
   const all=explanation.allSegments||[];currentSegments=all;activeSegmentIndex=-1;
   if(!all.length){$('trace-status').textContent='无可用谱段';return;}
   renderTimelineSvg(all);
   for(const segment of explanation.segments||[]){
    const topAxis=Object.entries(segment.contributions||{}).sort((a,b)=>b[1]-a[1])[0];
    const topLabel=topAxis&&topAxis[1]>1e-6?`${names[topAxis[0]]||topAxis[0]}主导`:'';
    const button=node('button',undefined,'segment');button.type='button';
    button.append(node('span',`${fmtTime(segment.startMs)}–${fmtTime(segment.endMs)}`),node('small',segment.totalContribution===null?'动作证据 · 贡献未分配':`${topLabel} +${f(segment.totalContribution,3)}`));
    button.addEventListener('click',()=>{const idx=all.findIndex(s=>s.startMs===segment.startMs&&s.endMs===segment.endMs);detail(segment,idx);});
    $('segments').append(button);
   }
   $('trace-status').textContent=`${all.length} 段 · 总账已对账 ${f(explanation.accountedEstimate,6)}${explanation.segmentContributionsAvailable===false?'；逐段贡献未分配':''}`;
  }catch(e){if(token===sequence)$('trace-status').textContent='谱段读取失败：'+e.message;}
 }

 function detail(segment,idx=-1){
  const svg=$('timeline').querySelector('svg');
  const bar=cssVar('--chart-bar','#7acacc'),hi=cssVar('--chart-highlight','#e8c872');
  if(svg&&activeSegmentIndex>=0){const prev=svg.querySelector(`rect[data-idx="${activeSegmentIndex}"]`);if(prev)prev.setAttribute('fill',bar);}
  activeSegmentIndex=idx;
  if(svg&&idx>=0){const curr=svg.querySelector(`rect[data-idx="${idx}"]`);if(curr)curr.setAttribute('fill',hi);}
  const panel=$('segment-detail');panel.replaceChildren();panel.hidden=false;
  panel.append(node('h4',`谱段 ${fmtTime(segment.startMs)}–${fmtTime(segment.endMs)}（${f(segment.startMs/1000,2)}–${f(segment.endMs/1000,2)} 秒）`),
               node('p',`${segment.totalContribution===null?'本候选逐段贡献未分配':`分配贡献 ${f(segment.totalContribution,6)}`} · 手序依据 ${qualityNames[segment.traceReliability]||segment.traceReliability}`,'muted compact-note'));
  const list=node('dl');
  const entries=Object.entries(segment.contributions||{}).sort((a,b)=>b[1]-a[1]);
  for(const [key,value] of entries){
   const box=node('div',undefined,'dl-pair'),dt=node('dt');dt.append(formulaLink(key));box.append(dt,node('dd',f(value,5)));list.append(box);
  }
  panel.append(list);
  panel.append(node('h4',`接触与手指（${(segment.contacts||[]).length}）`));
  const table=node('table'),head=node('tr');['接触 ID','手指','开始（秒）','结束（秒）'].forEach(v=>head.append(node('th',v)));table.append(head);
  for(const c of segment.contacts||[]){const tr=node('tr');[c.id,c.finger,f(c.startMs/1000,3),f(c.endMs/1000,3)].forEach(v=>tr.append(node('td',v)));table.append(tr);}
  const wrap=node('div',undefined,'table-wrap');wrap.append(table);panel.append(wrap);
  const srcList=(segment.sources||[]).map(s=>typeof s==='string'?s:JSON.stringify(s));
  panel.append(node('h4',`Source 对象（${srcList.length}）`),node('p',srcList.join('、')||'无','compact-ids'));
  const jList=segment.judgments||[];
  panel.append(node('h4',`判定 ID（${jList.length}）`),node('p',jList.join('、')||'无','compact-ids'));
  const raw=node('details');raw.append(node('summary','原始 JSON'),node('pre',JSON.stringify(segment,null,2)));panel.append(raw);
 }

 $('search').addEventListener('input',debounce(filterLibrary));
 for(const id of ['coverage-filter','difficulty-filter','quality-filter'])$(id).addEventListener('change',filterLibrary);
 $('upload').addEventListener('change',async event=>{
  const input=event.target,file=input.files[0];if(!file)return;
  const token=++sequence;error('');
  try{
   const result=await api('/api/a/predict',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({aff:await file.text()})});
   if(token!==sequence)return;
   const chart=findChart(charts,result.chartId);await select(chart,result);
  }catch(e){if(token===sequence)error(e.message,e.status===422?e.data?.legacyUrl||'/legacy.html':null);}
  finally{input.value='';}
 });

 filterLibrary();
 const requested=new URLSearchParams(location.search).get('chart');
 const initial=findChart(charts,requested)||charts.find(c=>c.available);
 if(initial)await select(initial,undefined,new URLSearchParams(location.search).get('mode')==='anomaly'?'anomaly':'normal');
}

if(typeof document!=='undefined'){try{preparePages();if($('formula-page'))await formulas();else await analysis();}catch(e){error(e.message);}}
