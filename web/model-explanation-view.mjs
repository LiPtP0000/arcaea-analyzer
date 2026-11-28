import {FEATURE_NAMES,ASPECT_COLORS,COMPONENT_LABELS} from './ui-constants.mjs';
import {FEATURE_LABELS} from './feature-labels.mjs';
import {renderFormula} from './math-renderer.mjs';
const $=id=>document.getElementById(id),cache=new Map();let generation=0,lastModel=null,focus=null,artifact=null,current=null;
const node=(tag,text)=>{const n=document.createElement(tag);if(text!==undefined)n.textContent=text;return n;};
const svg=(tag,attrs={})=>{const n=document.createElementNS('http://www.w3.org/2000/svg',tag);for(const[k,v]of Object.entries(attrs))n.setAttribute(k,v);return n;};
const pct=x=>(100*x).toFixed(1)+'%';
function renderCards(root,cards){root.replaceChildren();for(const [i,card]of cards.entries()){
 const article=node('article');article.className='math-card';article.dataset.formula=card.id;article.style.setProperty('--formula-color',ASPECT_COLORS[card.id]??'#c5a4ff');
 const head=node('div');head.className='math-card-head';const number=node('span',String(i+1).padStart(2,'0')),title=node('h3',card.title);head.append(number,title);article.append(head);
 for(const equation of card.equations){const math=node('div');renderFormula(math,equation);article.append(math);}if(card.speedCurve)article.append(speedCurve(card.speedCurve));article.append(node('p',card.note));root.append(article);
}}
function speedCurve(points){
 const s=svg('svg',{viewBox:'0 0 480 180',role:'img','aria-label':'爆发速度倍率：200门槛，225为1，以上对数缓增'}),x=b=>42+(b-150)/450*420,y=w=>145-w/1.5*125;
 const label=(t,a,b)=>{const n=svg('text',{x:a,y:b,fill:'#aaa2b9','font-size':12});n.textContent=t;s.append(n);};
 for(const v of [0,.5,1,1.5]){s.append(svg('line',{x1:42,x2:462,y1:y(v),y2:y(v),stroke:'#ffffff18'}));label(v,8,y(v)+4);}
 for(const b of [200,225,300,450,600])label(b,x(b)-10,167);
 s.append(svg('path',{d:points.map((p,i)=>(i?'L':'M')+x(p.bpm)+','+y(p.weight)).join(' '),fill:'none',stroke:'#ef917e','stroke-width':2.5}));s.append(svg('line',{x1:x(225),x2:x(225),y1:20,y2:145,stroke:'#cab4ee','stroke-dasharray':'3 4'}));label('225 BPM = 1',x(225)+6,20);s.style.width='100%';return s;
}
function graph(){
 const host=$('model-weight-graph');host.replaceChildren();if(!artifact)return;
 const mobile=host.clientWidth<500,W=mobile?450:960,H=mobile?300:330,left=mobile?44:50,right=20,top=22,bottom=42,span=W-left-right,height=H-top-bottom;
 const valid=artifact.bins.filter(b=>b.shares),min=Math.min(35,...artifact.bins.map(b=>b.start),Math.floor((current?.demandIndex??35)/5)*5),max=Math.max(100,...artifact.bins.map(b=>b.end),Math.ceil((current?.demandIndex??100)/5)*5),x=s=>left+(s-min)/(max-min)*span,y=p=>top+(1-p)*height;
 const chart=svg('svg',{viewBox:`0 0 ${W} ${H}`,role:'img','aria-label':focus?`${FEATURE_LABELS[focus]}局部敏感度与AFF需求的分布`:'八项配比随AFF需求的参考谱面分组趋势'}),description=svg('desc');description.textContent='横轴为独立AFF需求指数S，纵轴为局部边际占比。同一S下可有不同配比；连线是5点S分组均值。';chart.append(description);
 const text=(value,xx,yy,attrs={})=>{const n=svg('text',{x:xx,y:yy,fill:'#a9a4b9','font-size':mobile?14:11,...attrs});n.textContent=value;chart.append(n);};
 for(const p of [0,.25,.5,.75,1]){chart.append(svg('line',{x1:left,x2:W-right,y1:y(p),y2:y(p),stroke:'#ffffff12'}));text(pct(p),left-9,y(p)+4,{'text-anchor':'end'});}
 for(let s=Math.ceil(min/10)*10;s<=max;s+=10)text(s,x(s),H-21,{'text-anchor':'middle'});
 text('AFF 需求指数 S',W-right,H-3,{'text-anchor':'end'});
 if(focus){
  for(const p of artifact.points.filter(p=>p.shares)){const dot=svg('circle',{cx:x(p.demandIndex),cy:y(p.shares[focus]),r:2.7,fill:ASPECT_COLORS[focus],opacity:.34}),title=svg('title');title.textContent=`${p.title} ${p.difficulty} · S ${p.demandIndex.toFixed(1)} · ${pct(p.shares[focus])}`;dot.append(title);chart.append(dot);}
  chart.append(svg('path',{d:valid.map((b,i)=>(i?'L':'M')+x(b.center)+','+y(b.shares[focus])).join(' '),fill:'none',stroke:ASPECT_COLORS[focus],'stroke-width':3}));
 }else{
  const lower=valid.map(()=>0);
  for(const k of FEATURE_NAMES){const upper=lower.map((v,i)=>v+valid[i].shares[k]),d=[...valid.map((b,i)=>(i?'L':'M')+x(b.center)+','+y(upper[i])),...valid.map((b,j)=>{const i=valid.length-1-j;return 'L'+x(valid[i].center)+','+y(lower[i]);}),'Z'].join(' ');chart.append(svg('path',{d,fill:ASPECT_COLORS[k],opacity:.8,stroke:'#11111b','stroke-width':.5}));for(let i=0;i<lower.length;i++)lower[i]=upper[i];}
 }
 const marker=svg('line',{x1:left,x2:left,y1:top,y2:H-bottom,stroke:'#ffffffaa','stroke-dasharray':'3 5',visibility:'hidden','pointer-events':'none'});chart.append(marker);
 for(const bin of artifact.bins){const target=svg('rect',{x:x(bin.start),y:top,width:x(bin.end)-x(bin.start),height,fill:'transparent',tabindex:0,role:'button','aria-label':`S ${bin.start}至${bin.end}，${bin.n}张有效参考谱`});
  const select=()=>{marker.setAttribute('x1',x(bin.center));marker.setAttribute('x2',x(bin.center));marker.setAttribute('visibility','visible');$('weight-bin-detail').textContent=`S ${bin.start}～${bin.end} · ${bin.n}/${bin.total} 张有可定义的边际占比${bin.shares?' · '+FEATURE_NAMES.map(k=>FEATURE_LABELS[k]+' '+pct(bin.shares[k])).join(' / '):' · 不分配虚构占比'}`;};target.addEventListener('pointerenter',select);target.addEventListener('focus',select);target.addEventListener('click',select);chart.append(target);
 }
 if(current){const cx=x(Math.max(min,Math.min(max,current.demandIndex)));chart.append(svg('line',{x1:cx,x2:cx,y1:top,y2:H-bottom,stroke:'#fff','stroke-width':1.5,'stroke-dasharray':'7 5','pointer-events':'none'}));text('当前谱面',cx+6,top+12,{fill:'#fff'});if(focus&&current.shares)chart.append(svg('circle',{cx,cy:y(current.shares[focus]),r:5,fill:ASPECT_COLORS[focus],stroke:'#fff','stroke-width':2,'pointer-events':'none'}));}
 host.append(chart);
 for(const button of $('weight-legend').querySelectorAll('button'))button.setAttribute('aria-pressed',String(button.dataset.axis===(focus??'')));
}
function renderCurrent(){
 const host=$('current-model-shares');host.replaceChildren();if(!current)return;
 $('model-current-demand').textContent=`本谱 S=${current.demandIndex.toFixed(2)} · ${{'direct':'当前评分模型','learned-low':'低档曲线分支','preserved-middle':'保留中档分支','learned-upper':'上位曲线分支'}[current.branch]??'原高档分支'}`;
 if(!current.shares){host.append(node('p','本谱各项的局部变化率都为 0，无法计算占比。'));return;}
 for(const k of FEATURE_NAMES){const item=node('div');item.className='current-share';item.style.setProperty('--axis-color',ASPECT_COLORS[k]);const label=node('span',FEATURE_LABELS[k]),bar=node('i'),value=node('b',pct(current.shares[k]));bar.style.width=pct(current.shares[k]);item.append(label,bar,value);host.append(item);}
}
function renderParameters(bundle){
 if(bundle.predictor.method==='calibrated-risk'){
  const m=bundle.predictor.riskModel,spline=m.total.mechanismResponse==='anchor-spline',multiPresence=m.total.multiResponse==='presence-severity',hinge=m.total.mechanismResponse==='anchored-hinge',table=node('table');table.className='formula-table';
  const head=node('tr');for(const text of ['要素','人工锚点单位','总分换算系数',spline?'三段斜率比':hinge?'参考外／内斜率比':multiPresence?'响应参数':'曲率'])head.append(node('th',text));table.append(head);
  FEATURE_NAMES.forEach((k,i)=>{const row=node('tr'),curve=i===1?'—':multiPresence&&i===6?'ρ='+m.parameters[18].toFixed(4):spline?m.parameters.slice(13+3*(i===0?0:i-1),16+3*(i===0?0:i-1)).map(v=>v.toFixed(4)).join(' / '):m.parameters[m.total.curvatureMode==='per-axis'?13+(i===0?0:i-1):13].toFixed(4);for(const text of [FEATURE_LABELS[k],m.reference[k].toFixed(6),m.parameters[i].toFixed(4),curve])row.append(node('td',text));table.append(row);});
  const p=m.parameters;$('model-curve-parameters').replaceChildren(table,node('p',`密度响应指数 δ=${(m.total.densityCurvature==='independent'?p[20]:m.total.densityCurvature==='shared'?p[13]:1).toFixed(4)}；复合系数 λ=${p[8].toFixed(4)}；风险幂 p=${p[9].toFixed(4)}；${m.total.curvatureMode==='per-axis'?(spline?'各项正斜率比见表；归一节点0、0.05、1、2':hinge?'参考外／内斜率比见表':'各项曲率见表'):'共同曲率 '+p[13].toFixed(4)}；定数映射 a=${p[10].toFixed(6)}、b=${p[11].toFixed(6)}；每秒持续控制相当于 ${p[12].toFixed(4)} 次按压的风险单位。耐力行使用疲劳响应系数 κ。`));return;
 }
 const low=bundle.predictor.lowModel,table=node('table');table.className='formula-table';const head=node('tr');for(const text of ['要素','固定参考 r','分段起点 z → 斜率'])head.append(node('th',text));table.append(head);
 const names=bundle.predictor.method==='simple-additive'?[...new Set(low.definition.map(d=>d.feature))]:[...FEATURE_NAMES,...(low.components??[])];
 for(const k of names){const row=node('tr'),reference=node('td',low.reference[k].toFixed(6));reference.title=String(low.reference[k]);row.append(node('td',COMPONENT_LABELS[k]??FEATURE_LABELS[k]),reference,node('td',low.definition.flatMap((d,i)=>(d.feature??FEATURE_NAMES[d.axis])===k?[`${d.start.toFixed(4)} → ${low.parameters[i+1].toFixed(4)}`]:[]).join('；')));table.append(row);}
 $('model-curve-parameters').replaceChildren(table);
 if(low.lowerAnchor)$('model-curve-parameters').append(node('p',`低端刻度：冻结输入 ${low.lowerAnchor.input.toPrecision(15)} → 7.0；8 → 8；8及以上恒等。端点取自训练集 7.x 谱面的最低估计。`));
 if(low.upperCalibration?.knots){const caption=node('p','单调校准节点：中间分数 → 校准值'),knots=node('table');knots.className='formula-table';for(const q of low.upperCalibration.knots){const row=node('tr');row.append(node('td',q.input.toFixed(4)),node('td',q.output.toFixed(6)));knots.append(row);}$('model-curve-parameters').append(caption,knots);}
}
function renderValidation(){
 const host=$('model-validation-bands');if(!host||!artifact.validation)return;host.replaceChildren();const v=artifact.validation;
 host.append(node('p',`拟合 MAE 为全量拟合误差；留出 MAE 为该谱所在歌曲不参与训练时的误差。平均偏差为估计减标签，正值偏高，负值偏低；7.x按[7,8]区间计算。各项公式由标注校准，官方定数拟合总分换算。`));
 const table=node('table');table.className='formula-table';const head=node('tr');for(const text of ['官方区间','谱面数','拟合MAE','留出MAE','留出平均偏差'])head.append(node('th',text));table.append(head);
 for(const b of v.bands){const row=node('tr');for(const text of [b.to===99?`${b.from}及以上`:`${b.from}～${b.to}`,b.n,b.fitMae.toFixed(3),b.mae.toFixed(3),Number.isFinite(b.bias)?`${b.bias>=0?'+':''}${b.bias.toFixed(3)}`:'—'])row.append(node('td',text));table.append(row);}host.append(table);
}
export async function renderModelExplanation(bundle,scored){
 const root=$('model-explanation');if(!root||!bundle||!scored)return;const token=++generation;
 try{
  if(!cache.has(bundle.modelVersion))cache.set(bundle.modelVersion,fetch(`/data/reference/model-explanations/${encodeURIComponent(bundle.modelVersion)}.json`).then(r=>{if(!r.ok)throw Error('数学说明文件缺失');return r.json();}));
  const data=await cache.get(bundle.modelVersion);if(token!==generation)return;
  if(data.modelVersion!==bundle.modelVersion)throw Error('数学说明与所选模型不匹配');
  if(token!==generation)return;artifact=data;current=scored.sensitivity;
  if(lastModel!==bundle.modelVersion){
    $('model-explanation-version').textContent=bundle.modelVersion;$('model-graph-caption').textContent=`${data.cohort} 张参考谱面 · S 每 5 点一组 · 折线为各组均值${bundle.predictor.method==='calibrated-risk'?'；基础密度不计入八项敏感度占比':''}`;
    if($('model-relation-formulas'))renderCards($('model-relation-formulas'),data.formulas.relation);if($('model-aspect-formulas'))renderCards($('model-aspect-formulas'),data.formulas.aspects);renderParameters(bundle);renderValidation();
    const legend=$('weight-legend');legend.replaceChildren();for(const k of ['',...FEATURE_NAMES]){const button=node('button',k?FEATURE_LABELS[k]:'全部');button.type='button';button.dataset.axis=k;if(k)button.style.setProperty('--axis-color',ASPECT_COLORS[k]);button.addEventListener('click',()=>{focus=k||null;graph();});legend.append(button);}
    $('model-explanation-download').href=`/api/model?model=${encodeURIComponent(bundle.modelVersion)}`;lastModel=bundle.modelVersion;
  }
  root.dataset.model=bundle.modelVersion;root.dataset.ready='true';$('model-explanation-status').textContent='当前模型的图表与公式';renderCurrent();graph();
 }catch(error){if(token!==generation)return;root.dataset.ready='false';$('model-explanation-status').textContent='数学说明暂不可用：'+error.message;}
}

let resizeFrame;window.addEventListener('resize',()=>{cancelAnimationFrame(resizeFrame);resizeFrame=requestAnimationFrame(()=>{if(artifact)graph();});});
