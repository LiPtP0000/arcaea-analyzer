// Formula report: renders the reviewed explanation artifact of the active model.
import {renderFormula} from './math-renderer.mjs';
import {ASPECT_COLORS,FEATURE_LABELS,COMPONENT_LABELS} from './ui-constants.mjs';
const $=id=>document.getElementById(id);
const AXES=['burst','endurance','aim','arc','rhythm','coordination','multi','reading'];
const ORDER=['endurance','aim','coordination','arc','rhythm','reading','burst','multi'];
const f=(v,n=3)=>Number.isFinite(v)?v.toFixed(n):'—';
function node(tag,text,cls){const e=document.createElement(tag);if(text!==undefined)e.textContent=text;if(cls)e.className=cls;return e;}

function card(c,report,{color='#c5a4ff',number,chips=[]}={}){
  const article=node('article',undefined,'fcard');article.id='f-'+c.id;article.style.setProperty('--accent',color);
  const head=node('header',undefined,'fcard-head');
  if(number)head.append(node('span',number,'fcard-no'));
  head.append(node('h3',c.title));article.append(head);
  if(chips.length){const row=node('div',undefined,'chips');for(const [label,value] of chips){const chip=node('span',undefined,'chip');chip.append(node('i',label),node('b',value));row.append(chip);}article.append(row);}
  const math=node('div',undefined,'fcard-math');
  for(const eq of c.equations){const m=node('div');renderFormula(m,eq);math.append(m);}
  article.append(math);
  if(c.symbols){const list=node('dl',undefined,'formula-symbols');for(const [symbol,meaning] of c.symbols)list.append(node('dt',symbol),node('dd',meaning));article.append(list);}
  const qa=node('div',undefined,'qa');
  for(const [key,label,icon] of [['why','为什么这样算','?'],['parameters','参数从哪里来','θ'],['training','怎样训练','∇']]){
    const block=node('section',undefined,'qa-item qa-'+key);
    const h=node('h4');h.append(node('span',icon,'qa-icon'),document.createTextNode(label));
    block.append(h,node('p',report[c.id][key]));qa.append(block);
  }
  article.append(qa);
  if(c.note){const d=node('details',undefined,'fcard-note');d.append(node('summary','符号与实现细节'),node('p',c.note));article.append(d);}
  return article;
}

async function main(){
  const status=$('status');
  try{
    const bundle=await fetch('/api/model').then(r=>{if(!r.ok)throw Error('模型加载失败');return r.json();});
    const artifact=await fetch(`/data/reference/model-explanations/${encodeURIComponent(bundle.modelVersion)}.json`).then(r=>{if(!r.ok)throw Error('公式文件缺失');return r.json();});
    if(artifact.modelVersion!==bundle.modelVersion)throw Error('公式文件与模型版本不一致');
    const F=artifact.formulas,report=F.report;
    if(!report)throw Error('当前模型没有公式报告');
    const risk=bundle.predictor.method==='calibrated-risk',m=bundle.predictor.riskModel;
    const low=risk?{definition:AXES.map((feature,axis)=>({feature,axis})),reference:m.reference,parameters:[0,...m.parameters.slice(0,8)]}:bundle.predictor.lowModel,v=bundle.validation.ranking;
    $('measurement-count').textContent=risk?'基础密度 + 八项机制':`${low.definition.length} 个测量项`;
    $('training-cohort').textContent=`${bundle.training.charts} 张谱面，${bundle.training.songs} 首歌`;
    $('training-parameters').textContent=risk?`已有标注校准${bundle.training.formulaParameterCount?` ${bundle.training.formulaParameterCount} 个`:''}公式参数；冻结后，在全部 ${bundle.training.charts} 张上拟合 ${bundle.training.totalParameterCount??m.parameters.length} 个总分换算参数`:(bundle.training.charts?`最后在全部 ${bundle.training.charts} 张上拟合一次，共 ${low.parameters.length} 个参数`:'总分尚未拟合；先完成开发锚点确认。');
    if(risk){
      const steps=document.querySelectorAll('.pipeline li');steps[3].replaceChildren(node('b','固定单位'),node('span',m.total.fatigueNormalization==='raw'?'七项用人工单位，耐力用容量比例':'机制强度 ÷ 人工参考'));steps[4].replaceChildren(node('b','执行风险'),node('span','局部机制 + 历史疲劳交互'));steps[5].replaceChildren(node('b','估计定数'),node('span','共同正参数对数映射'));
      const scope=document.querySelector('#limits .good ul');scope.replaceChildren(...['使用固定的高分稳定执行参考；输入是单张AFF与固定显示条件。','强度与累计负担分开显示；单项等效定数排除基础密度，不能相加。','基础密度在八轴外单列，耐力只描述历史疲劳造成的增量。','同一可行执行计划用于全部机制；多指分类与多指难度评分分开。'].map(t=>node('li',t)));
      $('limits-list').replaceChildren(...['已有标注校准机制公式，官方标签拟合总分换算。','官方误差按歌曲分组留出，社区标签在拟合完成后用于诊断。','评级与参考单位随模型冻结，新增谱面不改变旧分数。','图中配比是固定其他输入时的局部敏感度；零总变化率时占比不显示。'].map(t=>node('li',t)));
    }
    const stats=bundle.diagnostics?.contributions;
    if(stats)$('contribution-summary').textContent=`本库耐力贡献占比中位数 ${(stats.enduranceMedianShare*100).toFixed(1)}%，为最大贡献的谱面占比 ${(stats.enduranceLargestFraction*100).toFixed(1)}%。`;
    if(bundle.endurance&&bundle.predictor.method!=='local-counterfactual'){const e=F.aspects.find(a=>a.id==='endurance');e.symbols=[['r_h','2 秒窗内的每手接触动作率，单位为每秒。'],['n_h','已确认且去重后的持续占用手指数。'],['F_h','每手的指数累积状态；休息时自然衰减。'],['τ',`模型选定的累积／恢复时间常数 ${bundle.endurance.tauSeconds} 秒。`]];}
    $('stat-model').textContent=bundle.modelVersion;$('stat-charts').textContent=String(v.n);
    const community=bundle.validation.community;if(risk&&community?.n){$('training-parameters').textContent+=`；社区诊断 MAE ${f(community.mae)}（${community.n}张，仅在拟合后读取）`;}
    $('stat-mae').textContent=f(v.mae);$('stat-rho').textContent=f(v.spearman);if($('limit-mae'))$('limit-mae').textContent=f(v.mae,2);
    $('model-download').href=`/api/model?model=${encodeURIComponent(bundle.modelVersion)}`;
    const slope={};low.definition.forEach((d,i)=>{slope[d.feature]=low.parameters[i+1];});
    const byId=Object.fromEntries(F.relation.map(c=>[c.id,c]));
    $('cards-preprocess').append(card(byId.extraction,report,{number:'1.1'}));
    const aspects=Object.fromEntries(F.aspects.map(a=>[a.id,a]));
    ORDER.forEach((id,i)=>{
      const a=aspects[id],features=low.definition.filter(d=>AXES[d.axis]===id).map(d=>d.feature);
      const chips=features.map(k=>[COMPONENT_LABELS[k]??FEATURE_LABELS[k]??k,(risk?'w = ':'β = ')+f(slope[k])]);
      $('cards-aspects').append(card(a,report,{color:ASPECT_COLORS[id],number:`2.${i+1}`,chips}));
      const li=node('li');const link=node('a',a.title);link.href='#f-'+id;li.append(link);$('toc-aspects').append(li);
    });
    ['normalization','component-curves','final-map','axis-equivalents','environment'].filter(id=>byId[id]).forEach((id,i)=>$('cards-model').append(card(byId[id],report,{number:`3.${i+1}`})));
    $('cards-shares').append(card(byId.sensitivity,report,{number:'4.1'}));
    const body=$('param-table').tBodies[0];
    low.definition.forEach((d,i)=>{const tr=node('tr');const axis=node('td');const dot=node('i',undefined,'dot');dot.style.background=ASPECT_COLORS[AXES[d.axis]];axis.append(dot,document.createTextNode(FEATURE_LABELS[AXES[d.axis]]));
      tr.append(axis,node('td',COMPONENT_LABELS[d.feature]??FEATURE_LABELS[d.feature]??d.feature),node('td',f(low.reference[d.feature],4)),node('td',f(low.parameters[i+1],4)));body.append(tr);});
    $('intercept-note').textContent=risk?`基础密度系数固定为1，响应指数 ${f(m.total.densityCurvature==='independent'?m.parameters[20]:m.total.densityCurvature==='shared'?m.parameters[13]:1,4)}；复合系数 ${f(m.parameters[8],4)}，风险幂 ${f(m.parameters[9],4)}，${m.total.curvatureMode==='per-axis'?(m.total.multiResponse==='presence-severity'?'各项响应参数（第6项为多指强度／类别代价比） ':m.total.mechanismResponse==='anchor-spline'?'各项三段斜率比 ':m.total.mechanismResponse==='anchored-hinge'?'参考外／内斜率比 ':'分项曲率 ')+m.parameters.slice(13,m.total.mechanismResponse==='anchor-spline'?34:20).map(x=>f(x,4)).join(' / '):'共同曲率 '+f(m.parameters[13],4)}；定数映射 a=${f(m.parameters[10],6)}、b=${f(m.parameters[11],6)}；持续控制风险换算 ${f(m.parameters[12],4)}。`:`截距 = ${f(low.parameters[0],4)}。${bundle.predictor.method==='local-counterfactual'?'局部无疲劳基准评分 + 疲劳开关增量 + 截距，再应用训练范围下界。':'各项贡献加截距，再应用模型的刻度修正。'}`;
    const bands=$('band-table').tBodies[0];let worstLow=null,worstHigh=null;
    for(const b of v.bands){const bias=b.predicted-b.actual;const tr=node('tr');
      tr.append(node('td',b.band===7?'7.x':`${b.band}.x`),node('td',String(b.count??b.n)),node('td',f(b.actual,2)),node('td',f(b.predicted,2)));
      const cell=node('td',(bias>=0?'+':'')+f(bias,2),bias>=0?'pos':'neg');tr.append(cell);bands.append(tr);
      if(b.band>=8&&(worstLow===null||b.band<worstLow.band))worstLow={band:b.band,bias};if(worstHigh===null||b.band>worstHigh.band)worstHigh={band:b.band,bias};}
    if(worstLow&&worstHigh&&$('limit-bias'))$('limit-bias').textContent=`${worstLow.band}.x 平均偏${worstLow.bias>=0?'高':'低'} ${f(Math.abs(worstLow.bias),2)}，${worstHigh.band}.x 平均偏${worstHigh.bias>=0?'高':'低'} ${f(Math.abs(worstHigh.bias),2)}（见上方分段表）。`;
    const n=document.querySelectorAll('.katex-display').length;
    document.querySelector('main').dataset.ready='true';document.querySelector('main').dataset.formulas=String(n);
    status.textContent=`共 ${n} 个公式 · 参数来自 ${bundle.modelVersion}`;
    observe();
  }catch(error){status.textContent='公式报告加载失败：'+error.message;status.classList.add('error');}
}

function observe(){
  const links=[...document.querySelectorAll('.toc a')];const map=new Map(links.map(a=>[a.getAttribute('href').slice(1),a]));
  const io=new IntersectionObserver(entries=>{for(const e of entries)if(e.isIntersecting){links.forEach(a=>a.classList.remove('active'));map.get(e.target.id)?.classList.add('active');}},{rootMargin:'-20% 0px -70% 0px'});
  for(const id of map.keys()){const el=document.getElementById(id);if(el)io.observe(el);}
}
main();
