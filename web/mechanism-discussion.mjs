import {player} from './reference-player.mjs';
import {request} from './ui-api.mjs';
const $=id=>document.getElementById(id),query=new URLSearchParams(location.search);
let charts=[],dispose=()=>{},generation=0;const affCache=new Map();
const node=(tag,text)=>{const e=document.createElement(tag);if(text!==undefined)e.textContent=text;return e;};
function describe(event){
 const kind=event.kind??event.type;
 const name={ground:'地键',tap:'地键',sky:'空中点击',arctap:'空中点击',hold:'长条落指',arc:'Arc起始'}[kind]??kind??'动作';
 if(kind==='ground'&&Number.isFinite(event.x)){const lane=Math.round(2*event.x+1.5);return lane>=1&&lane<=4?`地键${lane}`:`${lane<1?'左':'右'}外侧地键`;}
 return Number.isFinite(event.x)?`${name}（x=${event.x.toFixed(2)}）`:name;
}
function handTable(payload,begin,end){
 const events=(payload.result.execution.contactEvents??payload.result.execution.actions).filter(e=>e.time>=begin&&e.time<=end&&e.hand!==null);
 const groups=[];for(const e of [...events].sort((a,b)=>a.time-b.time)){
  if(!groups.length||e.time-groups.at(-1).time>2)groups.push({time:e.time,L:[],R:[]});
  const hand=e.hand??(e.finger%2===0?'L':'R');if(hand==='L'||hand==='R')groups.at(-1)[hand].push(describe(e));
 }
 $('hand-events').replaceChildren();for(const g of groups){const row=node('tr');row.append(node('td',`${(g.time/1000).toFixed(3)} s`),node('td',g.L.join('、')||'—'),node('td',g.R.join('、')||'—'));$('hand-events').append(row);}
 const count=h=>payload.result.execution.actions.filter(e=>e.hand===h&&e.time>=begin&&e.time<=end).length;
 $('plan-summary').textContent=`本段点击动作：左手 ${count('L')} 次，右手 ${count('R')} 次。下表另列长条头、Arc起始等接触，供核对完整分手。`;
 $('plan').hidden=false;
}
async function analysis(chart){
 if(!affCache.has(chart.id)){
  const response=await fetch('/api/chart?key='+encodeURIComponent(chart.key));if(!response.ok)throw Error('读取谱面失败');
  affCache.set(chart.id,await response.text());if(affCache.size>2)affCache.delete(affCache.keys().next().value);
 }
 // Reacquire the analysis ID: another open chart can evict the server cache.
 return request('/api/v1/analyses',{aff:affCache.get(chart.id),options:{}});
}
async function load(event){
 event?.preventDefault();const epoch=++generation,chart=charts.find(c=>c.id===$('chart').value);
 if(!chart)return;
 const begin=Number($('start').value)*1000,end=Number($('end').value)*1000;
 if(!Number.isFinite(begin)||!Number.isFinite(end)||begin<0||end<=begin||end-begin>30000){$('error').textContent='请选择0—30秒长的有效片段。';$('error').hidden=false;return;}
 $('error').hidden=true;$('status').textContent='正在准备片段…';$('load').disabled=true;dispose();$('players').replaceChildren();$('plan').hidden=true;
 try{
  const payload=await analysis(chart);if(epoch!==generation)return;
  const pair=charts.find(c=>c.id===query.get('compare')),panels=[{chart,payload,begin,end}];
  if(pair){const other=await analysis(pair);if(epoch!==generation)return;panels.push({chart:pair,payload:other,begin:Number(query.get('compareStart'))*1000,end:Number(query.get('compareEnd'))*1000});}
  const cleanups=[];dispose=()=>cleanups.forEach(f=>f());$('players').classList.toggle('has-comparison',panels.length>1);
  for(const panel of panels){
   const {chart:meta,payload:data,begin:lo,end:hi}=panel;
   if(!Number.isFinite(lo)||!Number.isFinite(hi)||lo<data.chart.start||hi>data.chart.end||hi<=lo||hi-lo>30000)throw Error(`片段应在 ${(data.chart.start/1000).toFixed(2)}—${(data.chart.end/1000).toFixed(2)} 秒内，且不超过30秒。`);
   const reference={title:meta.title,difficulty:meta.difficulty,startMs:lo,endMs:hi};
   cleanups.push(player($('players'),reference,async time=>{const r=await request('/api/v1/scenes',{analysisId:data.analysisId,time,start:lo,end:hi,quarterLines:true});return {...r,unsupportedDisplay:data.chart.parsed.events.some(e=>['camera','scenecontrol'].includes(e.kind))};}));
  }
  handTable(payload,begin,end);$('status').textContent='片段已载入。可拖动时刻、循环播放，并展开模型分手。';
  const url=new URL(location.href);url.searchParams.set('chart',chart.id);url.searchParams.set('start',begin/1000);url.searchParams.set('end',end/1000);history.replaceState(null,'',url);
  for(const key of ['compare','compareStart','compareEnd']){if(query.has(key))url.searchParams.set(key,query.get(key));else url.searchParams.delete(key);}history.replaceState(null,'',url);
 }catch(error){if(epoch===generation){$('error').hidden=false;$('error').textContent=error.message;$('status').textContent='片段未能载入。';}}
 finally{if(epoch===generation)$('load').disabled=false;}
}
async function init(){
 charts=(await fetch('/api/charts').then(r=>r.json())).charts;
 for(const c of charts){const o=node('option',`${c.title} · ${c.difficulty}`);o.value=c.id;$('chart').append(o);}
 const presets=[['Code ETR · 快速交互段','codeoblivion:eternal',53.575,61.575],['Code ETR · 后段交互与长条','codeoblivion:eternal',141.7,149.7],['Code ETR · 对照段','codeoblivion:eternal',99.45,107.45],['Code FTR · 后段对照','codeoblivion:future',140.7,148.7]];
 for(const [label,id,start,end]of presets){if(!charts.some(c=>c.id===id))continue;const b=node('button',label);b.type='button';b.onclick=()=>{for(const key of ['compare','compareStart','compareEnd'])query.delete(key);$('chart').value=id;$('start').value=start;$('end').value=end;load();};$('presets').append(b);}
 if(charts.some(c=>c.id==='edenwacca:future')){const b=node('button','短时输出对照：Code / eden');b.type='button';b.onclick=()=>{query.set('compare','edenwacca:future');query.set('compareStart','124.975');query.set('compareEnd','132.975');$('chart').value='codeoblivion:eternal';$('start').value=53.575;$('end').value=61.575;load();};$('presets').append(b);}
 $('chart').value=charts.some(c=>c.id===query.get('chart'))?query.get('chart'):presets.find(p=>charts.some(c=>c.id===p[1]))?.[1]??charts[0]?.id;
 const preset=presets.find(p=>p[1]===$('chart').value);$('start').value=query.get('start')??preset?.[2]??0;$('end').value=query.get('end')??preset?.[3]??8;
 $('segment-form').onsubmit=load;await load();
}
init().catch(e=>{$('error').hidden=false;$('error').textContent=e.message;});
window.addEventListener('pagehide',()=>dispose());
