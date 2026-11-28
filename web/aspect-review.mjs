import {player} from './reference-player.mjs';
import {FEATURE_LABELS} from './feature-labels.mjs';
const $=id=>document.getElementById(id),form=$('answer-form');
const definitions={burst:'短时间内快速执行动作和位移的要求。',endurance:'前面的负荷和休息，使后面的关键难段额外难了多少。此前负荷与恢复仍属于耐力判断依据。',aim:'在有限时间内准确移到离散目标的要求；原地快点不等于定位难。',arc:'沿连续音弧路径跟踪和转向的要求。',rhythm:'节拍结构、细分和节奏变化的理解要求。',coordination:'两手节律、任务独立性、手序切换和相互干扰。',multi:'额外手指的必要接触和控制要求。',reading:'参考显示条件下辨认目标、遮挡、慢速和变速的要求。'};
let data={tasks:[],answers:[]},index=0,cleanups=[],renderEpoch=0,submitting=false,draftTimer,editEpoch=0;
const client=localStorage.getItem('aspect-review-client')||crypto.randomUUID();localStorage.setItem('aspect-review-client',client);
async function api(route,body,method='POST'){const r=await fetch('/api/v1/'+route,body?{method,headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}:{});const d=await r.json();if(!r.ok)throw Error(d.error||'请求失败');return d;}
const task=()=>data.tasks[index],key=()=>`aspect-review:${task()?.id}`;
function draft(){return Object.fromEntries(new FormData(form));}
function localDraft(){try{const d=JSON.parse(localStorage.getItem(key())||'null');return d&&Object.keys(d).length?d:null;}catch{return null;}}
function restore(d){if(!d)return;for(const [name,value]of Object.entries(d))if(form.elements[name])form.elements[name].value=value;}
function saveDraft(snapshot,referenceId){if(!task()&&!referenceId)return;const d=snapshot??draft(),id=referenceId??task().id;try{localStorage.setItem('aspect-review:'+id,JSON.stringify(d));$('saved').textContent='已保存在本机浏览器；正在同步后端草稿。';}catch{$('saved').textContent='浏览器草稿保存失败，请先导出。';return;}api('drafts/'+client+'_'+id,{revision:Date.now(),...d},'PUT').then(()=>{if(task()?.id===id)$('saved').textContent='草稿已同步本机后端；尚未正式提交。';}).catch(()=>{if(task()?.id===id)$('saved').textContent='后端未确认，浏览器草稿仍在。';});}
async function render(){cleanups.forEach(f=>f());cleanups=[];const epoch=++renderEpoch,edit=editEpoch,t=task();$('task').hidden=!t;if(!t)return;
 $('axis').textContent=FEATURE_LABELS[t.axis];$('definition').textContent=definitions[t.axis];$('task-select').value=t.id;form.reset();$('saved').textContent='';$('answers').replaceChildren();
 const choices=t.kind==='anchor'?[['5','非常合适'],['4','合适'],['3','中立'],['2','不合适'],['1','非常不合适']]:[['left',t.axis==='endurance'?'左侧更累':'左侧更难'],['right',t.axis==='endurance'?'右侧更累':'右侧更难'],['tie','相近'],['unsure','不确定']];
 for(const [value,label]of choices){const l=document.createElement('label'),r=document.createElement('input');r.type='radio';r.name=t.kind==='anchor'?'rating':'answer';r.value=value;r.required=true;l.append(r,document.createTextNode(label));$('answers').append(l);}
 $('question').textContent=t.kind==='anchor'?`该片段适合作为${{absent:'没有这一机制',medium:'适中需求',high:'高需求'}[t.anchorLevel]}的参考吗？只判断这一项。`:t.axis==='endurance'&&t.left.focusStartMs!==undefined?'把每段视为从段首开始打。哪侧最后8秒受到前段累积疲劳的影响更大、更累？请比较持续负荷带来的额外影响。':'结合你对谱面的了解，哪一侧更考验这一项？这里只播放代表性的比较段。';
 $('players').replaceChildren();for(const side of ['left','right'])if(t[side])cleanups.push(player($('players'),t[side],time=>api('aspect-study/scene',{taskId:t.id,side,time})));
 const local=localDraft();const answer=data.answers.find(a=>a.task_id===t.id);restore(local||(answer?JSON.parse(answer.payload):null));
 try{const remote=await api('drafts/'+client+'_'+t.id);if(epoch===renderEpoch&&edit===editEpoch&&!local&&!answer&&remote&&!remote.cleared)restore(remote);}catch{}
}
async function load(){data=await api('aspect-study');const answered=new Set(data.answers.map(a=>a.task_id));
 const anchorAnswers=data.answers.filter(a=>data.tasks.some(t=>t.id===a.task_id&&t.kind==='anchor')).map(a=>JSON.parse(a.payload));
 const accepted=anchorAnswers.filter(a=>Number(a.rating)>=4).length;
 const complete=data.opened>0&&answered.size>=data.opened;
 const fatiguePairs=data.tasks.length>0&&data.tasks.every(t=>t.axis==='endurance'&&t.kind==='pair'&&t.left.focusStartMs!==undefined);
 const phase=fatiguePairs?(complete?'本轮耐力比较已保存完毕':'耐力比较题已开放；请按累积疲劳判断'):data.frozen===2?'机器比较未达标，本轮无需继续标注':data.validationReady?'方案已冻结，可继续独立验证':complete?(accepted<anchorAnswers.length?`开发评价已完成：${accepted}段合适、${anchorAnswers.length-accepted}段待复核；验证题尚未开放`:'开发评价已完成，等待机器对照；验证题尚未开放'):'先完成当前开发评价，再做机器对照；验证题尚未开放';
 $('progress').textContent=`已保存 ${answered.size} / 当前开放 ${data.opened} 题 · 本轮最多 ${data.total??data.tasks.length} 题 · ${phase}`;
 $('task-select').replaceChildren();for(const [i,t]of data.tasks.entries()){const o=document.createElement('option');o.value=t.id;o.textContent=`${i+1} · ${FEATURE_LABELS[t.axis]}${answered.has(t.id)?' · 已保存':''}`;$('task-select').append(o);}
 index=Math.max(0,data.tasks.findIndex(t=>!answered.has(t.id)));$('open').hidden=!data.validationReady||answered.size<data.opened||data.opened>=data.total;await render();}
form.addEventListener('input',()=>{editEpoch++;clearTimeout(draftTimer);draftTimer=setTimeout(saveDraft,200);});
form.onsubmit=async e=>{e.preventDefault();if(submitting)return;submitting=true;clearTimeout(draftTimer);const current=task(),savedKey=key(),d=draft(),submissionKey=savedKey+':submission';
 localStorage.setItem(savedKey,JSON.stringify(d));
 const controls=[...document.querySelectorAll('#answer-form input,#answer-form select,#answer-form textarea,#answer-form button,#task-select')];controls.forEach(e=>e.disabled=true);
 try{let pending=JSON.parse(localStorage.getItem(submissionKey)||'null');if(!pending||JSON.stringify(pending.answer)!==JSON.stringify(d)){pending={id:crypto.randomUUID(),answer:d};localStorage.setItem(submissionKey,JSON.stringify(pending));}
 const receipt=await api('aspect-study/answer',{...d,...(d.rating?{rating:Number(d.rating)}:{}),taskId:current.id,submissionId:pending.id});localStorage.removeItem(savedKey);localStorage.removeItem(submissionKey);await api('drafts/'+client+'_'+current.id,{revision:Date.now(),cleared:true},'PUT').catch(()=>{});await load();$('saved').textContent=`已写入本机 SQLite · 提交 ${receipt.submissionId} · 版本 ${receipt.revision}`;}
 catch(e){$('saved').textContent='提交未确认，草稿仍在：'+e.message;saveDraft(d,current.id);}finally{submitting=false;controls.forEach(e=>e.disabled=false);}};
$('task-select').onchange=async()=>{clearTimeout(draftTimer);saveDraft();index=data.tasks.findIndex(t=>t.id===$('task-select').value);await render();};$('skip').onclick=async()=>{clearTimeout(draftTimer);saveDraft();index=(index+1)%data.tasks.length;await render();};
$('backup').onclick=()=>{saveDraft();const saved={};for(let i=0;i<localStorage.length;i++){const k=localStorage.key(i);if(k.startsWith('aspect-review:'))saved[k]=localStorage.getItem(k);}const url=URL.createObjectURL(new Blob([JSON.stringify(saved,null,2)],{type:'application/json'})),a=document.createElement('a');a.href=url;a.download='aspect-review-drafts.json';a.click();URL.revokeObjectURL(url);};
$('open').onclick=async()=>{try{await api('aspect-study/open',{});await load();}catch(e){$('error').hidden=false;$('error').textContent=e.message;}};
load().catch(e=>{$('error').hidden=false;$('error').textContent=e.message;});
