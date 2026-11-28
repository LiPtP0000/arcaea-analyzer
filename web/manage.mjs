const $ = id => document.getElementById(id);
const reviewMode=new URLSearchParams(location.search).get('review')==='1';
const axes = {burst:'瞬时爆发',endurance:'耐力',aim:'定位',arc:'Arc 控制',rhythm:'复杂节奏',coordination:'手序协调',multi:'多指处理',reading:'读谱'};
const definitions = {burst:'短时动作强度，速度与有效位移共同决定。',endurance:'强度、持续量及恢复；请保留前置负荷和完整上下文。',aim:'空间目标获取，包括位移、方向、容差和可用移动时间。',arc:'合法路径上的连续跟随、转向和容差；不能把非法断触重接当作低难解法。',rhythm:'比较拍点时间结构，单纯加速不等于节奏结构更复杂。',coordination:'双手节奏配合、任务分离、职责交接和相互干扰。',multi:'必需额外接触或显著更有利的合理多指方案之控制负担。',reading:'固定显示条件下的识别与预判，包括可见时间、遮挡和 SV。'};
let charts=[],tasks=[],answers=[],taskIndex=0,revision=0,draftTimer,renderEpoch=0,editEpoch=0;
let annotationBusy=false;
const pendingDrafts=new Map(),draftWrites=new Map(),localFailures=new Set();
let client=crypto.randomUUID();
try{client=localStorage.getItem('analyzer-manager-client')||client;localStorage.setItem('analyzer-manager-client',client);}catch{}

function error(message){$('manager-error').hidden=!message;$('manager-error').textContent=message;}
async function request(path,body,method=body===undefined?'GET':'POST'){
  const response=await fetch('/api/v1/'+path,{method,headers:body===undefined?{}:{'Content-Type':'application/json'},body:body===undefined?undefined:JSON.stringify(body)});
  const value=await response.json();if(!response.ok)throw Error(value.error||`HTTP ${response.status}`);return value;
}
function node(tag,text){const element=document.createElement(tag);if(text!==undefined)element.textContent=text;return element;}
async function action(button,fn){button.disabled=true;error('');try{await fn();}catch(e){error(e.message);}finally{button.disabled=false;}}
async function loadCharts(){charts=(await request('charts')).charts;renderCharts();}
function renderCharts(){const query=$('chart-query').value.toLowerCase(),rows=$('chart-rows');rows.replaceChildren();const shown=charts.filter(c=>(c.title+' '+c.id).toLowerCase().includes(query));$('chart-count').textContent=`${shown.length} / ${charts.length} 张`;for(const chart of shown){const row=node('tr');row.append(node('td',chart.title),node('td',chart.difficulty),node('td',chart.official??'—'));const controls=node('td'),edit=node('button','修改'),remove=node('button','移除');edit.onclick=()=>action(edit,async()=>{const title=prompt('曲名',chart.title);if(title===null)return;await request('charts/'+encodeURIComponent(chart.id),{title},'PUT');await loadCharts();});remove.onclick=()=>action(remove,async()=>{if(!confirm(`从曲库移除 ${chart.title}？源 AFF 文件会保留。`))return;await request('charts/'+encodeURIComponent(chart.id),{},'DELETE');await loadCharts();});const background=node('select');background.setAttribute('aria-label',chart.title+' 背景读谱类别');for(const [value,label] of [['auto','自动'],['light','光侧类'],['dark','暗侧类'],['unknown','未知']]){const option=node('option',label);option.value=value;background.append(option);}background.value=chart.visualContext?.source==='manual'?chart.visualContext.readingClass:'auto';background.onchange=()=>action(background,async()=>{const context=background.value==='auto'?{...(chart.visualContext||{}),readingClass:null,source:'metadata'}:{...(chart.visualContext||{}),readingClass:background.value,source:'manual'};await request('charts/'+encodeURIComponent(chart.id),{visualContext:context},'PUT');await loadCharts();});controls.append(edit,document.createTextNode(' '),background,document.createTextNode(' '),remove);row.append(controls);rows.append(row);}}
async function createJob(kind,parameters={}){const result=await request('jobs',{kind,request:parameters});await loadJobs();return result;}
async function loadJobs(){const {jobs}=await request('jobs'),root=$('job-rows');root.replaceChildren();for(const job of jobs){const row=node('article');row.className='job-row';row.append(node('strong',`${job.kind} · ${job.status}`),node('p',job.id));let progress;try{progress=JSON.parse(job.progress);}catch{progress={};}if(progress.done!==undefined)row.append(node('p',`${progress.done} / ${progress.total}`));if(progress.error)row.append(node('p',progress.error));if(['queued','running'].includes(job.status)){const cancel=node('button','取消');cancel.onclick=()=>action(cancel,async()=>{await request(`jobs/${job.id}/cancel`,{});await loadJobs();});row.append(cancel);}if(progress.manifest)row.append(node('p',`候选：${progress.manifest}`));if(progress.status==='insufficient-labels')row.append(node('p',progress.reason));const details=node('details'),summary=node('summary','查看结果'),pre=node('pre',JSON.stringify(progress,null,2));details.append(summary,pre);row.append(details);root.append(row);}}
function currentTask(){return tasks[taskIndex];}
function draftKey(taskId){return 'analyzer-annotation-'+taskId;}
function localDraft(taskId){try{return JSON.parse(localStorage.getItem(draftKey(taskId)));}catch{return null;}}
function sameDraft(a,b){return a&&b&&a.taskId===b.taskId&&a.definitionVersion===b.definitionVersion&&a.revision===b.revision&&a.answer===b.answer&&a.notes===b.notes;}
function showDraftStatus(value,message){if(currentTask()?.id===value.taskId&&(!pendingDrafts.has(value.taskId)||sameDraft(pendingDrafts.get(value.taskId),value)))$('draft-status').textContent=message;}
function captureDraft(){
  const task=currentTask();if(!task)return null;
  revision=Math.max(revision+1,Date.now()*1000,(localDraft(task.id)?.revision||0)+1);
  return {taskId:task.id,definitionVersion:task.definitionVersion,answer:document.querySelector('[name=answer]:checked')?.value||null,notes:$('annotation-notes').value,revision};
}
function rememberDraft(value){
  pendingDrafts.set(value.taskId,value);
  try{localStorage.setItem(draftKey(value.taskId),JSON.stringify(value));localFailures.delete(value.taskId);}
  catch{localFailures.add(value.taskId);}
  showDraftStatus(value,localFailures.has(value.taskId)?'浏览器无法保存草稿，正在尝试同步后端；请暂勿关闭本页。':'草稿已保存在此浏览器，等待同步到本机后端（尚未提交）。');
}
function syncDraft(value){
  // Serialize immutable snapshots per task. A delayed write must never read a new form.
  const previous=draftWrites.get(value.taskId)||Promise.resolve();
  const write=previous.catch(()=>{}).then(async()=>{
    try{
      const saved=await request('drafts/'+client+'_'+value.taskId,value,'PUT');
      revision=Math.max(revision,saved?.revision||0);
      if(!sameDraft(saved,value))throw Error('服务器已有其他版本，本页草稿仍保留，请先导出或核对。');
      if(sameDraft(pendingDrafts.get(value.taskId),value))pendingDrafts.delete(value.taskId);
      showDraftStatus(value,'草稿已同步到本机后端数据库（尚未提交）。');
      return true;
    }catch(e){
      showDraftStatus(value,localFailures.has(value.taskId)?'草稿尚未保存：浏览器存储和后端均未确认。请保留本页并恢复连接。':'草稿保留在此浏览器，后端尚未确认；恢复连接后会重试。');
      return false;
    }
  });
  draftWrites.set(value.taskId,write);
  return write.finally(()=>{if(draftWrites.get(value.taskId)===write)draftWrites.delete(value.taskId);});
}
function queueDraft(){
  editEpoch++;clearTimeout(draftTimer);
  const value=captureDraft();if(!value)return;rememberDraft(value);
  draftTimer=setTimeout(()=>syncDraft(value),500);
}
async function flushDrafts(){
  clearTimeout(draftTimer);
  const values=[...pendingDrafts.values()];
  const saved=await Promise.all(values.map(syncDraft));
  if(values.some((value,i)=>!saved[i]&&localFailures.has(value.taskId)))throw Error('草稿尚未保存，已保留当前表单。请恢复后端连接后重试。');
}
function applyDraft(value){
  revision=Math.max(revision,value.revision||0);
  $('annotation-notes').value=value.notes||'';
  document.querySelectorAll('[name=answer]').forEach(n=>n.checked=n.value===value.answer);
}
async function renderTask(){
  const epoch=++renderEpoch,task=currentTask();$('annotation-card').hidden=!task;if(!task)return;
  const edited=editEpoch;
  $('annotation-axis').textContent=axes[task.axis];$('annotation-definition').textContent=definitions[task.axis];
  $('draft-status').textContent='';document.querySelectorAll('[name=answer]').forEach(n=>n.checked=false);$('annotation-notes').value='';
  for(const side of ['left','right']){
    const ref=task[side],root=$('annotation-'+side),chart=charts.find(c=>c.id===ref.chartId);
    const kinds={past:'PST',present:'PRS',future:'FTR',beyond:'BYD',eternal:'ETR',inscribed:'INS'};
    const kind=ref.difficulty||chart?.difficulty,level=ref.level??chart?.level;
    const difficulty=node('p',`难度：${kinds[kind]||kind||'未知'} ${level??'等级未知'}`);
    difficulty.className='annotation-difficulty';
    root.replaceChildren(node('h4',ref.title),difficulty,node('p',`${(ref.startMs/1000).toFixed(1)}—${(ref.endMs/1000).toFixed(1)} 秒`));
    const slots={future:2,eternal:4,beyond:3,inscribed:3};
    if(chart&&slots[chart.difficulty]){const a=node('a','打开分析与选区');a.href=`/?chart=${encodeURIComponent(chart.song_id+':'+slots[chart.difficulty])}&start=${ref.startMs}&end=${ref.endMs}`;a.target='_blank';a.rel='noopener';root.append(a);}
    root.append(node('p',task.axis==='endurance'?'比较时保留完整前置负荷与恢复上下文。':task.axis==='multi'?'仅比较额外手指的需求与控制负担。两侧都可双指完成且无明显多指收益时，可选相近；拿不准仍可选不确定。':'请只比较指定指标。'));
  }
  const local=pendingDrafts.get(task.id)||localDraft(task.id);
  if(local){applyDraft(local);$('draft-status').textContent='已恢复此浏览器的草稿，正在核对后端。';}
  let remote;
  try{remote=await request('drafts/'+client+'_'+task.id);}catch{}
  revision=Math.max(revision,remote?.revision||0);
  // A restore response must not overwrite text entered while it was in flight.
  if(epoch!==renderEpoch||edited!==editEpoch||currentTask()?.id!==task.id)return;
  const saved=!local?remote:!remote?local:local.revision>=remote.revision?local:remote;
  if(!saved)return;
  applyDraft(saved);
  if(sameDraft(saved,remote)){
    try{localStorage.setItem(draftKey(task.id),JSON.stringify(saved));localFailures.delete(task.id);}catch{localFailures.add(task.id);}
    if(sameDraft(pendingDrafts.get(task.id),saved))pendingDrafts.delete(task.id);
    $('draft-status').textContent='已从本机后端数据库恢复草稿（尚未提交）。';
  }else{rememberDraft(saved);await syncDraft(saved);}
}
async function loadAnnotations(){
  const previous=currentTask()?.id,data=await request('annotations/tasks');answers=data.answers;
  const completed=new Set(answers.map(a=>a.task_id));tasks=data.tasks.filter(t=>!completed.has(t.id));
  taskIndex=Math.max(0,tasks.findIndex(t=>t.id===previous));
  $('annotation-count').textContent=`${completed.size} 已标注 · ${tasks.length} 待标注`;
  await renderTask();
}
async function annotationAction(fn,lockForm=false){
  if(annotationBusy)return;annotationBusy=true;error('');
  const controls=[...document.querySelectorAll('#refresh-annotations,#next-annotation,#submit-annotation')];
  if(lockForm)controls.push(...document.querySelectorAll('#annotation-card input,#annotation-card textarea'));
  controls.forEach(n=>n.disabled=true);
  try{await fn();}catch(e){error(e.message);}finally{annotationBusy=false;controls.forEach(n=>n.disabled=false);}
}
// Local storage is written on every edit; these are best-effort extra syncs on exit.
window.addEventListener('online',()=>flushDrafts().catch(e=>error(e.message)));
window.addEventListener('pagehide',()=>{
  clearTimeout(draftTimer);
  for(const value of pendingDrafts.values())fetch('/api/v1/drafts/'+client+'_'+value.taskId,{method:'PUT',headers:{'Content-Type':'application/json'},body:JSON.stringify(value),keepalive:true}).catch(()=>{});
});
async function loadModels(){const data=await request('models');$('model-rows').replaceChildren(node('p',`当前模型 ${data.modelVersion}。`),node('p',`已导入 ${data.models.length} 个历史模型记录。`));}
$('import-library').onclick=event=>action(event.currentTarget,async()=>{await request('import',{});await loadCharts();});
$('upload-aff').onchange=async event=>{const file=event.target.files[0];if(!file)return;try{await request('charts',{aff:await file.text(),title:file.name,difficulty:'custom'});await loadCharts();}catch(e){error(e.message);}event.target.value='';};
$('chart-query').oninput=renderCharts;
for(const button of document.querySelectorAll('[data-job]'))button.onclick=()=>action(button,()=>button.dataset.job==='multi-review'?createJob('pilot',{batchId:'multi-contact-review-001'}):createJob(button.dataset.job,button.dataset.job==='pilot'?{targetPerAxis:10,excludeAxes:['multi']}:{}));
$('refresh-jobs').onclick=event=>action(event.currentTarget,loadJobs);
$('refresh-annotations').onclick=()=>annotationAction(async()=>{await flushDrafts();await loadAnnotations();},true);
$('next-annotation').onclick=()=>annotationAction(async()=>{await flushDrafts();taskIndex=(taskIndex+1)%Math.max(1,tasks.length);await renderTask();},true);
$('annotation-notes').oninput=queueDraft;document.querySelectorAll('[name=answer]').forEach(n=>n.onchange=queueDraft);
$('submit-annotation').onclick=()=>annotationAction(async()=>{
  clearTimeout(draftTimer);const value=captureDraft();
  if(!value?.answer)throw Error('请选择比较结果，也可以选不确定。');
  rememberDraft(value);
  const receipt=await request('annotations',value);
  if(receipt.saved!==true||receipt.taskId!==value.taskId||!Number.isInteger(receipt.revision)||receipt.revision<1)throw Error('未收到有效的数据库提交回执，草稿已保留，请重新加载题目核对。');
  if(sameDraft(pendingDrafts.get(value.taskId),value))pendingDrafts.delete(value.taskId);
  // Keep the browser snapshot as an additional recovery copy after submission.
  $('annotation-receipt').textContent=`已提交并写入本机数据库：${receipt.taskId}，第 ${receipt.revision} 版。`;
  await loadAnnotations();
},true);
$('export-annotations').onclick=event=>action(event.currentTarget,async()=>{const result=await request('annotations/export');const url=URL.createObjectURL(new Blob([JSON.stringify(result,null,2)],{type:'application/json'}));const link=node('a');link.href=url;link.download='arcaea-annotations.json';link.click();setTimeout(()=>URL.revokeObjectURL(url),0);});
$('train-model').onclick=event=>action(event.currentTarget,()=>createJob('train',{architecture:$('architecture').value,device:$('training-device').value}));
$('compare-models').onclick=event=>action(event.currentTarget,()=>createJob('compare',{device:$('training-device').value}));
if(reviewMode){await startExpertReview();}else{
 try{const health=await request('health');$('backend-status').textContent=`C++ 后端运行中 · ${health.modelVersion}。`;await loadCharts();await loadJobs();await loadModels();await loadAnnotations();}catch(e){error(e.message);$('backend-status').textContent='后端连接失败。';}
 setInterval(()=>{if(!document.hidden)loadJobs().catch(e=>error(e.message));},5000);
}

async function startExpertReview(){
 document.querySelectorAll('main>section,main>nav,main>header>a').forEach(n=>n.hidden=true);
 $('expert-review').hidden=false;document.querySelector('h1').textContent='Arcaea · 专家盲审';
 $('backend-status').textContent='本页只读取复核题面与本人回答，不加载曲库定数或模型预测。';
 let batch,tasks=[],index=0,epoch=0,edited=0,timer,busy=false,formBase=0;
 const pending=new Map(),writes=new Map(),localFailed=new Set();
 const names={estimate:'estimate',confidence:'confidence',familiarity:'familiarity',remembersOfficial:'remembers',basis:'basis',source:'source',notes:'notes',window:'window'};
 const task=()=>tasks[index],prefix=()=>`reviews/${batch.id}`,key=id=>'analyzer-expert-review-'+id;
 const read=k=>{try{return JSON.parse(localStorage.getItem(k));}catch{return null;}};
 const save=(k,value)=>{try{localStorage.setItem(k,JSON.stringify(value));return true;}catch{return false;}};
 const canonical=v=>Array.isArray(v)?v.map(canonical):v&&typeof v==='object'?Object.fromEntries(Object.keys(v).sort().map(k=>[k,canonical(v[k])])):v;
 const same=(a,b)=>a&&b&&JSON.stringify(canonical(a))===JSON.stringify(canonical(b));
 const show=(value,message)=>{if(task()?.id===value.taskId&&(!pending.has(value.taskId)||same(pending.get(value.taskId),value)))$('review-draft-status').textContent=message;};
 function capture(){
  const t=task();if(!t||batch.sealed)return null;
  const value={taskId:t.id,definitionVersion:t.definitionVersion,baseRevision:formBase,revision:Math.max(Date.now()*1000,(read(key(t.id))?.revision||0)+1)};
  for(const [name,id] of Object.entries(names))value[name]=$('review-'+id).value;
  value.tags=[...document.querySelectorAll('#review-tags input:checked')].map(n=>n.value);
  return value;
 }
 function remember(value){
  pending.set(value.taskId,value);
  if(save(key(value.taskId),value))localFailed.delete(value.taskId);else localFailed.add(value.taskId);
  show(value,localFailed.has(value.taskId)?'浏览器草稿保存失败，正在尝试后端同步，请保留本页。':'草稿已保存在本浏览器，等待后端同步〔尚未提交〕。');
 }
 function sync(value){
  const old=writes.get(value.taskId)||Promise.resolve();
  const write=old.catch(()=>{}).then(async()=>{
   try{
    const saved=await request(`${prefix()}/drafts/${value.taskId}/${client}`,value,'PUT');
    if(!same(saved,value))throw Error('后端草稿与本地不一致');
    if(same(pending.get(value.taskId),value))pending.delete(value.taskId);
    show(value,'草稿已同步至本机 SQLite〔尚未提交〕。');return true;
   }catch(e){show(value,'后端尚未确认：'+e.message+'。本地草稿保留，可导出备份。');return false;}
  });
  writes.set(value.taskId,write);return write.finally(()=>{if(writes.get(value.taskId)===write)writes.delete(value.taskId);});
 }
 function queue(){edited++;clearTimeout(timer);const value=capture();if(value){remember(value);timer=setTimeout(()=>sync(value),500);}}
 async function flush(){
  clearTimeout(timer);const values=[...pending.values()];const results=await Promise.all(values.map(sync));
  if(values.some((v,i)=>!results[i]&&localFailed.has(v.taskId)))throw Error('浏览器与后端均未确认保存，请保留当前表单。');
 }
 function apply(value){
  formBase=value.baseRevision??task().answerRevision;
  for(const [name,id] of Object.entries(names))$('review-'+id).value=value[name]??'';
  document.querySelectorAll('#review-tags input').forEach(n=>n.checked=value.tags?.includes(n.value)||false);
 }
 async function render(){
  const token=++epoch,t=task(),edit=edited;$('review-card').hidden=!t;if(!t)return;
  $('review-title').textContent=`第 ${t.number} 题 · ${t.title}`;
  $('review-type').textContent='谱面类型：'+({future:'FTR',beyond:'BYD',eternal:'ETR',inscribed:'INS'}[t.difficulty]||t.difficulty);
  formBase=t.answerRevision;apply({...t.answer,baseRevision:t.answerRevision});$('review-draft-status').textContent=t.answer?'已恢复正式回答；封存前可修订。':'';
  let local=read(key(t.id));
  // The accepted submission is authoritative over its own pre-submit draft.
  if(local&&t.answer&&local.revision<=t.answer.revision)local=null;
  if(local)apply(local);
  document.querySelectorAll('#review-form input,#review-form select,#review-form textarea,#review-submit').forEach(n=>n.disabled=batch.sealed||busy);
  if(batch.sealed){$('review-draft-status').textContent='本轮已封存，回答保持原样。';return;}
  let remote;try{remote=await request(`${prefix()}/drafts/${t.id}/${client}`);}catch(e){if(token===epoch)$('review-draft-status').textContent='无法读取后端草稿；本地副本仍保留。';}
  if(token!==epoch||edit!==edited||task()?.id!==t.id)return;
  if(remote&&t.answer&&remote.revision<=t.answer.revision)remote=null;
  const restored=!local?remote:!remote?local:local.revision>=remote.revision?local:remote;
  if(restored){apply(restored);if(same(restored,remote)){$('review-draft-status').textContent='已恢复后端草稿〔尚未提交〕。';save(key(t.id),restored);}else{remember(restored);await sync(restored);}}
 }
 async function load(preferred){
  const list=await request('reviews');batch=list.batches[0];
  if(!batch){$('review-progress').textContent='尚无专家复核批次。';return;}
  const result=await request(`${prefix()}/tasks`);batch=result.batch;tasks=result.tasks;
  index=preferred?Math.max(0,tasks.findIndex(t=>t.id===preferred)):Math.max(0,tasks.findIndex(t=>!t.answer));
  $('review-task-select').replaceChildren(...tasks.map(t=>{const option=node('option',`${t.number} · ${t.title}${t.answer?'〔已提交〕':''}`);option.value=t.id;return option;}));
  $('review-task-select').value=task()?.id||'';
  $('review-progress').textContent=`${batch.submitted} / ${batch.total} 已提交 · 已开放 ${batch.opened} 张${batch.sealed?' · 已封存':''}`;
  $('review-open').hidden=batch.sealed||batch.opened>=batch.total||batch.submitted<batch.opened;
  $('review-seal').hidden=batch.sealed||batch.submitted<batch.total;
  await render();
 }
 async function actionReview(fn){
  if(busy)return;busy=true;error('');
  const controls=[...document.querySelectorAll('#expert-review button,#review-task-select,#review-form input,#review-form select,#review-form textarea')];controls.forEach(n=>n.disabled=true);
  try{await fn();}catch(e){error(e.message);}finally{busy=false;controls.forEach(n=>n.disabled=false);if(batch?.sealed)document.querySelectorAll('#review-form input,#review-form select,#review-form textarea,#review-submit').forEach(n=>n.disabled=true);}
 }
 function download(name,value){const url=URL.createObjectURL(new Blob([JSON.stringify(value,null,2)],{type:'application/json'}));const link=node('a');link.href=url;link.download=name;link.click();setTimeout(()=>URL.revokeObjectURL(url),0);}
 $('review-form').addEventListener('input',queue);$('review-form').addEventListener('change',queue);
 $('review-task-select').onchange=()=>{const id=$('review-task-select').value;actionReview(async()=>{await flush();index=tasks.findIndex(t=>t.id===id);await render();});};
 $('review-next').onclick=()=>actionReview(async()=>{await flush();index=(index+1)%tasks.length;$('review-task-select').value=task().id;await render();});
 $('review-refresh').onclick=()=>actionReview(async()=>{await flush();await load(task()?.id);});
 $('review-form').onsubmit=e=>{e.preventDefault();actionReview(async()=>{
  const t=task(),value=capture();if(!value)return;
  if(!Number.isFinite(Number(value.estimate))||$('review-estimate').validity.badInput)throw Error('请输入有效定数，或留空表示不确定。');
  remember(value);await flush();
  const payload={...value,estimate:value.estimate===''?null:Number(value.estimate)};
  const pendingKey=key(t.id)+'-submission',previous=read(pendingKey);
  const content={...payload};delete content.revision;
  if(previous){const before={...previous};delete before.revision;delete before.submissionId;if(same(before,content))Object.assign(payload,previous);}
  payload.submissionId=payload.submissionId||crypto.randomUUID();save(pendingKey,payload);
  const receipt=await request(`${prefix()}/answers/${t.id}`,payload);
  if(receipt.saved!==true||receipt.taskId!==t.id||receipt.submissionId!==payload.submissionId||!Number.isInteger(receipt.revision))throw Error('未收到有效提交回执，本地副本保留。');
  $('review-receipt').textContent=`已写入本机 SQLite：第 ${t.number} 题，第 ${receipt.revision} 版，提交 ${receipt.submissionId}。`;
  // Advance the draft's answer revision as well: a response-loss retry may
  // have saved a newer pre-submit draft than the accepted payload timestamp.
  const committed={...payload,baseRevision:receipt.revision,revision:Math.max(Date.now()*1000,value.revision+1)};
  delete committed.submissionId;remember(committed);await sync(committed);await load();
 });};
 $('review-open').onclick=()=>actionReview(async()=>{await flush();await request(`${prefix()}/open`,{expectedOpen:batch.opened});await load();});
 $('review-seal').onclick=()=>actionReview(async()=>{await flush();if(!confirm('封存后本轮回答不能修改，并可导出分组和官方定数。确认已完成全部74张复核？'))return;await request(`${prefix()}/seal`,{expectedOpen:batch.opened});await load();});
 $('review-export').onclick=()=>actionReview(async()=>{await flush();download('arcaea-expert-review.json',await request(`${prefix()}/export`));});
 $('review-backup').onclick=()=>{const records={};try{for(let i=0;i<localStorage.length;i++){const k=localStorage.key(i);if(k.startsWith('analyzer-expert-review-'))records[k]=read(k);}}catch{}for(const [id,value] of pending)records[key(id)]=value;download('arcaea-expert-review-browser-backup.json',records);};
 window.addEventListener('online',()=>flush().catch(e=>error(e.message)));
 window.addEventListener('pagehide',()=>{clearTimeout(timer);for(const value of pending.values())fetch('/api/v1/'+`${prefix()}/drafts/${value.taskId}/${client}`,{method:'PUT',headers:{'Content-Type':'application/json'},body:JSON.stringify(value),keepalive:true}).catch(()=>{});});
 try{await load();}catch(e){error('复核后端连接失败：'+e.message);}
}

fetch('/api/model').then(r=>r.json()).then(m=>{const link=document.getElementById('local-review-link');if(link)link.hidden=m.predictor?.method!=='local-counterfactual';}).catch(()=>{});
