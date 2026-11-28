const $=id=>document.getElementById(id),names={aim:'定位',arc:'Arc控制',coordination:'协调',endurance:'耐力',reading:'读谱',rhythm:'复杂节奏',burst:'爆发',multi:'多指'};
const aspects=new Map(Object.entries(names).flatMap(([k,v])=>[[k,k],[v,k]]));aspects.set('Arc','arc');aspects.set('纵连','aim');aspects.set('手序协调','coordination');
const states={'awaiting-user-feedback':'等待体感反馈','awaiting-calibration':'反馈已收齐，等待校准','calibrated':'已应用校准','no-round':'暂无问题'};
const storage={get(key){try{return localStorage.getItem(key);}catch{return null;}},set(key,value){try{localStorage.setItem(key,value);return true;}catch{return false;}},remove(key){try{localStorage.removeItem(key);}catch{}}};
const clientId=storage.get('calibration-client-id')??(crypto.randomUUID?.()??String(Date.now())+'-'+Math.random().toString(16).slice(2));storage.set('calibration-client-id',clientId);
let current=null,loading=false,submitting=false,saveTimer=0,revision=0,historical=false;
const draftKey=r=>`calibration-draft:${r.round}:${r.modelVersion}`;
async function request(path,body){const response=await fetch(path,body?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}:{}),data=await response.json();if(!response.ok){const e=Error(data.error??`HTTP ${response.status}`);e.receiptId=data.receiptId;throw e;}return data;}
function error(message=''){$('calibration-error').textContent=message;$('calibration-error').hidden=!message;if(message)$('calibration-error').scrollIntoView({block:'nearest'});}
function el(tag,text){const node=document.createElement(tag);if(text!==undefined)node.textContent=text;return node;}
const baseline=c=>({chartId:c.id,judgment:c.feedback?.judgment??'',specializationsText:c.feedback?.specializationNotes||(c.feedback?.specializations??[]).map(k=>names[k]??k).join('，'),notes:c.feedback?.notes??''});
function capture(){if(!current?.round)return null;return {round:current.round,modelVersion:current.modelVersion,clientId,revision:++revision,updatedAt:new Date().toISOString(),answers:[...document.querySelectorAll('[data-chart-id]')].map(n=>({chartId:n.dataset.chartId,judgment:n.querySelector('[name=judgment]').value,specializationsText:n.querySelector('[name=specializations]').value,notes:n.querySelector('[name=notes]').value})),question:$('question-text').value};}
function localDraft(){const draft=capture();if(!draft)return null;const saved=storage.set(draftKey(current),JSON.stringify(draft));storage.set('revision:'+draftKey(current),String(revision));$('draft-status').textContent=saved?`第${current.round}轮草稿已在本机保存，尚未提交。`:'本机存储不可用，正在尝试保存到服务端；建议导出备份。';return draft;}
async function persistDraft(draft=localDraft()){if(!draft)return;try{await request('/api/calibration/drafts',draft);if(current?.round===draft.round&&revision===draft.revision)$('draft-status').textContent=`第${draft.round}轮草稿已保存，可刷新恢复；尚未提交。`;}catch{if(current?.round===draft.round)$('draft-status').textContent='草稿已保留在本机，服务端暂未确认；可导出备份。';}}
function scheduleDraft(){const draft=localDraft();clearTimeout(saveTimer);saveTimer=setTimeout(()=>persistDraft(draft),600);}
function busy(value){submitting=value;for(const field of $('feedback-form').querySelectorAll('input,select,textarea,button'))field.disabled=value||(historical&&!['refresh-questions','export-draft'].includes(field.id));$('submit-feedback').textContent=value?'正在提交，请稍候…':'提交本轮反馈';}
function showStatus(){$('calibration-status').textContent=current?.round?`第${current.round}轮 · ${current.modelVersion} · ${states[current.status]??current.status}${historical?' · 历史快照，只读':''}`:'暂无校准轮次';}
function renderHistory(state){
  $('question-history').replaceChildren(...(state.questions??[]).map(q=>el('li',`${q.status==='received'?'待处理':'已处理'}：${q.question}`)));
  const previous=(state.rounds??[]).filter(r=>r.status==='calibrated'&&r.afterCalibration).at(-1);$('last-calibration').hidden=!previous;if(!previous)return;
  const table=el('table'),head=el('thead'),header=el('tr');for(const text of ['谱面','修正前','修正后','官方','新差值'])header.append(el('th',text));head.append(header);table.append(head);const body=el('tbody');
  for(const item of previous.afterCalibration){const c=previous.cases.find(c=>c.id===item.id),row=el('tr');for(const text of [c.title+' '+c.difficulty,item.before.toFixed(2),item.after.toFixed(2),item.official.toFixed(1),(item.errorAfter>=0?'+':'')+item.errorAfter.toFixed(2)])row.append(el('td',text));body.append(row);}table.append(body);$('last-calibration-results').replaceChildren(table);
}
async function load(){
  if(submitting)return;loading=true;
  try{
    error();const selected=new URLSearchParams(location.search).get('round'),query=selected?`?round=${encodeURIComponent(selected)}`:'';
    const [state,round]=await Promise.all([request('/api/calibration'),request('/api/calibration/questions'+query)]);current=round;historical=round.status==='calibrated'||round.modelVersion!==state.modelVersion;showStatus();
    const m=state.metrics;$('calibration-metrics').textContent=m?`目标 MAE ≤0.2，所有误差≤0.75。当前8+榜单 MAE ${m.fit.mae.toFixed(3)} · ${m.fit.largeErrors}张误差>0.75 · 跨歌曲留出 MAE ${m.heldOut.mae.toFixed(3)}`:'当前模型的指标尚未生成';
    let draft=null;try{draft=JSON.parse(storage.get(draftKey(round))??'null');}catch{}
    try{const response=await request(`/api/calibration/drafts?round=${round.round}&clientId=${encodeURIComponent(clientId)}`),remote=response.draft;revision=Math.max(revision,response.revision??0);if(remote&&(!draft||remote.revision>draft.revision))draft=remote;}catch{}
    if(draft?.modelVersion!==round.modelVersion)draft=null;revision=Math.max(revision,draft?.revision??0,Number(storage.get('revision:'+draftKey(round)))||0);
    const restored=new Map((draft?.answers??[]).map(a=>[a.chartId,a])),root=$('calibration-cases');root.replaceChildren();
    for(const [i,c]of round.cases.entries()){
      const value=restored.get(c.id)??baseline(c),section=el('section');section.className='calibration-case';section.dataset.chartId=c.id;
      const heading=el('h2'),link=el('a',`${i+1}. ${c.title} ${c.difficulty}`),[song,diff]=c.id.split(':');link.href=`/?chart=${encodeURIComponent(song+':'+({future:2,eternal:4,beyond:3,inscribed:3}[diff]))}`;heading.append(link);section.append(heading);
      const values=el('p');values.className='case-values';for(const text of [`模型 ${c.estimate.toFixed(2)}`,`官方 ${c.official.toFixed(1)}`,`差值 ${c.error>=0?'+':''}${c.error.toFixed(2)}`])values.append(el('span',text));section.append(values);
      const fields=el('div');fields.className='case-fields';const judgment=el('label','你的判断'),select=el('select');select.name='judgment';select.setAttribute('aria-label',`${c.title}的判断`);
      for(const [key,text]of [['','可选择，也可直接写说明'],['official','官方更准确'],['model','模型更准确'],['specialization','需要考虑特化'],['weights','需要调整配比'],['comment','仅补充说明'],['skip','不熟悉，跳过']]){const option=el('option',text);option.value=key;select.append(option);}select.value=value.judgment;judgment.append(select);
      const specialization=el('label','特化描述（可自由填写）'),input=el('input');input.name='specializations';input.maxLength=4000;input.placeholder='例如：定位、协调、出张、天地交互';input.value=value.specializationsText;specialization.append(input);
      const note=el('label','理由、问题或权重建议');note.className='case-note';const textarea=el('textarea');textarea.name='notes';textarea.rows=3;textarea.maxLength=4000;textarea.value=value.notes;note.append(textarea);fields.append(judgment,specialization,note);section.append(fields);root.append(section);
    }
    $('question-text').value=draft?.question??'';renderHistory(state);busy(false);$('draft-status').textContent=draft?`已恢复第${round.round}轮草稿，请核对后提交。`:'填写内容会自动保存草稿；提交后会显示轮次、数量和回执。';
  }finally{loading=false;}
}
$('feedback-form').addEventListener('input',scheduleDraft);$('feedback-form').addEventListener('change',scheduleDraft);
$('feedback-form').addEventListener('submit',async event=>{
  event.preventDefault();if(submitting)return;error();const snapshot=localDraft();if(!snapshot)return;clearTimeout(saveTimer);busy(true);
  try{
    await persistDraft(snapshot);
    const answers=snapshot.answers.filter(a=>a.judgment||a.specializationsText.trim()||a.notes.trim()).map(a=>({chartId:a.chartId,judgment:a.judgment||'comment',specializations:[...new Set(a.specializationsText.split(/[,，、\s]+/).filter(t=>aspects.has(t)).map(t=>aspects.get(t)))],specializationNotes:a.specializationsText,notes:a.notes}));
    const question=snapshot.question.trim()==='无'?'':snapshot.question.trim();
    if(!answers.length&&!question)throw Error('请至少填写一条谱面反馈或补充问题');
    const result=await request('/api/calibration/feedback',{round:snapshot.round,modelVersion:snapshot.modelVersion,answers,question,clientId,draftRevision:snapshot.revision});
    if(result.round!==snapshot.round||result.modelVersion!==snapshot.modelVersion||result.saved!==answers.length||!result.receiptId||answers.some(a=>!result.acceptedChartIds?.includes(a.chartId)))throw Error('提交回执不完整，草稿已保留，请稍后重试');
    for(const answer of answers){const c=current.cases.find(c=>c.id===answer.chartId);if(c)c.feedback={...answer};}current.status=result.status;showStatus();$('question-text').value='';
    $('feedback-result').textContent=answers.length?`第${snapshot.round}轮已提交${result.saved}/${current.cases.length}条反馈${result.questionId?'，补充问题也已记录':''}。回执：${result.receiptId}。页面保持本轮，不会自动切换。`:`仅提交了补充问题，第${snapshot.round}轮5题尚未提交。回执：${result.receiptId}。`;
    storage.remove(draftKey(current));$('draft-status').textContent='本轮提交已由服务端确认。';
  }catch(e){error(e.message+(e.receiptId?`。服务端已保留原始内容，回执：${e.receiptId}`:'。草稿仍保留，可重试或导出备份。'));}finally{busy(false);}
});
$('refresh-questions').addEventListener('click',async()=>{if(loading||submitting)return;await persistDraft();history.replaceState(null,'',location.pathname);load().catch(e=>error(e.message));});
$('export-draft').addEventListener('click',()=>{const draft=localDraft();if(!draft)return;const url=URL.createObjectURL(new Blob([JSON.stringify(draft,null,2)],{type:'application/json'})),a=el('a');a.href=url;a.download=`calibration-round-${draft.round}-draft.json`;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);});
load().catch(e=>error(e.message));
setInterval(async()=>{if(document.hidden||loading||submitting)return;try{const next=await request('/api/calibration/questions');if(current&&(next.round!==current.round||next.modelVersion!==current.modelVersion))$('calibration-status').textContent=`第${next.round}轮已准备好。当前仍显示第${current.round}轮；内容不会被自动替换，请保存后点击“加载最新一轮”。`;}catch{}},5000);
