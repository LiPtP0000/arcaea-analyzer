import path from 'node:path';
export async function checkPages(page,base,model,viewport,output,fixture){
 const errors=[];page.on('pageerror',e=>errors.push(e.message));
 const assert=(ok,message)=>{if(!ok)throw Error(message);};
 if(fixture){
  await page.route('**/api/charts',route=>route.fulfill({json:{available:true,charts:[fixture]}}));
  await page.route('**/api/chart?key=*',route=>route.fulfill({body:fixture.aff,contentType:'text/plain'}));
 }
 await page.goto(base+(fixture?'/?chart='+encodeURIComponent(fixture.id):''),{waitUntil:'domcontentloaded'});
 if(fixture)await page.waitForFunction(title=>document.getElementById('chart-title').textContent===title,fixture.title);
 await page.waitForFunction(()=>document.getElementById('estimated-constant').textContent!=='—');
 await page.waitForFunction(()=>document.getElementById('model-explanation').dataset.ready==='true');
 assert(!await page.locator('#error').isVisible(),'Analysis error: '+await page.locator('#error').textContent());
 assert(await page.locator('.attribute-row').count()===8,'Eight axes missing');
 const risk=model.predictor.method==='calibrated-risk';
 if(risk){
  assert(await page.locator('#attribute-radar svg').count()===1&&await page.locator('#equivalent-radar svg').count()===1,'Both risk radars must render');
  assert(await page.locator('#attribute-radar polygon[stroke-dasharray]').count()===1,'Cumulative burden overlay missing');
  assert(await page.locator('#equivalent-radar circle[aria-label]').count()===8,'Numeric equivalent tooltips missing');
  assert(await page.locator('#risk-base').isVisible(),'Separate density base missing');
  assert(!await page.locator('#reading-factor').isVisible(),'Obsolete background multiplier remains');
  assert(await page.locator('#risk-history-policy').isVisible(),'Model recovery policy missing');
  if(model.validation.community?.n)assert((await page.locator('#validation-stats').textContent()).includes('社区诊断 MAE'),'Selected community diagnostic missing');
  assert(!await page.locator('#observation-history-controls').isVisible(),'Observation controls must not change the model history trace');
  await page.locator('#timeline').hover({position:{x:120,y:120}});
  await page.waitForFunction(()=>document.getElementById('tooltip').textContent.includes('历史状态 L'));
 }else{
  await page.selectOption('#reading-background','dark');await page.waitForFunction(()=>document.getElementById('background-effect').textContent.includes('暗侧类'));
  await page.selectOption('#reading-background','light');await page.waitForFunction(()=>document.getElementById('background-effect').textContent.includes('光侧类'));
  await page.fill('#reading-factor','1.05');await page.waitForFunction(()=>document.getElementById('background-effect').textContent.includes('1.05'));
 }
 assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Analysis overflows');
 await page.screenshot({path:path.join(output,`native-${viewport.width}.png`)});
 if(risk)await page.locator('.attributes').screenshot({path:path.join(output,`risk-profile-${viewport.width}.png`)});
 await page.getByRole('button',{name:'仅 Arc',exact:true}).click();await page.waitForFunction(()=>document.getElementById('chart-title').textContent==='只有 Arc，也没有休息');
 await page.goto(base+'/formulas.html',{waitUntil:'domcontentloaded'});await page.waitForFunction(()=>document.querySelector('main').dataset.ready==='true');
 assert(await page.locator('.katex-error').count()===0,'Formula render error');
 assert(await page.locator('.fcard').count()>0,'Formula cards missing');
 assert(await page.locator('#param-table tbody tr').count()===(risk?8:model.predictor.lowModel.definition.length),'Parameter table is stale');
 assert(await page.locator(risk?'#f-axis-equivalents':'#f-environment').count()===1,risk?'Equivalent-constant formula missing':'Background formula missing');
 assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Formula page overflows');
 await page.screenshot({path:path.join(output,`formulas-${viewport.width}.png`)});
 await page.goto(base+'/rankings.html',{waitUntil:'domcontentloaded'});await page.waitForFunction(()=>document.querySelector('#rankings tbody tr')!==null);
 await page.goto(base+'/manage.html',{waitUntil:'domcontentloaded'});await page.waitForFunction(()=>document.querySelector('#chart-rows select')!==null);
 const select=page.locator('#chart-rows select').first();await select.selectOption('dark');await page.waitForFunction(()=>document.querySelector('#chart-rows select')?.value==='dark');await page.reload({waitUntil:'domcontentloaded'});await page.waitForFunction(()=>document.querySelector('#chart-rows select')?.value==='dark');
 const requests=[];const observe=request=>{
  // Scope requests to the issuing document; prior-page requests can drain during navigation.
  const source=request.headers()['referer']||request.frame().url();
  if(new URL(source).pathname==='/aspect-review.html'&&request.url().includes('/api/'))requests.push(request.url());
 };page.on('request',observe);
 await page.goto(base+'/aspect-review.html',{waitUntil:'domcontentloaded'});await page.waitForFunction(()=>!document.getElementById('task').hidden);
 await page.locator('.review-player').first().getByRole('button',{name:'播放',exact:true}).click();
 await page.waitForFunction(()=>Number(document.querySelector('.review-player input[type=range]').value)>1000);
 await page.locator('.review-player').first().getByRole('button',{name:'暂停',exact:true}).click();
 const range=page.locator('.review-player input[type=range]').first();
 assert(await range.getAttribute('min')==='1000'&&await range.getAttribute('max')==='3000','Player is not cropped to the comparison');
 assert(await page.locator('[name=familiarity],[name=basis]').count()===0,'Unnecessary questions remain');
 assert(await page.getByText('节拍音',{exact:true}).count()===0,'Sound control remains');
 const grid=page.locator('.review-player').first().getByLabel('四分线',{exact:true});
 await page.waitForFunction(()=>Number(document.querySelector('.review-player canvas').dataset.quarterLines)>0);
 const pixels=await page.locator('.review-player canvas').first().evaluate(c=>c.toDataURL());
 await grid.uncheck();assert(await page.locator('.review-player canvas').first().getAttribute('data-quarter-lines')==='0','Grid toggle failed');
 assert(await page.locator('.review-player canvas').first().evaluate(c=>c.toDataURL())!==pixels,'Quarter lines were not painted');await grid.check();
 await page.locator('input[name=answer][value=left]').check();
 await page.getByRole('button',{name:'保存并继续',exact:true}).click();await page.waitForFunction(()=>document.getElementById('progress').textContent.includes('已保存 1'));
 await page.reload({waitUntil:'domcontentloaded'});
 try{await page.waitForFunction(()=>document.querySelector('input[name=answer][value=left]')?.checked,{},{timeout:5000});}catch(e){throw Error('Saved blind answer not restored: '+JSON.stringify(await page.evaluate(async()=>({local:Object.fromEntries(Object.entries(localStorage).filter(([k])=>k.startsWith('aspect-review'))),answerControls:[...document.querySelectorAll('[name=answer]')].map(e=>({value:e.value,checked:e.checked})),server:await fetch('/api/v1/aspect-study').then(r=>r.json())}))));}
 assert(!requests.some(url=>/api\/(model|chart|calibration)|api\/v1\/(analyses|measurements|score-record)/.test(url)),'Blind page requested model or label data: '+JSON.stringify(requests));
 assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Blind preview overflows');
 await page.screenshot({path:path.join(output,`aspect-review-${viewport.width}.png`)});page.off('request',observe);
 assert(errors.length===0,errors.join('\n'));
 return {viewport,passed:true,checks:['analysis','chart-id-deep-link','model-load-order','background-options','arc-demo','formulas','rankings','persistent-background','blind-preview-playback','comparison-only','quarter-lines-no-sound','blind-answer-persistence','blind-network-boundary']};
}
