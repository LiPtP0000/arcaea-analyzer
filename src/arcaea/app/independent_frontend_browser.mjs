// Browser checks for the frozen-A deployment; no training or annotation writes.
import fs from 'node:fs/promises';
import path from 'node:path';
import os from 'node:os';
import {pathToFileURL} from 'node:url';
const base=process.env.ANALYZER_FRONTEND_URL||'http://127.0.0.1:18896';
const output=process.env.ANALYZER_FRONTEND_OUTPUT||'runtime/independent-a-browser';
await fs.mkdir(output,{recursive:true});
let chromium;
try{({chromium}=await import('playwright-core'));}catch{({chromium}=await import(pathToFileURL(path.resolve('build/browser-tools/node_modules/playwright-core/index.mjs'))));}
let executable=process.env.CHROMIUM_PATH;
if(!executable){const cache=path.join(os.homedir(),'.cache/ms-playwright');for(const entry of (await fs.readdir(cache)).filter(x=>/^chromium-\d+$/.test(x)).sort().reverse()){const file=path.join(cache,entry,'chrome-linux/chrome');try{await fs.access(file);executable=file;break;}catch{}}}
if(!executable)throw Error('Chromium is missing');
const [model,library,formulas]=await Promise.all(['/api/a/model','/api/a/charts','/api/a/formulas'].map(p=>fetch(base+p).then(r=>r.json())));
const charts=library.charts.filter(c=>c.available),unsupported=library.charts.find(c=>!c.available);
const checks=[];const browser=await chromium.launch({executablePath:executable,headless:true,args:['--no-sandbox','--disable-dev-shm-usage','--renderer-process-limit=1']});
const assert=(ok,message)=>{if(!ok)throw Error(message);};
try{
 for(const viewport of [{width:1440,height:1000},{width:390,height:844}]){
  const page=await browser.newPage({viewport});const errors=[];page.on('pageerror',e=>errors.push(e.message));page.on('console',message=>{if(message.type()==='error')errors.push(message.text());});
  await page.goto(base+'/?chart='+encodeURIComponent(charts[0].id),{waitUntil:'domcontentloaded'});
  await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
  assert(await page.locator('header .brand').textContent()==='Arcaea 定数预测器','Wrong site title');
  assert(await page.locator('#terms, #s-trend, #sort-by-contrib, #show-zero').count()===0,'Debug UI must be removed');
  const point=await fetch(base+'/api/a/predict?id='+encodeURIComponent(charts[0].id)).then(r=>r.json());
  const estimate=point.executionAnalysis?.estimate??point.estimate;
  assert(Math.abs(Number(await page.locator('#estimate').textContent())-estimate)<.00051,'Wrong displayed prediction');
  assert(!await page.locator('#error').isVisible(),'Prediction error');
  assert(await page.locator('.peak-card').count()===3,'Expected three peak windows');
  await page.locator('.peak-card').first().click();assert(await page.locator('#segment-detail').isVisible(),'Segment detail absent');
  assert(await page.locator('#segment-detail tbody tr').count()>0,'Hand evidence missing');
  await page.locator('#segment-detail .evidence-close').click();
  const panel=page.locator('#chart-preview');
  await panel.scrollIntoViewIfNeeded();
  await page.waitForFunction(()=>document.querySelector('#chart-preview').dataset.ready==='normal');
  await panel.locator('.preview-column').first().click();
  const firstNote=panel.locator('select option').nth(1);
  if(await firstNote.count()){
   await panel.locator('select').selectOption(await firstNote.getAttribute('value'));
   assert(await panel.locator('.preview-note h4').isVisible(),'Chart note detail is absent');
  }
  await panel.getByRole('button',{name:'返回全谱'}).click();
  assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Main page overflows');
  await page.screenshot({path:path.join(output,`a-${viewport.width}.png`)});
  const next=charts.find(c=>c.id!==charts[0].id);await page.locator('#search').fill(next.id);await page.waitForTimeout(180);await page.locator('.chart:visible').first().click();
  await page.waitForFunction(id=>document.getElementById('chart-meta').textContent.includes(id),next.id);
  if(unsupported){await page.locator('#search').fill(unsupported.id);await page.waitForTimeout(180);await page.locator('.chart:visible').first().click();assert(await page.locator('#result').isHidden(),'Unsupported input silently scored');assert(await page.locator('#error a').getAttribute('href')==='/legacy.html?chart='+encodeURIComponent(unsupported.id),'Original analysis link missing');}
  await page.goto(base+'/formulas.html',{waitUntil:'domcontentloaded'});await page.waitForFunction(()=>document.getElementById('formula-page').dataset.ready==='true');
  assert(await page.locator('#parameters tr').count()===model.features.length,'Stale parameter table');
  const expectedCards=formulas.aspects.length+(Array.isArray(formulas.relation)?formulas.relation.length:0);
  assert(await page.locator('.fcard').count()===expectedCards,'Formula cards missing');
  assert(await page.locator('[data-render-error]').count()===0,'KaTeX formula rendering failed: '+JSON.stringify(await page.locator('[data-render-error]').evaluateAll(es=>es.map(e=>e.dataset.renderError))));
  assert(await page.locator('.katex').count()>formulas.aspects.length,'Formula renderer absent');
  assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Formula page overflows');
  await page.screenshot({path:path.join(output,`a-formulas-${viewport.width}.png`)});
  assert(errors.length===0,errors.join('\n'));checks.push({viewport,passed:true});await page.close();
 }
 const result={passed:true,base,modelVersion:model.modelVersion,checks};await fs.writeFile(path.join(output,'browser-verification.json'),JSON.stringify(result,null,2)+'\n');console.log(JSON.stringify(result));
}finally{await browser.close();}
