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
  await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('已对账'));
  assert(await page.locator('#model-version').textContent()===model.modelVersion,'Wrong selected model');
  await page.locator('#show-zero').check();
  await page.waitForFunction(n=>document.querySelectorAll('#terms tr').length===n,model.features.length);
  assert(await page.locator('#terms tr').count()===model.features.length,'Feature contributions missing');
  if(model.normalization==='log1-ratio')assert((await page.locator('#calc-subtitle').textContent()).includes('log₂(1+x/尺度)'),'Stale normalization explanation');
  const point=await fetch(base+'/api/a/predict?id='+encodeURIComponent(charts[0].id)).then(r=>r.json());
  assert(Math.abs(Number(await page.locator('#estimate').textContent())-point.estimate)<.00051,'Wrong displayed prediction');
  assert(!await page.locator('#error').isVisible(),'Prediction error');
  await page.locator('.segment').first().click();assert(await page.locator('#segment-detail').isVisible(),'Segment detail absent');
  const rawDetail=await page.locator('#segment-detail details pre').count()?await page.locator('#segment-detail details pre').textContent():await page.locator('#segment-detail').textContent();
  const detail=JSON.parse(rawDetail);assert(Array.isArray(detail.sources)&&Array.isArray(detail.contacts),'Source/hand trace missing');
  const unknown=point.imputedPopulationAxes.length;
  assert(await page.locator('#terms tr').filter({hasText:'训练总体期望'}).count()===unknown,'Missing hand features are misrepresented');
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
