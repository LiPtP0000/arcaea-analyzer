// Serve only packaged files at the production subpath; no analyzer or gateway.
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import path from 'node:path';
import os from 'node:os';
import {pathToFileURL} from 'node:url';
import {gunzipSync} from 'node:zlib';
import {multiEvidence,matchesChart,buildLoadTimeline,qualityNames,executionNames} from '../../../web/independent-a/app.mjs';
import {CHART_PREVIEW_COLUMN_MS} from '../../../web/independent-a/chart-preview.mjs';
import {verifyAnomaly} from './anomaly_browser.mjs';
const root=process.cwd();
const {chromium}=await import(pathToFileURL(path.join(root,'build/browser-tools/node_modules/playwright-core/index.mjs')));
const entries=(await fs.readdir(path.join(os.homedir(),'.cache/ms-playwright'))).filter(s=>/^chromium-\d+$/.test(s)).sort().reverse();
const executable=process.env.CHROMIUM_PATH||path.join(os.homedir(),'.cache/ms-playwright',entries[0],'chrome-linux/chrome');
const base='https://liptp0000.github.io/arcaea-analyzer/';
const library=JSON.parse(await fs.readFile('dist/pages/pages-data/charts.json'));
const model=JSON.parse(await fs.readFile('dist/pages/pages-data/model.json'));
const charts=library.charts.filter(c=>c.available);
assert.equal(library.total,library.charts.length);
const manifest=JSON.parse(await fs.readFile('dist/pages/pages-data/manifest.json'));
assert.equal(charts.length,manifest.chartIds.length);
assert.deepEqual(charts.map(c=>c.id).sort(),[...manifest.chartIds].sort());
for(const chart of charts)assert(matchesChart(chart,{query:chart.id,coverage:'covered'}),'Unsearchable chart: '+chart.id);
const samples=['acheron:future','testify:beyond','designant:future','tempestissimo:beyond','extradimensional:eternal','sayonarahatsukoi:future','seclusion:future','blacklotus:future','lamentrain:future','lamentrain:beyond'];
async function checkExecutionBadges(browser,serve){
 // Route fixtures leave both the tracked public data and packaged data intact.
 const statuses=Object.keys(executionNames);
 const fixtures=new Map(statuses.map((status,i)=>[charts[i].id,status]));
 fixtures.set('designant:future','red-only');
 const withoutExecution=value=>{
  const {executionStatus,executionProvenance,...legacy}=value;
  if(legacy.previews)legacy.previews=Object.fromEntries(Object.entries(legacy.previews).map(([mode,p])=>[mode,withoutExecution(p)]));
  return legacy;
 };
 const fixtureContext=await browser.newContext();
 const errors=[];
 try{
  await fixtureContext.route('**/*',serve);
  let inject=false;
  await fixtureContext.route('**/pages-data/charts.json',route=>route.fulfill({status:200,contentType:'application/json',body:JSON.stringify({
   ...library,charts:library.charts.map(chart=>({...withoutExecution(chart),...(inject&&fixtures.has(chart.id)?{executionStatus:fixtures.get(chart.id)}:{})}))
  })}));
  await fixtureContext.route('**/pages-data/predict/*.json',async route=>{
   const file=path.basename(new URL(route.request().url()).pathname);
   const point=withoutExecution(JSON.parse(await fs.readFile(path.join(root,'dist/pages/pages-data/predict',file))));
   if(inject&&fixtures.has(point.chartId))point.executionStatus=fixtures.get(point.chartId);
   await route.fulfill({status:200,contentType:'application/json',body:JSON.stringify(point)});
  });
  const page=await fixtureContext.newPage();
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text());});
  for(const width of [1440,390]){
   await page.setViewportSize({width,height:1000});
   inject=false;
   await page.goto(base+'?chart='+encodeURIComponent(charts[0].id));
   await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
   assert.equal(await page.locator('.execution-badge').count(),0,'Legacy data invented execution provenance');
   assert(await page.locator('#execution-status').isHidden());
   assert((await page.locator('.chart').first().textContent()).includes(qualityNames[charts[0].qualityTier]||charts[0].qualityTier));
   assert((await page.locator('#quality').textContent()).includes('手序状态：'));
   assert.equal(await page.locator('#quality-filter option[value^="execution:"]').count(),0);
   await page.locator('#quality-filter').selectOption(charts[0].qualityTier);
   assert.equal(await page.locator('.chart:not([hidden])').count(),charts.filter(c=>c.qualityTier===charts[0].qualityTier).length);
   inject=true;
   await page.reload();
   await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
   assert.equal(await page.locator('#quality-filter option[value^="execution:"]').count(),3);
   assert.equal(await page.locator('#library .execution-badge').count(),fixtures.size);
   for(const theme of ['light','dark']){
    if(await page.locator('html').getAttribute('data-theme')!==theme)await page.locator('#theme-toggle').click();
    const colors=[];
    for(const [id,status] of [...fixtures].slice(0,3)){
     await page.locator('#quality-filter').selectOption('execution:'+status);
     const expected=charts.filter(c=>fixtures.get(c.id)===status);
     assert.deepEqual(await page.locator('.chart:not([hidden])').evaluateAll(es=>es.map(e=>e.dataset.id)),expected.map(c=>c.id));
     assert.equal(matchesChart({...charts[0],executionStatus:status},{quality:'execution:'+status}),true);
     const row=page.locator('.chart[data-id="'+id+'"]');
     const badge=row.locator('.execution-badge');
     assert.equal(await badge.textContent(),executionNames[status]);
     assert.equal(await badge.getAttribute('data-execution-status'),status);
     assert((await badge.getAttribute('title')).length>20,'Missing explanatory hover tooltip');
     await badge.hover();
     await row.click();
     await page.waitForFunction(id=>!document.getElementById('result').hidden&&document.getElementById('chart-meta').textContent===id&&document.getElementById('trace-status').textContent.includes('峰值位置'),id);
     const headerBadge=page.locator('#execution-status .execution-badge');
     assert(await headerBadge.isVisible());
     assert.equal(await headerBadge.textContent(),executionNames[status]);
     assert.equal(await headerBadge.getAttribute('title'),await badge.getAttribute('title'));
     colors.push(await headerBadge.evaluate(e=>getComputedStyle(e).color));
     for(const element of [row,headerBadge,page.locator('.filters')]){
      assert(await element.evaluate(e=>e.scrollWidth<=e.clientWidth+1),'Badge or filter text clipped');
     }
     assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Execution badge causes page overflow');
    }
    assert.equal(new Set(colors).size,3,'Execution statuses need distinct colors');
   }
   // Provenance lives on the chart envelope, even when mode payloads omit it.
   await page.locator('#quality-filter').selectOption('');
   await page.locator('.chart[data-id="designant:future"]').click();
   await page.waitForFunction(()=>document.getElementById('chart-meta').textContent==='designant:future'&&document.getElementById('trace-status').textContent.includes('峰值位置'));
   await page.locator('#designant-anomaly').click();
   await page.waitForFunction(()=>document.getElementById('result').dataset.previewMode==='anomaly');
   assert.equal(await page.locator('#execution-status .execution-badge').textContent(),executionNames['red-only']);
   if(process.env.ARCAEA_SCREENSHOT_DIR){
    await fs.mkdir(process.env.ARCAEA_SCREENSHOT_DIR,{recursive:true});
    await page.locator('.result-heading').screenshot({path:path.join(process.env.ARCAEA_SCREENSHOT_DIR,`execution-badge-${width}.png`)});
   }
   console.log(`PASS: execution badges at ${width}px; three statuses, tooltips, light/dark colors, filtering, mode switching, legacy quality fallback; zero errors.`);
  }
  assert.deepEqual(errors,[],'Execution badge fixtures must have zero console errors');
 }finally{await fixtureContext.close();}
}
async function checkTimeline(page,id,viewport){
 if(await page.locator('html').getAttribute('data-theme')!=='light')await page.locator('#theme-toggle').click();
 const raw=JSON.parse(gunzipSync(await fs.readFile('dist/pages/pages-data/explain/'+id.replace(':','--')+'.json.gz')));
 const data=buildLoadTimeline(raw.previews?.normal||raw);
 assert.equal(await page.locator('.peak-card').count(),data.peaks.length);
 assert.equal(await page.locator('#timeline path[data-channel]').count(),2);
 assert(data.bins.some(b=>b.metrics.movement>0),'Missing movement evidence');
 assert.equal(await page.locator('#timeline svg path').evaluateAll(es=>es.some(e=>/NaN|Infinity/.test(e.getAttribute('d')))),false,'Invalid curve coordinates');
 assert.equal(await page.locator('#timeline svg').evaluate(el=>Math.abs(el.getBoundingClientRect().width-el.viewBox.baseVal.width)<2),true,'Timeline did not resize');
 const card=page.locator('.peak-card').first();await card.hover();
 assert.equal(await card.evaluate(el=>el.classList.contains('is-active')),true);
 assert.equal(await page.locator('#timeline rect[data-peak="1"]').getAttribute('opacity'),'.24');
 assert(await page.locator('#timeline-tooltip').isVisible());
 await card.click();assert(await page.locator('#segment-detail').isVisible());
 assert((await page.locator('#segment-detail').textContent()).includes('个来源对象'));
 assert.equal(await page.locator('#segment-detail pre, #segment-detail details').count(),0);
 await page.locator('#segment-detail .evidence-close').click();
 const graph=page.locator('#timeline svg');await graph.focus();await graph.press('Home');
 assert((await page.locator('#timeline-tooltip').textContent()).includes(`触键频率 ${data.bins[0].metrics.actions.toFixed(1)} 次/秒`));
 await graph.press('ArrowRight');await graph.press('Enter');assert(await page.locator('#segment-detail').isVisible());
 await page.locator('#segment-detail').press('Escape');assert(!await page.locator('#segment-detail').isVisible());
 // Pointer movement in a peak band must activate the matching summary card.
 await graph.scrollIntoViewIfNeeded();const box=await graph.boundingBox();
 const peak=data.peaks[0],px=18+(box.width-36)*(peak.time-data.startMs)/(data.endMs-data.startMs);
 await graph.hover({position:{x:px,y:180}});
 assert.equal(await card.evaluate(el=>el.classList.contains('is-active')),true);
 assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Timeline causes page overflow');
 if(process.env.ARCAEA_SCREENSHOT_DIR){
  await fs.mkdir(process.env.ARCAEA_SCREENSHOT_DIR,{recursive:true});
  await page.locator('#timeline-panel').screenshot({path:path.join(process.env.ARCAEA_SCREENSHOT_DIR,`timeline-${id.replace(':','-')}-${viewport}.png`)});
 }
 await graph.press('Escape');
}
async function checkDisplayedEstimate(page,point,official){
 const hasCurrentEstimate=Number.isFinite(point.executionAnalysis?.estimate);
 const estimate=hasCurrentEstimate?point.executionAnalysis.estimate:point.estimate;
 assert.equal(await page.locator('#estimate').textContent(),estimate.toFixed(3));
 assert.equal(await page.locator('#estimate-label').textContent(),hasCurrentEstimate?'预测定数':'冻结模型预测定数');
 if(official!=null){
  const diff=estimate-official;
  assert.equal(await page.locator('#official').textContent(),`官方 ${Number(official).toFixed(1)} (差值 ${diff>=0?'+':''}${diff.toFixed(2)})`);
 }
}
async function checkChartPreview(page, viewport) {
 const id='arcanaeden:beyond';
 const expected=JSON.parse(gunzipSync(await fs.readFile('dist/pages/pages-data/chart-preview/normal/arcanaeden--beyond.json.gz')));
 const thumb=expected.notes.find(note=>(note.presses||note.runs||[]).some(p=>expected.contacts[p.contact].finger.endsWith('.thumb')));
 assert.equal(expected.notes.reduce((total,note)=>total+(note.hits||0),0),2134);
 assert(Object.values(expected.contacts).filter(c=>c.finger.endsWith('.thumb')).length>=4,'Expected certified thumb contacts');
 assert(thumb,'Expected a note with a thumb contact');
 await page.goto(base+'?chart='+encodeURIComponent(id));
 const panel=page.locator('#chart-preview');
 await panel.waitFor();
 const overviewStart=performance.now();
 await panel.scrollIntoViewIfNeeded();
 await page.waitForFunction(()=>{
  const canvas=document.querySelector('.preview-column canvas');
  return canvas?.clientHeight>0&&canvas.height===Math.round(canvas.clientHeight*Math.min(2,devicePixelRatio));
 });
 const overviewMs=Math.round(performance.now()-overviewStart);
 const columns=panel.locator('.preview-column');
 assert.equal(await columns.count(),Math.ceil((expected.endMs-expected.startMs)/CHART_PREVIEW_COLUMN_MS));
 const inkWidth=await columns.first().locator('canvas').evaluate(canvas=>{
  const {width,height}=canvas;
  const pixels=canvas.getContext('2d').getImageData(0,0,width,height).data;
  let min=width,max=-1;
  for(let i=0;i<pixels.length;i+=4){
   const r=pixels[i],g=pixels[i+1],b=pixels[i+2];
   const tap=r>=130&&r>g+8&&b>r+15;
   const sky=r>=60&&g>r+32&&b>g+8;
   if(tap||sky){const x=(i/4)%width;min=Math.min(min,x);max=Math.max(max,x);}
  }
  return (max-min)/width;
 });
 assert(inkWidth>.30,'Distant decorative traces compressed the playable lanes');
 const zoomStart=performance.now();
 await columns.nth(Math.floor((thumb.t0-expected.startMs)/CHART_PREVIEW_COLUMN_MS)).click();
 await page.waitForFunction(()=>{
  const canvas=document.querySelector('.preview-zoom canvas');
  return canvas?.clientHeight>0&&canvas.height===Math.round(canvas.clientHeight*Math.min(2,devicePixelRatio));
 });
 const zoomMs=Math.round(performance.now()-zoomStart);
 await panel.locator('select').selectOption(thumb.id);
 assert.match(await panel.locator('.preview-note').textContent(),/拇指.*(?:按下|接触)/);
 const plot=panel.locator('.preview-zoom canvas');
 assert.equal(await plot.getAttribute('data-highlighted-note'),thumb.id);
 const seek=async seconds=>{
  await panel.getByRole('spinbutton',{name:'跳到（秒）'}).fill(String(seconds));
  await panel.getByRole('button',{name:'定位',exact:true}).click();
 };
 await seek(0);
 const pair=expected.notes.filter(n=>n.kind==='sky' && n.t0===2274);
 assert.equal(pair.length,2);
 const {width,height}=await plot.boundingBox();
 // Arcana Eden uses six lanes with horizontal bounds of −1 and 2.
 const position=note=>({x:39+(width-97)*(note.x+1)/3,
                        y:height-18-(height-34)*note.t0/CHART_PREVIEW_COLUMN_MS});
 await plot.hover({position:position(pair[0])});
 assert.equal(await plot.getAttribute('data-highlighted-note'),pair[0].id);
 await plot.click({position:position(pair[0])});
 assert.equal(await panel.locator('select').inputValue(),pair[0].id);
 await plot.hover({position:position(pair[1])});
 assert.equal(await plot.getAttribute('data-highlighted-note'),pair[1].id);
 await panel.getByRole('button',{name:'返回全谱'}).hover();
 assert.equal(await plot.getAttribute('data-highlighted-note'),pair[0].id);
 await page.evaluate(()=>{
  const proto=CanvasRenderingContext2D.prototype,fillText=proto.fillText;
  window.previewBpmLabels=[];
  window.restorePreviewFillText=()=>{proto.fillText=fillText;};
  proto.fillText=function(text,...args){
   if(text.endsWith(' BPM')) window.previewBpmLabels.push([text,args[1]]);
   return fillText.call(this,text,...args);
  };
 });
 await seek(31);
 const bpm=await page.evaluate(()=>{
  window.restorePreviewFillText();
  return [...new Map(window.previewBpmLabels.map(entry=>[entry.join('/'),entry[0]])).values()];
 });
 assert.deepEqual(bpm,['30.14 BPM','211 BPM'],'BPM labels must skip repeated timing');
 await page.evaluate(()=>{
  const proto=CanvasRenderingContext2D.prototype,gradient=proto.createLinearGradient;
  window.previewKeyHeights=[];
  window.restorePreviewGradient=()=>{proto.createLinearGradient=gradient;};
  proto.createLinearGradient=function(x0,y0,x1,y1){
   if(x0===0 && x1===0) window.previewKeyHeights.push(Math.round((y1-y0)*100)/100);
   return gradient.call(this,x0,y0,x1,y1);
  };
 });
 await seek(60); // Includes isolated notes and consecutive sky notes 71 ms apart.
 const keyHeights=await page.evaluate(()=>{
  window.restorePreviewGradient();
  return [...new Set(window.previewKeyHeights)].sort((a,b)=>a-b);
 });
 assert.deepEqual(keyHeights,[14,15],'Note dimensions must stay consistent across densities');
 if(process.env.ARCAEA_SCREENSHOT_DIR){
  await fs.mkdir(process.env.ARCAEA_SCREENSHOT_DIR,{recursive:true});
  await seek(24);
  await panel.locator('.preview-zoom').screenshot({path:path.join(process.env.ARCAEA_SCREENSHOT_DIR,`chart-preview-detail-${viewport}.png`)});
 }
 await panel.getByRole('button',{name:'返回全谱'}).click();
 assert(await columns.first().isVisible());
 await page.locator('.peak-card').first().click();
 await page.getByRole('button',{name:'查看此段谱面'}).click();
 await panel.locator('.preview-zoom').waitFor();
 assert(await panel.locator('.preview-interval').isVisible());
 assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Chart preview overflows');
 if(process.env.ARCAEA_SCREENSHOT_DIR){
  await fs.mkdir(process.env.ARCAEA_SCREENSHOT_DIR,{recursive:true});
  await panel.getByRole('button',{name:'返回全谱'}).click();
  await panel.screenshot({path:path.join(process.env.ARCAEA_SCREENSHOT_DIR,`chart-preview-${viewport}.png`)});
 }
 console.log(`Arcana Eden BYD preview at ${viewport}px, overview ${overviewMs} ms, zoom ${zoomMs} ms (browser end-to-end).`);
}
let medalChart;
for(const chart of charts){
 const point=JSON.parse(await fs.readFile('dist/pages/pages-data/predict/'+chart.id.replace(':','--')+'.json'));
 if(multiEvidence(point).active){medalChart=chart;break;}
}
const browser=await chromium.launch({executablePath:executable,headless:true,args:['--no-sandbox','--disable-dev-shm-usage','--renderer-process-limit=1','--num-raster-threads=1','--enable-unsafe-swiftshader']});
try{
 const context=await browser.newContext({viewport:{width:1440,height:1000}});
 await context.addInitScript(()=>{if(!localStorage.getItem('arcaea-a-theme'))localStorage.setItem('arcaea-a-theme','light');});
 const errors=[];let apiCalls=0;const reads=[];
 const serve=async route=>{
  const url=new URL(route.request().url());
  assert(url.href.startsWith(base),'Request escaped packaged site: '+url.href);
  assert.equal(route.request().method(),'GET');
  if(url.pathname.includes('/api/'))apiCalls++;
  if(['/a/app.mjs','/a/transport.mjs','/a/anomaly-effects.mjs','/a/chart-preview.mjs'].some(p=>url.pathname.endsWith(p)))assert(url.searchParams.has('v'),'Unversioned module request: '+url.href);
  const relative=url.pathname.slice('/arcaea-analyzer/'.length)||'index.html';reads.push(relative);
  const types={'.html':'text/html','.mjs':'text/javascript','.css':'text/css','.json':'application/json','.gz':'application/gzip','.woff2':'font/woff2'};
  try{await route.fulfill({status:200,contentType:types[path.extname(relative)]||'application/octet-stream',body:await fs.readFile(path.join(root,'dist/pages',relative))});}
  catch{await route.fulfill({status:404,contentType:'application/json',body:JSON.stringify({error:'Snapshot unavailable'})});}
 };
 await context.route('**/*',serve);
 await checkExecutionBadges(browser,serve);
 if(!process.env.ARCAEA_PROFILE_ONLY)await verifyAnomaly({browser,serve,base,output:process.env.ARCAEA_SCREENSHOT_DIR});
 const page=await context.newPage();page.on('pageerror',e=>errors.push(e.message));page.on('console',m=>{if(m.type()==='error')errors.push(m.text());});
 for(const chart of [charts[0],...(medalChart?[medalChart]:[]),...samples.map(id=>{const chart=charts.find(c=>c.id===id);assert(chart,id);return chart;}),charts.at(-1)]){
  await page.goto(base+'?chart='+encodeURIComponent(chart.id));
  await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
  assert(!await page.locator('#error').isVisible(),'Prediction failed');
  assert.deepEqual((await page.locator('.chart').evaluateAll(nodes=>nodes.map(n=>n.dataset.id))).sort(),charts.map(c=>c.id).sort());
  assert.equal(await page.locator('.chart:disabled').count(),0);
  await page.locator('#search').fill(chart.id);
  const selected=page.locator('.chart[data-id="'+chart.id+'"]');
  await selected.waitFor({state:'visible'});
  await selected.click();
  await page.waitForFunction(id=>document.getElementById('chart-meta').textContent===id&&document.getElementById('trace-status').textContent.includes('峰值位置'),chart.id);
  await page.locator('#search').fill('');
  assert.equal(await page.locator('.share-panel').count(),0);
  assert(new URL(page.url()).pathname==='/arcaea-analyzer/','Deep link escaped project subpath');
  const expected=JSON.parse(await fs.readFile('dist/pages/pages-data/predict/'+chart.id.replace(':','--')+'.json'));
  const rows=page.locator('#attribute-bars .attribute-row');
  assert.equal(await rows.count(),8,'All eight domains must be displayed');
  const axes=['endurance','burst','aim','technique','arc','coordination','rhythm','visual'];
  assert.equal(await page.locator('#attribute-radar polygon[data-layer="physical"][stroke-dasharray]').count(),1);
  assert.equal(await page.locator('#attribute-radar polygon[data-layer="contribution"]').count(),1);
  assert.equal(await page.locator('#attribute-radar polygon[data-grid]').count(),4);
  for(const [i,row] of (await rows.all()).entries()){
   const profile=expected.loadProfile[axes[i]];
   assert(!/未知|手序待完善/.test(await row.textContent()),'Measured domain shown as unknown');
   assert.equal(await row.locator('.attribute-grade').textContent(),profile.contrib_grade);
   assert((await row.textContent()).includes(`物理 ${profile.raw_feature_score.toFixed(1)} (${profile.raw_feature_grade})`));
   assert((await row.textContent()).includes(`#${profile.raw_feature_rank}/${profile.raw_feature_total}`));
   if(profile.is_near_zero){
    assert.equal(await row.locator('.attribute-score strong').textContent(),'—');
    assert.equal(await row.locator('.attribute-fill').evaluate(e=>e.style.width),'0%');
   }
  }
  if(chart.id==='tempestissimo:beyond'&&process.env.ARCAEA_SCREENSHOT_DIR){
   await fs.mkdir(process.env.ARCAEA_SCREENSHOT_DIR,{recursive:true});
   for(const width of [1440,390]){
    await page.setViewportSize({width,height:1000});
    await page.waitForTimeout(180);
    assert(await page.locator("#attribute-radar text").evaluateAll(nodes=>nodes.every(el=>parseFloat(getComputedStyle(el).fontSize)*Math.abs(el.getScreenCTM().a)>=11.99)),"Radar labels shrink below 12px");
    assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Dual profile overflows');
    await page.locator('.profile-panel').screenshot({path:path.join(process.env.ARCAEA_SCREENSHOT_DIR,`dual-profile-${width}.png`)});
    if(width===1440){
     if(await page.locator('html').getAttribute('data-theme')!=='light')await page.locator('#theme-toggle').click();
     await page.waitForTimeout(120);
     await page.goto(base+'?chart=coastalhighway%3Afuture');
     await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
     assert.equal(await page.locator('#attribute-radar [data-layer="physical"]').evaluate(el=>getComputedStyle(el).stroke),'rgb(82, 101, 123)','Light physical outline contrast');
     await page.locator('.profile-panel').screenshot({path:path.join(process.env.ARCAEA_SCREENSHOT_DIR,'dual-profile-light.png')});
     await page.locator('#theme-toggle').click();await page.waitForTimeout(120);
     await page.goto(base+'?chart='+encodeURIComponent(chart.id));
     await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
     assert.equal(await page.locator('#attribute-radar [data-layer="physical"]').evaluate(el=>getComputedStyle(el).stroke),'rgb(186, 199, 216)','Dark physical outline contrast');
    }
   }
   await page.setViewportSize({width:1440,height:1000});
  }
  assert.equal(await page.locator('#radar-legend button').count(),3);
  const physicalToggle=page.locator('[data-toggle-layer="physical"]');
  await physicalToggle.click();
  assert.equal(await physicalToggle.getAttribute('aria-pressed'),'false');
  assert(!await page.locator('[data-layer-group="physical"]').isVisible());
  await physicalToggle.click();
  assert(await page.locator('[data-layer-group="physical"]').isVisible());
  await rows.first().hover();
  assert(await page.locator('.radar-axis[data-profile-axis="endurance"]').evaluate(el=>el.classList.contains('is-active')));
  assert.equal(await page.locator('.radar-point.is-active').count(),2);
  await page.locator('.radar-label[data-profile-axis="visual"] text').first().hover();
  assert(await rows.last().evaluate(el=>el.classList.contains('is-active')));
  await page.locator('.radar-label[data-profile-axis="visual"]').press('Escape');
  for(const [i,row] of (await rows.all()).entries()){
   const profile=expected.loadProfile[axes[i]];
   assert.equal(await row.locator('.physical-marker').evaluate(el=>parseFloat(el.style.left)),profile.raw_feature_score*10);
   assert((await row.locator('.physical-detail').textContent()).includes(profile.raw_feature_value.toFixed(4)));
   if(profile.is_near_zero)assert((await row.textContent()).includes('当前区间未触发额外加分'));
  }
  assert((await rows.nth(6).textContent()).includes('原始节奏熵'));
  assert((await rows.nth(6).textContent()).includes('(前 '));
  assert(await page.locator('#attribute-radar text[font-weight="800"]').evaluateAll(nodes=>nodes.length===8&&nodes.every(el=>!el.textContent.includes('/')&&el.textContent.includes(' '))),'Compact bold dual grades missing');
  await page.locator('#profile-help').focus();
  assert((await page.locator('.profile-tooltip').textContent()).includes('610训练参考库正贡献样本'));
  await page.locator('#profile-help').press('Escape');
  const rhythmRow=rows.nth(6);
  await rhythmRow.focus();
  assert((await page.locator('.profile-tooltip').textContent()).includes(expected.loadProfile.rhythm.raw_feature_value.toFixed(4)),'Raw physical value missing from tooltip: '+JSON.stringify({id:chart.id,expected:expected.loadProfile.rhythm.raw_feature_value.toFixed(4),actual:await page.locator('.profile-tooltip').textContent()}));
  if(chart.id==='tempestissimo:beyond'&&process.env.ARCAEA_SCREENSHOT_DIR)await page.locator('.profile-tooltip').screenshot({path:path.join(process.env.ARCAEA_SCREENSHOT_DIR,'rhythm-tooltip.png')});
  await rhythmRow.press('Escape');await rhythmRow.evaluate(el=>el.blur());
  const tiny=await page.locator('body *').evaluateAll(nodes=>nodes.filter(el=>!el.closest('svg')&&el.getClientRects().length&&[...el.childNodes].some(n=>n.nodeType===3&&n.textContent.trim())&&parseFloat(getComputedStyle(el).fontSize)<12).map(el=>({tag:el.tagName,text:el.textContent.slice(0,40),size:getComputedStyle(el).fontSize})));
  assert.deepEqual(tiny,[],'Visible text below 12px');
  const award=multiEvidence(expected);
  assert.equal(await page.locator('#multi-bonus').isVisible(),award.active,'Multi medal visibility differs from measured evidence');
  assert.equal(await page.locator('#attribute-radar .gold-medal').count(),award.active?1:0,'Radar medal differs from bonus badge');
  await checkDisplayedEstimate(page,expected,chart.official);
  assert.equal(await page.locator('#terms, #s-trend, #sort-by-contrib, #show-zero').count(),0,'Debug UI must be removed');
  await checkTimeline(page,chart.id,1440);
 }
 assert.equal(await page.locator('.kpi-strip, .scope-box, #execution-estimate, #coverage, #model-version, #snapshot-info').count(),0);
 assert.equal(await page.locator('header .brand').textContent(),'Arcaea 定数预测器');
 assert(await page.locator('.profile-panel #density-kpi').isVisible());
 await checkChartPreview(page,1440);
 for(const [song,difficulty] of [['designant','future'],['designant','beyond'],['lamentrain','future'],['lamentrain','beyond']]){
  const id=song+':'+difficulty;
  const expected=JSON.parse(await fs.readFile('dist/pages/pages-data/predict/'+id.replace(':','--')+'.json'));
  assert(expected.previews?.normal&&expected.previews?.anomaly,'Both measured previews are required');
  await page.goto(base+'?chart='+encodeURIComponent(id));
  await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
  assert(await page.locator('#designant-panel').isVisible());
  await page.locator('#designant-anomaly').click();
  await page.waitForFunction(()=>document.getElementById('result').dataset.previewMode==='anomaly'&&document.getElementById('trace-status').textContent.includes('峰值位置'));
  await checkDisplayedEstimate(page,expected.previews.anomaly);
  assert.equal(await page.locator('#designant-anomaly').getAttribute('aria-pressed'),'true');
  assert((await page.locator('#official').textContent()).includes('不对齐官方定数'));
  assert(!(await page.locator('#official').textContent()).includes('差值'));
  assert.equal(await page.locator('#result').evaluate(e=>getComputedStyle(e).borderTopColor),'rgb(168, 85, 247)');
  assert.equal(await page.locator('#result').evaluate(e=>getComputedStyle(e).borderTopWidth),'2px');
  if(process.env.ARCAEA_SCREENSHOT_DIR&&(id==='designant:future'||id==='lamentrain:beyond')){
   await fs.mkdir(process.env.ARCAEA_SCREENSHOT_DIR,{recursive:true});
   await page.screenshot({path:path.join(process.env.ARCAEA_SCREENSHOT_DIR,song+'-'+difficulty+'-anomaly.png')});
  }
  await page.locator('#designant-normal').click();
  await page.waitForFunction(()=>document.getElementById('result').dataset.previewMode==='normal');
  await checkDisplayedEstimate(page,expected.previews.normal,charts.find(chart=>chart.id===id).official);
  if(process.env.ARCAEA_SCREENSHOT_DIR&&(id==='designant:future'||id==='lamentrain:beyond'))
   await page.screenshot({path:path.join(process.env.ARCAEA_SCREENSHOT_DIR,song+'-'+difficulty+'-normal.png')});
  await page.goto(base+'?chart='+encodeURIComponent(id)+'&mode=anomaly');
  await page.waitForFunction(()=>document.getElementById('result').dataset.previewMode==='anomaly');
  await page.locator('#chart-preview').scrollIntoViewIfNeeded();
  await page.waitForFunction(()=>document.getElementById('chart-preview').dataset.ready==='anomaly');
 }
 await page.goto(base+'?chart=yourbestnightmare%3Abeyond&mode=anomaly');
 await page.waitForFunction(()=>document.getElementById('result').dataset.previewMode==='anomaly'&&
  document.getElementById('chart-meta').textContent==='yourbestnightmare:beyond');
 const greenPoint=JSON.parse(await fs.readFile('dist/pages/pages-data/predict/yourbestnightmare--beyond.json')).previews.anomaly;
 if(Number.isFinite(greenPoint.executionAnalysis?.estimate)){
  await checkDisplayedEstimate(page,greenPoint,null);
  assert((await page.locator('#official').textContent()).includes('不对齐官方定数'));
  assert(await page.locator('.calc-panel').isVisible());
 }else{
  assert((await page.locator('#official').textContent()).includes('不参与定数'));
  assert(!await page.locator('#estimate').isVisible());
  assert(!await page.locator('.calc-panel').isVisible());
 }
 await page.locator('#chart-preview').scrollIntoViewIfNeeded();
 await page.waitForFunction(()=>document.getElementById('chart-preview').dataset.ready==='anomaly');
 await page.locator('#designant-normal').click();
 await page.waitForFunction(()=>document.getElementById('result').dataset.previewMode==='normal');
 assert((await page.locator('#designant-mode-note').textContent()).includes('绿蛇无需判定'));
 const normalFallback=JSON.parse(await fs.readFile('dist/pages/pages-data/predict/yourbestnightmare--beyond.json')).previews.normal;
 await checkDisplayedEstimate(page,normalFallback,charts.find(chart=>chart.id==='yourbestnightmare:beyond').official);
 await page.locator('#search').fill('no-such-chart-xyz');
 await page.waitForFunction(()=>![...document.querySelectorAll('.chart')].some(e=>!e.hidden));
 await page.locator('#search').fill('');
 await page.setViewportSize({width:390,height:844});
 assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Mobile overflow');
 await checkChartPreview(page,390);
 for(const id of ['sayonarahatsukoi:future','acheron:future','designant:future']){
  await page.goto(base+'?chart='+encodeURIComponent(id));
  await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
  await checkTimeline(page,id,390);
  assert.equal(await page.locator('.peak-highlights').evaluate(el=>getComputedStyle(el).gridTemplateColumns.split(' ').length),1);
 }
 // Verify older mobile browsers without DecompressionStream still decode .json.gz traces & chart previews.
 const fallbackContext=await browser.newContext({viewport:{width:390,height:844}});
 await fallbackContext.route('**/*',serve);
 await fallbackContext.addInitScript(()=>{try{delete window.DecompressionStream;}catch{window.DecompressionStream=undefined;}});
 const fallbackPage=await fallbackContext.newPage();
 const fallbackErrors=[];
 fallbackPage.on('pageerror',e=>fallbackErrors.push(e.message));
 fallbackPage.on('console',m=>{if(m.type()==='error')fallbackErrors.push(m.text());});
 await fallbackPage.goto(base+'?chart='+encodeURIComponent('worldender:beyond'));
 await fallbackPage.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
 await fallbackPage.locator('#chart-preview').scrollIntoViewIfNeeded();
 await fallbackPage.waitForFunction(()=>document.getElementById('chart-preview').dataset.ready==='normal');
 assert.equal(await fallbackPage.evaluate(()=>typeof window.DecompressionStream),'undefined');
 assert.deepEqual(fallbackErrors,[],'Mobile fallback without DecompressionStream must have zero errors');
 await fallbackContext.close();
 await context.route('**/pages-data/explain/sayonarahatsukoi--future.json.gz',route=>route.fulfill({status:200,contentType:'application/json',body:'{}'}));
 await Promise.all([page.waitForResponse(response=>response.url().endsWith('sayonarahatsukoi--future.json.gz')),page.goto(base+'?chart=sayonarahatsukoi%3Afuture')]);
 assert(!await page.locator('#timeline-panel').isVisible(),'Missing evidence must omit the timeline');
 await page.goto(base+'formulas.html');
 await page.waitForFunction(()=>document.getElementById('formula-page').dataset.ready==='true');
 assert(await page.locator('.katex').count()>0);
 assert((await page.getByRole('link',{name:'下载模型 JSON'}).getAttribute('href')).endsWith('/pages-data/model.json'));
 assert((await page.getByRole('link',{name:'下载公式 JSON'}).getAttribute('href')).endsWith('/pages-data/formulas.json'));
 assert.equal(await page.locator('.share-panel').count(),0);
 assert.equal(apiCalls,0,'Static site must not call backend APIs');
 assert(reads.some(p=>p.startsWith('pages-data/explain/')));
 assert.deepEqual(errors,[]);
 // A missing snapshot must show an error, never a successful empty result.
 await context.route('**/pages-data/model.json',route=>route.fulfill({status:404,contentType:'application/json',body:'{"error":"Snapshot unavailable"}'}));
 await page.goto(base);
 await page.locator('#error').waitFor({state:'visible'});
 assert((await page.locator('#error').textContent()).includes('Snapshot unavailable'));
 console.log('PASS: static predictions, compressed traces and chart previews, deep links, filtering, formulas, mobile layout, missing-data errors; no backend.');
}finally{await browser.close();}
