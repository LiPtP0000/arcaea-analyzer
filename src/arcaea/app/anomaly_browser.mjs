// Browser evidence for the visual lifecycle, including RAFs, GL resources and fallbacks.
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import path from 'node:path';
import {ANOMALY_THEMES,SONG_THEMES} from '../../../web/independent-a/anomaly-effects.mjs';

function auditFrames(){
 const request=window.requestAnimationFrame.bind(window),cancel=window.cancelAnimationFrame.bind(window),pending=new Set();
 const audit=window.__anomalyAudit={requested:0,completed:0,pending:0,contexts:0,glResources:0};
 window.requestAnimationFrame=callback=>{
  let id=request(now=>{pending.delete(id);audit.pending=pending.size;audit.completed++;callback(now);});
  pending.add(id);audit.pending=pending.size;audit.requested++;return id;
 };
 window.cancelAnimationFrame=id=>{pending.delete(id);audit.pending=pending.size;cancel(id);};
 const getContext=HTMLCanvasElement.prototype.getContext;
 const seen=new WeakSet();
 HTMLCanvasElement.prototype.getContext=function(type,...args){
  const gl=getContext.call(this,type,...args);
  if(gl&&type==='webgl'&&!seen.has(gl)){
   seen.add(gl);audit.contexts++;
   for(const [create,remove] of [['createShader','deleteShader'],['createProgram','deleteProgram'],['createBuffer','deleteBuffer']]){
    const allocate=gl[create].bind(gl),release=gl[remove].bind(gl);const live=new Set();
    gl[create]=(...values)=>{const object=allocate(...values);if(object){live.add(object);audit.glResources++;}return object;};
    gl[remove]=object=>{if(live.delete(object))audit.glResources--;return release(object);};
   }
  }
  return gl;
 };
}

export async function verifyAnomaly({browser,serve,base,output}){
 const report=[];
 if(output)await fs.mkdir(output,{recursive:true});
 for(const mobile of [false,true]){
  const context=await browser.newContext({viewport:mobile?{width:390,height:844}:{width:1440,height:1000},isMobile:mobile,hasTouch:mobile,deviceScaleFactor:1});
  await context.route('**/*',serve);await context.addInitScript(auditFrames);
  const page=await context.newPage(),errors=[];
  page.on('pageerror',error=>errors.push(error.message));page.on('console',message=>{if(message.type()==='error')errors.push(message.text());});
  const stopped=async()=>{
   await page.waitForFunction(()=>document.getElementById('result').dataset.anomalyMotion==='stopped');
   assert.deepEqual(await page.evaluate(()=>({pending:__anomalyAudit.pending,resources:__anomalyAudit.glResources,canvases:document.querySelectorAll('.anomaly-backdrop').length})),{pending:0,resources:0,canvases:0});
   const before=await page.evaluate(()=>__anomalyAudit.requested);await page.waitForTimeout(220);
   assert.equal(await page.evaluate(()=>__anomalyAudit.requested),before,'Inactive mode scheduled animation frames');
   assert.equal(await page.locator('#result').evaluate(e=>e.getAnimations({subtree:true}).filter(a=>a.playState==='running'&&a.effect.getTiming().iterations===Infinity).length),0);
  };
  for(const id of ['designant:future','designant:beyond','lamentrain:future','lamentrain:beyond']){
   await page.goto(base+'?chart='+encodeURIComponent(id));
   await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
   await stopped();
   for(const removed of ['designant:past','designant:present']){
    assert.equal(await page.locator(`.chart[data-id="${removed}"]`).count(),0);
    await page.locator('#search').fill(removed);
    await page.waitForFunction(()=>document.querySelectorAll('.chart:not([hidden])').length===0);
   }
   await page.locator('#search').fill('');
   await page.locator('#designant-anomaly').click();
   await page.waitForFunction(()=>document.getElementById('result').dataset.anomalyMotion==='running'&&document.getElementById('trace-status').textContent.includes('峰值位置'));
   await page.waitForTimeout(460);
   assert.equal(await page.locator('.anomaly-backdrop').count(),1);
   assert.equal(await page.locator('#result').getAttribute('data-anomaly-renderer'),'webgl','The primary shader path must run in Chromium');
   assert.equal(await page.evaluate(()=>document.querySelector('.anomaly-backdrop').getContext('webgl').getError()),0);
   assert(!(await page.locator('#official').textContent()).includes('差值'));
   assert.equal(await page.locator('#result').evaluate(e=>getComputedStyle(e).borderTopColor),'rgb(168, 85, 247)');
   assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Anomaly mobile overflow');
   const heading=page.locator('.result-heading');
   if(!mobile){
    const box=await heading.boundingBox();await page.mouse.move(box.x+box.width*.85,box.y+box.height*.3);await page.waitForTimeout(220);
    assert.notEqual(await heading.evaluate(e=>e.style.getPropertyValue('--tilt-y')),'0.000deg');
   }else assert.equal(await heading.evaluate(e=>e.style.getPropertyValue('--tilt-y')),'0.000deg');
   if(output){
    await page.locator('#result').scrollIntoViewIfNeeded();
    await page.screenshot({path:path.join(output,`${id.replace(':','-')}-${mobile?'mobile':'desktop'}-anomaly.png`)});
    if(mobile&&id==='designant:future'){
     await page.locator('#attribute-bars').scrollIntoViewIfNeeded();
     await page.screenshot({path:path.join(output,'designant-future-mobile-profile.png')});
    }
   }
   await page.locator('#designant-normal').click();await stopped();
   assert(!await page.locator('#result').evaluate(e=>e.classList.contains('anomaly-skin')));
   if(output&&id==='designant:future')await page.screenshot({path:path.join(output,`designant-future-${mobile?'mobile':'desktop'}-normal.png`)});
   report.push({id,mobile,renderer:'webgl',passed:true});
  }
  // Repeated switches must return to zero live GL objects and zero frame handles.
  const cdp=await context.newCDPSession(page);
  await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置')&&document.getElementById('result').getAnimations({subtree:true}).length===0);
  await cdp.send('HeapProfiler.collectGarbage');const heapBefore=await cdp.send('Memory.getDOMCounters');
  for(let i=0;i<10;i++){
   await page.locator('#designant-anomaly').click();
   await page.waitForFunction(()=>Boolean(document.querySelector('.anomaly-backdrop')));
   await page.locator('#designant-normal').click();
  }
  await stopped();await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置')&&document.getElementById('result').getAnimations({subtree:true}).length===0);
  await cdp.send('HeapProfiler.collectGarbage');const heapAfter=await cdp.send('Memory.getDOMCounters');
  assert(heapAfter.nodes<=heapBefore.nodes+40,`Retained DOM nodes: ${JSON.stringify({heapBefore,heapAfter})}`);
  assert(heapAfter.jsEventListeners<=heapBefore.jsEventListeners+4,'Event listeners accumulated across switches');
  await page.locator('#designant-anomaly').click();
  // Exercise the visibilitychange lifecycle deterministically in headless Chromium.
  await page.evaluate(()=>{Object.defineProperty(document,'hidden',{configurable:true,value:true});document.dispatchEvent(new Event('visibilitychange'));});
  await stopped();
  await page.evaluate(()=>{delete document.hidden;document.dispatchEvent(new Event('visibilitychange'));});
  await page.waitForFunction(()=>Boolean(document.querySelector('.anomaly-backdrop')));
  await page.evaluate(()=>document.querySelector('.anomaly-backdrop').getContext('webgl').getExtension('WEBGL_lose_context').loseContext());
  await page.waitForFunction(()=>document.getElementById('result').dataset.anomalyRenderer==='canvas');
  assert.equal(await page.evaluate(()=>__anomalyAudit.glResources),0,'Context loss retained GL resources');
  await page.emulateMedia({reducedMotion:'reduce'});await stopped();
  assert.equal(await page.locator('.result-heading').evaluate(e=>getComputedStyle(e).transform),'none');
  assert.equal(await page.locator('#result').evaluate(e=>getComputedStyle(e).borderTopColor),'rgb(168, 85, 247)');
  if(output)await page.screenshot({path:path.join(output,`anomaly-${mobile?'mobile':'desktop'}-reduced-motion.png`)});
  await page.locator('#designant-normal').click();await stopped();
  // A light normal theme must still produce a dark, readable anomaly panel.
  await page.locator('#theme-toggle').click();
  await page.locator('#designant-anomaly').click();
  assert.equal(await page.locator('#result').evaluate(e=>getComputedStyle(e).color),'rgb(248, 246, 252)');
  if(output)await page.screenshot({path:path.join(output,`anomaly-${mobile?'mobile':'desktop'}-light-theme.png`)});
  await page.locator('#designant-normal').click();await stopped();
  await page.emulateMedia({reducedMotion:'no-preference'});
  const catalog=JSON.parse(await fs.readFile('dist/pages/pages-data/charts.json')).charts;
  for(const [song,key] of Object.entries(SONG_THEMES)){
   const rows=catalog.filter(c=>c.id.split(':')[0]===song);
   for(const chart of rows){
    // A mode=anomaly URL must not invent alternate data for a native skin.
    await page.goto(base+'?chart='+encodeURIComponent(chart.id)+'&mode=anomaly');
    await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
    assert.equal(await page.locator('#result').getAttribute('data-anomaly-theme'),key);
    assert.equal(await page.locator('#result').getAttribute('data-preview-mode'),'normal');
    assert(!await page.locator('#designant-panel').isVisible());
    assert((await page.locator('#official').textContent()).includes('差值'));
    assert((await page.locator('#official').textContent()).includes(Number(chart.official).toFixed(1)));
    assert.equal(await page.locator('#anomaly-title').textContent(),ANOMALY_THEMES[key].title);
    assert.equal(await page.locator('#result').getAttribute('data-anomaly-renderer'),'webgl');
    const predicted=JSON.parse(await fs.readFile('dist/pages/pages-data/predict/'+chart.id.replace(':','--')+'.json'));
    const estimate=predicted.executionAnalysis?.estimate??predicted.estimate;
    assert(Math.abs(Number(await page.locator('#estimate').textContent())-estimate)<.00051);
    assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Theme overflow: '+chart.id);
   }
   if(output){
    await page.waitForTimeout(450);await page.locator('#result').scrollIntoViewIfNeeded();
    await page.screenshot({path:path.join(output,`${key}-${mobile?'mobile':'desktop'}.png`)});
   }
   await page.emulateMedia({reducedMotion:'reduce'});await stopped();
   assert(await page.locator('.anomaly-altar').isVisible());
   await page.emulateMedia({reducedMotion:'no-preference'});
   report.push({theme:key,song,charts:rows.map(c=>c.id),mobile,officialComparison:true,passed:true});
  }
  assert.deepEqual(errors,[]);
  report.push({mobile,lifecycle:true,heapBefore,heapAfter,errors});
  await context.close();
 }
 for(const fallback of ['canvas','css']){
  const context=await browser.newContext({viewport:{width:1100,height:900}});await context.route('**/*',serve);await context.addInitScript(auditFrames);
  await context.addInitScript(mode=>{
   const get=HTMLCanvasElement.prototype.getContext;
   HTMLCanvasElement.prototype.getContext=function(type,...args){return type==='webgl'||mode==='css'?null:get.call(this,type,...args);};
  },fallback);
  const page=await context.newPage();const errors=[];page.on('pageerror',e=>errors.push(e.message));
  await page.goto(base+'?chart=designant%3Afuture&mode=anomaly');
  await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('峰值位置'));
  assert.equal(await page.locator('#result').getAttribute('data-anomaly-renderer'),fallback);
  if(output)await page.screenshot({path:path.join(output,`anomaly-${fallback}-fallback.png`)});
  await page.locator('#designant-normal').click();assert.equal(await page.evaluate(()=>__anomalyAudit.pending),0);
  assert.deepEqual(errors,[]);await context.close();report.push({fallback,passed:true});
 }
 if(output)await fs.writeFile(path.join(output,'anomaly-browser.json'),JSON.stringify({passed:true,report},null,2)+'\n');
 console.log('PASS: anomaly desktop/mobile pairs, pointer tilt, clean RAF/GL teardown, visibility, reduced motion, light theme, canvas/CSS fallbacks.');
}
