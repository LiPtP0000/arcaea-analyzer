// Exercise the Pages origin/subpath and live JSON gateway without a public tunnel.
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import path from 'node:path';
import os from 'node:os';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {pathToFileURL} from 'node:url';
const root=process.cwd();
const {chromium}=await import(pathToFileURL(path.join(root,'build/browser-tools/node_modules/playwright-core/index.mjs')));
const entries=(await fs.readdir(path.join(os.homedir(),'.cache/ms-playwright'))).filter(s=>/^chromium-\d+$/.test(s)).sort().reverse();
const executable=process.env.CHROMIUM_PATH||path.join(os.homedir(),'.cache/ms-playwright',entries[0],'chrome-linux/chrome');
const upstream=process.env.ANALYZER_FRONTEND_URL||'http://127.0.0.1:8796';
const gateway=spawn('python3',['-u','-c',`from arcaea.app.sharing import serve; serve(port=0, upstream=${JSON.stringify(upstream)}, minutes=5)`],{cwd:root,env:{...process.env,PYTHONPATH:path.join(root,'src'),PYTHONDONTWRITEBYTECODE:'1'},stdio:['ignore','pipe','inherit']});
console.log('QA gateway PID:',gateway.pid);
let browser;
try{
 const ready=await new Promise((resolve,reject)=>{
  let text='';const timer=setTimeout(()=>reject(Error('Gateway readiness timeout')),10000);
  gateway.once('exit',code=>{clearTimeout(timer);reject(Error('Gateway exited: '+code));});
  gateway.stdout.on('data',chunk=>{text+=chunk;const port=text.match(/127\.0\.0\.1:(\d+)/),prefix=text.match(/Share path.*: (\/share\/\S+)/);if(port&&prefix){clearTimeout(timer);resolve({port:port[1],prefix:prefix[1]});}});
 });
 browser=await chromium.launch({executablePath:executable,headless:true,args:['--no-sandbox','--disable-dev-shm-usage','--renderer-process-limit=1']});
 const context=await browser.newContext({viewport:{width:1440,height:1000}});
 const errors=[];let calls=0;
 await context.route('https://liptp0000.github.io/**',async route=>{
  const url=new URL(route.request().url());
  assert(url.pathname.startsWith('/arcaea-analyzer/'),'Asset escaped target subdirectory: '+url.pathname);
  const relative=url.pathname.slice('/arcaea-analyzer/'.length)||'index.html';
  const types={'.html':'text/html','.mjs':'text/javascript','.css':'text/css','.woff2':'font/woff2','.woff':'font/woff','.ttf':'font/ttf'};
  await route.fulfill({status:200,contentType:types[path.extname(relative)]||'application/octet-stream',body:await fs.readFile(path.join(root,'dist/pages',relative))});
 });
 await context.route('https://share.example/**',async route=>{
  calls++;
  try{
   const url=new URL(route.request().url());
   const response=await fetch('http://127.0.0.1:'+ready.port+url.pathname+url.search);
   await route.fulfill({status:response.status,headers:Object.fromEntries(response.headers),body:Buffer.from(await response.arrayBuffer())});
  }catch{await route.abort('connectionfailed');}
 });
 const page=await context.newPage();page.on('pageerror',e=>errors.push(e.message));
 await page.goto('https://liptp0000.github.io/arcaea-analyzer/');
 await page.getByRole('button',{name:'连接只读接口',exact:true}).waitFor();
 assert.equal(calls,0,'Pages must not fetch JSON before connection');
 await page.getByLabel('临时 HTTPS 分享地址').fill('https://share.example'+ready.prefix);
 await page.getByRole('button',{name:'连接只读接口',exact:true}).click();
 await page.waitForFunction(()=>document.getElementById('trace-status').textContent.includes('已对账'),null,{timeout:60000});
 assert(!await page.locator('#error').isVisible(),'Prediction failed');
 assert((await page.locator('#json-link').getAttribute('href')).startsWith('https://share.example'+ready.prefix+'/api/a/predict?id='));
 assert(!await page.locator('#aff-link').isVisible(),'AFF exposed in Pages UI');
 assert(!await page.locator('#legacy-link').isVisible(),'Legacy management exposed');
 await page.setViewportSize({width:390,height:844});
 assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Mobile overflow');
 await page.goto('https://liptp0000.github.io/arcaea-analyzer/formulas.html');
 await page.getByRole('button',{name:'连接只读接口',exact:true}).click();
 await page.waitForFunction(()=>document.getElementById('formula-page').dataset.ready==='true');
 assert(await page.locator('.katex').count()>0,'KaTeX failed under subpath');
 assert.deepEqual(errors,[]);
 gateway.kill('SIGTERM');await once(gateway,'exit');
 await page.reload();
 await page.getByRole('button',{name:'连接只读接口',exact:true}).click();
 await page.waitForFunction(()=>document.querySelector('[role=status]').textContent.length>0);
 assert.notEqual(await page.locator('#formula-page').getAttribute('data-ready'),'true','Stopped gateway must not supply JSON');
 console.log('PASS: opt-in connection, live prediction/trace, subpath assets, formulas, mobile layout, gateway stop.');
}finally{
 if(browser)await browser.close();
 if(gateway.exitCode===null&&gateway.signalCode===null){gateway.kill('SIGTERM');await once(gateway,'exit');}
}
