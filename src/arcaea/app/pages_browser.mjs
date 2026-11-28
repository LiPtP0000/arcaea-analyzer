// Exercise static Pages without a data connection.
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import path from 'node:path';
import os from 'node:os';
import {pathToFileURL} from 'node:url';
const root=process.cwd();
const {chromium}=await import(pathToFileURL(path.join(root,'build/browser-tools/node_modules/playwright-core/index.mjs')));
const entries=(await fs.readdir(path.join(os.homedir(),'.cache/ms-playwright'))).filter(s=>/^chromium-\d+$/.test(s)).sort().reverse();
const executable=process.env.CHROMIUM_PATH||path.join(os.homedir(),'.cache/ms-playwright',entries[0],'chrome-linux/chrome');
let browser;
try{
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
 await context.route('**/api/**',async route=>{calls++;await route.abort();});
 const page=await context.newPage();page.on('pageerror',e=>errors.push(e.message));
 await page.goto('https://liptp0000.github.io/arcaea-analyzer/');
 await page.waitForFunction(()=>document.getElementById('aff-link').hidden);
 assert.equal(await page.locator('.share-panel').count(),0,'Share panel must be removed');
 assert.equal(await page.getByRole('button',{name:'连接只读接口',exact:true}).count(),0);
 assert.equal(calls,0,'Static Pages must not fetch API data');
 assert(!await page.locator('#aff-link').isVisible(),'AFF exposed in Pages UI');
 assert(!await page.locator('#legacy-link').isVisible(),'Legacy management exposed');
 await page.setViewportSize({width:390,height:844});
 assert(!await page.evaluate(()=>document.documentElement.scrollWidth>innerWidth+2),'Mobile overflow');
 await page.goto('https://liptp0000.github.io/arcaea-analyzer/formulas.html');
 await page.waitForFunction(()=>document.querySelector('a[href$="legacy.html"]').hidden);
 assert.equal(await page.locator('.share-panel').count(),0);
 assert.equal(calls,0,'Formula page must not fetch API data');
 assert.deepEqual(errors,[]);
 console.log('PASS: share panel removed, no API requests, subpath assets, mobile layout.');
}finally{
 if(browser)await browser.close();
}
