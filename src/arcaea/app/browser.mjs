// Serial, small browser regressions. No production DB, full library import or fixed chart count.
import fs from 'node:fs/promises';
import path from 'node:path';
import os from 'node:os';
import net from 'node:net';
import {spawn,spawnSync} from 'node:child_process';
import {pathToFileURL} from 'node:url';
import {modelFormulas} from '../../../formula-catalog.mjs';
import {checkPages} from '../../../tests/app/browser.mjs';
const root=process.cwd();
const selectedVersion=JSON.parse(await fs.readFile(path.join(root,'models/active.json'),'utf8')).modelVersion;
const selectedBundle=JSON.parse(await fs.readFile(path.join(root,'models',selectedVersion,'model.json'),'utf8'));
if(!process.env.ANALYZER_TEST_MODEL&&selectedBundle.format==='independent-a-model/1'){
 const result=spawnSync('node',['--single-threaded',path.join(root,'src/arcaea/app/independent_frontend_browser.mjs')],{cwd:root,stdio:'inherit',env:{...process.env,ANALYZER_FRONTEND_URL:process.env.ANALYZER_FRONTEND_URL||'http://127.0.0.1:8796'}});
 process.exit(result.status??1);
}
let chromium;
try{({chromium}=await import('playwright-core'));}catch{({chromium}=await import(pathToFileURL(path.join(root,'build/browser-tools/node_modules/playwright-core/index.mjs'))));}
let executable=process.env.CHROMIUM_PATH;
if(!executable){const cache=path.join(os.homedir(),'.cache/ms-playwright');for(const dir of (await fs.readdir(cache)).filter(x=>/^chromium-\d+$/.test(x)).sort().reverse()){const candidate=path.join(cache,dir,'chrome-linux/chrome');try{await fs.access(candidate);executable=candidate;break;}catch{}}}
if(!executable)throw Error('Chromium missing: install the browser tooling or set CHROMIUM_PATH');
const temporary=await fs.mkdtemp(path.join(root,'runtime/browser-check-')),source=path.join(temporary,'source'),state=path.join(temporary,'state');
await fs.mkdir(source);await fs.mkdir(state);
let server,browser,log;
try{
 for(const dir of ['web','vendor','config','models','docs'])await fs.cp(path.join(root,dir),path.join(source,dir),{recursive:true});
 await fs.mkdir(path.join(source,'data'));await fs.cp(path.join(root,'data/reference'),path.join(source,'data/reference'),{recursive:true});
 for(const dir of ['src','rules'])await fs.symlink(path.join(root,dir),path.join(source,dir),'dir');
 const config=JSON.parse(await fs.readFile(path.join(source,'config/app.json'),'utf8'));config.corpus='missing-corpus';config.catalog='missing-catalog';await fs.writeFile(path.join(source,'config/app.json'),JSON.stringify(config));
 let modelFile=process.env.ANALYZER_TEST_MODEL;
 if(!modelFile)modelFile=path.join(root,'models',JSON.parse(await fs.readFile(path.join(root,'models/active.json'),'utf8')).modelVersion,'model.json');
 const model=JSON.parse(await fs.readFile(modelFile,'utf8'));model.judgmentSemantics='judgment/2';model.executionSemantics='execution/2';
 await fs.writeFile(path.join(source,'models/active.json'),JSON.stringify({modelVersion:model.modelVersion}));
 modelFile=path.join(source,'models',model.modelVersion,'model.json');await fs.mkdir(path.dirname(modelFile),{recursive:true});await fs.writeFile(modelFile,JSON.stringify(model));
 const binary=process.env.ANALYZER_TEST_BINARY||path.join(root,'build/current/analyzer-server');
 const aff='AudioOffset:0\n-\ntiming(0,75,4);\n'+Array.from({length:64},(_,i)=>`(${i*200},${i%4+1});`).join('\n');
 const fixture=path.join(temporary,'fixture.aff');await fs.writeFile(fixture,aff);
 function native(args){const result=spawnSync(binary,args,{cwd:root,encoding:'utf8',maxBuffer:8*1024*1024});if(result.error||result.status)throw result.error||Error(result.stderr);return JSON.parse(result.stdout);}
 const record=native(['features','--file',fixture,'--compact','yes']);record.id='browser:future';
 const records=path.join(temporary,'records.json');await fs.writeFile(records,JSON.stringify({rows:[record]}));
 const evidence=native(['model-evidence','--input',records,'--model',modelFile]);
 const formulas=modelFormulas(model,JSON.parse(await fs.readFile(path.join(root,'config/formulas.json'),'utf8')));
 const point={id:record.id,title:'Browser fixture',difficulty:'FTR',...evidence[record.id]};
 const artifact={modelVersion:model.modelVersion,cohort:1,formulas,points:[point],bins:[{start:0,end:Math.ceil(point.demandIndex/5)*5+5,center:point.demandIndex,total:1,n:point.shares?1:0,shares:point.shares}],validation:{threshold:.2,achieved:false,bands:[]}};
 await fs.mkdir(path.join(source,'data/reference/model-explanations'),{recursive:true});await fs.writeFile(path.join(source,'data/reference/model-explanations',model.modelVersion+'.json'),JSON.stringify(artifact));
 const activeVersion=JSON.parse(await fs.readFile(path.join(root,'models/active.json'),'utf8')).modelVersion;
 const rankingFile=model.modelVersion===activeVersion?'reference/feature-rankings.json':`reference/model-rankings/${model.modelVersion}.json`;
 const rankings=JSON.parse(await fs.readFile(path.join(source,'data',rankingFile),'utf8'));if(rankings.modelVersion!==model.modelVersion)throw Error('Ranking asset belongs to a different model');rankings.cohort=1;rankings.charts=rankings.charts.slice(0,1);rankings.totalModel={...model.predictor,validation:model.validation,extraction:model.extraction};for(const feature of rankings.features)feature.rows=feature.rows.slice(0,1);await fs.writeFile(path.join(source,'data/reference/feature-rankings.json'),JSON.stringify(rankings));
 const socket=net.createServer();await new Promise(resolve=>socket.listen(0,'127.0.0.1',resolve));const port=socket.address().port;await new Promise(resolve=>socket.close(resolve));const base=`http://127.0.0.1:${port}`;
 log=await fs.open(path.join(temporary,'server.log'),'w');server=spawn(binary,['serve','--root',source,'--state',state,'--port',String(port)],{detached:true,stdio:['ignore',log.fd,log.fd]});
 let ready=false;for(let i=0;i<200;i++){try{if((await fetch(base+'/api/v1/health')).ok){ready=true;break;}}catch{}if(server.exitCode!==null)throw Error(await fs.readFile(path.join(temporary,'server.log'),'utf8'));await new Promise(r=>setTimeout(r,50));}if(!ready)throw Error('Browser fixture server did not start');
 const created=await fetch(base+'/api/v1/charts',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({id:record.id,song_id:'browser',title:'Browser fixture',difficulty:'future',aff,visualContext:{side:0,source:'song-metadata'}})});if(!created.ok)throw Error(await created.text());
 const installPilot=spawnSync(path.join(root,'src/arcaea/app/python.sh'),['-c',`import sqlite3,json,sys
sys.path.insert(0,'src')
from arcaea.model.local_review import install
ref=dict(chartId='browser:future',title='Browser fixture',difficulty='custom',startMs=1000,focusEndMs=3000,endMs=12000,contextStartMs=0)
task=dict(id='browser-blind',position=0,axis='endurance',kind='pair',left=ref,right=ref)
install(sqlite3.connect(sys.argv[1]),dict(id='browser-study',tasks=[dict(role='development',public=task,private=dict(sources=[dict(path=sys.argv[2]),dict(path=sys.argv[2])],songs=['a','b']))]))`,path.join(state,'analyzer.sqlite3'),fixture],{cwd:root,encoding:'utf8'});
 if(installPilot.status)throw Error(installPilot.stderr);
 browser=await chromium.launch({headless:true,executablePath:executable,args:['--no-sandbox','--disable-dev-shm-usage','--renderer-process-limit=1','--num-raster-threads=1']});
 const output=process.env.ANALYZER_VERIFICATION_DIR||path.join(root,'runtime/verification');await fs.mkdir(output,{recursive:true});
 const report=[];for(const viewport of [{width:1440,height:1000},{width:390,height:844}]){const page=await browser.newPage({viewport});page.setDefaultTimeout(30000);report.push(await checkPages(page,base,model,viewport,output,{id:record.id,key:'browser:2',title:'Browser fixture',difficulty:'FTR',aff}));await page.close();}
 await fs.writeFile(path.join(output,'browser.json'),JSON.stringify({passed:true,report},null,2)+'\n');console.log(JSON.stringify({passed:true,report}));
}catch(error){
 const output=process.env.ANALYZER_VERIFICATION_DIR||path.join(root,'runtime/verification');await fs.mkdir(output,{recursive:true});await fs.copyFile(path.join(temporary,'server.log'),path.join(output,'browser-failure-server.log')).catch(()=>{});if(browser)for(const [i,page] of browser.contexts().flatMap(c=>c.pages()).entries()){await page.screenshot({path:path.join(output,`browser-failure-${i}.png`)}).catch(()=>{});await fs.writeFile(path.join(output,`browser-failure-${i}.html`),await page.content()).catch(()=>{});}throw error;
}finally{
 await browser?.close();if(server&&server.exitCode===null){try{process.kill(-server.pid,'SIGTERM');}catch{}await new Promise(resolve=>{server.once('exit',resolve);setTimeout(()=>{try{process.kill(-server.pid,'SIGKILL');}catch{}resolve();},5000).unref();});}await log?.close();await fs.rm(temporary,{recursive:true,force:true});
}
