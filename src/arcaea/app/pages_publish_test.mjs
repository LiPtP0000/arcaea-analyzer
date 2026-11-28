import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import os from 'node:os';
import path from 'node:path';
import {createRequire} from 'node:module';
const publish=createRequire(import.meta.url)('../../../.github/scripts/publish-pages.cjs');
const required=['index.html','formulas.html','a/app.mjs','a/transport.mjs','a/style.css','.nojekyll','.gitignore'];
const directory=await fs.mkdtemp(path.join(os.tmpdir(),'arcaea-pages-api-'));
try{
 for(const name of required){const file=path.join(directory,name);await fs.mkdir(path.dirname(file),{recursive:true});await fs.writeFile(file,'fixture');}
 function fixture(parent,problem){
  const calls=[];
  const git={};
  for(const method of ['getRef','createBlob','createTree','createCommit','updateRef','createRef']){
   git[method]=async data=>{
    calls.push({method,data});
    if(method==='getRef'){
     if(problem)throw Object.assign(Error('Ref unavailable'),{status:problem});
     if(!parent)throw Object.assign(Error('Not found'),{status:404});
     return {data:{object:{sha:parent}}};
    }
    return {data:{sha:method+'-result'}};
   };
  }
  return {calls,options:{directory,github:{rest:{git}},context:{ref:'refs/heads/publish',sha:'source-commit',repo:{owner:'fixture',repo:'site'}},core:{info(){}}}};
 }
 for(const parent of [undefined,'existing-pages-commit']){
  const f=fixture(parent);await publish(f.options);
  const tree=f.calls.find(c=>c.method==='createTree').data;
  assert.deepEqual(tree.tree.map(f=>f.path).sort(),[...required].sort());
  assert(!('base_tree' in tree),'Old files must not survive in a replacement tree');
  const commit=f.calls.find(c=>c.method==='createCommit').data;
  assert.deepEqual(commit.parents,parent?[parent]:[]);
  assert(commit.message.includes('source-commit'));
  const updated=f.calls.find(c=>c.method===(parent?'updateRef':'createRef')).data;
  assert.equal(updated.ref,parent?'heads/gh-pages':'refs/heads/gh-pages');
  if(parent)assert.equal(updated.force,false);
 }
 for(const forbidden of ['AGENTS.md','data/debug.json','vendor/katex/token.json']){
  const file=path.join(directory,forbidden);await fs.mkdir(path.dirname(file),{recursive:true});await fs.writeFile(file,'private');
  const f=fixture();await assert.rejects(publish(f.options),/Unexpected website file/);assert.equal(f.calls.length,0);
  await fs.unlink(file);
 }
 await fs.symlink(path.join(directory,'index.html'),path.join(directory,'leak'));
 await assert.rejects(publish(fixture().options),/Symlinks/);await fs.unlink(path.join(directory,'leak'));
 const denied=fixture(undefined,403);await assert.rejects(publish(denied.options),/Ref unavailable/);
 assert.deepEqual(denied.calls.map(c=>c.method),['getRef']);
 const wrong=fixture();wrong.options.context.ref='refs/heads/gh-pages';await assert.rejects(publish(wrong.options),/source branch/);assert.equal(wrong.calls.length,0);
 console.log('PASS: create/update branch, remove stale files, reject private files/symlinks, fail on permissions and reject generated branch as source.');
}finally{await fs.rm(directory,{recursive:true,force:true});}
