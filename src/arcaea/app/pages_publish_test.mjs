import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import os from 'node:os';
import path from 'node:path';
import {execFileSync} from 'node:child_process';
import {createRequire} from 'node:module';
const publish=createRequire(import.meta.url)('../../../.github/scripts/publish-pages.cjs');
const temporary=await fs.mkdtemp(path.join(os.tmpdir(),'arcaea-pages-git-'));
const directory=path.join(temporary,'site'),remote=path.join(temporary,'remote.git');
const git=(...args)=>execFileSync('git',args,{encoding:'utf8',stdio:['ignore','pipe','pipe']});
const required=['index.html','formulas.html','a/app.mjs','a/transport.mjs','a/anomaly-effects.mjs','a/chart-preview.mjs','a/style.css','.nojekyll','.gitignore','pages-data/manifest.json','pages-data/model.json','pages-data/predict/test--future.json','pages-data/explain/test--future.json.gz','pages-data/chart-preview/normal/test--future.json.gz','pages-data/chart-preview/anomaly/test--future.json.gz'];
const options={directory,remote,context:{ref:'refs/heads/publish',sha:'source-commit'},core:{info(){}}};
try{
 git('init','--bare','-q',remote);
 for(const name of required){const file=path.join(directory,name);await fs.mkdir(path.dirname(file),{recursive:true});await fs.writeFile(file,'fixture');}
 await publish(options);
 const first=git('--git-dir='+remote,'rev-parse','gh-pages').trim();
 assert.deepEqual(git('--git-dir='+remote,'ls-tree','-r','--name-only','gh-pages').trim().split('\n'),[...required].sort());
 // Subsequent publications retain history and remove obsolete chart files.
 await fs.unlink(path.join(directory,'pages-data/predict/test--future.json'));
 await fs.writeFile(path.join(directory,'index.html'),'updated');
 await publish(options);
 assert.equal(git('--git-dir='+remote,'rev-parse','gh-pages^').trim(),first);
 assert(!git('--git-dir='+remote,'ls-tree','-r','--name-only','gh-pages').includes('predict/test--future.json'));
 for(const name of ['AGENTS.md','data/debug.json','pages-data/private.json','pages-data/explain/debug.json','pages-data/chart-preview/raw/test--future.json.gz']){
  const file=path.join(directory,name);await fs.mkdir(path.dirname(file),{recursive:true});await fs.writeFile(file,'private');
  await assert.rejects(publish(options),/Unexpected website file/);await fs.unlink(file);
 }
 await fs.symlink(path.join(directory,'index.html'),path.join(directory,'leak'));
 await assert.rejects(publish(options),/Symlinks/);await fs.unlink(path.join(directory,'leak'));
 await assert.rejects(publish({...options,context:{...options.context,ref:'refs/heads/gh-pages'}}),/source branch/);
 await assert.rejects(publish({...options,remote:path.join(temporary,'nonexistent')}));
 console.log('PASS: Git publication creates/updates branch, preserves history, removes stale files, rejects private files/symlinks and fails on remote errors.');
}finally{await fs.rm(temporary,{recursive:true,force:true});}
