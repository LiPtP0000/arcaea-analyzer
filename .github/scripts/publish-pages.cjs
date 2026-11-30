// Validate the generated tree, then push it using Git (not one API call per chart).
const fs = require('node:fs/promises');
const path = require('node:path');
const os = require('node:os');
const {execFileSync} = require('node:child_process');
function allowed(name) {
  return ['.gitignore', '.nojekyll', 'index.html', 'formulas.html',
    'a/app.mjs', 'a/transport.mjs', 'a/anomaly-effects.mjs', 'a/chart-preview.mjs', 'a/style.css',
    'vendor/katex/katex.mjs', 'vendor/katex/katex.min.css', 'vendor/katex/LICENSE'].includes(name)
    || /^pages-data\/(manifest|model|formulas|charts|trends)\.json$/.test(name)
    || /^pages-data\/(?:predict\/[A-Za-z0-9_-]+--[A-Za-z0-9_-]+\.json|explain\/[A-Za-z0-9_-]+--[A-Za-z0-9_-]+\.json\.gz)$/.test(name)
    || /^pages-data\/chart-preview\/(?:normal|anomaly)\/[A-Za-z0-9_-]+--[A-Za-z0-9_-]+\.json\.gz$/.test(name)
    || /^vendor\/katex\/fonts\/[A-Za-z0-9_-]+\.woff2$/.test(name);
}
module.exports = async function publishPages({context, core, directory='dist/pages', remote, token}) {
  if (!['refs/heads/main','refs/heads/publish'].includes(context.ref)) throw Error('Build from the main or publish source branch.');
  const files=[];
  async function walk(dir,prefix='') {
    for (const entry of await fs.readdir(dir,{withFileTypes:true})) {
      const name=prefix+entry.name, file=path.join(dir,entry.name);
      if(entry.isSymbolicLink())throw Error('Symlinks are not allowed: '+name);
      if(entry.isDirectory())await walk(file,name+'/');
      else if(!entry.isFile()||!allowed(name))throw Error('Unexpected website file: '+name);
      else files.push({name,file});
    }
  }
  await walk(directory);
  for(const name of ['index.html','formulas.html','a/app.mjs','a/transport.mjs','a/anomaly-effects.mjs','a/chart-preview.mjs','a/style.css','.nojekyll','.gitignore','pages-data/manifest.json']) {
    if(!files.some(f=>f.name===name))throw Error('Missing website file: '+name);
  }
  if(!remote&&!token)throw Error('Missing publication token');
  const env={...process.env};
  if(token) {
    env.GIT_CONFIG_COUNT='1';
    env.GIT_CONFIG_KEY_0='http.https://github.com/.extraheader';
    env.GIT_CONFIG_VALUE_0='AUTHORIZATION: basic '+Buffer.from('x-access-token:'+token).toString('base64');
  }
  const temp=await fs.mkdtemp(path.join(os.tmpdir(),'arcaea-publish-'));
  const git=(...args)=>execFileSync('git',args,{cwd:temp,env,encoding:'utf8',stdio:['ignore','pipe','pipe']});
  try {
    git('init','-q');git('remote','add','origin',remote||`https://github.com/${context.repo.owner}/${context.repo.repo}.git`);
    let exists=true;
    try {git('ls-remote','--exit-code','origin','refs/heads/gh-pages');}
    catch(error) {if(error.status===2)exists=false;else throw error;}
    if(exists){git('fetch','--depth=1','origin','gh-pages');git('checkout','-B','gh-pages','FETCH_HEAD');git('rm','-r','-f','--ignore-unmatch','.');}
    else git('checkout','--orphan','gh-pages');
    for(const {name,file} of files){const dest=path.join(temp,name);await fs.mkdir(path.dirname(dest),{recursive:true});await fs.copyFile(file,dest);}
    git('add','--all');
    if(git('diff','--cached','--name-only').trim()){
      git('-c','user.name=github-actions[bot]','-c','user.email=41898282+github-actions[bot]@users.noreply.github.com','commit','-m','Build frontend from '+context.sha);
      git('push','origin','HEAD:refs/heads/gh-pages');
    }
    core.info('Published '+files.length+' static files to gh-pages.');
  }finally{await fs.rm(temp,{recursive:true,force:true});}
};
