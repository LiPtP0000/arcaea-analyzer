export const pagesMode=typeof document!=='undefined'&&Boolean(document.querySelector('meta[name="arcaea-pages"]'));
export function apiUrl(path){
 if(!pagesMode)return path;
 const url=new URL(path,location.origin);
 const route=url.pathname.replace('/api/a/','');
 if(['model','formulas','charts','trends','manifest'].includes(route))return assetUrl('/pages-data/'+route+'.json');
 const id=url.searchParams.get('id');
 if(route==='chart-preview'&&id&&/^[A-Za-z0-9_-]+:[A-Za-z0-9_-]+$/.test(id)){
  const mode=url.searchParams.get('mode')||'normal';
  if(['normal','anomaly'].includes(mode))return assetUrl('/pages-data/chart-preview/'+mode+'/'+id.replace(':','--')+'.json.gz');
 }
 if(!['predict','explain'].includes(route)||!id||!/^[A-Za-z0-9_-]+:[A-Za-z0-9_-]+$/.test(id))throw Error('静态快照不支持此请求');
 return assetUrl('/pages-data/'+route+'/'+id.replace(':','--')+'.json'+(route==='explain'?'.gz':''));
}
export function assetUrl(path){return pagesMode?new URL('.'+path,new URL('../',import.meta.url)).href:path;}
export function pageUrl(path){return pagesMode?'./'+path.replace(/^\//,''):path;}
export function preparePages(){
 if(!pagesMode)return;
 // Keep management and original AFF tools local to the analyzer.
 for(const link of document.querySelectorAll('a[href]')){
  const path=new URL(link.href).pathname;
  if(/\/(legacy|manage)(?:-formulas)?\.html$/.test(path)||link.id==='aff-link')link.hidden=true;
 }
 for(const link of document.querySelectorAll('a[href]')){
  const path=new URL(link.href).pathname;
  const i=path.indexOf('/api/a/');if(i>=0)link.href=apiUrl(path.slice(i));
 }
 const badge=document.createElement('span');badge.className='coverage-pill';badge.id='snapshot-info';badge.textContent='分析快照';
 document.querySelector('header .header-left').append(badge);
 fetch(apiUrl('/api/a/manifest')).then(r=>{if(!r.ok)throw Error('快照信息不可用');return r.json();}).then(data=>{badge.textContent='数据更新：'+new Date(data.exportedAt).toLocaleString('zh-CN');badge.title='模型 '+data.modelVersion;}).catch(()=>{badge.textContent='快照信息不可用';});
 const affLink=document.getElementById('aff-link');if(affLink)affLink.hidden=true;
 const upload=document.getElementById('upload');if(upload){upload.disabled=true;upload.closest('label')?.setAttribute('hidden','');}
}
