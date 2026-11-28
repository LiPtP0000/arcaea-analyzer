export const pagesMode=typeof document!=='undefined'&&Boolean(document.querySelector('meta[name="arcaea-pages"]'));
export function apiUrl(path){return path;}
export function assetUrl(path){return pagesMode?new URL('.'+path,new URL('../',import.meta.url)).href:path;}
export function pageUrl(path){return pagesMode?'./'+path.replace(/^\//,''):path;}
export function preparePages(){
 if(!pagesMode)return;
 // Keep management and original AFF tools local to the analyzer.
 for(const link of document.querySelectorAll('a[href]')){
  const path=new URL(link.href).pathname;
  if(/\/(legacy|manage)(?:-formulas)?\.html$/.test(path)||link.id==='aff-link')link.hidden=true;
 }
 const affLink=document.getElementById('aff-link');if(affLink)affLink.hidden=true;
 const upload=document.getElementById('upload');if(upload){upload.disabled=true;upload.closest('label')?.setAttribute('hidden','');}
}
