export const pagesMode=typeof document!=='undefined'&&Boolean(document.querySelector('meta[name="arcaea-pages"]'));
let shareBase='';
export function validateShareBase(value){
 const url=new URL(value);
 if(url.protocol!=='https:'||url.username||url.password||url.search||url.hash||!/^\/share\/[A-Za-z0-9_-]{40,}$/.test(url.pathname.replace(/\/$/,'')))throw Error('请填写 HTTPS 分享地址，末尾为 /share/随机串，不含 /index.json。');
 return url.origin+url.pathname.replace(/\/$/,'');
}
export function apiUrl(path){return pagesMode?shareBase+path:path;}
export function assetUrl(path){return pagesMode?new URL('.'+path,new URL('../',import.meta.url)).href:path;}
export function pageUrl(path){return pagesMode?'./'+path.replace(/^\//,''):path;}
export async function connectPages(){
 if(!pagesMode)return;
 const panel=document.createElement('section');panel.className='share-panel';
 const title=document.createElement('strong');title.textContent='连接临时只读分享';
 const note=document.createElement('p');note.textContent='默认不连接数据。先在本机启动 analyzer share，再填入 HTTPS 分享地址。停止公网分享需在本机按 Ctrl+C；此处断开只清除本标签页的连接。已被 AI 获取的数据无法撤回。';
 const input=document.createElement('input');input.type='url';input.placeholder='https://临时域名/share/随机串';input.setAttribute('aria-label','临时 HTTPS 分享地址');input.autocomplete='off';
 const connect=document.createElement('button');connect.textContent='连接只读接口';connect.type='button';
 const disconnect=document.createElement('button');disconnect.textContent='断开本页连接';disconnect.type='button';
 const copy=document.createElement('button');copy.textContent='复制 AI 入口';copy.type='button';copy.disabled=true;
 const status=document.createElement('p');status.setAttribute('role','status');
 panel.append(title,note,input,connect,disconnect,copy,status);document.querySelector('header').after(panel);
 // Keep management and original AFF tools local to the analyzer.
 for(const link of document.querySelectorAll('a[href]')){
  const path=new URL(link.href).pathname;
  if(/\/(legacy|manage)(?:-formulas)?\.html$/.test(path)||link.id==='aff-link')link.hidden=true;
 }
 const affLink=document.getElementById('aff-link');if(affLink)affLink.hidden=true;
 const upload=document.getElementById('upload');if(upload){upload.disabled=true;upload.closest('label')?.setAttribute('hidden','');}
 disconnect.onclick=()=>{try{sessionStorage.removeItem('arcaea-share');}catch{}location.reload();};
 copy.onclick=async()=>{try{await navigator.clipboard.writeText(shareBase+'/index.json');status.textContent='已复制 AI GET 入口。';}catch{status.textContent='AI GET 入口：'+shareBase+'/index.json';}};
 try{const saved=sessionStorage.getItem('arcaea-share');if(saved)input.value=saved;}catch{}
 await new Promise(resolve=>{
  connect.onclick=async()=>{
   connect.disabled=true;
   try{
    const base=validateShareBase(input.value.trim());
    const response=await fetch(base+'/index.json',{credentials:'omit',cache:'no-store',referrerPolicy:'no-referrer'});
    const data=await response.json();if(!response.ok||data.format!=='arcaea-json-share/1')throw Error('分享未开启、已到期或地址不可用。');
    shareBase=base;try{sessionStorage.setItem('arcaea-share',base);}catch{}
    copy.disabled=false;
    status.textContent='已连接只读接口；剩余约 '+Math.ceil(data.remainingSeconds/60)+' 分钟。';
    for(const link of document.querySelectorAll('a[href]')){const path=new URL(link.href).pathname;const i=path.indexOf('/api/a/');if(i>=0)link.href=apiUrl(path.slice(i));}
    resolve();
   }catch(error){status.textContent=error.message;}finally{connect.disabled=Boolean(shareBase);}
  };
 });
}
