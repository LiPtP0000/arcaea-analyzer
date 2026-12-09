import {createAnomalyEffects,anomalyPresentation} from './anomaly-effects.mjs';
import {createChartPreview} from './chart-preview.mjs';
const pagesMode=typeof document!=='undefined'&&Boolean(document.querySelector('meta[name="arcaea-pages"]'));
const {apiUrl,assetUrl,pageUrl,preparePages}=pagesMode?await import('./transport.mjs'):{apiUrl:path=>path,assetUrl:path=>path,pageUrl:path=>path,preparePages:()=>{}};
const $=id=>document.getElementById(id);
const names={density:'密度',occupation:'持续对象暴露',trajectory:'AFF 参考轨迹',rhythm:'节奏组织',reading:'读谱',multi_required:'必要多指',burst:'爆发',aim:'定位',arc:'Arc 控制',coordination:'协调',multi:'实际多指',multi_geometry:'多指参考几何',endurance:'耐力',input_rate:'实际动作率',occupation_two:'双指持续占用',burst_same_finger:'同指爆发',aim_pure:'纯定位',tech_side:'技巧·越界',tech_crowd:'技巧·近距离',tech_event:'技巧·事件几何',bonus_instant:'多指 Bonus',visual_scroll:'视觉·变速',visual_occlusion:'视觉·遮挡',arc_fixed:'Arc 控制',coord_async_switch:'协调·异步切换',rhythm_entropy:'节奏·条件熵'};
const direct=new Set(['visual_scroll','visual_occlusion']);
export const qualityNames={'replay-only':'已验证手序','explained':'有解释依据','unreliable':'待完善手序',trusted:'可信',usable:'可用',incomplete:'未完整'};
const qualityDetails={
 'replay-only':'代码状态 replay-only：物理手序已通过 0 错 0 歧义完整回放，实测手序指标已全部启用（尚未附加额外人工逐段解释背书）。',
 'explained':'代码状态 explained：物理手序已完全合法通过回放，且已完成完整逐段解释追踪。',
 'unreliable':'代码状态 unreliable：手序尚有未解约束，系统不采用未实测手序特征，改用训练集总体期望插补。'
};
export const executionNames={accepted:'完整通过','red-only':'红过黄未清','p13-fallback':'P13旧底本回退'};
const executionDetails={
 accepted:'发布执行底本已通过软件验收（红线）和触控稳定性检查（黄线）。',
 'red-only':'发布执行底本尚未同时通过软件验收（红线）和触控稳定性检查（黄线）；请结合手序证据查看未清项。',
 'p13-fallback':'发布执行底本回退到 P13 旧合法手序，未采用本轮新执行方案。'
};
function executionBadge(status){
 if(!Object.keys(executionNames).includes(status))return null;
 const badge=node('span',executionNames[status],'execution-badge');
 badge.dataset.executionStatus=status;
 badge.title=executionDetails[status];
 badge.setAttribute('aria-label',executionNames[status]+'：'+executionDetails[status]);
 return badge;
}
const ASPECT_META=[
 {key:'endurance',label:'耐力',color:'#edb677',hint:'历史负荷与当前操作的叠加'},
 {key:'burst',label:'爆发',color:'#ef917e',hint:'实际同指快速重复超额'},
 {key:'aim',label:'定位',color:'#c5a4ff',hint:'实际接触间的距离与可用时间'},
 {key:'technique',label:'技巧',color:'#ed94b8',hint:'越界、反转与近距离操作几何'},
 {key:'arc',label:'Arc 控制',color:'#70cdbf',hint:'实际染色控制与重入'},
 {key:'coordination',label:'协调',color:'#c9a3da',hint:'不均匀双手相位与角色切换'},
 {key:'rhythm',label:'节奏',color:'#e2ca72',hint:'局部 IOI 转移条件熵'},
 {key:'visual',label:'视觉',color:'#84b9f3',hint:'投影中的变速、可见时间与遮挡'}
];
const f=(value,digits=4)=>value===null||value===undefined||Number.isNaN(Number(value))?'未定义':Number(value).toFixed(digits);
const fmtTime=ms=>{const s=Math.max(0,Number(ms)||0)/1000;const m=Math.floor(s/60);const r=(s-m*60).toFixed(1).padStart(4,'0');return `${m}:${r}`;};
const timelineTime=ms=>{const s=Math.max(0,Math.floor(ms/1000));return `${Math.floor(s/60)}:${String(s%60).padStart(2,'0')}`;};
const LOAD_METRICS=[
 {key:'actions',label:'触键频率',unit:'次/秒',tag:'触键密集'},
 {key:'movement',label:'双手位移强度',unit:'坐标单位/秒',tag:'位移密集'},
 {key:'judgments',label:'判定密度',unit:'次/秒',tag:'判定密集'},
 {key:'occupation',label:'平均占用',unit:'指',tag:'持续占用'}
];

// Presentation only: the contact-centre travel proxy never enters the model.
// Within each hand, average simultaneous contact positions. Connect successive
// supported poses linearly, including released gaps; no inferred initial pose.
export function handTravel(contacts){
 const moves=[];
 for(const hand of ['L','R']){
  const cs=contacts.filter(c=>c.finger?.startsWith(hand+'.')&&c.path?.length);
  const events=new Map();
  for(const c of cs)for(const k of c.path){
   if(!Number.isFinite(k.timeMs)||!Array.isArray(k.point)||!k.point.every(Number.isFinite))continue;
   if(!events.has(k.timeMs))events.set(k.timeMs,new Set());
   events.get(k.timeMs).add(c);
  }
  const ordered=[...events.keys()].sort((a,b)=>a-b);
  const starts=[...cs].sort((a,b)=>a.startMs-b.startMs),active=new Set();let cursor=0,previous;
  const position=(c,t)=>{
   const path=c.path;let lo=0,hi=path.length-1;
   while(lo<hi){const mid=Math.ceil((lo+hi)/2);if(path[mid].timeMs<=t)lo=mid;else hi=mid-1;}
   const a=path[lo],b=path[Math.min(lo+1,path.length-1)];
   const u=b.timeMs>a.timeMs?Math.max(0,Math.min(1,(t-a.timeMs)/(b.timeMs-a.timeMs))):0;
   return a.point.map((v,i)=>v+u*(b.point[i]-v));
  };
  for(const t of ordered){
   while(cursor<starts.length&&starts[cursor].startMs<=t)active.add(starts[cursor++]);
   for(const c of active)if(c.endMs<t)active.delete(c);
   const poses=[...new Set([...active,...events.get(t)])].map(c=>position(c,t));
   const point=poses[0].map((_,i)=>poses.reduce((sum,p)=>sum+p[i],0)/poses.length);
   if(previous&&t>previous.timeMs)moves.push({startMs:previous.timeMs,endMs:t,distance:Math.hypot(...point.map((v,i)=>v-previous.point[i]))});
   previous={timeMs:t,point};
  }
 }
 return moves;
}
export function buildLoadTimeline(payload){
 const segments=(payload.allSegments??payload.segments??[])
  .filter(s=>Number.isFinite(s.startMs)&&Number.isFinite(s.endMs)&&s.endMs>s.startMs)
  .slice().sort((a,b)=>a.startMs-b.startMs||a.endMs-b.endMs);
 if(!segments.length)return null;
 // End of supplied chart evidence, not an inferred audio-track duration.
 const startMs=Math.min(0,segments[0].startMs),endMs=Math.max(...segments.map(s=>s.endMs));
 const duration=endMs-startMs;if(!(duration>0))return null;
 const allocated=payload.segmentContributionsAvailable!==false&&segments.every(s=>Number.isFinite(s.totalContribution)&&s.totalContribution>=0);
 const contactMap=new Map();
 for(const s of segments)for(const c of s.contacts||[]){
  if(c.id!=null&&Number.isFinite(c.startMs)&&Number.isFinite(c.endMs)&&c.endMs>c.startMs&&!contactMap.has(c.id))contactMap.set(c.id,c);
 }
 const contacts=[...contactMap.values()].sort((a,b)=>a.startMs-b.startMs);
 const moves=handTravel(contacts);
 // Union contact intervals per known finger: duplicates and overlapping contacts
 // must not inflate occupancy. Unknown finger assignments stay unknown.
 const fingers=new Map();
 for(const c of contacts){
  if(!c.finger||['unknown','unassigned','?'].includes(c.finger))continue;
  if(!fingers.has(c.finger))fingers.set(c.finger,[]);
  const intervals=fingers.get(c.finger),last=intervals.at(-1);
  if(last&&c.startMs<=last[1])last[1]=Math.max(last[1],c.endMs);
  else intervals.push([c.startMs,c.endMs]);
 }
 const overlap=(a,b,c,d)=>Math.max(0,Math.min(b,d)-Math.max(a,c));
 function measure(a,b){
  const seconds=(b-a)/1000,metrics={actions:0,judgments:0,occupation:0,movement:0,contribution:0};
  metrics.actions=contacts.filter(c=>c.startMs>=a&&c.startMs<b).length/seconds;
  for(const s of segments){
   const fraction=overlap(a,b,s.startMs,s.endMs)/(s.endMs-s.startMs);
   // Judgment IDs lack timestamps inside a slice. Deduplicate within each slice
   // and apportion its count by overlap; this is a density, not invented hits.
   metrics.judgments+=new Set(s.judgments||[]).size*fraction/seconds;
   if(allocated)metrics.contribution+=s.totalContribution*fraction/seconds;
  }
  for(const intervals of fingers.values())for(const [c,d] of intervals)metrics.occupation+=overlap(a,b,c,d)/(1000*seconds);
  for(const move of moves)metrics.movement+=move.distance*overlap(a,b,move.startMs,move.endMs)/(move.endMs-move.startMs)/seconds;
  return {startMs:a,endMs:b,metrics};
 }
 const count=Math.max(2,Math.min(100,Math.max(60,Math.ceil(duration/2000))));
 const bins=Array.from({length:count},(_,i)=>{
  const time=startMs+duration*i/(count-1);
  return {...measure(Math.max(startMs,time-1000),Math.min(endMs,time+1000)),time};
 });
 const channels=LOAD_METRICS.filter(m=>['actions','movement'].includes(m.key));
 const maxima=Object.fromEntries(channels.map(({key})=>[key,Math.max(...bins.map(b=>b.metrics[key]))]));
 const relative=(m,key)=>maxima[key]>0?Math.max(0,Math.min(1,m[key]/maxima[key])):0;
 const intensity=m=>(relative(m,'actions')+relative(m,'movement'))/2;
 for(const bin of bins){bin.relative=Object.fromEntries(channels.map(({key})=>[key,relative(bin.metrics,key)]));bin.intensity=intensity(bin.metrics);}
 const tags=metrics=>channels.filter(m=>metrics[m.key]>0).sort((a,b)=>relative(metrics,b.key)-relative(metrics,a.key)).map(m=>m.tag);
 // Rank six-second mean-load windows; keep a full six-second gap between
 // windows. Short/empty charts produce fewer peaks rather than fabricated ones.
 const width=Math.min(6000,duration),candidates=[];
 for(let a=startMs;a<=endMs-width;a+=500){const w=measure(a,a+width);w.intensity=intensity(w.metrics);if(w.intensity>0)candidates.push(w);}
 candidates.sort((a,b)=>b.intensity-a.intensity||a.startMs-b.startMs);
 const peaks=[];
 for(const w of candidates){
  if(peaks.some(p=>w.startMs<p.endMs+6000&&w.endMs>p.startMs-6000))continue;
  const inside=bins.filter(b=>b.time>=w.startMs&&b.time<=w.endMs);
  const marker=inside.reduce((best,b)=>!best||b.intensity>best.intensity?b:best,null);
  peaks.push({...w,rank:peaks.length+1,tags:tags(w.metrics),time:marker?.time??(w.startMs+w.endMs)/2});
  if(peaks.length===3)break;
 }
 const peakBin=bins.reduce((best,b)=>b.intensity>best.intensity?b:best,bins[0]);
 return {segments,contacts,startMs,endMs,bins,peaks,allocated,peakBin,tags};
}
export const findChart=(charts,key)=>charts.find(c=>c.id===key||c.key===key);
export function previewPoint(payload,mode='normal'){
 if(!['normal','anomaly'].includes(mode))throw Error('未知的预览模式');
 return payload.previews?.[mode]||payload;
}
export function matchesChart(c,{query='',coverage='all',difficulty='',quality=''}={}){
 return `${c.title} ${c.id} ${c.key||''} ${c.difficulty} ${c.level}`.toLowerCase().includes(query.trim().toLowerCase())&&
  (coverage==='all'||(coverage==='covered'?c.available:!c.available))&&(!difficulty||String(c.difficulty)===difficulty)&&
  (!quality||(quality.startsWith('execution:')?c.executionStatus===quality.slice('execution:'.length):c.qualityTier===quality));
}
export function debounce(callback,delay=150){let timer;return(...args)=>{clearTimeout(timer);timer=setTimeout(()=>callback(...args),delay);};}
const GZIP_CL_ORDER=[16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15];
const GZIP_LEN_BASE=[3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258];
const GZIP_LEN_EXT=[0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0];
const GZIP_DIST_BASE=[1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577];
const GZIP_DIST_EXT=[0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13];
function buildHuff(lengths){
 const counts=new Int32Array(16),offs=new Int32Array(16);let maxBits=0;
 for(let i=0;i<lengths.length;i++){const l=lengths[i];if(l){counts[l]++;if(l>maxBits)maxBits=l;}}
 let total=0;for(let b=1;b<=15;b++){offs[b]=total;total+=counts[b];}
 const syms=new Int32Array(total);
 for(let i=0;i<lengths.length;i++){const l=lengths[i];if(l)syms[offs[l]++]=i;}
 return {counts,syms,maxBits};
}
const FIXED_LIT_HUFF=(()=>{const l=new Uint8Array(288);l.fill(8,0,144);l.fill(9,144,256);l.fill(7,256,280);l.fill(8,280,288);return buildHuff(l);})();
const FIXED_DIST_HUFF=buildHuff(new Uint8Array(32).fill(5));
export function gunzipBytes(bytes){
 if(bytes.length<18||bytes[0]!==0x1f||bytes[1]!==0x8b||bytes[2]!==8)throw Error('Invalid gzip header');
 const flg=bytes[3];let pos=10;
 if(flg&4){const xlen=bytes[pos]|(bytes[pos+1]<<8);pos+=2+xlen;}
 if(flg&8)while(pos<bytes.length&&bytes[pos++]!==0);
 if(flg&16)while(pos<bytes.length&&bytes[pos++]!==0);
 if(flg&2)pos+=2;
 let bitBuf=0,bitLen=0;
 const bits=n=>{while(bitLen<n){if(pos>=bytes.length)throw Error('Truncated gzip stream');bitBuf|=bytes[pos++]<<bitLen;bitLen+=8;}const v=bitBuf&((1<<n)-1);bitBuf>>>=n;bitLen-=n;return v;};
 const decode=h=>{
  let code=0,first=0,index=0;
  for(let b=1;b<=h.maxBits;b++){
   code=(code<<1)|bits(1);
   const c=h.counts[b];
   if(code-c<first)return h.syms[index+(code-first)];
   index+=c;first=(first+c)<<1;
  }
  throw Error('Invalid Huffman code');
 };
 let out=new Uint8Array(Math.max(4096,bytes.length*4)),o=0;
 const grow=need=>{if(o+need<=out.length)return;let cap=out.length;while(cap<o+need)cap*=2;const next=new Uint8Array(cap);next.set(out.subarray(0,o));out=next;};
 let bfinal=0;
 while(!bfinal){
  bfinal=bits(1);const btype=bits(2);
  if(btype===0){
   pos-=bitLen>>3;bitBuf=0;bitLen=0;
   const len=bytes[pos]|(bytes[pos+1]<<8),nlen=bytes[pos+2]|(bytes[pos+3]<<8);pos+=4;
   if((len^0xffff)!==nlen)throw Error('Invalid stored gzip block');
   grow(len);out.set(bytes.subarray(pos,pos+len),o);pos+=len;o+=len;
  }else if(btype===1||btype===2){
   let litH=FIXED_LIT_HUFF,distH=FIXED_DIST_HUFF;
   if(btype===2){
    const hlit=bits(5)+257,hdist=bits(5)+1,hclen=bits(4)+4;
    const cl=new Uint8Array(19);
    for(let i=0;i<hclen;i++)cl[GZIP_CL_ORDER[i]]=bits(3);
    const clH=buildHuff(cl),all=new Uint8Array(hlit+hdist);
    for(let i=0;i<all.length;){
     const s=decode(clH);
     if(s<16)all[i++]=s;
     else{
      const rep=s===16?bits(2)+3:s===17?bits(3)+3:bits(7)+11;
      const val=s===16?all[i-1]:0;
      all.fill(val,i,i+rep);i+=rep;
     }
    }
    litH=buildHuff(all.subarray(0,hlit));distH=buildHuff(all.subarray(hlit));
   }
   for(;;){
    const sym=decode(litH);
    if(sym<256){grow(1);out[o++]=sym;}
    else if(sym===256)break;
    else{
     const li=sym-257,len=GZIP_LEN_BASE[li]+(GZIP_LEN_EXT[li]?bits(GZIP_LEN_EXT[li]):0);
     const di=decode(distH),dist=GZIP_DIST_BASE[di]+(GZIP_DIST_EXT[di]?bits(GZIP_DIST_EXT[di]):0);
     grow(len);
     for(let i=0;i<len;i++){out[o]=out[o-dist];o++;}
    }
   }
  }else throw Error('Invalid deflate block type');
 }
 return out.subarray(0,o);
}
async function decodeGzipJson(bytes){
 if(bytes[0]===0x1f&&bytes[1]===0x8b){
  if(typeof DecompressionStream==='function'){
   try{return await new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).json();}
   catch{}
  }
  return JSON.parse(new TextDecoder().decode(gunzipBytes(bytes)));
 }
 return JSON.parse(new TextDecoder().decode(bytes));
}
async function api(url,options){
 const target=apiUrl(url);
 const response=await fetch(target,{...options,credentials:'omit',cache:'no-store',referrerPolicy:'no-referrer'});
 let data;
 if(!response.ok){
  try{data=await response.json();}catch{}
  const error=Error(data?.error||`HTTP ${response.status}`);error.status=response.status;error.data=data;
  throw error;
 }
 if(target.endsWith('.json.gz')){
  const bytes=new Uint8Array(await response.arrayBuffer());
  // Hosts may serve the gzip file verbatim or decode it through Content-Encoding.
  data=await decodeGzipJson(bytes);
 }else data=await response.json();
 return data;
}
function node(tag,text,className){const el=document.createElement(tag);if(text!==undefined)el.textContent=text;if(className)el.className=className;return el;}
const PROFILE_POLICY='实线填充：模型分组定数贡献在610训练参考库正贡献样本（>1e-12）中的分位，0–10对应P0–P100，原分位节点及插值不变。贡献≤1e-12记为近零，显示 —，不计入正贡献分母。实线半径由14%内圈映射到外圈；虚线为底层物理特征全库分位，按0–10线性半径。网格对应D 2.0、B 6.0、S 9.5及近零内圈。物理分位=round(10×严格小于该值的谱数/全库谱数,1)；并列同分，排名=1+严格大于该值的谱数。技巧、视觉为原始特征除以模型既有尺度后的等权均值，其余为单特征原值；同指爆发还原平方根变换。等级：S≥9.5、A≥8、B≥6、C≥4、D≥2、F<2。物理分位仅表示相对特征位置，不是绝对难度。定数贡献保持原值，可与截距、密度和独立多指Bonus精确对账；缺失手序输入的贡献包含训练期望。';
function attachProfileTooltip(target,text){
 target.dataset.tooltip=text;
 let tip,hideTimer;
 const hide=()=>{if(tip){tip.remove();tip=null;target.removeAttribute('aria-describedby');}};
 const later=()=>{if(document.activeElement!==target)hideTimer=setTimeout(hide,160);};
 const show=event=>{
  clearTimeout(hideTimer);
  document.querySelectorAll('.profile-tooltip').forEach(el=>el.remove());
  tip=node('div',text.replaceAll('。','。\n'),'profile-tooltip');tip.id='profile-tooltip';tip.setAttribute('role','tooltip');
  tip.addEventListener('pointerenter',()=>clearTimeout(hideTimer));tip.addEventListener('pointerleave',later);
  document.body.append(tip);target.setAttribute('aria-describedby',tip.id);
  const box=target.getBoundingClientRect(),width=tip.offsetWidth;
  tip.style.left=`${Math.max(12,Math.min(innerWidth-width-12,box.left))}px`;
  const height=tip.offsetHeight;
  tip.style.top=`${Math.max(12,Math.min(innerHeight-height-12,box.bottom+8))}px`;
 };
 target.addEventListener('pointerenter',show);target.addEventListener('pointerleave',later);
 target.addEventListener('focus',show);target.addEventListener('blur',hide);
 target.addEventListener('click',show);
 target.addEventListener('keydown',e=>{if(e.key==='Escape'){hide();e.stopPropagation();}});
}
function error(message,legacyUrl){$('error').textContent=message;$('error').hidden=!message;if(legacyUrl&&!pagesMode){const link=node('a','打开原分析页');link.href=legacyUrl;$('error').append(node('br'),link);}}
function equation(text){const el=node('div',undefined,'equation');try{if(!globalThis.katex)throw Error('Renderer unavailable');katex.render(text,el,{displayMode:true,throwOnError:true,strict:'error',trust:false});}catch(e){el.textContent=text;el.dataset.renderError=e.message;}return el;}

function cssVar(name,fallback=''){
 if(typeof getComputedStyle==='undefined')return fallback;
 const result=document.getElementById('result');
 return getComputedStyle(result?.classList.contains('anomaly-skin')?result:document.documentElement).getPropertyValue(name).trim()||fallback;
}
function percentileFromKnots(raw,knots,percentiles){
 if(raw===null||raw===undefined||Number.isNaN(Number(raw))||!knots||knots.length!==percentiles.length)return null;
 const v=Number(raw);
 if(v<=0)return 0;
 if(v<=knots[0])return Math.max(0,percentiles[0]*v/Math.max(1e-9,knots[0]));
 if(v>=knots[knots.length-1])return 100;
 for(let i=1;i<knots.length;i++){
  if(v<=knots[i]){
   const span=knots[i]-knots[i-1];
   const frac=span>1e-12?(v-knots[i-1])/span:1;
   return percentiles[i-1]+frac*(percentiles[i]-percentiles[i-1]);
  }
 }
 return 100;
}
function gradeFromPercentile(p){
 if(p===null||p===undefined||Number.isNaN(p))return null;
 if(p>=95)return 'S';
 if(p>=80)return 'A';
 if(p>=60)return 'B';
 if(p>=40)return 'C';
 if(p>=20)return 'D';
 return 'F';
}
function gradeColor(grade){
 const map={S:'--grade-s',A:'--grade-a',B:'--grade-b',C:'--grade-c',D:'--grade-d',F:'--grade-f'};
 return cssVar(map[grade]||'--muted','#92909f');
}
function initTheme(onThemeChange){
 const btn=$('theme-toggle');if(!btn)return;
 const sync=()=>{
  const dark=document.documentElement.dataset.theme!=='light';
  btn.textContent=dark?'☀ 亮色':'☾ 暗色';
  btn.setAttribute('aria-pressed',String(!dark));
 };
 sync();
 btn.addEventListener('click',()=>{
  const next=document.documentElement.dataset.theme==='light'?'dark':'light';
  document.documentElement.dataset.theme=next;
  try{localStorage.setItem('arcaea-a-theme',next);}catch{}
  sync();
  if(onThemeChange)onThemeChange();
 });
}

function modelSlopes(model,i){
 const k=model.features.length,p=model.parameters||[];
 const b0=Number(p[i+1]||0),b1=Number(p[k+i+1]||0);
 const floor=Number(model.upperSlopeFloor||0);
 if(model.method==='additive')return [b0,b0];
 if(model.method==='convex-spline')return [b0,b0+b1];
 if(model.method==='floored-spline')return [b0,floor*b0+b1];
 return [b0,b1];
}

function modelParametersFromBundle(model){
 const knots=model.knots||model.features.map(()=>1);
 const affAxes=model.affExpectation?.axes||{};
 return model.features.map((key,i)=>{
  const [lowSlope,upperSlope]=modelSlopes(model,i);
  return {key,scale:model.scale[i],fallback:model.median[i],knot:knots[i]??1,lowSlope,upperSlope,expectation:Boolean(affAxes[key])};
 });
}

export function evaluateClient(features,model){
 const k=model.features.length,knots=model.knots||model.features.map(()=>1),obs=model.observed||model.features.map(()=>true);
 const aff=model.affExpectation;
 const expected=key=>{
  if(!aff?.axes?.[key])return null;
  const inputs=aff.inputs||[],scales=aff.scale||[],coefs=aff.axes[key].coefficients||[];
  let sum=Number(coefs[0]||0);
  for(let j=0;j<inputs.length;j++){const v=features[inputs[j]];if(v===null||v===undefined)return null;sum+=Number(coefs[j+1]||0)*Math.log1p(Math.max(0,Number(v)))/Math.log1p(Number(scales[j]||1));}
  return Math.max(0,sum);
 };
 const normalizedDemands={},activeSlopes={},axisContributions={},localSensitivity={},imputed=[];
 let observedSum=0,imputedSum=0,sSum=0,sCount=0,sComplete=true;
 const directKeys=model.features.filter(key=>direct.has(key));
 for(let i=0;i<k;i++){
  const key=model.features[i],raw=features[key],missing=raw===null||raw===undefined;
  const fill=missing?(expected(key)??Number(model.median[i])):Number(raw);
  const z=obs[i]?(model.normalization==='log1-ratio'?Math.log1p(Math.max(0,fill)/Number(model.scale[i]))/Math.LN2:Math.log1p(Math.max(0,fill))/Math.log1p(Number(model.scale[i]))):0;
  const knot=Number(knots[i]??1);
  const [lo,hi]=modelSlopes(model,i);
  const contrib=obs[i]?(lo*Math.min(z,knot)+hi*Math.max(0,z-knot)):0;
  const slope=obs[i]?(z>=knot?hi:lo):0;
  normalizedDemands[key]=z;activeSlopes[key]=slope;axisContributions[key]=contrib;localSensitivity[key]=slope;
  if(missing){imputed.push(key);imputedSum+=contrib;}else observedSum+=contrib;
  if(direct.has(key)){if(missing)sComplete=false;else{sSum+=z;sCount++;}}
 }
 let intercept=Number(model.parameters[0]||0);
 if(model.outerCalibration){
  const c=model.outerCalibration,[u1,u2,ref]=c.anchors,t=c.tau;
  const soft=x=>t*(Math.max(x/t,0)+Math.log1p(Math.exp(-Math.abs(x/t))));
  const sigmoid=x=>Math.exp(-(Math.max(-x,0)+Math.log1p(Math.exp(-Math.abs(x)))));
  const curve=x=>Number(model.parameters[0])+x+c.gammaLo*(soft(u1-x)-soft(u1-ref))+c.gammaHi*(soft(x-u2)-soft(ref-u2));
  const energy=observedSum+imputedSum;
  intercept=curve(0);
  const multiplier=energy>1e-8?(curve(energy)-intercept)/energy:1-c.gammaLo*sigmoid(u1/t)+c.gammaHi*sigmoid(-u2/t);
  const derivative=1-c.gammaLo*sigmoid((u1-energy)/t)+c.gammaHi*sigmoid((energy-u2)/t);
  for(const key of model.features){axisContributions[key]*=multiplier;localSensitivity[key]*=derivative;activeSlopes[key]*=derivative;}
  observedSum*=multiplier;imputedSum*=multiplier;
 }
 const totalM=Object.values(localSensitivity).reduce((a,b)=>a+b,0);
 const marginalShareDefined=totalM>0;
 const marginalShares={};
 for(const key of model.features)marginalShares[key]=marginalShareDefined?localSensitivity[key]/totalM:null;
 return {
  intercept,estimate:intercept+observedSum+imputedSum,normalizedDemands,activeSlopes,axisContributions,localSensitivity,marginalShares,
  marginalShareDefined,affIndependentDemandIndex:null,
  observedDemandContributionSum:observedSum,imputedPopulationContributionSum:imputedSum,imputedPopulationAxes:imputed
 };
}

function enrichPoint(result,model){
 if(result.normalizedDemands&&result.localSensitivity&&result.marginalShares&&result.observedDemandContributionSum!==undefined)return result;
 const calc=evaluateClient(result.features||{},model);
 const imputedSet=new Set(result.imputedPopulationAxes||calc.imputedPopulationAxes);
 let obsSum=0,impSum=0;
 for(const key of model.features){const c=Number((result.axisContributions||calc.axisContributions)[key]||0);if(imputedSet.has(key))impSum+=c;else obsSum+=c;}
 return {
  ...calc,...result,
  normalizedDemands:result.normalizedDemands||calc.normalizedDemands,
  activeSlopes:result.activeSlopes||calc.activeSlopes,
  localSensitivity:result.localSensitivity||calc.localSensitivity,
  marginalShares:result.marginalShares||calc.marginalShares,
  marginalShareDefined:result.marginalShareDefined??calc.marginalShareDefined,
  affIndependentDemandIndex:result.affIndependentDemandIndex!==undefined?result.affIndependentDemandIndex:calc.affIndependentDemandIndex,
  observedDemandContributionSum:result.observedDemandContributionSum??obsSum,
  imputedPopulationContributionSum:result.imputedPopulationContributionSum??impSum,
  imputedPopulationAxes:result.imputedPopulationAxes||calc.imputedPopulationAxes
 };
}

function buildCapabilityProfile(result,model){
 return ASPECT_META.map(meta=>{
  const raw=result.radarRaw?.[meta.key]??null;
  const near=raw!==null&&raw<=1e-12;
  const pct=near?null:percentileFromKnots(raw,model.presentation.quantiles[meta.key],model.presentation.percentileKnots);
  const physical=result.loadProfile?.[meta.key]||{};
  const members=model.features.filter(k=>model.groupMapping[k]===meta.key);
  const imputed=members.some(k=>result.imputedPopulationAxes.includes(k));
  return {...meta,...physical,is_near_zero:near,raw,pct,score:pct===null?null:pct/10,grade:near?'—':gradeFromPercentile(pct),imputed,
   sourceLabel:imputed?'分组贡献（包含训练期望）':'分组贡献（定数增量）'};
 });
}

async function formulas(){
 initTheme();
 const {default:katexModule}=await import(assetUrl('/vendor/katex/katex.mjs'));globalThis.katex=katexModule;
 const [catalog,model]=await Promise.all([api('/api/a/formulas'),api('/api/a/model')]);
 $('model-version').textContent=catalog.modelVersion||model.modelVersion;
 const intercept=catalog.intercept!==undefined?catalog.intercept:model.parameters[0];
 $('intercept').textContent=`截距 b = ${f(intercept,8)} · 参数、尺度与节点均读取自${pagesMode?'发布快照中的':'当前选中'}模型。`;
 for(const item of catalog.relation||[]){const card=node('section',undefined,'fcard');card.id=`f-${item.id}`;card.append(node('h2',item.title));for(const text of item.equations||[])card.append(equation(text));card.append(node('p',item.note));$('combination').append(card);}
 const params=Array.isArray(catalog.parameters)&&catalog.parameters.length?catalog.parameters:modelParametersFromBundle(model);
 for(const p of params){const tr=node('tr');for(const value of [names[p.key]||p.key,f(p.scale,6),f(p.fallback,6),f(p.knot,6),f(p.lowSlope,6),f(p.upperSlope,6),p.expectation?'AFF 条件期望':'训练总体回退'])tr.append(node('td',value));$('parameters').append(tr);}
 for(const item of catalog.aspects||[]){const card=node('section',undefined,'fcard');card.id=`f-${item.id}`;card.append(node('h2',item.title));for(const text of item.equations||[])card.append(equation(text));card.append(node('p',item.note));$('formula-cards').append(card);}
 const execution=catalog.executionAnalysis;
 for(const item of [...(execution?.relation.filter(row=>row.id==='final-map'||row.id.startsWith('selected-plan-'))||[]),
                    ...(execution?.parameters ? execution.aspects : [])]){
  const card=node('section',undefined,'fcard');card.id=`f-execution-${item.id}`;
  card.append(node('h2',item.title),node('p',execution.modelVersion,'muted'));
  for(const text of item.equations||[])card.append(equation(text));
  card.append(node('p',item.note));$('formula-cards').append(card);
 }
 $('formula-page').dataset.ready='true';
}

const ns='http://www.w3.org/2000/svg';
function svgNode(tag,attrs={},text){const el=document.createElementNS(ns,tag);for(const [key,value] of Object.entries(attrs))el.setAttribute(key,String(value));if(text!==undefined)el.textContent=text;return el;}

let cleanupLoadTimeline=()=>{};
function renderLoadTimeline(data,showChart){
 cleanupLoadTimeline();
 const host=$('timeline'),cards=$('peak-highlights'),panel=$('timeline-panel');
 panel.hidden=false;host.replaceChildren();cards.replaceChildren();
 $('timeline-title').textContent='谱段负荷时间线';
 $('timeline-subtitle').textContent='紫线：触键频率 · 青线：双手位移强度 · 各自按本曲峰值归一 · 2 秒平滑 · 排名取两项等权平均；位移按同手接触中心估算，松手空档直线连接';
 $('trace-status').textContent=`全长 ${timelineTime(data.endMs)} · 峰值位置 ${timelineTime(data.peakBin.time)}`;
 const tooltip=node('div',undefined,'timeline-tooltip');tooltip.hidden=true;tooltip.id='timeline-tooltip';tooltip.setAttribute('role','tooltip');
 const peakColors=['#e5a15b','#8b6bd6','#6b9cce'],cardNodes=[];
 let svg,cursor,cursorDot,bands=[],markers=[],width=0,activeIndex=0;
 const x=time=>18+(width-36)*(time-data.startMs)/(data.endMs-data.startMs);
 const y=value=>208-148*value;
 const nearest=time=>data.bins.reduce((best,b,i)=>Math.abs(b.time-time)<Math.abs(data.bins[best].time-time)?i:best,0);
 const metricText=metrics=>LOAD_METRICS.map(m=>`${m.label} ${m.key==='judgments'?'约 ':''}${f(metrics[m.key],1)} ${m.unit}`);
 function sync(rank){
  cardNodes.forEach((el,i)=>el.classList.toggle('is-active',i+1===rank));
  bands.forEach((el,i)=>el.setAttribute('opacity',rank===i+1?'.24':'.09'));
  markers.forEach((el,i)=>el.classList.toggle('is-active',i+1===rank));
 }
 function show(index,rank){
  activeIndex=Math.max(0,Math.min(data.bins.length-1,index));const bin=data.bins[activeIndex];
  sync(rank??data.peaks.find(p=>bin.time>=p.startMs&&bin.time<=p.endMs)?.rank);
  cursor.removeAttribute('hidden');cursorDot.removeAttribute('hidden');
  cursor.setAttribute('x1',x(bin.time));cursor.setAttribute('x2',x(bin.time));
  for(const dot of cursorDot.children){dot.setAttribute('cx',x(bin.time));dot.setAttribute('cy',y(bin.relative[dot.dataset.channel]));}
  tooltip.replaceChildren(node('strong',`${timelineTime(bin.startMs)}–${timelineTime(bin.endMs)}`),node('b',`两项平均强度 ${Math.round(bin.intensity*100)}%`));
  tooltip.append(node('span',`触键 ${Math.round(bin.relative.actions*100)}% · 位移 ${Math.round(bin.relative.movement*100)}%`));
  for(const text of metricText(bin.metrics))tooltip.append(node('span',text));
  tooltip.hidden=false;
  tooltip.style.left=`${Math.max(0,Math.min(width-tooltip.offsetWidth,x(bin.time)+12))}px`;
 }
 function hide(){sync(0);tooltip.hidden=true;if(cursor){cursor.setAttribute('hidden','');cursorDot.setAttribute('hidden','');}}
 function inspect(window){
  const dialog=$('segment-detail');dialog.replaceChildren();
  const header=node('div',undefined,'section-head');
  const title=node('h3',`手序依据 · ${timelineTime(window.startMs)}–${timelineTime(window.endMs)}`);title.id='segment-detail-title';
  const actions=node('div',undefined,'segment-actions');
  const preview=node('button','查看此段谱面','segment-preview');preview.type='button';
  preview.addEventListener('click',()=>{dialog.close();showChart(window.startMs,window.endMs);});
  const close=node('button','关闭','evidence-close');close.type='button';close.addEventListener('click',()=>dialog.close());
  actions.append(preview,close);header.append(title,actions);dialog.append(header);
  dialog.append(node('p',metricText(window.metrics).join(' · '),'muted compact-note'));
  const contacts=data.contacts.filter(c=>c.startMs<window.endMs&&c.endMs>window.startMs);
  const sourceCount=new Set(data.segments.filter(s=>s.startMs<window.endMs&&s.endMs>window.startMs).flatMap(s=>s.sources||[])).size;
  dialog.append(node('p',`${contacts.length} 次接触 · ${new Set(contacts.map(c=>c.finger).filter(Boolean)).size} 个已记录手指 · ${sourceCount} 个来源对象`,'evidence-summary'));
  if(contacts.length){
   const wrap=node('div',undefined,'table-wrap'),table=node('table'),head=node('thead'),row=node('tr');
   for(const label of ['手指','开始时间','结束时间'])row.append(node('th',label));head.append(row);table.append(head);
   const body=node('tbody');
   for(const c of contacts.slice(0,12)){
    const tr=node('tr');for(const text of [c.finger||'未标注',fmtTime(c.startMs),fmtTime(c.endMs)])tr.append(node('td',text));body.append(tr);
   }
   table.append(body);wrap.append(table);dialog.append(wrap);
   if(contacts.length>12)dialog.append(node('p','按时间展示前 12 次接触；完整依据可从页面上方「谱段解释」下载。','muted compact-note'));
  }else dialog.append(node('p','此窗口没有记录到接触动作。','muted'));
  dialog.onclick=e=>{if(e.target===dialog){const r=dialog.getBoundingClientRect();if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)dialog.close();}};
  hide();dialog.showModal();
 }
 for(const peak of data.peaks){
  const card=node('button',undefined,'peak-card');card.type='button';card.dataset.peak=peak.rank;card.style.setProperty('--peak-color',peakColors[peak.rank-1]);
  const heading=node('span',undefined,'peak-heading');heading.append(node('b',`#${peak.rank} ${['最高压段','次高压段','高能段'][peak.rank-1]}`),node('span',`${timelineTime(peak.startMs)}–${timelineTime(peak.endMs)}`));
  const tags=node('span',undefined,'peak-tags');for(const tag of peak.tags)tags.append(node('span',tag));
  const track=node('span',undefined,'peak-track'),fill=node('i');fill.style.width=`${peak.intensity*100}%`;track.append(fill);
  const foot=node('span',`窗口平均强度 ${Math.round(peak.intensity*100)}%`,'peak-caption');
  card.append(heading,tags,track,foot);card.setAttribute('aria-haspopup','dialog');
  card.addEventListener('pointerenter',()=>show(nearest(peak.time),peak.rank));card.addEventListener('pointerleave',hide);
  card.addEventListener('focus',()=>show(nearest(peak.time),peak.rank));card.addEventListener('blur',hide);card.addEventListener('click',()=>inspect(peak));
  cardNodes.push(card);cards.append(card);
 }
 function draw(){
  const nextWidth=Math.max(200,host.clientWidth);if(svg&&nextWidth===width)return;width=nextWidth;
  hide();bands=[];markers=[];
  svg=svgNode('svg',{viewBox:`0 0 ${width} 246`,tabindex:0,role:'group','aria-label':'负荷时间线：左右方向键查看谱段，回车查看手序依据','aria-describedby':tooltip.id});
  for(const value of [0,.5,1])svg.append(svgNode('line',{x1:18,x2:width-18,y1:y(value),y2:y(value),class:'timeline-reference'}));
  for(const peak of data.peaks){
   const band=svgNode('rect',{x:x(peak.startMs),y:48,width:x(peak.endMs)-x(peak.startMs),height:160,rx:6,fill:peakColors[peak.rank-1],opacity:'.09','data-peak':peak.rank});bands.push(band);svg.append(band);
  }
  // Monotone cubic interpolation: horizontal endpoint tangents keep each piece
  // inside its two real samples, avoiding negative/overshooting spline values.
  for(const [key,color] of [['actions','#7c3aed'],['movement','#159e98']]){
   let path='';data.bins.forEach((b,i)=>{
    if(!i){path=`M${x(b.time)},${y(b.relative[key])}`;return;}
    const prev=data.bins[i-1],mid=(x(prev.time)+x(b.time))/2;
    path+=`C${mid},${y(prev.relative[key])} ${mid},${y(b.relative[key])} ${x(b.time)},${y(b.relative[key])}`;
   });
   svg.append(svgNode('path',{d:path,'data-channel':key,fill:'none',stroke:color,'stroke-width':2,'stroke-linecap':'round'}));
  }
  for(const peak of data.peaks){
   const bin=data.bins[nearest(peak.time)],px=x(peak.time),py=y(bin.intensity),group=svgNode('g',{class:'peak-marker','data-peak':peak.rank});
   const badgeX=Math.max(16,Math.min(width-16,px));
   group.append(svgNode('circle',{cx:px,cy:py,r:4,fill:peakColors[peak.rank-1],stroke:'var(--card)','stroke-width':2}),svgNode('rect',{x:badgeX-14,y:py-31,width:28,height:20,rx:8,fill:'var(--card)',stroke:peakColors[peak.rank-1],'stroke-opacity':'.5'}),svgNode('text',{x:badgeX,y:py-17,'text-anchor':'middle',class:'peak-rank'},`#${peak.rank}`));
   markers.push(group);svg.append(group);
  }
  const duration=data.endMs-data.startMs,step=(width<400||duration>210000)?60000:30000;
  const ticks=[data.startMs];for(let t=Math.ceil((data.startMs+1)/step)*step;t<data.endMs;t+=step)if(data.endMs-t>duration*65/width)ticks.push(t);ticks.push(data.endMs);
  for(const [i,t] of ticks.entries())svg.append(svgNode('text',{x:x(t),y:237,'text-anchor':i===0?'start':i===ticks.length-1?'end':'middle'},timelineTime(t)));
  cursor=svgNode('line',{y1:48,y2:208,class:'timeline-cursor'});cursorDot=svgNode('g');
  for(const [key,color] of [['actions','#7c3aed'],['movement','#159e98']])cursorDot.append(svgNode('circle',{'data-channel':key,r:4,fill:color,stroke:'var(--card)','stroke-width':2}));
  svg.append(cursor,cursorDot);
  const hit=svgNode('rect',{x:0,y:0,width,height:216,fill:'transparent',class:'timeline-hit'});svg.append(hit);
  const indexAt=e=>{const r=svg.getBoundingClientRect();return nearest(data.startMs+Math.max(0,Math.min(1,((e.clientX-r.left)*width/r.width-18)/(width-36)))*duration);};
  hit.addEventListener('pointermove',e=>show(indexAt(e)));hit.addEventListener('click',e=>inspect(data.bins[indexAt(e)]));svg.addEventListener('pointerleave',hide);
  svg.addEventListener('focus',()=>show(activeIndex));svg.addEventListener('blur',hide);
  svg.addEventListener('keydown',e=>{
   if(['ArrowLeft','ArrowRight','Home','End','Enter',' ','Escape'].includes(e.key))e.preventDefault();
   if(e.key==='ArrowLeft')show(activeIndex-1);if(e.key==='ArrowRight')show(activeIndex+1);
   if(e.key==='Home')show(0);if(e.key==='End')show(data.bins.length-1);if(e.key==='Escape')hide();
   if(e.key==='Enter'||e.key===' ')inspect(data.bins[activeIndex]);
  });
  host.replaceChildren(svg,tooltip);hide();
 }
 draw();const observer=new ResizeObserver(draw);observer.observe(host);
 cleanupLoadTimeline=()=>observer.disconnect();
}

// Shared vector artwork keeps the inline badge and radar medal consistent.
export function goldMedal(){
 const svg=svgNode('svg',{viewBox:'0 0 40 46',class:'gold-medal','aria-hidden':'true',focusable:'false'});
 svg.append(svgNode('path',{d:'M9 22 6 43l9-4 5 6 3-22',fill:'#e7a844',stroke:'#a96322','stroke-width':1.2}),svgNode('path',{d:'m21 23 4 22 5-6 9 4-8-24',fill:'#f3c361',stroke:'#a96322','stroke-width':1.2}));
 svg.append(svgNode('circle',{cx:20,cy:18,r:16,fill:'#f5c953',stroke:'#bc8227','stroke-width':2}),svgNode('circle',{cx:20,cy:18,r:12.5,fill:'#ffe596',stroke:'#fff3bc','stroke-width':1.5}));
 svg.append(svgNode('path',{d:'m20 7 2.5 5 5.5.8-4 3.9.9 5.5-4.9-2.6-4.9 2.6.9-5.5-4-3.9 5.5-.8Z',fill:'#efb52c'}));
 for(const x of [16,24])svg.append(svgNode('circle',{cx:x,cy:22,r:1.1,fill:'#785124'}));
 svg.append(svgNode('path',{d:'M18 25q2 2 4 0',fill:'none',stroke:'#785124','stroke-width':1.2,'stroke-linecap':'round'}));
 for(const x of [12,28])svg.append(svgNode('ellipse',{cx:x,cy:24,rx:2.3,ry:1.4,fill:'#edaa80',opacity:.8}));
 return svg;
}
export function multiEvidence(point){
 // Unknown values must not turn into an award or an invented bonus.
 const bonus=point.bonusContribution??point.externalRaw?.bonus??point.axisContributions?.bonus_instant;
 const active=Number.isFinite(bonus)?bonus>0:[point.features?.multi,point.features?.multi_required].some(v=>Number.isFinite(v)&&v>0);
 return {active,bonus:Number.isFinite(bonus)?bonus:null};
}

async function analysis(){
 const [model,library]=await Promise.all([api('/api/a/model'),api('/api/a/charts')]);
 $('model-version').textContent=model.modelVersion;
 $('coverage').textContent=`覆盖 ${library.supported}/${library.total} 张谱面`;
 const charts=library.charts,buttons=new Map();
 const chartPreview=createChartPreview($('chart-preview'),api);
 const anomalyEffects=createAnomalyEffects($('result'));
 let selected='',sequence=0,point=null,previewEnvelope=null;
 for(const mode of ['normal','anomaly'])$('designant-'+mode).addEventListener('click',()=>{
  if(previewEnvelope)select(findChart(charts,selected),previewEnvelope,mode);
 });

 initTheme(()=>{
  if(point)renderProfile();
 });

 for(const value of [...new Set(charts.map(c=>String(c.difficulty)))].sort())$('difficulty-filter').append(new Option(value,value));
 const qualityGroup=node('optgroup');qualityGroup.label='手序质量';
 for(const value of [...new Set(charts.map(c=>c.qualityTier).filter(Boolean))].sort())qualityGroup.append(new Option(qualityNames[value]||value,value));
 $('quality-filter').append(qualityGroup);
 const executionGroup=node('optgroup');executionGroup.label='执行底本';
 for(const [status,label] of Object.entries(executionNames)){
  if(charts.some(c=>c.executionStatus===status))executionGroup.append(new Option(label,'execution:'+status));
 }
 if(executionGroup.children.length)$('quality-filter').append(executionGroup);
 const fragment=document.createDocumentFragment();
 for(const chart of charts){
  const button=node('button',undefined,`chart${chart.available?'':' unavailable'}`);
  button.type='button';button.dataset.id=chart.id;button.setAttribute('aria-current','false');
  const badge=executionBadge(chart.executionStatus);
  const tierText=!badge&&chart.qualityTier?` · ${qualityNames[chart.qualityTier]||chart.qualityTier}`:'';
  button.append(node('strong',chart.title),node('small',`${chart.difficulty} ${chart.level} · ${chart.available?'模型 A':(pagesMode?'暂无分析结果':'原分析页')}${tierText}`));
  if(badge)button.append(badge);
  button.addEventListener('click',()=>select(chart));
  buttons.set(chart.id,button);fragment.append(button);
 }
 $('library').append(fragment);

 function filterLibrary(){
  let count=0;const filters={query:$('search').value,coverage:$('coverage-filter').value,difficulty:$('difficulty-filter').value,quality:$('quality-filter').value};
  for(const chart of charts){const show=matchesChart(chart,filters);buttons.get(chart.id).hidden=!show;count+=show;}
  $('library-count').textContent=`显示 ${count} / ${charts.length} 张谱面`;
 }
 function markSelection(id){
  const old=buttons.get(selected);if(old){old.classList.remove('selected');old.setAttribute('aria-current','false');}
  selected=id;
  const current=buttons.get(id);if(current){current.classList.add('selected');current.setAttribute('aria-current','true');}
 }

 async function select(chart,payload,mode='normal'){
  chartPreview.reset();
  if(!payload)anomalyEffects.setTheme(null);
  if(!chart){$('result').hidden=true;$('empty').hidden=true;error('匹配结果缺少谱面资料，请打开原分析页。','/legacy.html');return;}
  const token=++sequence;markSelection(chart.id);error('');$('empty').hidden=true;$('result').hidden=true;
  history.replaceState(null,'',pageUrl('/')+'?chart='+encodeURIComponent(selected));
  if(!chart.available){error('此谱面不在模型 A 的冻结输入中。',pagesMode?undefined:'/legacy.html?chart='+encodeURIComponent(selected));return;}
  $('empty').hidden=false;$('empty').textContent='正在读取预测…';
  try{
   const rawResult=payload||await api('/api/a/predict?id='+encodeURIComponent(selected));
   if(token!==sequence)return;
   previewEnvelope=rawResult;
   if(!anomalyPresentation(chart.id,mode,Boolean(rawResult.previews)).canSwitch)mode='normal';
   const chosen=previewPoint(rawResult,mode);
   history.replaceState(null,'',pageUrl('/')+'?chart='+encodeURIComponent(selected)+(rawResult.previews?'&mode='+mode:''));
   const enriched=chosen.previewOnly?chosen:enrichPoint(chosen,model);
   renderPoint(enriched,chart);
   chartPreview.reset(chart.id,chosen.previewMode||'normal');
   if(!chosen.previewOnly)await trace(enriched,token);
  }catch(e){if(token===sequence){$('empty').hidden=true;error(e.message,e.data?.legacyUrl);}}
 }

 window.addEventListener('resize',debounce(()=>{if(point)renderRadar(buildCapabilityProfile(point,model));},100));
 const hiddenProfileLayers=new Set();
 document.querySelectorAll('[data-toggle-layer]').forEach(button=>button.addEventListener('click',()=>{
  const layer=button.dataset.toggleLayer;
  hiddenProfileLayers.has(layer)?hiddenProfileLayers.delete(layer):hiddenProfileLayers.add(layer);
  button.setAttribute('aria-pressed',String(!hiddenProfileLayers.has(layer)));
  if(point)renderRadar(buildCapabilityProfile(point,model));
 }));
 function highlightProfile(key){
  const panel=$('attribute-bars').closest('.profile-panel');
  panel.classList.toggle('has-active-axis',Boolean(key));
  panel.querySelectorAll('[data-profile-axis]').forEach(el=>el.classList.toggle('is-active',el.dataset.profileAxis===key));
 }
 function bindProfileAxis(target,it){
  target.dataset.profileAxis=it.key;
  target.addEventListener('pointerenter',()=>highlightProfile(it.key));
  target.addEventListener('pointerleave',()=>highlightProfile(null));
  target.addEventListener('focus',()=>highlightProfile(it.key));
  target.addEventListener('blur',()=>highlightProfile(null));
 }
 function profileDetail(it){
  const rank=`#${it.raw_feature_rank??'—'}/${it.raw_feature_total??'—'}`;
  const value=`${it.key==='rhythm'?'原始节奏熵':'值'} ${f(it.raw_feature_value,4)}`;
  const top=it.raw_feature_total?` (前 ${f(100*it.raw_feature_rank/it.raw_feature_total,1)}%)`:'';
  return `物理 ${f(it.raw_feature_score,1)} (${it.raw_feature_grade??'—'}) · ${value} · ${rank}${it.key==='rhythm'?top:''}`;
 }
 function profileTooltip(it){
  return `${it.label}：${it.hint}。贡献 +${f(it.raw,3)} · ${it.is_near_zero?'当前区间未触发额外加分':`${f(it.score,1)}/10 (${it.grade??'—'})`}${it.imputed?' · 包含训练期望':''}。${profileDetail(it)}。`;
 }
 function renderRadar(items){
  const size=480,c=size/2,r=157,n=items.length,minRadiusRatio=.14;
  const displayWidth=Math.min(size,$('attribute-radar').clientWidth||size),labelScale=size/displayWidth;
  const pt=(i,ratio)=>{const a=-Math.PI/2+i*2*Math.PI/n;return [c+Math.cos(a)*r*ratio,c+Math.sin(a)*r*ratio];};
  const radius=score=>minRadiusRatio+(1-minRadiusRatio)*(score??0)/10;
  const svg=svgNode('svg',{viewBox:`0 0 ${size} ${size}`,role:'group','aria-label':'八维双层画像：实线为模型贡献分位，虚线为物理特征分位；内圈代表近零模型贡献'});
  const defs=svgNode('defs'),gradient=svgNode('radialGradient',{id:'load-gradient'});
  gradient.append(svgNode('stop',{offset:'0%','stop-color':'var(--radar-contrib-fill)','stop-opacity':.06}),svgNode('stop',{offset:'100%','stop-color':'var(--radar-contrib-fill)','stop-opacity':.32}));defs.append(gradient);svg.append(defs);
  const layer=(name)=>{const g=svgNode('g',{'data-layer-group':name});if(hiddenProfileLayers.has(name))g.style.display='none';svg.append(g);return g;};
  const zero=layer('zero');
  zero.append(svgNode('circle',{cx:c,cy:c,r:r*minRadiusRatio,fill:'var(--radar-zero-zone)',stroke:'var(--radar-outer)','stroke-dasharray':'2 3'}));
  for(const score of [null,2,6,9.5]){
   const ratio=score===null?minRadiusRatio:radius(score);
   (score===null?zero:svg).append(svgNode('polygon',{points:items.map((_,i)=>pt(i,ratio).join(',')).join(' '),fill:'none',stroke:'var(--radar-ring)','stroke-width':1,'data-grid':score===null?'near-zero':score}));
  }
  items.forEach((it,i)=>{const [x,y]=pt(i,1);const axis=svgNode('line',{x1:c,y1:c,x2:x,y2:y,stroke:'var(--radar-ring)','stroke-width':1,class:'radar-axis'});bindProfileAxis(axis,it);svg.append(axis);});
  const physical=items.map((it,i)=>pt(i,(it.raw_feature_score??0)/10));
  const pts=items.map((it,i)=>pt(i,radius(it.score)));
  const contrib=layer('contribution'),phys=layer('physical');
  contrib.append(svgNode('polygon',{points:pts.map(p=>p.join(',')).join(' '),fill:'url(#load-gradient)',stroke:'var(--radar-contrib-stroke)','stroke-width':2,'stroke-linejoin':'round','data-layer':'contribution'}));
  phys.append(svgNode('polygon',{points:physical.map(p=>p.join(',')).join(' '),fill:'none',stroke:'var(--radar-phys-stroke)','stroke-dasharray':'4 3','stroke-width':1.5,'stroke-linejoin':'round','data-layer':'physical'}));
  items.forEach((it,i)=>{
   const addTarget=(target,parent)=>{target.tabIndex=0;target.setAttribute('role','img');target.setAttribute('aria-label',profileTooltip(it));bindProfileAxis(target,it);attachProfileTooltip(target,profileTooltip(it));parent.append(target);};
   addTarget(svgNode('circle',{cx:physical[i][0],cy:physical[i][1],r:2.7,fill:'var(--radar-dot-ring)',stroke:'var(--radar-phys-stroke)','stroke-width':1.5,class:'radar-point physical-point'}),phys);
   addTarget(svgNode('circle',{cx:pts[i][0],cy:pts[i][1],r:4,fill:it.is_near_zero?'var(--radar-dot-ring)':'var(--radar-contrib-stroke)',stroke:'var(--radar-contrib-stroke)','stroke-width':1.5,'stroke-dasharray':it.is_near_zero?'2 2':'none',class:'radar-point contribution-point'}),contrib);
   const [labelX,labelY]=pt(i,1.2),x=Math.max(60*labelScale,Math.min(size-60*labelScale,labelX)),y=labelY-(i===2||i===6?22*labelScale:0),anchor='middle';
   const label=svgNode('g',{class:'radar-label'});
   label.append(svgNode('text',{x,y:y-3*labelScale,'text-anchor':anchor,'font-size':13*labelScale,'font-weight':800,fill:'var(--radar-label)'},`${it.label} ${it.grade??'—'}`),svgNode('text',{x,y:y+14*labelScale,'text-anchor':anchor,'font-size':12*labelScale,class:'radar-values',fill:'var(--muted)'},`${it.score===null?'—':f(it.score,1)} · 物 ${f(it.raw_feature_score,1)}`));
   addTarget(label,svg);
  });
  $('attribute-radar').replaceChildren(svg);
  highlightProfile(null);
  const award=multiEvidence(point);
  if(award.active){const medal=goldMedal();medal.setAttribute('x','435');medal.setAttribute('y','8');medal.setAttribute('width','32');medal.setAttribute('height','38');medal.prepend(svgNode('title',{},award.bonus===null?'多指谱面':`多指 Bonus +${f(award.bonus,4)}`));svg.append(medal);}
  const help=$('profile-help');if(!help.dataset.tooltip)attachProfileTooltip(help,PROFILE_POLICY);
 }

 function renderProfile(){
  if(!point)return;
  document.querySelectorAll('.profile-tooltip').forEach(el=>el.remove());
  const items=buildCapabilityProfile(point,model);
  renderRadar(items);
  const award=multiEvidence(point),badge=$('multi-bonus');badge.replaceChildren();badge.hidden=!award.active;
  if(award.active){badge.append(goldMedal(),node('span',award.bonus===null?'多指谱面':`多指 Bonus +${f(award.bonus,4)}`));badge.title=award.bonus===null?'此模型尚未提供独立多指 Bonus；奖章仅标示已有多指需求。':'已计入预测定数的多指增量';}
  const rank={S:6,A:5,B:4,C:3,D:2,F:1};
  const top=items.filter(it=>it.score!==null&&!it.imputed&&it.score>0).sort((a,b)=>((rank[b.grade]||0)-(rank[a.grade]||0))||(b.score-a.score)).slice(0,3);
  const tags=$('profile-tags');tags.replaceChildren();
  for(const it of top){
   const tag=node('span',undefined,'profile-tag');
   const dot=node('i');dot.style.background='var(--radar-contrib-stroke)';
   const grade=node('b',it.grade,'profile-tag-grade');grade.style.color=gradeColor(it.grade);
   tag.append(dot,document.createTextNode(it.label+' '),grade,document.createTextNode(` (${f(it.score,1)})`));
   tags.append(tag);
  }
  const bars=$('attribute-bars');bars.replaceChildren();
  for(const it of items){
   const row=node('div',undefined,'attribute-row');row.tabIndex=0;row.setAttribute('role','group');row.setAttribute('aria-label',it.label+'负荷');
   const name=node('span',undefined,'attribute-name');
   name.append(document.createTextNode(it.label));
   const grade=node('b',it.grade??'—',`attribute-grade grade-${it.grade??'none'}`);
   const track=node('div',undefined,'attribute-track');
   const fill=node('div',undefined,`attribute-fill${it.imputed?' imputed':''}`);
   fill.style.width=`${it.is_near_zero||it.score===null?0:it.score*10}%`;
   const marker=node('i',undefined,'physical-marker');
   marker.style.left=`${(it.raw_feature_score??0)*10}%`;
   marker.title=`物理 ${f(it.raw_feature_score,1)}/10`;
   track.append(fill,marker);
   const score=node('span',undefined,'attribute-score');score.append(node('strong',it.score===null?'—':f(it.score,1)));if(it.score!==null)score.append(node('small','/10'));
   const sub=node('div',undefined,'attribute-sub');
   const ledger=node('span',it.is_near_zero?'当前区间未触发额外加分':`贡献 +${f(it.raw,3)}${it.imputed?' · 含训练期望':''}`,'contribution-ledger');
   sub.append(ledger,node('span',profileDetail(it),'physical-detail'));
   attachProfileTooltip(row,profileTooltip(it));
   bindProfileAxis(row,it);
   row.append(name,grade,track,score,sub);
   bars.append(row);
  }
 }

const AXIS_COLORS={
 density:'#7acacc',occupation:'#64a8d1',trajectory:'#5ec4b6',rhythm:'#e2ca72',
 reading:'#84b9f3',multi_required:'#acb9c9',burst:'#ef917e',aim:'#c5a4ff',
 arc:'#70cdbf',coordination:'#ed94b8',multi:'#9aa8bd',multi_geometry:'#8fa2be',endurance:'#edb677'
};

function renderTerms(){
  if(!point)return;
  const grouped=point.groupedContributions;
  const rows=Object.entries(grouped||point.axisContributions||{}).map(([key,contrib])=>({
   key,contrib,optional:['synergy','calibration'].includes(key),label:({density:'综合密度',bonus:'多指 Bonus',technique:'技巧',visual:'视觉',synergy:'协同加分',calibration:'校准'})[key]||names[key]||key,
   color:ASPECT_META.find(m=>m.key===key)?.color||AXIS_COLORS[key]||'#a5a0ef'
  })).filter(r=>Number.isFinite(r.contrib)&&r.contrib!==0);
  // Optional additive payload terms only; never infer a residual from estimate.
  for(const [field,key,label,color] of [['synergyContribution','synergy','协同加分','#ed94b8'],['calibrationContribution','calibration','校准','#70cdbf']]){
   if(Number.isFinite(point[field])&&point[field]!==0&&!rows.some(r=>r.key===key))rows.push({key,label,color,contrib:point[field],optional:true});
  }
  const posRows=rows.filter(r=>r.contrib>0).sort((a,b)=>b.contrib-a.contrib);
  const signed=value=>`${value>=0?'+':'−'}${f(Math.abs(value),2)}`;
  const eq=$('calc-equation');eq.replaceChildren();
  const baseChip=node('span',undefined,'eq-chip eq-base');
  baseChip.append(document.createTextNode('基础起点 '),node('b',f(point.intercept,2)));
  eq.append(baseChip);
  const regular=posRows.filter(r=>!r.optional),topChips=regular.slice(0,2),restChips=regular.slice(2);
  for(const r of topChips){
   eq.append(node('span','+','eq-op'));
   const chip=node('span',undefined,'eq-chip');
   const dot=node('i');dot.style.background=r.color;
   chip.append(dot,document.createTextNode(`${r.label} `),node('b',f(r.contrib,2)));
   eq.append(chip);
  }
  if(restChips.length){
   const restSum=restChips.reduce((s,r)=>s+r.contrib,0);
   eq.append(node('span','+','eq-op'));
   const chip=node('span',undefined,'eq-chip');
   chip.append(document.createTextNode(`其余 ${restChips.length} 项 `),node('b',f(restSum,2)));
   eq.append(chip);
  }
  for(const r of rows.filter(r=>r.optional||r.contrib<0)){
   eq.append(node('span',r.contrib>=0?'+':'−','eq-op'));
   const chip=node('span',`${r.label} ${f(Math.abs(r.contrib),2)}`,'eq-chip eq-special');eq.append(chip);
  }
  eq.append(node('span','=','eq-op'));
  const resChip=node('span',undefined,'eq-chip eq-result');
  resChip.append(document.createTextNode('预测定数 '),node('b',f(point.estimate,3)));
  eq.append(resChip);

  const posTotal=posRows.reduce((s,r)=>s+r.contrib,0)||1;
  const stack=$('calc-stack'),legend=$('calc-legend');
  stack.replaceChildren();legend.replaceChildren();
  for(const r of posRows){
   const pct=100*r.contrib/posTotal;
   const seg=node('div',undefined,'calc-seg');
   seg.style.width=`${pct.toFixed(2)}%`;
   seg.style.background=r.color;
   seg.title=`${r.label}：${signed(r.contrib)}（占正加分 ${pct.toFixed(1)}%）`;
   stack.append(seg);
   const item=node('span',undefined,'calc-legend-item');
   const dot=node('i');dot.style.background=r.color;
   item.append(dot,document.createTextNode(`${r.label} ${signed(r.contrib)} · ${pct.toFixed(1)}%`));
   legend.append(item);
  }
  $('calc-subtitle').textContent='基础起点与各项加分相加；色条展示正加分的构成。';
 }

 function renderPoint(result,chart){
  const previewOnly=Boolean(result.previewOnly);
  point=previewOnly?null:result;$('empty').hidden=true;$('result').hidden=false;
  $('result').classList.toggle('preview-only',previewOnly);
  const presentation=anomalyPresentation(chart.id,result.previewMode,Boolean(previewEnvelope?.previews));
  const anomaly=presentation.modeAnomaly,hasPreviews=presentation.canSwitch;
  $('result').dataset.previewMode=result.previewMode||'normal';
  $('designant-panel').hidden=!hasPreviews;
  anomalyEffects.setTheme(presentation.themeKey);
  $('designant-mode-title').textContent=anomaly?'异象预览':'普通预览';
  const greenArcs=chart.id==='yourbestnightmare:beyond';
  $('designant-mode-note').textContent=greenArcs
   ?(anomaly?'假设绿蛇需要判定，仅用于谱面与手序预览。':'游戏中的绿蛇无需判定，不计入负荷。')
   :(anomaly?'本谱的 Designant 天键全部需要击打。':'本谱的 Designant 天键无需击打，不计入负荷。');
  for(const mode of ['normal','anomaly'])$('designant-'+mode).setAttribute('aria-pressed',String((result.previewMode||'normal')===mode));
  $('estimate-label').textContent=anomaly?'模型估计（无定数对照）':'预测定数';
  const badge=$('diff-badge');
  badge.textContent=`${chart.difficulty} ${chart.level}`;
  badge.className=`diff-badge ${chart.difficulty}`;
  $('chart-title').textContent=chart.title;
  $('chart-meta').textContent=chart.id;
  $('estimate').textContent=previewOnly?'—':f(result.estimate,3);
  const executionEstimate=$('execution-estimate');
  const executionAnalysis=result.executionAnalysis;
  executionEstimate.hidden=!Number.isFinite(executionAnalysis?.estimate);
  executionEstimate.textContent=executionEstimate.hidden?'':`按最新手序重算 ${f(executionAnalysis.estimate,3)}`;
  executionEstimate.title=executionEstimate.hidden?'':executionAnalysis.modelVersion;
  if(previewOnly)$('official').textContent='异象预览 · 不参与定数';
  else if(!presentation.officialComparable)$('official').textContent='异象预览 · 不对齐官方定数';
  else if(chart.official!=null){
   const diff=result.estimate-Number(chart.official);
   $('official').textContent=`官方 ${f(chart.official,1)}（差值 ${diff>=0?'+':''}${f(diff,2)}）`;
  }else $('official').textContent='';
  const q=result.quality,qEl=$('quality');
  qEl.className=`quality-line${q.usable?'':' quality-unreliable'}`;
  qEl.title=qualityDetails[q.tier]||'';
  qEl.textContent=`手序状态：${qualityNames[q.tier]||q.tier} · 覆盖 ${f(100*q.coverage,1)}% · ${q.usable?'实测手序指标已生效':'部分指标暂用期望插补'}`;
  const execution=executionBadge(result.executionStatus||previewEnvelope?.executionStatus||chart.executionStatus);
  $('execution-status').replaceChildren(...(execution?[execution]:[]));
  $('execution-status').hidden=!execution;
  const dens=result.groupedContributions?.density;
  $('density-kpi').textContent=dens!=null?`+${f(dens,3)} 定数`:'—';
  $('s-kpi').textContent=f(result.affIndependentDemandIndex,3);
  const obsPos=Math.max(0,Number(result.observedDemandContributionSum||0)),impPos=Math.max(0,Number(result.imputedPopulationContributionSum||0));
  const denom=obsPos+impPos||1;
  const obsPct=(100*obsPos/denom),impPct=(100*impPos/denom);
  $('split-bar').replaceChildren(
   Object.assign(node('div',undefined,'split-obs'),{style:`width:${obsPct.toFixed(1)}%`}),
   Object.assign(node('div',undefined,'split-imp'),{style:`width:${impPct.toFixed(1)}%`})
  );
  $('split-caption').textContent=`实测 ${obsPct.toFixed(0)}%（+${f(obsPos,2)}） · 插补 ${impPct.toFixed(0)}%（+${f(impPos,2)}）`;
  $('legacy-link').href='/legacy.html?chart='+encodeURIComponent(chart.key||selected);
  $('aff-link').href=result.affUrl;$('aff-link').download=selected.replaceAll(':','-')+'.aff';
  $('json-link').href=apiUrl('/api/a/predict?id='+encodeURIComponent(selected));$('json-link').download='prediction.json';
  $('trace-link').href=pagesMode?apiUrl('/api/a/explain?id='+encodeURIComponent(selected)):result.explanationUrl;$('trace-link').download=pagesMode?'explanation.json.gz':'explanation.json';
  if(!previewOnly){
   renderProfile();
   renderTerms();
  }
  cleanupLoadTimeline();$('timeline-panel').hidden=true;$('trace-status').textContent='';
  $('timeline').replaceChildren();$('peak-highlights').replaceChildren();
  if($('segment-detail').open)$('segment-detail').close();
 }

 async function trace(result,token){
  try{
   const envelope=await api(result.explanationUrl);if(token!==sequence)return;
   const explanation=previewPoint(envelope,result.previewMode||'normal');
   const data=buildLoadTimeline(explanation);
   if(data)renderLoadTimeline(data,chartPreview.openWindow);
  }catch(e){if(token===sequence)console.warn('谱段时间线暂不可用：'+e.message);}
 }

 $('search').addEventListener('input',debounce(filterLibrary));
 for(const id of ['coverage-filter','difficulty-filter','quality-filter'])$(id).addEventListener('change',filterLibrary);
 $('upload').addEventListener('change',async event=>{
  const input=event.target,file=input.files[0];if(!file)return;
  const token=++sequence;error('');
  try{
   const result=await api('/api/a/predict',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({aff:await file.text()})});
   if(token!==sequence)return;
   const chart=findChart(charts,result.chartId);await select(chart,result);
  }catch(e){if(token===sequence)error(e.message,e.status===422?e.data?.legacyUrl||'/legacy.html':null);}
  finally{input.value='';}
 });

 filterLibrary();
 const requested=new URLSearchParams(location.search).get('chart');
 const initial=findChart(charts,requested)||charts.find(c=>c.available);
 if(initial)await select(initial,undefined,new URLSearchParams(location.search).get('mode')==='anomaly'?'anomaly':'normal');
}

if(typeof document!=='undefined'){try{preparePages();if($('formula-page'))await formulas();else await analysis();}catch(e){error(e.message);}}
