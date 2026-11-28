// Reference geometry only: no predictions, reveal overlays, or sound.
export function paint(canvas,items,{quarterLines=true}={}){
 const g=canvas.getContext('2d'),W=canvas.width,H=canvas.height;
 const X=x=>W/2+x*H/2,Y=y=>H/2-y*H/2,colors=['#4fb3e8','#ec6fa5','#7fd38a','#c9c9c9'];
 g.fillStyle='#0b0b12';g.fillRect(0,0,W,H);
 canvas.dataset.quarterLines=String(quarterLines?items.filter(i=>i.type==='quarter').length:0);
 canvas.dataset.notes=String(items.filter(i=>['tap','hold','arc','archead','arctap'].includes(i.type)).length);
 for(const it of items){
  if(it.type==='quarter'&&!quarterLines)continue;
  if(it.type==='archead'){
   g.beginPath();g.arc(X(it.a[0]),Y(it.a[1]),Math.max(2,it.r*H*.3),0,2*Math.PI);
   g.fillStyle=colors[it.color]??'#ccc';g.fill();continue;
  }
  const [ax,ay]=it.a,[bx,by]=it.b;g.lineCap='round';
  if(it.type==='quarter'){
   g.lineWidth=it.bar?1.5:1;g.strokeStyle=it.bar?'#b7a6ce88':'#a7a2b544';g.lineCap='butt';
  }else if(it.type==='lane'||it.type==='judge'){
   g.lineWidth=it.type==='judge'?2:1;g.strokeStyle=it.type==='judge'?'#c9b0ed':'#3a3448';g.lineCap='butt';
  }else{
   g.lineWidth=Math.max(2,(it.w[0]+it.w[1])*H/4*(it.type==='arc'?1.6:it.type==='hold'?1:2.2));
   g.strokeStyle=it.type==='hold'?'#4f8f8a':it.type==='trace'?'#d8d8e0aa':it.type==='arc'?(colors[it.color]??'#ccc'):it.type==='arctap'?'#e6d8a8':'#efe9ff';
  }
  g.beginPath();g.moveTo(X(ax),Y(ay));g.lineTo(X(bx),Y(by));g.stroke();
 }
}
export function player(host,reference,request){
 const node=(tag,text)=>{const e=document.createElement(tag);if(text!==undefined)e.textContent=text;return e;};
 const begin=Number(reference.startMs),end=Number(reference.focusEndMs??reference.endMs);
 const root=node('section');root.className='review-player';
 const difficulty={past:'Past',present:'Present',future:'Future',beyond:'Beyond',eternal:'Eternal',inscribed:'Inscribed'}[reference.difficulty]??reference.difficulty;
 const title=node('h3',reference.title+(difficulty?' · '+difficulty:'')),caption=node('p',`比较段 ${(begin/1000).toFixed(1)}—${(end/1000).toFixed(1)} 秒`),canvas=node('canvas');
 if(reference.focusStartMs!==undefined)caption.textContent+=`；重点比较 ${(reference.focusStartMs/1000).toFixed(1)}—${(end/1000).toFixed(1)} 秒，前段用于判断累积疲劳。`;
 canvas.width=640;canvas.height=360;canvas.setAttribute('aria-label','比较段谱面预览');
 const slider=node('input');slider.type='range';slider.min=begin;slider.max=end;slider.step=10;slider.value=begin;slider.setAttribute('aria-label','比较段时刻');
 const controls=node('div');controls.className='review-controls';
 const play=node('button','播放'),pause=node('button','暂停'),restart=node('button','回到段首'),loop=node('input'),grid=node('input'),clock=node('output'),warning=node('p');
 loop.type=grid.type='checkbox';loop.checked=grid.checked=true;warning.className='review-warning';
 const wrap=(input,text)=>{const l=node('label');l.append(input,document.createTextNode(text));return l;};
 for(const b of [play,pause,restart])b.type='button';
 controls.append(play,pause,restart,wrap(loop,'循环'),wrap(grid,'四分线'));
 root.append(title,caption,canvas,slider,clock,controls,warning);host.append(root);
 let running=false,disposed=false,busy=false,epoch=0,time=begin,last=0,pending=false,lastItems=[];
 function draw(){paint(canvas,lastItems,{quarterLines:grid.checked});}
 async function render(){
  if(busy){pending=true;return;}busy=true;const generation=epoch,requested=time;pending=false;
  try{
   const result=await request(requested);if(disposed||generation!==epoch)return;
   lastItems=result.items;draw();
   warning.textContent=result.unsupportedDisplay?'此段包含未还原的显示效果，请结合游玩经验判断。':'';
  }catch(e){if(!disposed)warning.textContent='预览读取失败：'+e.message;}
  finally{busy=false;if(pending&&!disposed)render();}
 }
 function display(){slider.value=time;clock.textContent=`${(time/1000).toFixed(2)} 秒 · 段内 ${((time-begin)/1000).toFixed(2)} / ${((end-begin)/1000).toFixed(2)} 秒`;}
 function set(value){epoch++;time=Math.max(begin,Math.min(end,value));display();render();}
 const timer=setInterval(()=>{
  if(!running||disposed)return;const now=performance.now();time+=now-last;last=now;
  if(time>=end){if(loop.checked){epoch++;time=begin;}else{time=end;running=false;}}
  display();render();
 },125);
 play.onclick=()=>{running=true;last=performance.now();};pause.onclick=()=>running=false;
 slider.oninput=()=>{running=false;set(Number(slider.value));};restart.onclick=()=>{running=false;set(begin);};grid.onchange=draw;
 display();render();return()=>{disposed=true;running=false;clearInterval(timer);};
}
