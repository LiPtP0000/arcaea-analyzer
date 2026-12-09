// Visual identity is independent of prediction mode and official comparisons.
const theme=(title,subtitle,base,primary,secondary,highlight,variant,surface='#100c1a')=>Object.freeze({title,subtitle,base,primary,secondary,highlight,variant,surface});
export const ANOMALY_THEMES=Object.freeze({
 insight:theme('洞烛降临','INSIGHT · 8TH SEEKER','#0d0718','#a855f7','#6d28d9','#fde047',0),
 grievous:theme('暗黑的迷宫','VICIOUS LABYRINTH','#08070e','#7961b0','#37316d','#d3d5e2',1),
 fracture:theme('沉溺于光','LUMINOUS SKY','#081729','#bae6fd','#7dd3fc','#fef9c3',2,'#0b192b'),
 tempest:theme('血色暴风雨','BLACK FATE · #1F1E33','#1f1e33','#ef4444','#a78bfa','#fca5a5',3,'#151423'),
 testify:theme('终末裁决','A FATAL DECISION','#17171b','#d4d4d8','#991b1b','#e5e7eb',4,'#19191e'),
 deinos:theme('神临现世','SAYA VS. INSIGHT · DIVINE OBLIVION','#081914','#6ee7b7','#a855f7','#fef08a',5,'#0c1719'),
 cataclysm:theme('Battle at the Edge of Life','','#0a1019','#34d399','#a855f7','#fef08a',6,'#0c1719'),
 aegleseeker:theme('In that light, I found deliverance','','#150d27','#c4b5fd','#a78bfa','#f5f3ff',7),
 alterego:theme('虚无之镜','ABSOLUTE NIHIL · SAYA','#052e2b','#10b981','#e11d48','#fda4af',8,'#081e1b'),
 macula:theme('谢谢你回应我的期待','','#050308','#dc2626','#f43f5e','#f8fafc',9,'#100a12'),
 arcanaeden:theme('Mark of Survival','','#090514','#fde047','#be123c','#e0f2fe',10),
 pentiment:theme('Mark of submission','','#070507','#dc2626','#991b1b','#fca5a5',11,'#160b10'),
 maou:theme('The border of divinity','','#102034','#fef08a','#f59e0b','#fefce8',12,'#0d1a2a'),
 infinitestrife:theme('A desperate heart','','#090612','#e11d48','#7e22ce','#f9a8d4',13),
});
// Verified catalog song IDs. 用户确认「魔王」对应 World Ender (worldender).
export const SONG_THEMES=Object.freeze({grievouslady:'grievous',fractureray:'fracture',tempestissimo:'tempest',testify:'testify',deinosphainein:'deinos',cataclysmcry:'cataclysm',aegleseeker:'aegleseeker',arghena:'insight',alterego:'alterego',undyingmacula:'macula',arcanaeden:'arcanaeden',pentiment:'pentiment',worldender:'maou',infinitestrife:'infinitestrife'});
export const MODE_PREVIEW_IDS=Object.freeze(['designant:future','designant:beyond','lamentrain:future','lamentrain:beyond','yourbestnightmare:beyond']);
export function anomalyPresentation(chartId,mode='normal',hasPreviews=false){
 const canSwitch=MODE_PREVIEW_IDS.includes(chartId)&&hasPreviews;
 const modeAnomaly=canSwitch&&mode==='anomaly';
 return {canSwitch,modeAnomaly,themeKey:modeAnomaly?'insight':SONG_THEMES[String(chartId).split(':')[0]]||null,officialComparable:!modeAnomaly};
}
const rgb=hex=>hex.match(/[a-f\d]{2}/gi).map(x=>parseInt(x,16)/255);
// One bounded renderer per page. Unskinned charts never own a canvas or RAF.
const fragment=`
precision mediump float;
uniform vec2 resolution;
uniform float time;
uniform vec3 baseColor,primaryColor,secondaryColor,highlightColor;
uniform float variant;
float line(float x,float width){return exp(-abs(x)*width);}
void main(){
 vec2 uv=gl_FragCoord.xy/resolution;
 vec2 p=(uv-vec2(.69,.90))*vec2(resolution.x/resolution.y,1.);
 float r=length(p),a=atan(p.y,p.x);
 float twist=a+3.7*exp(-r*1.8)-time*.12;
 float flow=sin(twist*3.+r*13.-time*.19);
 flow+=.48*sin(twist*5.-r*19.+time*.11);
 flow+=.24*sin(p.x*19.+sin(p.y*12.+time*.13)*2.);
 float lava=smoothstep(.05,1.45,flow)*exp(-r*.95);
 float t=time,ink=lava*.5,accent=0.,light=0.;
 if(variant<.5){
  accent=pow(abs(sin((p.x+p.y)*58.+sin(p.y*8.+t*.16)*.6)),60.)*.34;
  accent+=pow(abs(sin((p.x-p.y)*53.-t*.13)),65.)*.25;
  light=line(abs(p.x)+abs(p.y)-.085,180.)*(.6+.15*sin(t));
 }else if(variant<1.5){
  ink=.3*pow(abs(sin(r*48.+floor(a*6.)*.7-t*.14)),12.);
  light=pow(max(0.,sin(p.x*186.+floor(p.y*92.)*13.+t*.13)),100.)*.25;
 }else if(variant<2.5){
  ink=pow(max(0.,sin((p.x+p.y*.6)*12.+t*.14)),12.)*.65;
  light=pow(max(0.,sin(p.x*143.+floor(p.y*77.)*17.+t*.3)),95.)*.4;
  accent=line(p.x+p.y*.6-.18*sin(t*.1),60.)*.5;
 }else if(variant<3.5){
  ink=pow(max(0.,sin(p.x*130.+p.y*80.+t*3.)),45.)*.65;
  accent=pow(max(0.,sin(t*.7)),32.)*exp(-r*2.)*.3;
 }else if(variant<4.5){
  ink=.15+.12*sin(p.x*7.+sin(p.y*9.)+t*.12);
  accent=line(p.x+.08*sin(p.y*43.),80.)*(.3+.1*sin(t*1.3));
 }else if(variant<6.5||abs(variant-10.)<.1){
  ink=(1.-smoothstep(-.4,.15,p.x))*(.2+.15*sin(p.x*17.-t*.3));
  accent=smoothstep(-.15,.4,p.x)*(.3+.2*sin(p.x*19.+t*.3));
  light=line(p.x+.02*sin(p.y*32.),95.)*.5+line(r-mod(t*.035,.5),160.)*.18;
  if(variant>5.5&&variant<6.5)light+=line(p.y+.04*sin(p.x*64.),120.)*.16;
 }else if(variant<7.5){
  ink=line(r-mod(t*.025,.5),90.)*.45+line(r-.24,60.)*.24;
  light=pow(max(0.,sin(p.x*171.+floor((p.y-t*.008)*107.)*19.)),110.)*.4;
 }else if(variant<8.5){
  ink=.3*exp(-abs(p.x+p.y)*4.);
  accent=line(abs(p.x)-abs(p.y)-.1*sin(t*.1),90.)*.6;
 }else if(variant<9.5){
  float disk=length(p*vec2(1.,3.));
  ink=line(disk-.17,65.)*(.4+.2*sin(a*5.-t*.2));
  accent=line(disk-.2,55.)*.4;
  light=(line(p.x+p.y-.22,180.)+line(p.x-p.y+.15,180.))*.38;
  ink*=smoothstep(.07,.11,disk);
 }else if(variant<11.5){
  ink=smoothstep(-.3,1.4,flow)*.65;
  accent=line(sin(p.y*20.+sin(p.x*12.+t*.16)*2.)*.1,120.)*.3;
 }else if(variant<12.5){
  ink=pow(max(0.,cos(a*12.+t*.04)),12.)*exp(-r*2.)*.6;
  light=exp(-r*8.)*.5;accent=line(p.x+p.y*.4-.1*sin(t*.1),50.)*.4;
 }else{
  ink=line(sin((p.x+p.y*.8)*28.+t*.13)*.1,90.)*.4;
  accent=line(sin((p.x-p.y*.5)*20.-t*.12)*.1,90.)*.4;
 }
 vec3 col=baseColor+primaryColor*ink+secondaryColor*accent;
 col+=highlightColor*light;
 if(variant<.5)col=baseColor+primaryColor*ink*.65+highlightColor*(accent*.8+light);
 col=mix(baseColor,col,exp(-r*.7));
 gl_FragColor=vec4(col,1.);
}`;

function webglRenderer(canvas,theme){
 const gl=canvas.getContext('webgl',{alpha:false,antialias:false,depth:false,stencil:false,powerPreference:'low-power'});
 if(!gl)return null;
 const shaders=[];let program,buffer;
 function dispose(){
  if(buffer)gl.deleteBuffer(buffer);
  if(program)gl.deleteProgram(program);
  for(const shader of shaders)gl.deleteShader(shader);
  gl.getExtension('WEBGL_lose_context')?.loseContext();
 }
 try{
  function compile(type,source){
   const shader=gl.createShader(type);shaders.push(shader);gl.shaderSource(shader,source);gl.compileShader(shader);
   if(!gl.getShaderParameter(shader,gl.COMPILE_STATUS))throw Error('Shader unavailable');
   return shader;
  }
  program=gl.createProgram();
  gl.attachShader(program,compile(gl.VERTEX_SHADER,'attribute vec2 position;void main(){gl_Position=vec4(position,0.,1.);}'));
  gl.attachShader(program,compile(gl.FRAGMENT_SHADER,fragment));gl.linkProgram(program);
  if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error('Program unavailable');
  gl.useProgram(program);buffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buffer);
  gl.bufferData(gl.ARRAY_BUFFER,new Float32Array([-1,-1,1,-1,-1,1,1,1]),gl.STATIC_DRAW);
  const position=gl.getAttribLocation(program,'position');gl.enableVertexAttribArray(position);gl.vertexAttribPointer(position,2,gl.FLOAT,false,0,0);
  const size=gl.getUniformLocation(program,'resolution'),time=gl.getUniformLocation(program,'time');
  for(const [name,color] of [['baseColor',theme.base],['primaryColor',theme.primary],['secondaryColor',theme.secondary],['highlightColor',theme.highlight]])gl.uniform3fv(gl.getUniformLocation(program,name),rgb(color));
  gl.uniform1f(gl.getUniformLocation(program,'variant'),theme.variant);
  return {kind:'webgl',draw(t){gl.viewport(0,0,canvas.width,canvas.height);gl.uniform2f(size,canvas.width,canvas.height);gl.uniform1f(time,t);gl.drawArrays(gl.TRIANGLE_STRIP,0,4);},dispose};
 }catch{dispose();return null;}
}

function canvasRenderer(canvas,theme){
 const ctx=canvas.getContext('2d',{alpha:false});if(!ctx)return null;
 return {kind:'canvas',dispose(){},draw(t){
  const w=canvas.width,h=canvas.height;ctx.fillStyle=theme.base;ctx.fillRect(0,0,w,h);
  ctx.save();ctx.translate(w*.72,h*.07);
  for(let i=0;i<7;i++){
   ctx.save();ctx.rotate(t*.025+i*.9);
   const glow=ctx.createRadialGradient(w*.12,0,0,w*.12,0,w*.46);
   glow.addColorStop(0,(i%2?theme.primary:theme.secondary)+'77');glow.addColorStop(1,theme.base+'00');
   ctx.scale(1,.36);ctx.fillStyle=glow;ctx.fillRect(-w,-w,w*2,w*2);ctx.restore();
  }
  ctx.strokeStyle=theme.highlight+'88';ctx.lineWidth=.7;
  for(let i=0;i<9;i++){
   ctx.beginPath();
   if([7,9].includes(theme.variant))ctx.ellipse(0,0,w*(.07+i*.014),w*(theme.variant===9?.025:.07+i*.014),t*.04,0,Math.PI*2);
   else{ctx.moveTo(-w*.8+i*w*.15,-h*.2);ctx.lineTo(-w*.4+i*w*.15+Math.sin(t*.1)*8,h*.4);}
   ctx.stroke();
  }
  const wick=ctx.createRadialGradient(0,0,0,0,0,w*.08);wick.addColorStop(0,theme.highlight+'bb');wick.addColorStop(.12,theme.primary+'66');wick.addColorStop(1,theme.primary+'00');
  ctx.fillStyle=wick;ctx.fillRect(-w*.1,-w*.1,w*.2,w*.2);ctx.restore();
 }};
}

export function createAnomalyEffects(panel){
 const reduced=matchMedia('(prefers-reduced-motion: reduce)'),fine=matchMedia('(hover: hover) and (pointer: fine)');
 const card=panel.querySelector('.result-heading');
 let active=false,currentTheme=null,disposed=false,canvas=null,renderer=null,raf=0,last=0,elapsed=0,previous=0,observer=null,fallback=false;
 let x=0,y=0,targetX=0,targetY=0;
 const running=()=>active&&!panel.hidden&&!document.hidden&&!reduced.matches&&!disposed;
 function resize(){
  if(!canvas)return;
  // Fixed pixel budget, independent of DPR and the length of the data panel.
  canvas.width=Math.max(1,Math.min(800,Math.round(panel.clientWidth*.75)));
  canvas.height=Math.max(1,Math.min(640,Math.round(Math.min(panel.clientHeight,1000)*.65)));
 }
 function move(event){
  if(!fine.matches||event.pointerType==='touch')return;
  const box=card.getBoundingClientRect();
  targetX=Math.max(-1,Math.min(1,(event.clientX-box.left)/box.width*2-1));
  targetY=Math.max(-1,Math.min(1,(event.clientY-box.top)/box.height*2-1));
 }
 function leave(){targetX=0;targetY=0;}
 function frame(now){
  raf=0;if(!running()){stop();return;}
  if(!last||now-last>=1000/30-.5){
   const delta=previous?Math.min(70,now-previous):33;previous=now;elapsed+=delta/1000;last=now;
   x+=(targetX-x)*.15;y+=(targetY-y)*.15;
   card.style.setProperty('--tilt-x',`${(-y*1.2).toFixed(3)}deg`);card.style.setProperty('--tilt-y',`${(x*1.6).toFixed(3)}deg`);
   card.style.setProperty('--foil-x',`${50+x*35}%`);
   renderer?.draw(elapsed);
  }
  raf=requestAnimationFrame(frame);
 }
 function stop(){
  cancelAnimationFrame(raf);raf=0;last=0;previous=0;
  observer?.disconnect();observer=null;
  card.removeEventListener('pointermove',move);card.removeEventListener('pointerleave',leave);
  canvas?.removeEventListener('webglcontextlost',lost);
  renderer?.dispose();renderer=null;canvas?.remove();canvas=null;
  x=y=targetX=targetY=0;
  for(const key of ['--tilt-x','--tilt-y','--foil-x'])card.style.removeProperty(key);
  panel.dataset.anomalyMotion='stopped';
 }
 function sync(){
  if(!running()){stop();return;}
  if(raf)return;
  canvas=document.createElement('canvas');canvas.className='anomaly-backdrop';canvas.setAttribute('aria-hidden','true');
  // Context creation failure uses a fresh canvas: a WebGL canvas cannot become 2D.
  try{renderer=fallback?null:webglRenderer(canvas,ANOMALY_THEMES[currentTheme]);}catch{renderer=null;}
  if(!renderer){canvas=document.createElement('canvas');canvas.className='anomaly-backdrop';canvas.setAttribute('aria-hidden','true');try{renderer=canvasRenderer(canvas,ANOMALY_THEMES[currentTheme]);}catch{renderer=null;}}
  if(renderer){panel.prepend(canvas);resize();observer=new ResizeObserver(resize);observer.observe(panel);canvas.addEventListener('webglcontextlost',lost);}
  else{canvas=null;}
  panel.dataset.anomalyRenderer=renderer?.kind||'css';panel.dataset.anomalyMotion='running';
  card.addEventListener('pointermove',move,{passive:true});card.addEventListener('pointerleave',leave);
  raf=requestAnimationFrame(frame);
 }
 function lost(event){event.preventDefault();if(!active)return;fallback=true;stop();sync();}
 function suspend(){stop();}
 function enterEnd(event){if(event.target===panel)panel.classList.remove('anomaly-enter','anomaly-exit');}
 document.addEventListener('visibilitychange',sync);reduced.addEventListener('change',sync);
 window.addEventListener('pagehide',suspend);window.addEventListener('pageshow',sync);panel.addEventListener('animationend',enterEnd);
 return {
  setTheme(key){
   const value=Boolean(ANOMALY_THEMES[key]),changed=key!==currentTheme;
   if(changed)stop();
   const entering=value&&(!active||changed),leaving=!value&&active;active=value;currentTheme=value?key:null;
   panel.classList.toggle('anomaly-skin',value);
   const theme=ANOMALY_THEMES[key];
   if(theme){
    panel.dataset.anomalyTheme=key;
    for(const name of ['base','primary','secondary','highlight','surface'])panel.style.setProperty('--anomaly-'+name,theme[name]);
    panel.querySelector('#anomaly-title').textContent=theme.title;
    panel.querySelector('#anomaly-subtitle').textContent=theme.subtitle;
    panel.querySelector('#anomaly-subtitle').hidden=!theme.subtitle;
   }else{
    delete panel.dataset.anomalyTheme;
    for(const name of ['base','primary','secondary','highlight','surface'])panel.style.removeProperty('--anomaly-'+name);
   }
   panel.classList.toggle('anomaly-enter',entering&&!reduced.matches&&!document.hidden);
   panel.classList.toggle('anomaly-exit',leaving&&!reduced.matches&&!document.hidden);
   sync();
  },
  dispose(){this.setTheme(null);disposed=true;stop();panel.classList.remove('anomaly-enter','anomaly-exit');document.removeEventListener('visibilitychange',sync);reduced.removeEventListener('change',sync);window.removeEventListener('pagehide',suspend);window.removeEventListener('pageshow',sync);panel.removeEventListener('animationend',enterEnd);}
 };
}
