// One bounded renderer per page. Normal mode never owns a canvas or an RAF.
const fragment=`
precision mediump float;
uniform vec2 resolution;
uniform float time;
void main(){
 vec2 uv=gl_FragCoord.xy/resolution;
 vec2 p=(uv-vec2(.72,.93))*vec2(resolution.x/resolution.y,1.);
 float r=length(p),a=atan(p.y,p.x);
 float twist=a+3.7*exp(-r*1.8)-time*.12;
 float flow=sin(twist*3.+r*13.-time*.19);
 flow+=.48*sin(twist*5.-r*19.+time*.11);
 flow+=.24*sin(p.x*19.+sin(p.y*12.+time*.13)*2.);
 float lava=smoothstep(.05,1.45,flow)*exp(-r*.95);
 vec3 col=mix(vec3(.027,.012,.031),vec3(.72,.059,.18),lava*.72);
 col+=vec3(1.,.118,.259)*pow(lava,5.)*.38;
 float wick=exp(-length(p*vec2(15.,4.))*3.);
 float halo=exp(-r*12.);
 col+=vec3(1.,.839,.647)*(wick*.78+halo*.15);
 col=mix(vec3(.027,.012,.031),col,1.-smoothstep(.18,1.05,length(uv-.5)));
 gl_FragColor=vec4(col,1.);
}`;

function webglRenderer(canvas){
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
  return {kind:'webgl',draw(t){gl.viewport(0,0,canvas.width,canvas.height);gl.uniform2f(size,canvas.width,canvas.height);gl.uniform1f(time,t);gl.drawArrays(gl.TRIANGLE_STRIP,0,4);},dispose};
 }catch{dispose();return null;}
}

function canvasRenderer(canvas){
 const ctx=canvas.getContext('2d',{alpha:false});if(!ctx)return null;
 return {kind:'canvas',dispose(){},draw(t){
  const w=canvas.width,h=canvas.height;ctx.fillStyle='#070308';ctx.fillRect(0,0,w,h);
  ctx.save();ctx.translate(w*.72,h*.07);
  for(let i=0;i<7;i++){
   ctx.save();ctx.rotate(t*.025+i*.9);
   const glow=ctx.createRadialGradient(w*.12,0,0,w*.12,0,w*.46);
   glow.addColorStop(0,i%2?'#b80f2e77':'#ff1e4233');glow.addColorStop(1,'#07030800');
   ctx.scale(1,.36);ctx.fillStyle=glow;ctx.fillRect(-w,-w,w*2,w*2);ctx.restore();
  }
  const wick=ctx.createRadialGradient(0,0,0,0,0,w*.08);wick.addColorStop(0,'#fff2dcbb');wick.addColorStop(.12,'#ffd6a566');wick.addColorStop(1,'#ff1e4200');
  ctx.fillStyle=wick;ctx.fillRect(-w*.1,-w*.1,w*.2,w*.2);ctx.restore();
 }};
}

export function createAnomalyEffects(panel){
 const reduced=matchMedia('(prefers-reduced-motion: reduce)'),fine=matchMedia('(hover: hover) and (pointer: fine)');
 const card=panel.querySelector('.result-heading');
 let active=false,disposed=false,canvas=null,renderer=null,raf=0,last=0,elapsed=0,previous=0,observer=null,fallback=false;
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
  raf=0;if(!running())return;
  if(!last||now-last>=1000/30){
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
  try{renderer=fallback?null:webglRenderer(canvas);}catch{renderer=null;}
  if(!renderer){canvas=document.createElement('canvas');canvas.className='anomaly-backdrop';canvas.setAttribute('aria-hidden','true');try{renderer=canvasRenderer(canvas);}catch{renderer=null;}}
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
  setActive(value){
   const entering=value&&!active,leaving=!value&&active;active=value;
   panel.classList.toggle('designant-anomaly',value);
   panel.classList.toggle('anomaly-enter',entering&&!reduced.matches&&!document.hidden);
   panel.classList.toggle('anomaly-exit',leaving&&!reduced.matches&&!document.hidden);
   sync();
  },
  dispose(){active=false;disposed=true;stop();panel.classList.remove('designant-anomaly','anomaly-enter','anomaly-exit');document.removeEventListener('visibilitychange',sync);reduced.removeEventListener('change',sync);window.removeEventListener('pagehide',suspend);window.removeEventListener('pageshow',sync);panel.removeEventListener('animationend',enterEnd);}
 };
}
