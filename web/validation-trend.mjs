const observers=new WeakMap();
const node=(tag,className,text)=>{const e=document.createElement(tag);e.className=className;if(text!==undefined)e.textContent=text;return e;};
const svgNode=(tag,attrs={},text)=>{const e=document.createElementNS('http://www.w3.org/2000/svg',tag);for(const[k,v]of Object.entries(attrs))e.setAttribute(k,v);if(text!==undefined)e.textContent=text;return e;};
const fixed=n=>n.toFixed(3),signed=n=>`${n>=0?'+':''}${fixed(n)}`;

export function renderValidationTrend(host,source){
 observers.get(host)?.disconnect();
 const bands=source.filter(b=>Number.isFinite(b.actual)&&Number.isFinite(b.predicted)&&b.n>0);
 if(!bands.length){host.replaceChildren();return;}
 const chart=node('section','validation-trend');
 const head=node('div','validation-trend-head'),heading=node('div','validation-trend-heading');
 heading.append(node('h3','','分档均值对照'),node('span','validation-trend-caption',`${bands.reduce((n,b)=>n+b.n,0)} 张谱面 · 按歌曲留出`));
 const legend=node('div','validation-trend-legend');
 for(const [name,kind]of [['官方均值','official'],['留出预测','predicted']]){const item=node('span',kind,name);item.prepend(node('i',''));legend.append(item);}
 head.append(heading,legend);
 const plot=node('div','validation-trend-plot'),detail=node('div','validation-trend-detail');detail.setAttribute('aria-live','polite');
 chart.append(head,plot,detail);host.replaceChildren(chart);
 let selected=Math.max(0,bands.findIndex(b=>b.band===8)),targets=[],highlight;
 const show=i=>{
  selected=i;const b=bands[i];
  detail.replaceChildren(node('div','validation-trend-band',`${b.band}.x · ${b.n} 张谱面`));
  for(const [label,value,kind]of [['官方均值',fixed(b.actual),'official'],['留出预测',fixed(b.predicted),'predicted'],['预测 − 官方',signed(b.predicted-b.actual),'difference']]){
   const valueNode=node('div',`validation-trend-value ${kind}`);valueNode.append(node('span','',label),node('strong','',value));detail.append(valueNode);
  }
  targets.forEach((target,j)=>target.setAttribute('aria-pressed',String(j===i)));
  if(highlight)highlight.setAttribute('x',highlight.dataset.positions.split(',')[i]);
 };
 let previousWidth=0;
 const draw=()=>{
  const width=Math.max(260,Math.round(plot.getBoundingClientRect().width));if(width===previousWidth)return;previousWidth=width;
  const height=width<460?220:242,left=38,right=18,top=20,bottom=36,step=(width-left-right)/Math.max(1,bands.length-1);
  const values=bands.flatMap(b=>[b.actual,b.predicted]),lo=Math.floor((Math.min(...values)-.3)*2)/2,hi=Math.ceil((Math.max(...values)+.3)*2)/2;
  const x=i=>left+i*step,y=v=>height-bottom-(v-lo)/(hi-lo)*(height-top-bottom);
  const svg=svgNode('svg',{viewBox:`0 0 ${width} ${height}`,role:'group','aria-roledescription':'交互折线图','aria-label':'按官方定数分档的官方均值与歌曲留出预测均值'});
  svg.append(svgNode('desc',{},'实线圆点为官方均值，虚线空心点为留出预测。点选分档查看样本数、均值和差值；方向键可切换分档。'));
  highlight=svgNode('rect',{x:x(selected)-step*.38,y:top-8,width:step*.76,height:height-top-bottom+14,rx:9,fill:'#ffffff05'});
  highlight.dataset.positions=bands.map((_,i)=>x(i)-step*.38).join(',');svg.append(highlight);
  const tickStep=hi-lo>7?2:1;
  for(let tick=Math.ceil(lo/tickStep)*tickStep;tick<=hi;tick+=tickStep){
   svg.append(svgNode('line',{x1:left,x2:width-right,y1:y(tick),y2:y(tick),stroke:'#ffffff10','stroke-dasharray':'3 5'}));
   svg.append(svgNode('text',{x:left-12,y:y(tick)+4,'text-anchor':'end',class:'trend-axis'},tick));
  }
  const area=[...bands.map((b,i)=>`${i?'L':'M'}${x(i)},${y(b.actual)}`),...bands.map((_,j)=>{const i=bands.length-1-j;return `L${x(i)},${y(bands[i].predicted)}`;}),'Z'].join(' ');
  svg.append(svgNode('path',{d:area,fill:'#c3a6fa0c',stroke:'none'}));
  for(const[field,color,dash]of [['actual','#85cdd0',''],['predicted','#c8acf4','5 5']]){
   svg.append(svgNode('path',{d:bands.map((b,i)=>`${i?'L':'M'}${x(i)},${y(b[field])}`).join(' '),fill:'none',stroke:color,'stroke-width':2.2,'stroke-linecap':'round','stroke-linejoin':'round','stroke-dasharray':dash}));
   bands.forEach((b,i)=>svg.append(svgNode('circle',{cx:x(i),cy:y(b[field]),r:field==='actual'?4:4.5,fill:field==='actual'?color:'#1b1a25',stroke:color,'stroke-width':field==='actual'?0:2})));
  }
  targets=bands.map((b,i)=>{
   svg.append(svgNode('text',{x:x(i),y:height-10,'text-anchor':'middle',class:'trend-axis'},`${b.band}.x`));
   const target=svgNode('rect',{x:Math.max(0,x(i)-step*.5),y:top-10,width:Math.min(step,width),height:height-top+10,fill:'transparent',tabindex:0,role:'button','aria-label':`${b.band}.x，${b.n}张，官方均值${fixed(b.actual)}，留出预测${fixed(b.predicted)}，平均差${signed(b.predicted-b.actual)}`});
   target.append(svgNode('title',{},`${b.band}.x · ${b.n}张\n官方 ${fixed(b.actual)} · 预测 ${fixed(b.predicted)}\n预测 − 官方 ${signed(b.predicted-b.actual)}`));
   for(const event of ['pointerenter','click','focus'])target.addEventListener(event,()=>show(i));
   target.addEventListener('keydown',event=>{if(['ArrowLeft','ArrowRight','Enter',' '].includes(event.key)){event.preventDefault();const next=event.key==='ArrowLeft'?Math.max(0,i-1):event.key==='ArrowRight'?Math.min(bands.length-1,i+1):i;targets[next].focus();show(next);}});
   svg.append(target);return target;
  });
  plot.replaceChildren(svg);show(selected);
 };
 draw();const observer=new ResizeObserver(draw);observer.observe(plot);observers.set(host,observer);
}
