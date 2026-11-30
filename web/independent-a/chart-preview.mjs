const COLUMN_MS = 10000;
const COLORS = {
  track: '#171b2c', lane: '#211f36', grid: '#666b86', time: '#b3bbd6',
  tap: '#f0dcff', sky: '#abcbfa', trace: '#858da770', unknown: '#c1c6d2',
  L: '#ffbf77', R: '#82e7dc', arcs: ['#58a9fc', '#ed7bac', '#a6dc99'],
};
const FINGERS = {index:'食指', thumb:'拇指', middle:'中指', ring:'无名指'};
const SHORT_FINGERS = {thumb:'拇', middle:'中', ring:'无名'};
const KINDS = {tap:'Tap', hold:'Hold', sky:'ArcTap', arc:'Arc', trace:'Trace'};
const clamp = (n, min, max) => Math.max(min, Math.min(max, n));

function clock(time, precision=0) {
  const seconds = Math.round(Math.abs(time) / 1000 * 10 ** precision) / 10 ** precision;
  const minutes = Math.floor(seconds / 60);
  return (time < 0 ? '−' : '') + minutes + ':' +
    (seconds % 60).toFixed(precision).padStart(precision ? precision + 3 : 2, '0');
}

function element(tag, label, className) {
  const node = document.createElement(tag);
  if (label !== undefined) node.textContent = label;
  if (className) node.className = className;
  return node;
}

function button(label, action, className) {
  const node = element('button', label, className);
  node.type = 'button';
  node.addEventListener('click', action);
  return node;
}

function easing(style, t) {
  if (style === 'i') return Math.sin(Math.PI * t / 2);
  if (style === 'o') return 1 - Math.cos(Math.PI * t / 2);
  if (style === 'b') return t * t * (3 - 2 * t);
  return t;
}

// Horizontal geometry follows judgment/geometry.cpp. Height is available in
// the detail view since the vertical axis of the drawing represents time.
function pointAt(note, time) {
  if (!note.arc) return [note.x, note.h];
  const {x0,x1,y0,y1,curve} = note.arc;
  const [start,end] = note.carrier || (note.reverse ? [note.t1,note.t0] : [note.t0,note.t1]);
  const t = start === end ? 0 : clamp((time - start) / (end - start), 0, 1);
  const horizontal = easing(curve === 'b' ? 'b' : curve[1], t);
  const vertical = easing(curve === 'b' ? 'b' : curve[3], t);
  return [x0 + (x1 - x0) * horizontal, (1 + 4.5 * (y0 + (y1 - y0) * vertical)) / 8.5];
}

function belongs(note, start, end, last=false) {
  return note.t0 === note.t1
    ? note.t0 >= start && (note.t0 < end || (last && note.t0 === end))
    : note.t0 < end && note.t1 > start;
}

function trackBounds(notes) {
  let low = -.5, high = 1.5;
  for (const note of notes) {
    // Long decorative traces can start far outside the playable track.
    if (note.displayOnly) continue;
    const [x] = pointAt(note, note.t0);
    const margin = note.kind === 'sky' ? .22 * (note.width || 1) : .25;
    low = Math.min(low, x - margin, pointAt(note, note.t1)[0] - margin);
    high = Math.max(high, x + margin, pointAt(note, note.t1)[0] + margin);
  }
  return [low, high];
}

function colorFor(note) {
  if (note.displayOnly) return COLORS.trace;
  if (note.kind === 'arc') return COLORS.arcs[note.arc.color] || '#d8b4fe';
  return note.kind === 'sky' ? COLORS.sky : COLORS.tap;
}

function evidence(note, contacts) {
  const rows = note.presses || note.runs || [];
  return rows.map(row => ({...row, ...contacts[row.contact]}));
}

function handColor(finger) {
  return COLORS[finger?.[0]] || COLORS.unknown;
}

function fingerName(finger) {
  if (!finger) return '未确认用指';
  const [hand, type] = finger.split('.');
  return (hand === 'L' ? '左' : '右') + FINGERS[type];
}

function fingerTag(finger) {
  if (!finger || finger.endsWith('.index')) return finger?.[0] || '?';
  const [hand,type] = finger.split('.');
  return (hand === 'L' ? '左' : '右') + SHORT_FINGERS[type];
}

function transition(before, after) {
  if (!before.finger || !after.finger) return '接触变化';
  if (before.finger===after.finger) return '同指重新接触';
  return before.finger[0]===after.finger[0] ? '同手换指' : '换手';
}

function draw(canvas, {data, notes, bounds, mainTiming, start, end, detail, selected}) {
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (!width || !height) return null;
  const density = Math.min(2, window.devicePixelRatio || 1);
  canvas.width = Math.round(width * density);
  canvas.height = Math.round(height * density);
  const ctx = canvas.getContext('2d');
  ctx.scale(density, density);
  const left = detail ? 49 : 7, right = width - (detail ? 13 : 7);
  const top = 9, bottom = height - 9;
  const [low, high] = bounds;
  const x = position => left + (right - left) * (position - low) / (high - low);
  const y = time => bottom - (bottom - top) * (time - start) / (end - start);
  const timeAt = pixel => start + (end - start) * (bottom - pixel) / (bottom - top);
  const laneWidth = x(.5) - x(0);
  const line = (x0,y0,x1,y1,color,weight=1) => {
    ctx.strokeStyle=color; ctx.lineWidth=weight;
    ctx.beginPath(); ctx.moveTo(x0,y0); ctx.lineTo(x1,y1); ctx.stroke();
  };
  ctx.fillStyle = COLORS.track;
  ctx.fillRect(0, 0, width, height);
  for (let lane=-.5; lane < 1.5; lane+=.5) {
    ctx.fillStyle = COLORS.lane;
    ctx.fillRect(x(lane), top, laneWidth, bottom-top);
    line(x(lane),top,x(lane),bottom, lane===.5 ? '#8389a484' : '#666b8640');
  }
  line(x(1.5),top,x(1.5),bottom,'#666b8640');
  for (const lateral of [-1, 2]) {
    if (lateral >= low && lateral <= high) line(x(lateral),top,x(lateral),bottom,'#666b8640');
  }
  ctx.font = '10px system-ui';
  for (let i=0; i<mainTiming.length; i++) {
    const {timeMs, bpm, beats} = mainTiming[i];
    const limit = Math.min(end,mainTiming[i+1]?.timeMs ?? end);
    if (limit < start || limit < timeMs || bpm === 0 || beats <= 0) continue;
    const barMs = 60000 * beats / Math.abs(bpm);
    if (!Number.isFinite(barMs) || barMs <= 0) continue;
    const every = Math.max(1,Math.ceil((detail ? 13 : 9)* (end-start) / (bottom-top) / barMs));
    const interval = barMs * every;
    for (let t=timeMs+Math.max(0,Math.ceil((start-timeMs)/interval))*interval; t<limit; t+=interval)
      line(left,y(t),right,y(t),'#8a93b137');
  }
  if (detail) {
    const step = [125,250,500,1000,2000,5000,10000,20000].find(ms => (end-start)/ms <= 11) || 30000;
    let latestTimingY = Infinity;
    for (let t=Math.ceil(start/step)*step; t<=end; t+=step) {
      ctx.fillStyle=COLORS.time; ctx.fillText(clock(t,step<1000 ? 2 : 0),4,y(t)+3);
      line(left-5,y(t),left,y(t),COLORS.grid);
    }
    for (const t of mainTiming.filter(t => t.timeMs>=start && t.timeMs<end)) {
      if (latestTimingY-y(t.timeMs)<13) continue;
      latestTimingY=y(t.timeMs);
      const label=t.bpm>0 ? `${t.bpm} BPM` : t.bpm===0 ? '停速' : `${t.bpm} BPM · 反向`;
      const labelWidth=ctx.measureText(label).width;
      ctx.fillStyle=COLORS.track;
      ctx.fillRect(right-labelWidth-7, y(t.timeMs)-11, labelWidth+7, 13);
      ctx.fillStyle=COLORS.time; ctx.fillText(label,right-labelWidth-3,y(t.timeMs));
    }
  }

  const stroke = (note, from, to, color, weight, offset=0) => {
    const a = Math.max(start, from), b = Math.min(end, to);
    if (a>b) return;
    const count = note.arc ? clamp(Math.ceil(Math.abs(y(b)-y(a))/4),2,96) : 1;
    ctx.strokeStyle=color; ctx.lineWidth=weight; ctx.lineCap='round';
    ctx.beginPath();
    for (let i=0;i<=count;i++) {
      const t=a+(b-a)*i/count, px=x(pointAt(note,t)[0])+offset;
      if (i===0) ctx.moveTo(px,y(t));
      else ctx.lineTo(px,y(t));
    }
    ctx.stroke();
  };
  const labels=[];
  const layers = {trace:0,hold:1,arc:2,tap:3,sky:4};
  ctx.save();
  ctx.beginPath(); ctx.rect(left,top-2,right-left,bottom-top+4); ctx.clip();
  for (const note of notes.slice().sort((a,b)=>layers[a.kind]-layers[b.kind])) {
    const [position] = pointAt(note,note.t0);
    const at=x(position), py=y(note.t0), color=colorFor(note);
    const options=evidence(note,data.contacts);
    const unresolved=!note.displayOnly && (note.ambiguous || !options.length || options.some(c=>!c.finger) || note.hits<note.expected);
    const glyphWidth=laneWidth*(note.kind==='sky' ? .72*(note.width || 1) : .82);
    const active=note.id===selected;
    if (note.t0===note.t1) {
      const shortHeight=detail ? (note.kind==='sky' ? 7 : 8) : 3;
      ctx.fillStyle=color; ctx.strokeStyle=color; ctx.lineWidth=1;
      if (note.displayOnly) ctx.strokeRect(at-glyphWidth/2,py-shortHeight/2,glyphWidth,shortHeight);
      else ctx.fillRect(at-glyphWidth/2,py-shortHeight/2,glyphWidth,shortHeight);
      if (options.length || unresolved) {
        const finger=options.length===1 && !note.ambiguous ? options[0].finger : null;
        const edge=at+(finger?.[0]==='L' ? -1 : 1)*glyphWidth/2;
        line(edge,py-shortHeight/2-1,edge,py+shortHeight/2+1,handColor(finger),detail?3:2);
        labels.push({x:edge,y:py-4,finger});
      }
      if (active) {
        ctx.strokeStyle='#ffffff';ctx.lineWidth=1;
        ctx.strokeRect(at-glyphWidth/2-3,py-shortHeight/2-3,glyphWidth+6,shortHeight+6);
      }
    } else {
      const weight=note.kind==='hold' ? Math.max(3,laneWidth*.58) : note.kind==='arc' ? (detail?4:2.3) : 1;
      if (active) stroke(note,note.t0,note.t1,'white',weight+4);
      stroke(note,note.t0,note.t1,color,weight);
      for (const run of options) {
        const sign=run.finger?.[0]==='L' ? -1 : 1;
        const from=Math.max(note.t0,run.startMs,options.length>1?run.firstMs:note.t0);
        const to=Math.min(note.t1,run.endMs,options.length>1?run.lastMs:note.t1);
        const marker=clamp((run.firstMs+run.lastMs)/2,note.t0,note.t1);
        const offset=sign*(weight/2+2);
        if (to>from) stroke(note,from,to,handColor(run.finger),detail?2:1.45,offset);
        if (marker>=start && marker<=end) {
          const px=x(pointAt(note,marker)[0])+offset;
          line(px,y(marker)-1,px,y(marker)+1,handColor(run.finger),2);
          labels.push({x:px,y:y(marker),finger:run.finger});
        }
      }
      if (unresolved) {
        ctx.setLineDash([2,3]);
        stroke(note,note.t0,note.t1,COLORS.unknown,1.1,weight/2+2);
        ctx.setLineDash([]);
        const t=Math.max(start,note.t0);
        labels.push({x:x(pointAt(note,t)[0])+weight/2+3,y:y(t)-3,finger:null});
      }
    }
  }
  ctx.restore();
  ctx.font=`bold ${detail ? 11 : 9}px system-ui`;
  const occupied=[];
  const labelPriority = label => label.finger && !label.finger.endsWith('.index') ? 2 : label.finger ? 0 : 1;
  for (const mark of labels.sort((a,b)=>labelPriority(b)-labelPriority(a))) {
    const text=fingerTag(mark.finger), w=ctx.measureText(text).width+5;
    const px=clamp(mark.x+(mark.finger?.[0]==='L' ? -w-2 : 2),1,width-w-1);
    let py=clamp(mark.y,top+1,bottom-11);
    const conflicts = y => occupied.some(b=>px<b.x+b.w && px+w>b.x && Math.abs(y-b.y)<12);
    if (conflicts(py)) {
      if (labelPriority(mark)<2) continue;
      py=[py-12,py+12,py-24,py+24].find(y=>y>=top && y<=bottom-11 && !conflicts(y)) ?? py;
    }
    occupied.push({x:px,y:py,w});
    ctx.fillStyle='#111424ed';ctx.fillRect(px,py,w,11);
    ctx.fillStyle=handColor(mark.finger);ctx.fillText(text,px+2,py+9);
  }
  return {x,y,timeAt,laneWidth};
}

function nearestNote(notes, layout, px, py) {
  if (!layout) return null;
  const time=layout.timeAt(py);
  let best=null, distance=17;
  for (const note of notes) {
    const t=clamp(time,note.t0,note.t1);
    const dx=Math.abs(px-layout.x(pointAt(note,t)[0]));
    const halfWidth=['tap','hold','sky'].includes(note.kind) ? layout.laneWidth*.35*(note.width||1) : 0;
    const score=Math.hypot(Math.max(0,dx-halfWidth),py-layout.y(t))+(note.displayOnly ? 5 : 0);
    if (score<distance) {best=note;distance=score;}
  }
  return best;
}

function describe(note, data) {
  const fragment=document.createDocumentFragment();
  const rows=evidence(note,data.contacts);
  const time=note.t0===note.t1 ? clock(note.t0,3) : `${clock(note.t0,3)} – ${clock(note.t1,3)}`;
  fragment.append(element('h4',`${KINDS[note.kind]} · ${time}`));
  const [x,h]=pointAt(note,note.t0);
  fragment.append(element('p',`时间组 ${note.group} · 横向 ${x.toFixed(2)} · 高度 ${h.toFixed(2)}`,'muted'));
  if (note.displayOnly) {
    fragment.append(element('p','装饰或无输入对象。'));
    return fragment;
  }
  fragment.append(element('p',note.expected ? `判定覆盖 ${note.hits} / ${note.expected}` : '此对象没有计分判定。'));
  if (note.rules?.length) fragment.append(element('p',`回放提示 ${note.rules.join('、')}`,'preview-warning'));
  if (note.ambiguous) fragment.append(element('p','回放记录了归属歧义，以下为当前方案中的用指。','preview-warning'));
  if (!rows.length) {
    fragment.append(element('p','此对象暂无可确认的手序。','preview-warning'));
    return fragment;
  }
  const list=element('ul');
  if (note.incomingControl) {
    const before={...note.incomingControl,...data.contacts[note.incomingControl.contact]};
    const after=rows[0];
    list.append(element('li',`接前一 Arc · ${transition(before,after)} · ${fingerName(before.finger)} → ${fingerName(after.finger)} · ${clock(before.lastMs,3)} – ${clock(after.firstMs,3)}（前后命中）`,'preview-transition'));
  }
  for (const [i,row] of rows.entries()) {
    if (note.presses) {
      list.append(element('li',`${fingerName(row.finger)} · 按下 ${clock(row.timeMs,3)}${row.scored===false?' · 无计分命中':''}`));
      continue;
    }
    const previous=rows[i-1];
    if (previous) {
      list.append(element('li',`${transition(previous,row)} · ${clock(previous.lastMs,3)} – ${clock(row.firstMs,3)}（前后命中）`,'preview-transition'));
    }
    list.append(element('li',`${fingerName(row.finger)} · 接触 ${clock(row.startMs,3)} – ${clock(row.endMs,3)} · ${row.count} 条命中`));
  }
  fragment.append(list);
  return fragment;
}

export function createChartPreview(panel, request) {
  const status=panel.querySelector('.preview-status');
  const overview=panel.querySelector('.preview-overview');
  const zoom=panel.querySelector('.preview-zoom');
  const canvas=zoom.querySelector('canvas');
  const notePicker=zoom.querySelector('select');
  const detail=zoom.querySelector('.preview-note');
  const interval=zoom.querySelector('.preview-interval');
  const seek=zoom.querySelector('input');
  const controls=zoom.querySelector('.preview-controls');
  let selection=null, controller=null, pending=null, data=null, geometry=null, repaintQueued=false;
  let view=null, current=null, lastColumn=null, onScreen=false;
  const overviewColumns=[];

  const close=button('返回全谱',()=>{
    view=current=null;
    zoom.hidden=true;
    overview.hidden=false;
    lastColumn?.focus();
    schedule();
  });
  const previous=button('上一段',()=>pan(-1));
  const next=button('下一段',()=>pan(1));
  const zoomIn=button('放大',()=>scale(.6));
  const zoomOut=button('缩小',()=>scale(1.65));
  controls.prepend(close,previous,next,zoomIn,zoomOut);

  const lazy=new IntersectionObserver(entries=>{
    onScreen=entries.at(-1).isIntersecting;
    if (onScreen) load();
  },{rootMargin:'180px 0px'});
  lazy.observe(panel);
  const resize=new ResizeObserver(schedule);
  resize.observe(overview); resize.observe(canvas);

  function schedule() {
    if (!data || repaintQueued) return;
    repaintQueued=true;
    queueMicrotask(()=>{
      repaintQueued=false;
      if (!data) return;
      if (view) view.layout=draw(canvas,{data,...geometry,...view,detail:true,selected:current?.id});
      else for (const col of overviewColumns) draw(col.canvas,{data,...geometry,...col});
    });
  }

  function reset(chartId, mode='normal') {
    controller?.abort();
    controller=pending=data=geometry=view=current=lastColumn=null;
    selection=chartId ? {chartId,mode} : null;
    panel.hidden=!selection;
    delete panel.dataset.ready;
    overview.hidden=zoom.hidden=true;
    overview.replaceChildren();
    overviewColumns.length=0;
    status.replaceChildren(element('p','正在读取谱面预览…'));
    status.hidden=false;
    if (selection && onScreen) load();
  }

  async function load() {
    if (!selection || data) return data;
    if (pending) return pending;
    const target=selection, abort=new AbortController();
    controller=abort;
    pending=(async()=>{
      try {
        const payload=await request('/api/a/chart-preview?id='+encodeURIComponent(target.chartId)+'&mode='+target.mode,
          {signal:abort.signal});
        if (selection!==target || abort.signal.aborted) return null;
        if (payload.format!=='arcaea-chart-preview/1'||payload.chartId!==target.chartId||payload.mode!==target.mode)
          throw Error('谱面预览数据与当前选择不一致');
        data=payload;
        const group=data.timing.some(t=>t.group===0) ? 0 : data.timing[0]?.group;
        geometry={bounds:trackBounds(data.notes),mainTiming:data.timing.filter(t=>t.group===group)};
        renderOverview();
        panel.dataset.ready=target.mode;
        const notice=!data.replayAvailable ? '已加载谱面，暂时没有冻结手序。' :
          data.qualityTier==='unreliable' ? '此谱有待确认的手序。' : '';
        status.hidden=!notice;
        status.replaceChildren(element('p',notice));
        return data;
      } catch (error) {
        if (selection!==target || abort.signal.aborted) return null;
        data=null;
        status.replaceChildren(element('p',error.message||'暂时无法读取谱面预览'),button('重试',load));
        return null;
      } finally {
        if (controller===abort) pending=null;
      }
    })();
    return pending;
  }

  function renderOverview() {
    overview.hidden=false;
    for (let start=data.startMs;start<data.endMs;start+=COLUMN_MS) {
      const end=start+COLUMN_MS, last=end>=data.endMs;
      const column=button(undefined,()=>{lastColumn=column;open(start,Math.min(end,data.endMs),true);},'preview-column');
      column.setAttribute('aria-label',`放大 ${clock(start)} 至 ${clock(Math.min(end,data.endMs))}`);
      const plot=element('canvas');
      plot.setAttribute('aria-hidden','true');
      column.append(plot,element('span',clock(start),'preview-column-time'));
      overview.append(column);
      overviewColumns.push({start,end,canvas:plot,notes:data.notes.filter(n=>belongs(n,start,end,last))});
    }
    schedule();
  }

  function open(from, to, focus=false) {
    const length=data.endMs-data.startMs;
    const span=clamp(to-from,Math.min(600,length),Math.min(30000,length));
    const start=clamp(from,data.startMs,data.endMs-span), end=start+span;
    view={start,end,notes:data.notes.filter(n=>belongs(n,start,end,end===data.endMs)),layout:null};
    overview.hidden=true; zoom.hidden=false;
    interval.textContent=`${clock(start,2)} – ${clock(end,2)}`;
    seek.min=data.startMs / 1000; seek.max=data.endMs / 1000;
    seek.value=Number((start/1000).toFixed(3));
    previous.disabled=start<=data.startMs; next.disabled=end>=data.endMs;
    zoomIn.disabled=span<=Math.min(600,length);
    zoomOut.disabled=span>=Math.min(30000,length);
    notePicker.replaceChildren(new Option('选择此段的音符',''));
    for (const note of view.notes) {
      if (!note.displayOnly) {
        const hands=[...new Set(evidence(note,data.contacts).map(c=>fingerTag(c.finger)))].join('/');
        notePicker.add(new Option(`${clock(note.t0,3)} · ${KINDS[note.kind]} · ${hands||'?'}`,note.id));
      }
    }
    selectNote(view.notes.find(note=>note.id===current?.id));
    if (focus) {
      panel.scrollIntoView({block:'start'});
      close.focus({preventScroll:true});
    }
  }

  function pan(direction) {
    const span=view.end-view.start, start=view.start+direction*span;
    open(start,start+span);
  }

  function scale(factor) {
    const midpoint=(view.start+view.end)/2, half=(view.end-view.start)*factor/2;
    open(midpoint-half,midpoint+half);
  }

  function selectNote(note) {
    current=note;
    notePicker.value=note?.id||'';
    detail.replaceChildren(note ? describe(note,data) : element('p','点谱上的音符，或从列表选择。','muted'));
    schedule();
  }

  zoom.querySelector('form').addEventListener('submit',event=>{
    event.preventDefault();
    if (!view || !Number.isFinite(seek.valueAsNumber)) return;
    const from=seek.valueAsNumber*1000;
    open(from,from+view.end-view.start);
  });
  notePicker.addEventListener('change',()=>selectNote(view.notes.find(n=>n.id===notePicker.value)));
  canvas.addEventListener('click',event=>{
    if (!view) return;
    const box=canvas.getBoundingClientRect();
    const note=nearestNote(view.notes,view.layout,event.clientX-box.left,event.clientY-box.top);
    if (note) selectNote(note);
  });
  return {
    reset,
    async openWindow(from,to) {
      const target=selection;
      panel.scrollIntoView({block:'start'});
      if (await load() && selection===target) {
        const column=clamp(Math.floor((from-data.startMs)/COLUMN_MS),0,overviewColumns.length-1);
        lastColumn=overview.children[column];
        open(from,to,true);
      }
    },
  };
}
