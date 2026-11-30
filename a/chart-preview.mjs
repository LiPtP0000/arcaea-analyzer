export const CHART_PREVIEW_COLUMN_MS = 6000;
const COLORS = {
  field: '#111725', lane: ['#192135', '#1c2539'], grid: '#475472',
  bar: '#6c7e9a70', beat: '#6c7e9a2b', time: '#adbad1',
  outline: '#0d1422', trace: '#9eacc65c', focus: '#fff1c6',
  tap: {edge:'#f4e8ff', face:'#c5a7ed', shade:'#8765b5'},
  sky: {edge:'#d9f8ff', face:'#80d6ef', shade:'#3c819c'},
  arcs: ['#59b1f7', '#f577a0', '#a6dc99'],
};
const HANDS = {
  L: {ink:'#ffe4ba', fill:'#392b23', edge:'#f2b878'},
  R: {ink:'#d2fff7', fill:'#173932', edge:'#6dddc6'},
  '?': {ink:'#f0f3fb', fill:'#303949', edge:'#a9b7ce'},
};
const LAYERS = ['hold', 'tap', 'trace', 'arc', 'sky'];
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

function evidence(note, contacts) {
  const rows = note.presses || note.runs || [];
  return rows.map(row => ({...row, ...contacts[row.contact]}));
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

function chartGeometry(data) {
  const group = data.timing.some(t => t.group === 0) ? 0 : data.timing[0]?.group;
  const timing = [...new Map(data.timing.filter(t => t.group === group).map(t => [t.timeMs,t])).values()];
  const initial = timing.findLast(t => t.timeMs <= data.startMs);
  const changes = timing.filter((t,i) => t.timeMs>data.startMs && (i===0 || timing[i-1].bpm!==t.bpm));
  if (initial) changes.unshift({...initial,timeMs:data.startMs});
  const starts = new Map(), ends = new Map();
  for (const note of data.notes) {
    if (note.kind !== 'arc') continue;
    const key = time => [note.group,note.arc.color,time,...pointAt(note,time).map(v => v.toFixed(4))].join('/');
    const start=key(note.t0), end=key(note.t1);
    if (!starts.has(start)) starts.set(start,[]);
    starts.get(start).push(note);
    ends.set(end,ends.has(end) ? null : note);
  }
  // A continuous, unbranched Arc gets one visible head. A witnessed controller
  // change can still get its own badge at the junction.
  const before = new Map(), after = new Map();
  for (const [key,notes] of starts) {
    const previous=ends.get(key);
    if (previous && notes.length===1 && previous!==notes[0]) {
      before.set(notes[0].id,previous.id);
      after.set(previous.id,notes[0].id);
    }
  }
  return {bounds:trackBounds(data.notes),timing,changes,before,after};
}

function makeLayout(width, height, detail, bounds, start, end) {
  const left = detail ? 39 : 6, right = width - (detail ? 58 : 6);
  const top = detail ? 16 : 11, bottom = height - (detail ? 18 : 13);
  const [low, high] = bounds;
  const x = position => left + (right - left) * (position - low) / (high - low);
  const y = time => bottom - (bottom - top) * (time - start) / (end - start);
  return {width,height,left,right,top,bottom,x,y,start,end,detail,laneWidth:x(.5)-x(0)};
}

function line(ctx, x0, y0, x1, y1, color, weight=1) {
  ctx.beginPath();
  ctx.moveTo(x0,y0); ctx.lineTo(x1,y1);
  ctx.lineWidth=weight; ctx.strokeStyle=color; ctx.stroke();
}

function paintTrack(ctx, layout, geometry) {
  const {width,height,left,right,top,bottom,x,y,start,end,detail,laneWidth}=layout;
  const [low,high]=geometry.bounds;
  ctx.fillStyle=COLORS.field;
  ctx.fillRect(0,0,width,height);
  const firstLane=Math.max(-1, .5*Math.ceil(low/.5));
  for (let lane=firstLane; lane<Math.min(2,high); lane+=.5) {
    ctx.fillStyle=COLORS.lane[Math.round((lane+1)*2)%2];
    ctx.fillRect(x(lane),top,Math.min(laneWidth,right-x(lane)),bottom-top);
    line(ctx,x(lane),top,x(lane),bottom,lane===.5 ? '#63718f' : '#46527490');
  }
  const lastLane=Math.min(2,.5*Math.floor(high/.5));
  line(ctx,x(lastLane),top,x(lastLane),bottom,COLORS.grid);
  for (const [index,{timeMs,bpm,beats}] of geometry.timing.entries()) {
    const limit=Math.min(end,geometry.timing[index+1]?.timeMs ?? end);
    if (limit<=Math.max(start,timeMs) || bpm===0 || beats<=0) continue;
    const beatMs=60000/Math.abs(bpm), pixels=(bottom-top)/(end-start);
    for (const [period,color,spacing] of [[beatMs,COLORS.beat,8],[beatMs*beats,COLORS.bar,10]]) {
      if (!Number.isFinite(period) || period<=0 || (color===COLORS.beat && period*pixels<spacing)) continue;
      const interval=period*Math.max(1,Math.ceil(spacing/(period*pixels)));
      if (!Number.isFinite(interval)) continue;
      const first=timeMs+Math.max(0,Math.ceil((start-timeMs)/interval))*interval;
      for (let t=first;t<limit;t+=interval) line(ctx,left,y(t),right,y(t),color);
    }
  }
  if (!detail) return;
  ctx.font='10px system-ui';
  ctx.textBaseline='middle';
  const step=[125,250,500,1000,2000,5000,10000,20000].find(ms => (end-start)/ms<=11) || 30000;
  for (let t=Math.ceil(start/step)*step;t<=end;t+=step) {
    ctx.fillStyle=COLORS.time;
    ctx.fillText(clock(t,step<1000 ? 2 : 0),4,y(t));
    line(ctx,left-4,y(t),left,y(t),COLORS.grid);
  }
  let lastLabelY=Infinity;
  for (const {timeMs,bpm} of geometry.changes) {
    if (timeMs<start || timeMs>end) continue;
    const py=y(timeMs);
    line(ctx,left,py,right+3,py,COLORS.bar);
    if (lastLabelY-py<13) continue;
    const label=bpm===0 ? '停速' : `${bpm} BPM`;
    ctx.fillStyle=COLORS.time;
    ctx.fillText(label,right+6,py,width-right-8);
    lastLabelY=py;
  }
}

function glyphsFor(notes, layout, geometry) {
  const {x,y,start,end,laneWidth,detail}=layout;
  const glyphs=notes.map(note => {
    const {kind,t0,t1}=note;
    const headVisible=t0>=start && t0<=end;
    const cx=x(pointAt(note,t0)[0]), headY=y(t0);
    if (kind==='tap' || kind==='sky') {
      const w=laneWidth*(kind==='sky' ? .78*(note.width || 1) : .83);
      const h=detail ? (kind==='sky' ? 15 : 14) : (kind==='sky' ? 7 : 6);
      return {note,cx,headY,w,h,headVisible};
    }
    if (kind==='hold') {
      return {note,cx,headY,w:laneWidth*.76,top:y(Math.min(end,t1)),bottom:y(Math.max(start,t0)),headVisible};
    }
    const from=Math.max(start,t0),to=Math.min(end,t1);
    const count=clamp(Math.ceil(Math.abs(y(to)-y(from))/3),3,128);
    const points=Array.from({length:count+1},(_,i)=>{
      const t=from+(to-from)*i/count;
      return [x(pointAt(note,t)[0]),y(t)];
    });
    const path=new Path2D();
    path.moveTo(...points[0]);
    for (const point of points.slice(1)) path.lineTo(...point);
    return {note,cx,headY,headVisible,path,points,head:kind==='arc' && headVisible && !geometry.before.has(note.id)};
  });
  const faces=glyphs.filter(g => g.note.kind==='tap' || g.note.kind==='sky');
  for (const [i,g] of faces.entries()) {
    const maxGap=detail ? 16 : 8;
    let gap=maxGap;
    // Consecutive notes in the same visual column keep an air gap where the
    // time scale permits it. Simultaneous notes preserve their authored time.
    for (const direction of [-1,1]) {
      for (let j=i+direction;j>=0 && j<faces.length;j+=direction) {
        const neighbor=faces[j], dy=Math.abs(g.headY-neighbor.headY);
        if (dy>=gap) break;
        if (dy>0 && Math.abs(g.cx-neighbor.cx)<(g.w+neighbor.w)/2) gap=dy;
      }
    }
    g.h=Math.min(g.h,Math.max(detail ? 5 : 3.5,gap-1.25));
  }
  return LAYERS.flatMap(kind => glyphs.filter(g => g.note.kind===kind));
}

function facePath(ctx,x,y,w,h,bevel=0) {
  ctx.beginPath();
  ctx.moveTo(x+bevel,y); ctx.lineTo(x+w-bevel,y); ctx.lineTo(x+w,y+bevel);
  ctx.lineTo(x+w,y+h-bevel); ctx.lineTo(x+w-bevel,y+h); ctx.lineTo(x+bevel,y+h);
  ctx.lineTo(x,y+h-bevel); ctx.lineTo(x,y+bevel); ctx.closePath();
}

function paintGlyph(ctx, g, layout, active=false) {
  const {note,cx,headY,w,h}=g;
  const {detail,end}=layout;
  const {kind,displayOnly}=note;
  ctx.lineJoin='round';
  if (kind==='trace' || kind==='arc') {
    ctx.lineCap='round';
    const weight=kind==='trace' ? (detail ? 1.35 : 1.05) : (detail ? 5.65 : 3.6);
    const color=kind==='trace' ? COLORS.trace : COLORS.arcs[note.arc.color] || '#d8b4fe';
    if (kind==='arc' || active) {
      ctx.lineWidth=weight+(active ? 4 : 2.5);
      ctx.strokeStyle=active ? COLORS.focus : '#090f1dbe';
      ctx.stroke(g.path);
    }
    ctx.lineWidth=weight;
    ctx.strokeStyle=color;
    ctx.stroke(g.path);
    if (g.head) {
      const r=detail ? 4.8 : 3.5;
      facePath(ctx,cx-r,headY-r,r*2,r*2,r);
      ctx.fillStyle=color; ctx.fill();
      ctx.strokeStyle=active ? COLORS.focus : COLORS.outline;
      ctx.lineWidth=active ? 1.8 : 1.1; ctx.stroke();
    }
    return;
  }
  ctx.save();
  if (displayOnly) ctx.globalAlpha=.42;
  const x=cx-w/2;
  if (kind==='hold') {
    const {top,bottom,headVisible}=g;
    const cap=detail ? 7 : 4.5;
    if (active) {
      ctx.strokeStyle=COLORS.focus; ctx.lineWidth=1.5;
      ctx.strokeRect(x-1,top-1,w+2,bottom-top+2);
    }
    ctx.fillStyle='#a78ad084';
    ctx.fillRect(x,top,w,bottom-top);
    line(ctx,x+.5,top,x+.5,bottom,'#d6b9fcae');
    line(ctx,x+w-.5,top,x+w-.5,bottom,'#6c519ded');
    if (note.t1<=end) line(ctx,x,top+.5,x+w,top+.5,'#d6b9fcac');
    if (headVisible) {
      ctx.fillStyle='#d7baf5'; ctx.fillRect(x,headY-cap/2,w,cap);
      line(ctx,x,headY-cap/2+.5,x+w,headY-cap/2+.5,'#f4e6ff');
    }
  } else {
    const skin=COLORS[kind], y=headY-h/2;
    const bevel=kind==='sky' ? Math.min(3,h*.34,w*.16) : 0;
    facePath(ctx,x,y,w,h,bevel);
    const fill=ctx.createLinearGradient(0,y,0,y+h);
    fill.addColorStop(0,skin.face); fill.addColorStop(1,skin.shade);
    ctx.fillStyle=fill; ctx.fill();
    ctx.lineWidth=active ? 1.8 : 1;
    ctx.strokeStyle=active ? COLORS.focus : COLORS.outline; ctx.stroke();
    line(ctx,x+Math.max(1,bevel),y+1,x+w-Math.max(1,bevel),y+1,skin.edge,.85);
  }
  ctx.restore();
}

function paintArcLayer(ctx, arcs, layout, geometry) {
  const byId=new Map(arcs.map(g=>[g.note.id,g]));
  for (const first of arcs) {
    if (byId.has(geometry.before.get(first.note.id))) continue;
    let next=byId.get(geometry.after.get(first.note.id));
    if (!next) {
      paintGlyph(ctx,first,layout);
      continue;
    }
    // The outline follows the complete visual path. Stroking every AFF
    // segment separately would leave dark caps at otherwise smooth joins.
    const path=new Path2D(first.path);
    while (next) {
      for (const point of next.points.slice(1)) path.lineTo(...point);
      next=byId.get(geometry.after.get(next.note.id));
    }
    paintGlyph(ctx,{...first,path},layout);
  }
}

function badgeMarkers(glyphs, data, layout) {
  const markers=[];
  for (const g of glyphs) {
    const {note,cx,headY}=g;
    const {id,kind,t0,t1}=note;
    if (note.displayOnly) continue;
    const rows=evidence(note,data.contacts);
    const uncertain=note.ambiguous || !rows.length || note.hits<note.expected;
    const finger=uncertain || (note.presses && rows.some(row=>row.finger!==rows[0].finger)) ? null : rows[0].finger;
    const visibleStart=Math.max(t0,layout.start);
    const continuation=g.path && !g.head;
    const marker={id,kind,finger,cx:g.headVisible ? cx : layout.x(pointAt(note,visibleStart)[0]),cy:layout.y(visibleStart),w:g.w||0,h:g.h||0};
    // A continuation is still identifiable on hover, even where no head badge
    // would improve the default rendering.
    if (kind==='arc' && continuation && (note.incomingControl || finger===null))
      markers.push(marker);
    else if (g.headVisible && !continuation) markers.push(marker);
    else markers.push({...marker,focusOnly:true});
    if (kind!=='arc' || note.ambiguous) continue;
    for (let i=1;i<rows.length;i++) {
      if (rows[i].finger===rows[i-1].finger) continue;
      const time=clamp(rows[i].firstMs,t0,t1);
      if (time<layout.start || time>layout.end || time===visibleStart) continue;
      markers.push({id,kind,finger:rows[i].finger,cx:layout.x(pointAt(note,time)[0]),cy:layout.y(time),w:0,h:0,change:true});
    }
  }
  return markers;
}

function overlaps(a,b,padding=0) {
  return a.x<b.x+b.w+padding && a.x+a.w+padding>b.x && a.y<b.y+b.h+padding && a.y+a.h+padding>b.y;
}

function chooseBadge(ctx, marker, layout, protectedFaces, occupied, active) {
  const {finger,cx,cy,kind}=marker;
  const hand=finger?.[0] || '?', style=HANDS[hand];
  const extra=finger && !finger.endsWith('.index');
  const tag=extra ? fingerTag(finger) : hand;
  const maxWidth=kind==='hold' ? marker.w : Infinity;
  const fontSize=layout.detail ? 10 : 8;
  const font=size=>`700 ${size}px system-ui`;
  ctx.font=font(fontSize);
  const text=ctx.measureText(tag).width+6<=maxWidth ? tag : hand+'⁺';
  const size=Math.min(fontSize,kind==='hold' ? Math.max(5,marker.w*.72) : fontSize);
  ctx.font=font(size);
  const w=Math.min(maxWidth,Math.max(11,ctx.measureText(text).width+6));
  const h=layout.detail ? 14 : 11;
  const at=(x,y,inline=false)=>({x,y,w,h,inline});
  const center=cx-w/2, sideOffset=marker.w/2+3;
  const above=cy-Math.max(5,marker.h/2)-h-3;
  const below=cy+Math.max(5,marker.h/2)+3;
  let positions;
  if (kind==='hold') {
    positions=[at(center,cy-h-5),at(center,cy+5),at(center,cy-h/2,true)];
  } else {
    const left=at(cx-sideOffset-w,cy-h/2), right=at(cx+sideOffset,cy-h/2);
    const sides=hand==='L' ? [left,right] : [right,left];
    positions=[at(center,above),...sides,at(center,below)];
    if (kind!=='arc' && marker.h>=h && marker.w>=w+2) positions.unshift(at(center,cy-h/2,true));
  }
  const inBounds=p=>p.x>=1 && p.x+p.w<=layout.width-1 && p.y>=1 && p.y+p.h<=layout.height-1;
  const clear=p=>!protectedFaces.some(f=>f.id!==marker.id && overlaps(p,f,1)) &&
    !occupied.some(b=>overlaps(p,b,2));
  let placed=positions.find(p=>inBounds(p) && clear(p));
  if (!placed && active) placed=positions.find(inBounds);
  return placed ? {...placed,marker,style,text,size} : null;
}

function packBadges(ctx, markers, layout, faces, active=null) {
  const priority=({finger,change})=>finger && !finger.endsWith('.index') ? 0 : !finger ? 1 : change ? 3 : 2;
  const candidates=markers.filter(m=>active ? m.id===active : !m.focusOnly);
  const placed=[];
  for (const marker of candidates.sort((a,b)=>priority(a)-priority(b))) {
    const badge=chooseBadge(ctx,marker,layout,faces,placed,Boolean(active && placed.length===0));
    if (badge) placed.push(badge);
  }
  return placed;
}

function paintBadge(ctx, badge, active=false) {
  const {x,y,w,h,marker,style,text,size}=badge;
  if (!badge.inline) {
    const tx=clamp(marker.cx,x,x+w), ty=clamp(marker.cy,y,y+h);
    line(ctx,marker.cx,marker.cy,tx,ty,'#111725cd',2);
    line(ctx,marker.cx,marker.cy,tx,ty,style.edge,.75);
  }
  ctx.beginPath(); ctx.roundRect(x+.5,y+.5,w-1,h-1,3);
  ctx.fillStyle=style.fill; ctx.fill();
  ctx.strokeStyle=active ? COLORS.focus : style.edge;
  ctx.lineWidth=active ? 1.35 : .7; ctx.stroke();
  ctx.fillStyle=style.ink;
  ctx.font=`700 ${size}px system-ui`;
  ctx.textAlign='center'; ctx.textBaseline='middle';
  ctx.fillText(text,x+w/2,y+h/2,w-2);
  ctx.textAlign='start';
}

function clipTrack(ctx, {left,right,top,bottom}) {
  ctx.beginPath(); ctx.rect(left,top-5,right-left,bottom-top+10); ctx.clip();
}

function prepareFrame(surface, data, geometry, width, height, density) {
  const {canvas,detail,start,end}=surface;
  const layout=makeLayout(width,height,detail,geometry.bounds,start,end);
  const base=document.createElement('canvas');
  canvas.width=base.width=Math.round(width*density);
  canvas.height=base.height=Math.round(height*density);
  const ctx=base.getContext('2d');
  ctx.scale(density,density);
  const glyphs=glyphsFor(surface.notes,layout,geometry);
  paintTrack(ctx,layout,geometry);
  ctx.save();
  clipTrack(ctx,layout);
  for (const kind of LAYERS) {
    const layer=glyphs.filter(g=>g.note.kind===kind);
    if (kind==='arc') paintArcLayer(ctx,layer,layout,geometry);
    else for (const glyph of layer) paintGlyph(ctx,glyph,layout);
  }
  ctx.restore();
  const faces=glyphs.filter(g=>g.headVisible && !g.note.displayOnly && (g.w || g.head)).map(g=>{
    const w=g.w || 8,h=g.h || 8;
    return {id:g.note.id,x:g.cx-w/2,y:g.headY-h/2,w,h};
  });
  const markers=badgeMarkers(glyphs,data,layout);
  return {base,density,layout,glyphs,faces,markers,badges:packBadges(ctx,markers,layout,faces),active:undefined};
}

function draw(surface, data, geometry, active) {
  const {canvas}=surface;
  const width=canvas.clientWidth,height=canvas.clientHeight;
  if (!width || !height) return;
  const density=Math.min(2,window.devicePixelRatio || 1);
  if (surface.frame?.layout.width!==width || surface.frame?.layout.height!==height || surface.frame?.density!==density)
    surface.frame=prepareFrame(surface,data,geometry,width,height,density);
  const frame=surface.frame;
  if (frame.active===active) return;
  frame.active=active;
  const {base,layout,badges,glyphs,markers,faces}=frame;
  const ctx=canvas.getContext('2d');
  ctx.setTransform(density,0,0,density,0,0);
  ctx.drawImage(base,0,0,width,height);
  ctx.globalAlpha=active ? .28 : 1;
  for (const badge of badges) if (badge.marker.id!==active) paintBadge(ctx,badge);
  ctx.globalAlpha=1;
  frame.activeBadges=[];
  if (active) {
    const glyph=glyphs.find(g=>g.note.id===active);
    if (glyph) {
      ctx.save(); clipTrack(ctx,layout); paintGlyph(ctx,glyph,layout,true); ctx.restore();
      frame.activeBadges=packBadges(ctx,markers,layout,faces,active);
      for (const badge of frame.activeBadges) paintBadge(ctx,badge,true);
    }
    canvas.dataset.highlightedNote=active;
  } else delete canvas.dataset.highlightedNote;
}

function distanceToSegment(px,py,[x0,y0],[x1,y1]) {
  const dx=x1-x0,dy=y1-y0;
  const along=clamp(((px-x0)*dx+(py-y0)*dy)/(dx*dx+dy*dy || 1),0,1);
  return Math.hypot(px-x0-along*dx,py-y0-along*dy);
}

function nearestNote(surface,event) {
  const frame=surface?.frame;
  if (!frame) return null;
  const box=surface.canvas.getBoundingClientRect();
  const px=event.clientX-box.left,py=event.clientY-box.top;
  const badge=[...frame.activeBadges,...frame.badges].find(b=>px>=b.x && px<=b.x+b.w && py>=b.y && py<=b.y+b.h);
  if (badge) return frame.glyphs.find(g=>g.note.id===badge.marker.id)?.note;
  const {left,right,top,bottom}=frame.layout;
  if (px<left || px>right || py<top-5 || py>bottom+5) return null;
  let best=null,distance=frame.layout.detail ? 13 : 7;
  for (let i=frame.glyphs.length-1;i>=0;i--) {
    const g=frame.glyphs[i];
    let score;
    if (g.path) {
      score=Infinity;
      for (let j=1;j<g.points.length;j++)
        score=Math.min(score,distanceToSegment(px,py,g.points[j-1],g.points[j]));
    } else {
      const top=g.top ?? g.headY-g.h/2,bottom=g.bottom ?? g.headY+g.h/2;
      score=Math.hypot(Math.max(0,Math.abs(px-g.cx)-g.w/2),py-clamp(py,top,bottom));
    }
    if (g.note.displayOnly) score+=3;
    if (score<distance) {best=g.note;distance=score;}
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
  const dirty=new Set();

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
  const resize=new ResizeObserver(()=>schedule());
  resize.observe(overview); resize.observe(canvas);

  function schedule(surfaces=view ? [view] : overviewColumns) {
    if (!data) return;
    for (const surface of surfaces) dirty.add(surface);
    if (repaintQueued) return;
    repaintQueued=true;
    queueMicrotask(()=>{
      repaintQueued=false;
      if (!data) return;
      for (const surface of dirty) {
        const active=surface.hovered?.id ?? (surface===view ? current?.id : null);
        draw(surface,data,geometry,active ?? null);
      }
      dirty.clear();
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
    dirty.clear();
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
        geometry=chartGeometry(data);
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
    for (let start=data.startMs;start<data.endMs;start+=CHART_PREVIEW_COLUMN_MS) {
      const end=start+CHART_PREVIEW_COLUMN_MS, last=end>=data.endMs;
      const plot=element('canvas');
      const surface={start,end,canvas:plot,notes:data.notes.filter(n=>belongs(n,start,end,last))};
      const column=button(undefined,event=>{
        const picked=event.target===plot ? nearestNote(surface,event) : null;
        setHover(surface,null);
        lastColumn=column;
        open(start,Math.min(end,data.endMs),true,picked);
      },'preview-column');
      column.setAttribute('aria-label',`放大 ${clock(start)} 至 ${clock(Math.min(end,data.endMs))}`);
      plot.setAttribute('aria-hidden','true');
      plot.addEventListener('pointermove',event=>hover(surface,event));
      plot.addEventListener('pointerleave',()=>setHover(surface,null));
      column.append(plot,element('span',clock(start),'preview-column-time'));
      overview.append(column);
      overviewColumns.push(surface);
    }
    schedule();
  }

  function open(from, to, focus=false, picked=current) {
    const length=data.endMs-data.startMs;
    const span=clamp(to-from,Math.min(600,length),Math.min(30000,length));
    const start=clamp(from,data.startMs,data.endMs-span), end=start+span;
    dirty.clear();
    view={start,end,canvas,detail:true,notes:data.notes.filter(n=>belongs(n,start,end,end===data.endMs))};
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
    selectNote(view.notes.find(note=>note.id===picked?.id));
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
    view.hovered=null;
    canvas.style.cursor='';
    current=note;
    notePicker.value=note?.id||'';
    detail.replaceChildren(note ? describe(note,data) : element('p','点谱上的音符，或从列表选择。','muted'));
    schedule([view]);
  }

  function setHover(surface,note) {
    if (surface.hovered===note) return;
    surface.hovered=note;
    if (surface.detail) canvas.style.cursor=note ? 'pointer' : '';
    schedule([surface]);
  }

  function hover(surface,event) {
    if (surface && event.pointerType!=='touch') setHover(surface,nearestNote(surface,event));
  }

  zoom.querySelector('form').addEventListener('submit',event=>{
    event.preventDefault();
    if (!view || !Number.isFinite(seek.valueAsNumber)) return;
    const from=seek.valueAsNumber*1000;
    open(from,from+view.end-view.start);
  });
  notePicker.addEventListener('change',()=>selectNote(view.notes.find(n=>n.id===notePicker.value)));
  canvas.addEventListener('pointermove',event=>hover(view,event));
  canvas.addEventListener('pointerleave',()=>{if (view) setHover(view,null);});
  canvas.addEventListener('click',event=>{
    if (view) selectNote(nearestNote(view,event));
  });
  return {
    reset,
    async openWindow(from,to) {
      const target=selection;
      panel.scrollIntoView({block:'start'});
      if (await load() && selection===target) {
        const column=clamp(Math.floor((from-data.startMs)/CHART_PREVIEW_COLUMN_MS),0,overviewColumns.length-1);
        lastColumn=overview.children[column];
        open(from,to,true);
      }
    },
  };
}
