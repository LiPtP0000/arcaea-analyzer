"""Companion source-onset tables for the same 15 windows, including held carry-in."""
from audit import *
results=[]
for cid in SLICES:
    c=Chart(cid);slug=cid.replace(':','--');saved=read(OUT/'slices'/(slug+'.json'));a,b=saved['start_ms'],saved['end_ms']
    events=parse_aff((SNAP/slug/'chart.aff').read_text());rawby={e['index']:e for e in events};hits=collections.defaultdict(list)
    for h in c.p['report']['judgmentHits']:hits[h['source']].append(h)
    actionrows={(r['finger_id'],r['t_us']):r for r in c.actions()};rows=[];previous=None
    objects=sorted([o for o in c.s['objects'] if not o['auxiliary'] and (a<c.t(o['timeMs'])/1000<=b or o['kind'] in ('arc','hold') and c.t(o['timeMs'])/1000<=a<c.t(o['endMs'])/1000)],key=lambda o:(o['timeMs'],o['id']))
    for o in objects:
        t=c.t(o['timeMs']);actual=hits[o['id']];contacts=sorted({h['contact'] for h in actual});fingers=sorted({c.by[q]['finger'] for q in contacts});finger=fingers[0] if len(fingers)==1 else None
        matched=next((h for h in c.p['report']['timelineAudit']['physicalInputConsumptions'] if h['source']==o['id']),None)
        action=actionrows.get((c.by[matched['contact']]['finger'],c.t(matched['timeMs']))) if matched else actionrows.get((finger,t))
        xy=np.asarray(o['point']);other=c.other(finger,t,xy) if finger and t>=0 else {}
        rows.append(dict(t_ms=t/1000,dt_prev_ms=(t-previous)/1000 if previous is not None else None,event_type={'tap':'Tap','sky':'SkyTap','hold':'HoldStart','arc':'ArcStart'}[o['kind']],x=xy[0],y=xy[1],assigned_hand=';'.join(sorted({q[0] for q in fingers})),finger_id=';'.join(fingers),same_finger_ioi_ms=action['same_finger_ioi_ms'] if action else None,is_alternating=action['is_alternating'] if action else None,other_hand_state=other.get('other_hand_state'),source=o['id'],source_end_ms=c.t(o['endMs'])/1000,aff_ms=o['timeMs']+c.s['timeOriginMs'],carry_in=t/1000<=a,requires_discrete_down=o['kind'] in ('tap','sky'),new_effective_down_at_source_onset=(finger,t) in actionrows,actual_down_ms=c.t(matched['timeMs'])/1000 if matched else None,contacts=';'.join(contacts),sourceIndex=o['sourceIndex'],raw_aff=rawby[o['sourceIndex']]['raw']))
        previous=t
    csvwrite('slices/'+slug+'__source_events.csv',rows);results.append(dict(id=cid,source_events=len(rows),carry_in=sum(r['carry_in'] for r in rows)))
write('source_slice_index.json',results);write('slice_read_write_audit.json',dict(reads=READS,writes=sorted(set(WRITES))))
print('source companion slices',len(results))
