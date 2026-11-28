"""Individual AFF events, canonically ordered without title or difficulty inputs."""
from __future__ import annotations
import hashlib, sqlite3, time
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
from arcaea.model.encoding import KINDS,signed_log
from arcaea.model.total_encoding import corrected_events
from arcaea.common.runtime import atomic_json,digest,guard_resources

VERSION='total-note-events/1'
CURVES=('s','b','si','so','sisi','siso','sosi','soso')
COMMANDS=('enwidencamera','enwidenlanes','trackhide','trackshow','redline')
EVENT_DIM=45

def note_events(measurement):
    events=corrected_events(measurement)
    # Same-time ordering comes from physical content, never AFF source order.
    def key(event):
        # Numeric tuples avoid the Python dtoa/x87 restore crash observed when
        # formatting millions of floating point values into JSON sort keys.
        numeric=tuple(float(event.get(k,0.)) for k in ('lane','x0','x1','y0','y1','end','color','bpm','noinput','group'))
        arguments=tuple((0,float(v)) if isinstance(v,(int,float,np.floating)) else (1,v) if isinstance(v,str) else (2,type(v).__name__) for v in event.get('args',[]))
        return (float(event['time']),event['kind']!='timing',event['kind'],event.get('curve',''),event.get('type',''),event.get('command',''),numeric,arguments)
    events.sort(key=key);start=measurement.get('startMs',0.);duration=max(1.,measurement['durationMs']-start)
    previous=start;bpms={};output=[]
    for event in events:
        t=float(event['time']);kind=event.get('kind','unmodeled');group=event.get('group',0)
        if kind=='timing':bpms[group]=float(event.get('bpm',0))
        onehot=[float(kind==k) for k in KINDS]+[float(event.get('curve','s')==k) for k in CURVES]
        onehot += [float(event.get('type')==k) for k in ('false','true','designant')]
        onehot += [float(event.get('command')==k) for k in COMMANDS]
        values=[event.get(k,0.) for k in ('lane','x0','x1','y0','y1','color')]
        values += [float(event.get('end',t))-t,event.get('bpm',0.),bpms.get(group,0.),(t-start)/duration,(t-start)/1000,max(0.,t-previous),float(event.get('noinput',False))]
        arguments=[]
        for value in event.get('args',[])[:8]:
            try:number=float(value)
            except (TypeError,ValueError):number=0.
            arguments.append(number if np.isfinite(number) else 0.)
        arguments += [0.]*(8-len(arguments));output.append(onehot+[signed_log(float(v)) for v in values+arguments]);previous=t
    result=np.asarray(output or [np.zeros(EVENT_DIM)],dtype=np.float32)
    if result.shape[1]!=EVENT_DIM or not np.isfinite(result).all():raise ValueError('Invalid individual event tokens')
    return result

def prepare_notes(root,study,dataset,deadline):
    root,study=Path(root),Path(study);manifest_path=study/'notes/dataset.json'
    source=VERSION;data=json.loads(Path(dataset).read_text())
    if manifest_path.exists():
        value=json.loads(manifest_path.read_text())
        return manifest_path
    folder=manifest_path.parent;folder.mkdir(parents=True,exist_ok=True)
    rows={};db=sqlite3.connect((root/'runtime/analyzer.sqlite3').as_uri()+'?mode=ro',uri=True)
    for row in data['rows']:
        if not row['primary']:continue
        guard_resources()
        if time.time()>deadline:raise TimeoutError('Study deadline during note preparation')
        path=db.execute("SELECT path FROM artifacts WHERE input_sha=? AND dependency_sha=? AND stage='event-measurements' ORDER BY created DESC LIMIT 1",(row['sha'],data['coreHash'])).fetchone()
        if not path:raise ValueError('Missing primary event artifact')
        path=Path(path[0]).resolve()
        if not path.is_relative_to(root/'runtime/artifacts') or path.stat().st_size>16*1024**2:raise ValueError('Unsafe note source')
        event=json.loads(path.read_text())
        key=hashlib.sha256((row['sha']+source+data['coreHash']).encode()).hexdigest();target=folder/(key+'.npz')
        if not target.exists():np.savez_compressed(target,events=note_events(event))
        rows[row['id']]=dict(path=target.name,sha256=digest(target))
    atomic_json(manifest_path,dict(format=VERSION,sourceSemantics=source,datasetSha256=data['datasetSha256'],rows=rows));return manifest_path
