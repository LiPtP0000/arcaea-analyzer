"""Label-free total-difficulty inputs. Metadata and labels never enter tensors."""
from __future__ import annotations
import copy
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
from arcaea.model.encoding import encode as aspect_encode
from arcaea.common.runtime import AXES

VERSION='total-tensors/1'
PARTS=('aim.p95','arc.movement','arc.turn','coordination.cross','coordination.layers','coordination.motion','coordination.reach','coordination.rhythm','coordination.stability','coordination.triangle','endurance.long','endurance.short','multi.anchored','multi.holding','multi.motion','multi.onsets','reading.occlusion','reading.slow','reading.sv','rhythm.metrical','rhythm.pattern')


def arc_location(event,time):
    t=np.clip((time-event['time'])/max(1e-12,event['end']-event['time']),0.,1.)
    c=event.get('curve','s');cx=cy='s'
    if c=='b':cx=cy='b'
    elif c in ('si','so'):cx=c[1]
    elif len(c)==4:cx,cy=c[1],c[3]
    def ease(k):
        return np.sin(t*np.pi/2) if k=='i' else 1-np.cos(t*np.pi/2) if k=='o' else t*t*(3-2*t) if k=='b' else t
    return event['x0']+(event['x1']-event['x0'])*ease(cx),event['y0']+(event['y1']-event['y0'])*ease(cy)


def corrected_events(record):
    output=[]
    for event in record['events']:
        e=dict(event)
        if e['kind']=='arc':
            e['taps']=[]
            for tap in event.get('taps',[]):
                x,y=arc_location(event,tap)
                output.append({**event,'kind':'sky','time':tap,'end':tap,'parentStart':event['time'],'taps':[],'x0':float(x),'x1':float(x),'y0':float(y),'y1':float(y)})
        output.append(e)
    return output


def describe(values):
    values=np.asarray(values,dtype=np.float64)
    if not len(values):return [0.]*9
    ordered=np.sort(values)
    return [float(values.mean()),float(values.std()),float(values.max()),*np.quantile(values,[.5,.9,.95,.99]).tolist(),float(ordered[-max(1,int(len(values)*.01)):].mean()),float(ordered[-max(1,int(len(values)*.1)):].mean())]


def tensors(event,physical):
    source={k:copy.deepcopy(event[k]) for k in ('format','durationMs','startMs','binMs','values','events')}
    source['events']=corrected_events(source)
    encoded=aspect_encode(source)
    values=np.asarray(source['values'],dtype=np.float64);duration=(source['durationMs']-source.get('startMs',0))/1000
    if values.ndim!=2 or values.shape[1]!=12 or not np.isfinite(values).all():raise ValueError('Invalid total measurements')
    stats=[physical['features'][a] for a in AXES]+[physical['features'].get('coordinationReference',0.)]+[physical['components'][k] for k in PARTS]+[duration,len(source['events'])/max(.01,duration)]
    for column in values.T:stats.extend(describe(column))
    streams=np.stack([values[:,0]+values[:,1]+values[:,2],values[:,3],values[:,4],values[:,5]],axis=1)
    for seconds in (.25,.5,1,2,4,8,16):
        width=max(1,round(seconds*1000/event['binMs']));prefix=np.r_[np.zeros((1,4)),np.cumsum(streams,axis=0)]
        sums=(prefix[width:]-prefix[:-width])/seconds if len(values)>=width else streams.sum(0,keepdims=True)/max(.01,duration)
        for column in sums.T:stats.extend(describe(column))
    active=[e for e in source['events'] if not e.get('noinput')]
    onset=np.sort([e['time'] for e in active if e['kind'] in ('tap','hold','sky')]);gaps=np.diff(np.unique(onset))
    stats.extend(describe(gaps));stats.extend(describe(np.asarray([e.get('end',e['time'])-e['time'] for e in active if e['kind'] in ('hold','arc')])))
    for kind in ('tap','hold','arc','sky','timing','camera','scenecontrol'):
        stats.append(sum(e['kind']==kind for e in active)/max(.01,duration))
    stats=np.asarray(stats,dtype=np.float32);stats=np.sign(stats)*np.log1p(abs(stats))
    if not np.isfinite(stats).all():raise ValueError('Nonfinite total inputs')
    return dict(summary=stats,measurements=encoded['measurements'].astype(np.float32),events=encoded['events'].astype(np.float32))


class Dataset:
    def __init__(self,manifest):
        self.path=Path(manifest).resolve();self.manifest=json.loads(self.path.read_text());self.rows=self.manifest['rows'];self.by_id={r['id']:r for r in self.rows}
        self.cache={}
    def get(self,id):
        if id not in self.cache:
            path=(self.path.parent/self.by_id[id]['tensor']).resolve()
            if not path.is_relative_to(self.path.parent):raise ValueError('Tensor escaped dataset')
            with np.load(path,allow_pickle=False) as source:self.cache[id]={k:source[k] for k in ('summary','measurements','events')}
        return self.cache[id]
    def ids(self,groups=None,primary=False):return [r['id'] for r in self.rows if (groups is None or r['group'] in groups) and (not primary or r['primary'])]


class Standardizer:
    def fit(self,dataset,ids):
        if not ids:raise ValueError('Empty training partition')
        self.state={}
        for key in ('summary','measurements','events'):
            count=0;total=squares=None
            for id in ids:
                value=dataset.get(id)[key];array=value[None,:] if key=='summary' else value.T if key=='measurements' else value
                if total is None:total=np.zeros(array.shape[1]);squares=np.zeros(array.shape[1])
                count+=len(array);total+=array.sum(0,dtype=np.float64);squares+=(array.astype(np.float64)**2).sum(0)
            mean=total/count;scale=np.sqrt(np.maximum(0,squares/count-mean*mean));scale[scale<1e-5]=1
            self.state[key]=dict(mean=mean.tolist(),scale=scale.tolist())
        return self
    def apply(self,record):
        out={}
        for key,value in record.items():
            mean=np.asarray(self.state[key]['mean'],np.float32);scale=np.asarray(self.state[key]['scale'],np.float32)
            out[key]=((value.T-mean)/scale).T if key=='measurements' else (value-mean)/scale
        return out
