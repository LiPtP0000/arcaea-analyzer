"""Required entry movement under frozen Source acceptance rectangles.

The regions mirror the already supplied judgment/2 geometry. This A-side
measurement does not change game acceptance or ask B for a different plan.
Moving Arc targets outside their authored interval remain unknown here; their
scroll-dependent post-tail position is not replaced by a guessed centre.
"""
from collections import defaultdict
import math
import numpy as np
from arcaea.demands.independent import _arc_points,tail

SPEC=dict(groundHalfWidth=.25,groundTop=2.8/8.5,skyHalfX=1.9/8.5,
          skyHalfY=2.5/8.5,skyLine=5.5/8.5,movementReference=1.,timeFloor=.035)


def region(obj,time,spec):
    kind=obj['kind']
    if kind in ('tap','hold'):
        x=obj['point'][0];return [x-spec['groundHalfWidth'],x+spec['groundHalfWidth'],-math.inf,spec['groundTop']]
    if kind=='sky':point=obj['point'];rx=spec['skyHalfX']*obj.get('width',1.)
    elif kind=='arc':
        g=obj['geometry'];static=g['x0']==g['x1'] and g['y0']==g['y1']
        if not static and not obj['timeMs']<=time<=obj['endMs']:return None
        point=_arc_points(obj,np.asarray([time]))[0];rx=spec['skyHalfX']
    else:return None
    x,y=point;ry=spec['skyHalfY'];upper=math.inf if y<=spec['skyLine'] and y+ry>=spec['skyLine'] else y+ry
    return [x-rx,x+rx,y-ry,upper]


def entry_load(previous_point,bounds,seconds,spec):
    """Separate required displacement and directional precision, real zero."""
    nearest=np.asarray([np.clip(previous_point[0],bounds[0],bounds[1]),np.clip(previous_point[1],bounds[2],bounds[3])]);delta=nearest-np.asarray(previous_point);distance=float(np.linalg.norm(delta))
    if distance<=1e-12:return dict(requiredDistance=0.,directionalWidth=None,movement=0.,precision=0.,value=0.)
    direction=delta/distance;widths=[bounds[1]-bounds[0],bounds[3]-bounds[2]]
    inverse=sum((direction[i]/widths[i])**2 for i in range(2) if math.isfinite(widths[i]) and widths[i]>1e-12)
    width=1/math.sqrt(inverse) if inverse>0 else math.inf;available=max(spec['timeFloor'],seconds)
    movement=distance/spec['movementReference']/available;precision=math.log2(1+distance/width)/available if math.isfinite(width) else 0.
    return dict(requiredDistance=distance,directionalWidth=width if math.isfinite(width) else None,movement=movement,precision=precision,value=movement+precision)


def witnesses(source,plan,local,spec=None):
    spec=dict(SPEC if spec is None else spec);objects={o['id']:o for o in source['objects']};contacts={c['id']:c for c in plan['contacts']};hits=defaultdict(list);origin=source.get('timeOriginMs',0)
    for h in plan['report']['judgmentHits']:hits[h['contact']].append(h)
    records=[]
    for e in local['evidence']:
        for move in e['aimMoves']:
            entry=dict(move);previous=contacts[move['previous']];current=contacts[move['contact']];consumed=hits[current['id']]
            if not consumed:entry.update(geometryObserved=False,reason='no-consumed-source');records.append(entry);continue
            first=min(h['timeMs'] for h in consumed);targets=[h for h in consumed if abs(h['timeMs']-first)<1e-7];bounds=[-math.inf,math.inf,-math.inf,math.inf];observed=True
            for target in targets:
                obj=objects.get(target['source']);r=region(obj,first,spec) if obj else None
                if r is None:observed=False;break
                bounds=[max(bounds[0],r[0]),min(bounds[1],r[1]),max(bounds[2],r[2]),min(bounds[3],r[3])]
            if not observed or bounds[0]>=bounds[1] or bounds[2]>=bounds[3]:
                entry.update(geometryObserved=False,reason='unsupported-or-empty-consumed-region');records.append(entry);continue
            old=entry_load(previous['path'][-1]['point'],bounds,(current['startMs']-previous['endMs'])/1000,spec)
            deadline=entry_load(previous['path'][-1]['point'],bounds,(first-previous['endMs'])/1000,spec)
            entry.update(geometryObserved=True,reason=None,geometry=old,consumptionTime=deadline,firstConsumptionMs=first+origin,
                targetSources=[h['source'] for h in targets],bounds=[v if math.isfinite(v) else None for v in bounds])
            records.append(entry)
    return dict(version='source-required-aim-witness/1',spec=spec,records=records,
        scope='Source region geometry at first consumption; existing down-time and first-consumption-time variants are evaluated separately')


def clip_value(local,witness,part,mode,formula_spec):
    a=part.get('focusStartMs',part.get('startMs',0));b=part.get('focusEndMs',part.get('endMs',math.inf));selected=[e for e in local['evidence'] if e['endMs']>a and e['startMs']<b]
    if not selected or any(e['values']['aim'] is None for e in selected):return dict(value=None,reason='unresolved-local-context')
    moves=[r for r in witness['records'] if a<=r['timeMs']<b]
    if any(not m['observed'] for m in moves):return dict(value=None,reason='unresolved-movement-boundary')
    if mode=='baseline':values=[m['value'] for m in moves]
    else:
        if any(not m['geometryObserved'] for m in moves):return dict(value=None,reason='unsupported-target-region')
        values=[m['geometry']['precision'] if mode=='region-bits' else m[mode]['value'] for m in moves]
    return dict(value=tail(values,np.ones(len(values)),formula_spec['tailFraction'],8.),reason=None,moves=len(moves))
