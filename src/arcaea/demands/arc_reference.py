"""AFF reference-role accepted-region travel, separate from actual B control.

The bound concerns sampled positions inside authored-time Source envelopes.
It is not a minimum legal game execution: timing windows, handovers, Source
alternatives and post-tail presence can relax the reference task further.
"""
from collections import defaultdict
import math
import numpy as np
from arcaea.demands.entry_control import SourceGeometry,PARAMETERS as GEOMETRY
from arcaea.demands.independent import tail,_arc_points

VERSION='sampled-arc-reference-region-travel/1'
PARAMETERS={k:GEOMETRY[k] for k in ('groundHalfWidth','groundTop','skyHalfX','skyHalfY','skyLine','geometryTolerance','tailFraction','minimumSupportSeconds')}
PARAMETERS.update(windowSeconds=1.,sampleMs=125.,movementReference=.5,centerVelocityHalfMs=10.)
VARIANTS=('center-sum-frozen','center-role-sum','center-window-sum','center-window-max','accepted-window-max')
PRIMARY=VARIANTS[-1]


def minimum_axis_variation(intervals):
    """Exact minimum total variation through ordered closed 1-D intervals.

    The minimum-cost endpoint set is an interval. If a new constraint is
    disjoint, only its closest endpoint has minimum cost; widening that state
    to the full new interval would silently lose subsequent travel.
    """
    if not len(intervals):return 0.,[]
    low,high=map(float,intervals[0]);cost=0.;ledger=[]
    if math.isnan(low) or math.isnan(high) or low>high:raise ValueError('Invalid accepted interval')
    for left,right in intervals[1:]:
        if math.isnan(left) or math.isnan(right) or left>right:raise ValueError('Invalid accepted interval')
        before=cost
        if right<low:cost+=low-right;low=high=float(right)
        elif left>high:cost+=left-high;low=high=float(left)
        else:low=max(low,float(left));high=min(high,float(right))
        ledger.append(dict(extra=float(cost-before),total=float(cost),minimizerInterval=[low,high]))
    return float(cost),ledger


def travel_bound(regions):
    regions=np.asarray(regions,float)
    if regions.size==0:return dict(distance=0.,axisVariation=[0.,0.],axisLedgers=[[],[]])
    if regions.ndim!=2 or regions.shape[1]!=4:raise ValueError('Accepted rectangles need four bounds')
    x,xl=minimum_axis_variation(regions[:,:2]);y,yl=minimum_axis_variation(regions[:,2:]);return dict(distance=math.hypot(x,y),axisVariation=[x,y],axisLedgers=[xl,yl])


def roles(source):
    objects={o['id']:o for o in source['objects'] if o['kind']=='arc' and not o.get('auxiliary',False) and o['endMs']>o['timeMs']};parent={s:s for s in objects}
    def root(s):
        while parent[s]!=s:parent[s]=parent[parent[s]];s=parent[s]
        return s
    for c in source.get('connections',[]):
        if c['from'] in objects and c['to'] in objects:parent[root(c['to'])]=root(c['from'])
    groups=defaultdict(list)
    for sid,o in objects.items():groups[root(sid)].append(o)
    result=[]
    for os in groups.values():
        episodes=[]
        for o in sorted(os,key=lambda o:(o['timeMs'],o['endMs'],o['id'])):
            if episodes and o['timeMs']<=episodes[-1]['endMs']:
                episodes[-1]['endMs']=max(episodes[-1]['endMs'],o['endMs']);episodes[-1]['objects'].append(o)
            else:episodes.append(dict(startMs=o['timeMs'],endMs=o['endMs'],objects=[o]))
        result+=episodes
    return result


def reference_window(geometry,role,a,b,parameters):
    if b<=a:return None
    times=np.unique(np.r_[a,np.arange(a+parameters['sampleMs'],b,parameters['sampleMs']),b,[t for o in role['objects'] for t in (o['timeMs'],o['endMs']) if a<t<b]])
    regions=[];centers=[];sources=[]
    for t in times:
        active=[o for o in role['objects'] if o['timeMs']<=t<=o['endMs']];rs=[geometry.region(o,t) for o in active]
        if not active or any(r is None for r in rs):return None
        # A branch is relaxed to its containing rectangle. This is conservative
        # for every individual choice, not a proof that the whole rectangle or
        # an arbitrary sequence of branch choices is physically attainable.
        regions.append([min(r[0] for r in rs),max(r[1] for r in rs),min(r[2] for r in rs),max(r[3] for r in rs)])
        centers.append(np.mean([geometry.target(o,t) for o in active],axis=0));sources.append(sorted(o['id'] for o in active))
    bound=travel_bound(regions);seconds=(b-a)/1000;center_distance=float(np.linalg.norm(np.diff(np.asarray(centers),axis=0),axis=1).sum());return dict(startMs=float(a),endMs=float(b),times=times.tolist(),regions=regions,sourceIds=sources,axisVariation=bound['axisVariation'],axisLedgers=bound['axisLedgers'],distanceLowerBound=bound['distance'],centerTravel=center_distance,referenceSpeedLowerBound=bound['distance']/seconds,centerSpeed=center_distance/seconds)


def measure(source,text,evidence,parameters=None,_context=None):
    p=dict(PARAMETERS if parameters is None else parameters)
    if min(p['sampleMs'],p['windowSeconds'],p['movementReference'],p['centerVelocityHalfMs'])<=0:raise ValueError('Positive reference sampling/time/distance parameters required')
    geometry=SourceGeometry(source,text,p);origin=source.get('timeOriginMs',0.);starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence]);dt=(ends-starts)/1000;n=len(dt);curves={v:np.zeros(n) for v in VARIANTS};curves['center-sum-frozen']=np.asarray([e['values']['trajectory'] for e in evidence]);known=np.ones(n,bool);ledger=[]
    for role in roles(source):
        for i in np.flatnonzero((starts<role['endMs'])&(ends>role['startMs'])):
            mid=(starts[i]+ends[i])/2;a=max(role['startMs'],mid-p['windowSeconds']*500,_context[0] if _context else -math.inf);b=min(role['endMs'],mid+p['windowSeconds']*500,_context[1] if _context else math.inf);q=reference_window(geometry,role,a,b,p)
            active=[o for o in role['objects'] if o['timeMs']<=mid<o['endMs']]
            if active:
                half=p['centerVelocityHalfMs'];left=max(mid-half,_context[0]) if _context else mid-half;right=min(mid+half,_context[1]) if _context else mid+half;points=np.mean([_arc_points(o,np.asarray([left,right])) for o in active],axis=0);speed=float(np.linalg.norm(points[1]-points[0])/max(1e-12,(right-left)/1000));curves['center-role-sum'][i]+=math.log2(1+speed/p['movementReference'])
            if q is None:known[i]=False;ledger.append(dict(frame=int(i),observed=False,sourceIds=[o['id'] for o in role['objects']]));continue
            fraction=(min(ends[i],role['endMs'])-max(starts[i],role['startMs']))/(ends[i]-starts[i]);center=math.log2(1+q['centerSpeed']/p['movementReference'])*fraction;accepted=math.log2(1+q['referenceSpeedLowerBound']/p['movementReference'])*fraction
            curves['center-window-sum'][i]+=center;curves['center-window-max'][i]=max(curves['center-window-max'][i],center);curves[PRIMARY][i]=max(curves[PRIMARY][i],accepted);ledger.append(dict(q,frame=int(i),observed=True,frameFraction=float(fraction),referenceIndex=float(accepted),centerIndex=float(center)))
    def aggregate(part,v):
        a=part.get('focusStartMs',part.get('startMs',-math.inf))-origin;b=part.get('focusEndMs',part.get('endMs',math.inf))-origin;selected=(starts<b)&(ends>a);duration=np.maximum(0,np.minimum(ends,b)-np.maximum(starts,a))/1000
        if not selected.any():return dict(value=None,reason='empty-fixed-clip')
        if v!='center-sum-frozen' and _context is None and math.isfinite(a+b):
            context=part.get('contextStartMs',part.get('startMs',a+origin));end=b+origin;clipped=[dict(e,startMs=max(e['startMs'],context),endMs=min(e['endMs'],end)) for e in evidence if e['startMs']<end and e['endMs']>context]
            if not clipped:return dict(value=None,reason='empty-visible-context')
            return measure(source,text,clipped,p,_context=(context-origin,b))['aggregate'](part,v)
        if v!='center-sum-frozen' and not known[selected].all():return dict(value=None,reason='unsupported-reference-region')
        return dict(value=tail(curves[v][selected],duration[selected],p['tailFraction'],p['minimumSupportSeconds']),reason=None,scope='Authored-time sampled single-role geometry relaxation; not minimum legal execution or actual B Arc control')
    return dict(version=VERSION,parameters=p,curves={v:x.tolist() for v,x in curves.items()},known=known.tolist(),ledger=ledger,features={v:aggregate({},v)['value'] for v in VARIANTS},aggregate=aggregate)


def serializable(result):
    def encode(x):
        if isinstance(x,float) and not math.isfinite(x):return None
        if isinstance(x,dict):return {k:encode(v) for k,v in x.items() if not callable(v)}
        if isinstance(x,(list,tuple)):return [encode(v) for v in x]
        return x
    return dict(encode(result),unboundedEncoding='Null rectangle/state endpoints mean unbounded geometry; raw null features mean unsupported measurement')
