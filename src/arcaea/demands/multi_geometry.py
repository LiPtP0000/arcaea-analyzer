"""AFF/registered-proof geometry, independent from actual B hand reliability.

This is a lower bound on within-hand target extent and extra target precision,
not an executed hand plan or a measured simultaneous anatomical finger span.
"""
import itertools,math
import numpy as np
from arcaea.demands.entry_control import SourceGeometry,PARAMETERS as SOURCE_PARAMETERS
from arcaea.demands.independent import tail

VERSION='registered-multi-geometry-bound/1'
PARAMETERS={k:SOURCE_PARAMETERS[k] for k in ('groundHalfWidth','groundTop','skyHalfX','skyHalfY','skyLine','geometryTolerance','tailFraction','minimumSupportSeconds')}
PARAMETERS.update(maximumContacts=5,maximumPerHand=3,distanceReference=.5,precisionReferenceX=.5,precisionReferenceY=.5,marginFraction=.1)
VARIANTS=('count-only','acceptance-span','extra-precision','joint-bound','preferred-reference','margin-sensitivity')
PRIMARY='joint-bound'


def rectangle_distance(a,b):
    return math.hypot(max(0.,a[0]-b[1],b[0]-a[1]),max(0.,a[2]-b[3],b[2]-a[3]))


def partitions(n,capacity):
    # Unlabelled two-hand assignments: the first task fixes label symmetry.
    for bits in itertools.product((0,1),repeat=max(0,n-1)):
        side=(0,)+bits;left=[i for i,h in enumerate(side) if h==0];right=[i for i,h in enumerate(side) if h==1]
        if right and len(left)<=capacity and len(right)<=capacity:yield [left,right]


def bound(regions,precisions,parameters):
    n=len(regions)
    if n<3:return dict(span=0.,precision=0.,joint=0.,partition=[],alternatives=[])
    if n>parameters['maximumContacts']:return dict(span=None,precision=None,joint=None,reason='outside-frozen-contact-profile')
    distances=np.asarray([[rectangle_distance(a,b) for b in regions] for a in regions]);alternatives=[]
    for groups in partitions(n,parameters['maximumPerHand']):
        extent=max((distances[i,j] for group in groups for i in group for j in group),default=0.)
        spatial=math.log2(1+extent/parameters['distanceReference']);extra=sum(precisions)-sum(max(precisions[i] for i in group) for group in groups);extra=max(0.,float(extra))
        alternatives.append(dict(partition=groups,distanceLowerBound=float(extent),span=float(spatial),precision=extra,joint=float(spatial+extra)))
    if not alternatives:return dict(span=None,precision=None,joint=None,reason='no-reference-profile-partition')
    chosen=min(alternatives,key=lambda q:q['joint']);return dict(span=min(q['span'] for q in alternatives),precision=min(q['precision'] for q in alternatives),joint=chosen['joint'],partition=chosen['partition'],alternatives=alternatives)


def envelope(geometry,source_ids,time,margin):
    """A conservative rectangle union and largest feasible target widths.

    Arc coordinates are monotone over their authored interval under the frozen
    supported easing family. Using the full authored box also covers special
    scroll mappings and widens this relaxation rather than inventing precision.
    """
    regions=[];widths=[];references=[]
    for sid in source_ids:
        obj=geometry.objects.get(sid)
        if obj is None:return None
        p=geometry.parameters;kind=obj['kind']
        if kind in ('tap','sky','hold'):
            r=geometry.region(obj,time)
            if r is None:return None
            widths.append([r[1]-r[0],r[3]-r[2]])
            reference=geometry.reference([sid],time)
        elif kind in ('arc','auxiliary'):
            endpoints=np.asarray([geometry.target(obj,obj['timeMs']),geometry.target(obj,obj['endMs'])]);rx=p['skyHalfX'];ry=p['skyHalfY'];lo=endpoints.min(0);hi=endpoints.max(0)
            unclamped=not (lo[1]<=p['skyLine'] and hi[1]+ry>=p['skyLine'])
            r=np.asarray([lo[0]-rx,hi[0]+rx,lo[1]-ry,hi[1]+ry if unclamped else math.inf]);widths.append([2*rx,2*ry if unclamped else math.inf]);reference=geometry.reference([sid],time) if geometry.present(obj,time) else None
        else:return None
        r=np.asarray(r,float);w=np.asarray(widths[-1],float)
        if margin:
            # A sensitivity assumption, not an unconditional necessity bound.
            for k in (0,1):
                if math.isfinite(w[k]):
                    r[2*k]+=margin*w[k]/2;r[2*k+1]-=margin*w[k]/2;w[k]*=1-margin
            widths[-1]=w.tolist()
        regions.append(r)
        if reference is not None:references.append(reference)
    if not regions:return None
    union=[min(r[0] for r in regions),max(r[1] for r in regions),min(r[2] for r in regions),max(r[3] for r in regions)]
    widest=np.asarray(widths).max(0)
    if (widest<=0).any():return None
    ref=np.mean(references,axis=0) if references else np.asarray(geometry.target(geometry.objects[source_ids[0]],time))
    return dict(region=union,widths=widest.tolist(),reference=ref.tolist(),sourceIds=source_ids)


def certificate_geometry(source,geometry,certificate,parameters):
    c=certificate;down=c.get('downSources',[]);controls=c.get('controls',[]);count=len(down)+len(controls);time=(c['startMs']+c['endMs'])/2
    if c.get('kind') not in ('distinct-down-no-roll','contiguous-color-control-and-downs') or count!=c.get('minimumDistinctFingers') or count-2!=c.get('extraBeyondTwo') or count<3 or count>parameters['maximumContacts']:
        return dict(observed=False,reason='unsupported-or-inconsistent-registered-premise',certificate=c)
    tasks=[[sid] for sid in down]+[list(q['sources']) for q in controls];results={};task_records={};precision_records={}
    for margin in (0.,parameters['marginFraction']):
        es=[envelope(geometry,sids,time,margin) for sids in tasks]
        if any(e is None for e in es):return dict(observed=False,reason='unsupported-source-region',certificate=c)
        refs=[parameters['precisionReferenceX'],parameters['precisionReferenceY']];precisions=[sum(max(0.,math.log2(refs[k]/e['widths'][k])) for k in (0,1) if math.isfinite(e['widths'][k])) for e in es]
        measured=bound([e['region'] for e in es],precisions,parameters);results[margin]=measured;task_records[margin]=es;precision_records[margin]=precisions
    normal=results[0.];points=task_records[0.];preferred=bound([[e['reference'][0]]*2+[e['reference'][1]]*2 for e in points],[0.]*len(points),parameters)
    span=[c['startMs'],c['endMs']]
    if controls and not down:span=[max(q['requiredSpanMs'][0] for q in controls),min(q['requiredSpanMs'][1] for q in controls)]
    if span[1]<span[0]:return dict(observed=False,reason='inconsistent-required-span',certificate=c)
    values={'count-only':0.,'acceptance-span':normal['span'],'extra-precision':normal['precision'],'joint-bound':normal['joint'],'preferred-reference':preferred['span'],'margin-sensitivity':results[parameters['marginFraction']]['joint']}
    return dict(observed=True,certificate=c,requiredSpanMs=span,values=values,tasks=points,precisions=precision_records[0.],bound=normal,preferred=preferred,marginBound=results[parameters['marginFraction']],scope='Registered-family target-extent relaxation over its task context; partition is not an executed hand plan or simultaneous anatomical span')


def measure(source,text,certificates,evidence,parameters=None,plan=None):
    p=dict(PARAMETERS if parameters is None else parameters);geometry=SourceGeometry(source,text,p);origin=source.get('timeOriginMs',0.);starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence]);dt=(ends-starts)/1000
    if not (p['distanceReference']>0 and p['precisionReferenceX']>0 and p['precisionReferenceY']>0 and 0<=p['marginFraction']<1 and p['maximumPerHand']>=1):raise ValueError('Invalid geometry reference or profile parameters')
    witnesses=[certificate_geometry(source,geometry,c,p) for c in certificates if c.get('basis','necessary')!='ergonomic'];curves={v:np.zeros(len(evidence)) for v in VARIANTS};known=np.ones(len(evidence),bool)
    for q in witnesses:
        c=q['certificate'];a,b=q.get('requiredSpanMs',[c['startMs'],c['endMs']]);selected=(starts<max(b,a+1e-6))&(ends>a)
        if not q['observed']:known[selected]=False;continue
        for v in VARIANTS:curves[v][selected]=np.maximum(curves[v][selected],q['values'][v])
    # Actual ergonomic geometry is an execution statistic, separately from the
    # registered necessary-family lower bound. Unused preferences add nothing.
    ergonomic=[]
    if plan is not None:
        segments=[q for q in plan.get('fingerPolicy',{}).get('multiFingerSegments',[]) if q.get('basis')=='ergonomic' and q.get('usedInPlan')]
        contacts=plan.get('contacts',[])
        for c in contacts:
            finger=c['finger']
            if finger in ('L.index','R.index'):continue
            if not any(c['startMs']<=q['endMs'] and c['endMs']>=q['startMs'] for q in segments):continue
            peers=[]
            for d in contacts:
                if d['finger']!=finger[0]+'.index':continue
                gap=max(0,c['startMs']-d['endMs'],d['startMs']-c['endMs'])
                if gap<=140:peers.append((gap,d))
            if not peers:continue
            gap,d=min(peers,key=lambda q:q[0]);bits=math.log2(1+math.dist(c['path'][0]['point'],d['path'][0]['point'])/p['distanceReference'])
            selected=(starts<c['endMs'])&(ends>c['startMs'])
            for v in VARIANTS:
                if v not in ('count-only','extra-precision'):curves[v][selected]=np.maximum(curves[v][selected],bits)
            ergonomic.append(dict(auxiliaryContact=c['id'],indexContact=d['id'],startMs=c['startMs'],endMs=c['endMs'],spanBits=bits,episodeGapMs=gap))
    def aggregate(part,v):
        a=part.get('focusStartMs',part.get('startMs',-math.inf))-origin;b=part.get('focusEndMs',part.get('endMs',math.inf))-origin;selected=(starts<b)&(ends>a);weights=np.maximum(0,np.minimum(ends,b)-np.maximum(starts,a))/1000
        if not selected.any():return dict(value=None,reason='empty-fixed-clip')
        if not known[selected].all():return dict(value=None,reason='unsupported-registered-geometric-premise')
        return dict(value=tail(curves[v][selected],weights[selected],p['tailFraction'],p['minimumSupportSeconds']),reason=None,scope='Lower bound for the frozen registered family; zero is not observed absence of actual multi')
    whole={v:aggregate({},v)['value'] if all(w['observed'] for w in witnesses) else None for v in VARIANTS}
    return dict(version=VERSION,parameters=p,witnesses=witnesses,ergonomicPairs=ergonomic,curves={v:x.tolist() for v,x in curves.items()},known=known.tolist(),features=whole,aggregate=aggregate)


def serializable(result):
    """Encode unbounded rectangle endpoints explicitly, never as raw features."""
    def encode(value):
        if isinstance(value,float) and not math.isfinite(value):return None
        if isinstance(value,dict):return {k:encode(v) for k,v in value.items() if not callable(v)}
        if isinstance(value,(list,tuple)):return [encode(v) for v in value]
        return value
    return dict(encode(result),unboundedEncoding='Null task region endpoints or widths denote unbounded geometry; null raw features denote unsupported measurement, not zero')


def paired_arc_motion(first, second, start, end, sample_ms, speed_reference):
    """Integrate differential velocity of two saved contact paths in bit-seconds."""
    times = np.linspace(start, end, 1 + math.ceil((end - start) / sample_ms))

    def positions(contact):
        path = contact['path']
        t = [p['timeMs'] for p in path]
        xy = np.asarray([p['point'] for p in path])
        return np.column_stack([np.interp(times, t, column) for column in xy.T])

    dt = np.diff(times) / 1000
    relative_speed = np.linalg.norm(np.diff(positions(first) - positions(second), axis=0), axis=1) / dt
    return float(dt @ np.log2(1 + relative_speed / speed_reference))
