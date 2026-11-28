"""Whole-role reference context complements local accepted-region travel.

A contextual average lower bound is allocated over its reference role. It is
not an assertion that the finger must move at that speed in every local frame.
"""
import math
import numpy as np
from arcaea.demands.arc_reference import VERSION as LOCAL_VERSION,PARAMETERS as LOCAL_PARAMETERS,PRIMARY as LOCAL_PRIMARY,roles,reference_window,measure as local_measure
from arcaea.demands.entry_control import SourceGeometry
from arcaea.demands.independent import tail

VERSION='whole-role-arc-reference-context/1'
PARAMETERS=dict(LOCAL_PARAMETERS)
VARIANTS=('center-control','local-only','role-mean-only','local-role-max')
PRIMARY=VARIANTS[-1]


def measure(source,text,evidence,local,parameters=None,_context=None):
    p=dict(PARAMETERS if parameters is None else parameters);geometry=SourceGeometry(source,text,p);origin=source.get('timeOriginMs',0.);starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence]);dt=(ends-starts)/1000
    if min(p['sampleMs'],p['movementReference'])<=0:raise ValueError('Positive context sampling and movement reference required')
    if local.get('version')!=LOCAL_VERSION or any(local['parameters'].get(k)!=p[k] for k in LOCAL_PARAMETERS):raise ValueError('Frozen local reference method/parameters differ from the whole-role context')
    local_curve=np.asarray(local['curves'][LOCAL_PRIMARY]);role_curve=np.zeros(len(dt));known=np.asarray(local['known']);ledger=[]
    if len(local_curve)!=len(dt) or len(known)!=len(dt):raise ValueError('Local reference context is not aligned with the frozen frames')
    for role in roles(source):
        a=max(role['startMs'],_context[0] if _context else -math.inf);b=min(role['endMs'],_context[1] if _context else math.inf)
        if b<=a:continue
        frames=np.flatnonzero((starts<b)&(ends>a));q=reference_window(geometry,role,a,b,p)
        if q is None:known[frames]=False;ledger.append(dict(observed=False,startMs=a,endMs=b,sourceIds=[o['id'] for o in role['objects']]));continue
        value=math.log2(1+q['referenceSpeedLowerBound']/p['movementReference']);fractions=np.maximum(0,np.minimum(ends[frames],b)-np.maximum(starts[frames],a))/(ends[frames]-starts[frames]);role_curve[frames]=np.maximum(role_curve[frames],value*fractions)
        ledger.append(dict(q,observed=True,contextIndex=float(value),frames=frames.tolist(),frameFractions=fractions.tolist(),allocation='Contextual whole-role average lower bound allocated over authored active support, not required instantaneous local speed'))
    curves={'center-control':np.asarray(local['curves']['center-sum-frozen']),'local-only':local_curve,'role-mean-only':role_curve,PRIMARY:np.maximum(local_curve,role_curve)}
    def aggregate(part,v):
        a=part.get('focusStartMs',part.get('startMs',-math.inf))-origin;b=part.get('focusEndMs',part.get('endMs',math.inf))-origin;selected=(starts<b)&(ends>a);duration=np.maximum(0,np.minimum(ends,b)-np.maximum(starts,a))/1000
        if not selected.any():return dict(value=None,reason='empty-fixed-clip')
        if v!='center-control' and _context is None and math.isfinite(a+b):
            context=part.get('contextStartMs',part.get('startMs',a+origin));end=b+origin;clipped=[dict(e,startMs=max(e['startMs'],context),endMs=min(e['endMs'],end)) for e in evidence if e['startMs']<end and e['endMs']>context]
            if not clipped:return dict(value=None,reason='empty-visible-context')
            bounds=(context-origin,b);lm=local_measure(source,text,clipped,p,_context=bounds);return measure(source,text,clipped,lm,p,_context=bounds)['aggregate'](part,v)
        if v!='center-control' and not known[selected].all():return dict(value=None,reason='unsupported-reference-context')
        return dict(value=tail(curves[v][selected],duration[selected],p['tailFraction'],p['minimumSupportSeconds']),reason=None,scope='Local and whole-role sampled Source reference envelope; role-average allocation is contextual, not instantaneous actual B control')
    return dict(version=VERSION,parameters=p,timeOriginMs=origin,curves={v:x.tolist() for v,x in curves.items()},known=known.tolist(),ledger=ledger,features={v:aggregate({},v)['value'] for v in VARIANTS},aggregate=aggregate)
