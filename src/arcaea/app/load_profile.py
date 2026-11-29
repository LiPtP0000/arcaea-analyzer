"""Presentation only: fixed positive-contribution knots and label-free physical ranks."""
from bisect import bisect_left, bisect_right
import math

AXES = ('endurance', 'burst', 'aim', 'technique', 'arc', 'coordination', 'rhythm', 'visual')

def grade(score):
    if score is None: return '—'
    return next((g for threshold, g in ((9.5,'S'),(8,'A'),(6,'B'),(4,'C'),(2,'D')) if score >= threshold), 'F')

def contribution_score(value, knots, percentiles):
    if value <= 1e-12: return None
    if value <= knots[0]: return max(0., percentiles[0]*value/max(1e-9,knots[0]))/10
    if value >= knots[-1]: return 10.
    for i in range(1,len(knots)):
        if value <= knots[i]:
            span=knots[i]-knots[i-1]
            frac=(value-knots[i-1])/span if span>1e-12 else 1.
            return (percentiles[i-1]+frac*(percentiles[i]-percentiles[i-1]))/10

def physical_values(features, model):
    scales=dict(zip(model['features'],model['scale']))
    result={}
    for axis in AXES:
        keys=[k for k in model['features'] if model['groupMapping'][k]==axis]
        values=[features[k] for k in keys]
        if not values or any(v is None or not math.isfinite(v) for v in values):
            result[axis]=None
        elif len(keys)==1:
            # The inference input stores sqrt(burst); recover its physical raw value.
            result[axis]=values[0]**2 if keys[0]=='burst_same_finger' else values[0]
        else:
            result[axis]=sum(v/scales[k] for k,v in zip(keys,values))/len(keys)
    return result

class PhysicalReference:
    def __init__(self, rows, model):
        self.model=model
        values=[physical_values(r['features'],model) for r in rows.values()]
        self.reference={a:sorted(v[a] for v in values if v[a] is not None) for a in AXES}
        self.total=len(rows)

    def profile(self, result, features):
        raw=physical_values(features,self.model); output={}
        for axis in AXES:
            value=result['radarRaw'][axis]; score=contribution_score(value,self.model['presentation']['quantiles'][axis],self.model['presentation']['percentileKnots'])
            ref=self.reference[axis]; x=raw[axis]
            # Strict empirical CDF: ties share a score, physical zero stays at zero.
            physical_score=10*bisect_left(ref,x)/len(ref) if x is not None and ref else None
            output[axis]=dict(contrib_value=value,contrib_score=score,contrib_grade=grade(score),is_near_zero=value<=1e-12,
                raw_feature_value=x,raw_feature_score=round(physical_score,1) if physical_score is not None else None,
                raw_feature_grade=grade(round(physical_score,1)) if physical_score is not None else '—',
                raw_feature_rank=1+len(ref)-bisect_right(ref,x) if x is not None and ref else None,
                raw_feature_total=len(ref),raw_feature_members=[k for k in self.model['features'] if self.model['groupMapping'][k]==axis])
        return output
