"""Feature extraction for the execution-sensitivity audit."""
from collections import Counter

import numpy as np

from arcaea.demands import independent as demand


def compact_quality(quality):
    q=dict(quality)
    for key in ('issues','dyeAmbiguities'):
        values=q[key]
        q[key]=dict(count=len(values),byRule=dict(Counter(v.get('rule',v.get('kind','unspecified')) for v in values)),
                    examples=[{k:str(v[k])[:160] for k in ('rule','kind','reason') if k in v} for v in values[:3]],fullEvidence='B execution artifact')
    policy=q['fingerPolicy']
    q['fingerPolicy']={k:len(v) if isinstance(v,list) else v for k,v in policy.items() if isinstance(v,(str,bool,int,float,list))}
    return q


def extract_features(source,plan,text,spec,aff_reading,aff_rhythm,quality_row=None):
    """Rebuild the selected physical definitions in memory; persist point values only."""
    from arcaea.demands.local_evidence import measure_local
    from arcaea.demands.entry_control import measure as entry
    from arcaea.demands.burst_witness import measure as burst,PARAMETERS as BURST
    from arcaea.demands.coordination_dependency import measure as dependency
    from arcaea.demands.coordination_memory import measure as memory
    from arcaea.demands.multi_evidence import measure as multi
    from arcaea.demands.multi_geometry import measure as geometry
    from arcaea.demands.arc_reference import measure as reference
    from arcaea.demands.arc_role_context import measure as role
    from arcaea.demands.endurance_witness import measure as endurance,summarize as endurance_clip
    missing=plan is None
    if missing:plan=dict(contacts=[],report=dict(counts=dict(error=1),coverage=0.,judgmentHits=[]),fingerPolicy=dict(accepted=False,certificates=[]))
    quality=demand.quality(quality_row or {},plan);record=demand.measure(source,plan,text,quality,spec)
    demand.apply_aff_reading(record,aff_reading,spec);demand.apply_aff_rhythm(record,aff_rhythm,spec)
    local=measure_local(source,plan,record,spec);f=dict(record['features'])
    if not missing:
        e=entry(source,plan,text,local,spec['entryControl'])
        f['aim']=e['partitionPreferredAim'](-np.inf,np.inf)['value'] if quality['usable'] else None
        f['arc']=e['arc'](-np.inf,np.inf)['value'] if quality['usable'] else None
        if 'burstSupported' in spec:f['burst']=burst(source,plan,local,spec['burstSupported']['variant'],spec['burstSupported'],spec)['whole']['value'] if quality['usable'] else None
        if spec.get('coordinationIrregular'):
            from arcaea.demands.coordination_irregular import measure as irregular
            measured=irregular(source,plan,local,spec['coordinationIrregular'])
            f['coordination']=measured['aggregate']()['value'] if quality['usable'] else None
            for frame,value in zip(record['evidence'],measured['curve']):frame['values']['coordination']=value
        else:
            prior=dependency(source,plan,local,spec['coordinationDependency'])
            f['coordination']=memory(source,plan,local,prior,spec['coordinationMemory'])['aggregate']({},spec['coordinationMemory']['variant'])['value'] if quality['usable'] else None
        multi_record=multi(source,plan,text,record,local,spec,spec['multiEvidence'])
        f['multi']=multi_record['features'][spec['multiEvidence']['variant']]
        for frame,value in zip(record['evidence'],multi_record['curves'][spec['multiEvidence']['variant']]):frame['values']['multi']=float(value) if np.isfinite(value) else None
        en=endurance(source,plan,local,record,spec['enduranceBounded'])
        f['endurance']=endurance_clip(en,spec['enduranceBounded']['variant'])['value']
        bounds=en['variants'][spec['enduranceBounded']['variant']]
        for frame,lo,hi in zip(record['evidence'],bounds['lower'],bounds['upper']):
            frame['values']['endurance']=float(lo) if np.isfinite(lo) and abs(hi-lo)<1e-10 else None
    else:
        for k in demand.HAND:f[k]=None
        f['multi_required']=None
    certificates=plan.get('fingerPolicy',{}).get('certificates',[])
    # Geometry is a Source-family relaxation; missing B does not certify no multi.
    if missing:f['multi_geometry']=None
    else:
        mg=geometry(source,text,certificates,record['evidence'],spec['multiGeometry'],plan=plan)
        f['multi_geometry']=mg['features'][spec['multiGeometry']['variant']]
        for frame,value in zip(record['evidence'],mg['curves'][spec['multiGeometry']['variant']]):frame['values']['multi_geometry']=value
    ref=reference(source,text,record['evidence'],spec['arcRoleContext'])
    context=role(source,text,record['evidence'],ref,spec['arcRoleContext']);f['trajectory']=context['features'][spec['arcRoleContext']['variant']]
    for frame,value in zip(record['evidence'],context['curves'][spec['arcRoleContext']['variant']]):frame['values']['trajectory']=value
    report=plan['report'];counts=Counter(c['finger'].split('.')[-1] for c in plan['contacts'])
    q=dict(quality,tier=quality['tier'],physicalClean=report.get('physicalClean'),legalityStatus=report.get('legalityStatus',report.get('status','missing' if missing else 'unknown')),
        issues=report.get('issues',[])+report.get('sourceIssues',[]),dyeAmbiguities=report.get('timelineAudit',{}).get('ambiguities',[]),fingerPolicy={k:v for k,v in plan.get('fingerPolicy',{}).items() if k not in ('certificates','extraEpisodes')},
        thumb=counts['thumb'],middle=counts['middle'],ring=counts['ring'],missingPlan=missing,fingerCountUnit='contact episodes',distinctFingers=len({c['finger'] for c in plan['contacts']}))
    return f,compact_quality(q),record['evidence']
