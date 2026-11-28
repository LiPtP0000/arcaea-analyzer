"""Supported hand activation cadence, separate from total Source density.

Only copied contacts and Source provenance are read. This module cannot solve,
repair or reprice an execution. A sustained contact is not repeated pressing.
"""
from collections import defaultdict
import numpy as np
from arcaea.demands.independent import tail

VERSION='source-press-supported-cadence/1'
PARAMETERS=dict(rateThreshold=5.,maximumRunMs=1000.,maximumGapMs=500.,
                minimumSpanMs=150.,fullSupportIntervals=3.,packetMs=2.,
                tailFraction=.2,minimumSupportActions=8.)
VARIANTS=('contact-supported-time','contact-supported-opportunity',
          'press-supported-opportunity','packet-press-supported-opportunity')


def opportunities(source,plan,variant,parameters):
    if variant not in VARIANTS:raise ValueError('Unknown supported burst variant')
    objects={o['id']:o for o in source['objects']};events=[];missing=[]
    hits=plan['report'].get('judgmentHits',[]);contact_map={c['id']:c for c in plan['contacts']};hit_sources=defaultdict(set)
    for h in hits:hit_sources[h['contact']].add(h['source'])
    if variant.startswith(('press-','packet-press-')):
        for hit in hits:
            o=objects.get(hit['source']);c=contact_map.get(hit['contact'])
            if o and o['kind'] in ('tap','sky') and (c is None or c.get('pressSource')!=hit['source']):
                missing.append(dict(timeMs=hit['timeMs'],source=hit['source'],contact=hit['contact'],reason='missing-required-press-provenance'))
    for c in plan['contacts']:
        if variant.startswith(('press-','packet-press-')):
            obj=objects.get(c.get('pressSource'))
            if not obj or obj['kind'] not in ('tap','sky'):continue
            sources=[obj['id']]
            if obj['id'] not in hit_sources[c['id']]:
                missing.append(dict(timeMs=c['startMs'],source=obj['id'],contact=c['id'],reason='press-without-saved-source-hit'));continue
        else:sources=sorted(hit_sources[c['id']])
        events.append(dict(timeMs=c['startMs'],hand=0 if c['finger'].startswith('L.') else 1,contactIds=[c['id']],sourceIds=sources))
    if variant.startswith('packet-'):
        packets=[]
        for hand in (0,1):
            for event in sorted((e for e in events if e['hand']==hand),key=lambda e:e['timeMs']):
                if packets and packets[-1]['hand']==hand and event['timeMs']-packets[-1]['timeMs']<=parameters['packetMs']:
                    packets[-1]['contactIds']+=event['contactIds'];packets[-1]['sourceIds']+=event['sourceIds']
                else:packets.append(dict(event))
        events=packets
    result=[]
    for hand in (0,1):
        es=sorted((dict(e,value=0.,support=None) for e in events if e['hand']==hand),key=lambda e:e['timeMs'])
        for i in range(max(0,len(es)-1)):
            for j in range(i+1,len(es)):
                span=es[j]['timeMs']-es[i]['timeMs']
                if span>parameters['maximumRunMs'] or es[j]['timeMs']-es[j-1]['timeMs']>parameters['maximumGapMs']:break
                rate=(j-i)*1000/max(parameters['minimumSpanMs'],span)
                support=min(1.,(j-i)/parameters['fullSupportIntervals'])
                value=support*max(0.,rate-parameters['rateThreshold'])
                if value<=0:continue
                witness=dict(startMs=es[i]['timeMs'],endMs=es[j]['timeMs'],intervals=j-i,rate=rate,fraction=support,
                    contactIds=sorted({c for e in es[i:j+1] for c in e['contactIds']}),sourceIds=sorted({s for e in es[i:j+1] for s in e['sourceIds']}))
                for k in range(i,j+1):
                    if value>es[k]['value']:es[k]['value']=value;es[k]['support']=witness
        result+=es
    return sorted(result,key=lambda e:(e['timeMs'],e['hand'])),missing


def measure(source,plan,local,variant,parameters,spec):
    events,missing=opportunities(source,plan,variant,parameters);origin=source.get('timeOriginMs',0.)
    evidence=local['evidence'];starts=np.asarray([e['startMs'] for e in evidence]);ends=np.asarray([e['endMs'] for e in evidence])
    known=np.asarray([e['values']['burst'] is not None for e in evidence]);frame_values=np.zeros(len(ends));by_frame=defaultdict(list)
    for m in missing:known&=~((starts<m['timeMs']+origin+2000)&(ends>m['timeMs']+origin-2000))
    for e in events:
        t=e['timeMs']+origin;ix=int(np.clip(np.searchsorted(ends,t,side='right'),0,len(ends)-1));e['timeMs']=t
        support=e['support']
        if support:
            support=dict(support,startMs=support['startMs']+origin,endMs=support['endMs']+origin);e['support']=support
            relevant=(starts<=support['endMs'])&(ends>support['startMs'])
        else:relevant=np.arange(len(ends))==ix
        e['observed']=bool(known[ix] and known[relevant].all());e['frame']=ix;by_frame[ix].append(e['value'])
    for ix,values in by_frame.items():frame_values[ix]=float(np.mean(values))
    seconds=(ends-starts)/1000
    def aggregate(a,b):
        selected=(ends>a)&(starts<b);dt=np.maximum(0,np.minimum(ends,b)-np.maximum(starts,a))/1000
        if not selected.any():return dict(value=None,reason='empty-fixed-clip')
        if not known[selected].all():return dict(value=None,reason='unresolved-local-context')
        es=[e for e in events if a<=e['timeMs']<b]
        if any(not e['observed'] for e in es):return dict(value=None,reason='unresolved-supported-run')
        if variant.endswith('-time'):value=tail(frame_values[selected],dt[selected],spec['tailFraction'],spec['minimumSupportSeconds'])
        else:value=tail([e['value'] for e in es],np.ones(len(es)),parameters['tailFraction'],parameters['minimumSupportActions'])
        return dict(value=value,reason=None,opportunities=len(es),contactIds=sorted({c for e in es for c in e['contactIds']}))
    whole=aggregate(-float('inf'),float('inf'))
    return dict(version=VERSION,variant=variant,parameters=parameters,events=events,missingPressProvenance=missing,
        known=known.tolist(),frameValues=frame_values.tolist(),whole=whole,aggregate=aggregate)
