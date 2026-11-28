"""Source-target positioning and disjoint continuous Arc-control intervals.

This A measurement reproduces the frozen Source target geometry. It never
changes Source acceptance, B search, execution contacts or execution costs.
"""
from collections import defaultdict
import math
import numpy as np
from arcaea.aff.transforms import parse_text
from arcaea.demands.independent import _arc_points,tail
from arcaea.demands.aim_witness import SPEC

VERSION='source-obligation-entry-control/3'
PARAMETERS=dict(SPEC,geometryTolerance=1e-7,velocityHalfMs=10.,accelerationHalfMs=20.,
                targetWidth=.5,normalAccelerationWeight=.15,minimumSupportActions=8.,
                tailFraction=.2,minimumSupportSeconds=4.,joinBoundaryMsTolerance=1e-7)


class SourceGeometry:
    """Read the AFF timing primitive used by the frozen Source::target."""
    def __init__(self,source,text,parameters):
        self.source=source;self.parameters=parameters;self.objects={o['id']:o for o in source['objects']};self.timings=defaultdict(list);self.spans={};origin=source.get('timeOriginMs',0.);counter=0
        def walk(nodes,group=0):
            nonlocal counter
            for node in nodes:
                if node['kind']=='timinggroup':counter+=1;walk(node['nodes'],counter)
                elif node['kind']=='timing':self.timings[group].append((float(node['args'][0])-origin,float(node['args'][1])))
        walk(parse_text(text)['nodes'])
        for group,rows in list(self.timings.items()):
            rows.sort(key=lambda x:x[0]);primitive=0.;result=[]
            for i,(t,bpm) in enumerate(rows):
                if i:primitive+=(t-rows[i-1][0])*rows[i-1][1]
                result.append((t,bpm,primitive))
            self.timings[group]=np.asarray(result,float)

    def timing(self,group):return self.timings.get(group,self.timings.get(0,np.empty((0,3))))

    def primitive(self,group,time):
        rows=self.timing(group)
        if not len(rows):return 0.
        i=int(np.searchsorted(rows[:,0],time,side='right')-1)
        if i<0:return float(rows[0,2])
        return float(rows[i,2]+(time-rows[i,0])*rows[i,1])

    def authored_times(self,obj):
        rows=self.timing(obj['group']);a,b=obj['timeMs'],obj['endMs']
        return np.unique(np.r_[a,rows[(rows[:,0]>a)&(rows[:,0]<b),0] if len(rows) else [],b])

    def present(self,obj,time):
        if obj['kind'] in ('tap','sky'):return True
        if obj['id'] not in self.spans:
            values=[self.primitive(obj['group'],t) for t in self.authored_times(obj)];self.spans[obj['id']]=(min(values),max(values))
        lo,hi=self.spans[obj['id']];v=self.primitive(obj['group'],time);eps=self.parameters['geometryTolerance']
        return lo-eps<=v<=hi+eps

    def target(self,obj,time):
        if obj['kind'] not in ('arc','auxiliary'):return np.asarray(obj['point'],float)
        a,b=obj['timeMs'],obj['endMs']
        if a<=time<=b:return _arc_points(obj,np.asarray([time]))[0]
        value=self.primitive(obj['group'],time);times=self.authored_times(obj);eps=self.parameters['geometryTolerance'];mapped=float(np.clip(time,a,b))
        for x,y in zip(times[:-1],times[1:]):
            px,py=self.primitive(obj['group'],x),self.primitive(obj['group'],y)
            if min(px,py)-eps<=value<=max(px,py)+eps:
                mapped=float(np.clip(time,x,y)) if abs(py-px)<eps else x+(y-x)*(value-px)/(py-px);break
        return _arc_points(obj,np.asarray([mapped]))[0]

    def region(self,obj,time):
        p=self.parameters;kind=obj['kind']
        if not self.present(obj,time):return None
        if kind in ('tap','hold'):
            x=obj['point'][0];return np.asarray([x-p['groundHalfWidth'],x+p['groundHalfWidth'],-math.inf,p['groundTop']])
        if kind not in ('arc','sky','auxiliary'):return None
        x,y=self.target(obj,time);rx=p['skyHalfX']*(obj.get('width',1.) if kind=='sky' else 1.);ry=p['skyHalfY']
        top=math.inf if y<=p['skyLine'] and y+ry>=p['skyLine'] else y+ry
        return np.asarray([x-rx,x+rx,y-ry,top])

    def intersection(self,sources,time):
        r=np.asarray([-math.inf,math.inf,-math.inf,math.inf])
        for source in sources:
            obj=self.objects.get(source);next_=self.region(obj,time) if obj else None
            if next_ is None:return None
            r=np.asarray([max(r[0],next_[0]),min(r[1],next_[1]),max(r[2],next_[2]),min(r[3],next_[3])])
        return r if r[0]<=r[1] and r[2]<=r[3] else None

    def reference(self,sources,time):
        bounds=self.intersection(sources,time)
        if bounds is None:return None
        authored=np.mean([self.target(self.objects[s],time) for s in sources],axis=0)
        return np.asarray([(bounds[2*k]+bounds[2*k+1])/2 if math.isfinite(bounds[2*k]) and math.isfinite(bounds[2*k+1]) else np.clip(authored[k],bounds[2*k],bounds[2*k+1]) for k in (0,1)])


def point(contact,time):
    ts=np.asarray([p['timeMs'] for p in contact['path']]);ps=np.asarray([p['point'] for p in contact['path']])
    return np.asarray([np.interp(time,ts,ps[:,k]) for k in range(2)])


def entry_load(previous,bounds,seconds,parameters):
    """Distance to the closed Source envelope, with exact ray-chord width.

    Ground strict-edge distance is an infimum. Required movement remains
    positive for vertical travel even when longitudinal precision is unbounded.
    """
    nearest=np.asarray([np.clip(previous[0],bounds[0],bounds[1]),np.clip(previous[1],bounds[2],bounds[3])]);delta=nearest-np.asarray(previous);distance=float(np.linalg.norm(delta))
    if distance<=1e-12:return dict(requiredDistance=0.,directionalWidth=None,movement=0.,precision=0.,value=0.,actualSeconds=seconds,nearest=nearest.tolist())
    if seconds<=0:return None
    direction=delta/distance;lengths=[]
    for k in (0,1):
        if direction[k]>1e-12:lengths.append((bounds[2*k+1]-nearest[k])/direction[k])
        elif direction[k]<-1e-12:lengths.append((bounds[2*k]-nearest[k])/direction[k])
    width=min(lengths,default=math.inf)
    if width<=0:return None
    available=max(parameters['timeFloor'],seconds);movement=distance/parameters['movementReference']/available;precision=math.log2(1+distance/width)/available if math.isfinite(width) else 0.
    return dict(requiredDistance=distance,directionalWidth=float(width) if math.isfinite(width) else None,movement=movement,precision=precision,value=movement+precision,actualSeconds=seconds,nearest=nearest.tolist())


def preferred_load(previous,bounds,preferred,seconds,parameters):
    """A max-margin reference pose, not the geometric movement lower bound.

    Finite rectangle coordinates use its midpoint; unbounded coordinates use
    the authored Source reference projected into the permitted interval.
    Effective width is the full line chord through this reference pose.
    """
    target=np.asarray([(bounds[2*k]+bounds[2*k+1])/2 if math.isfinite(bounds[2*k]) and math.isfinite(bounds[2*k+1]) else np.clip(preferred[k],bounds[2*k],bounds[2*k+1]) for k in (0,1)])
    delta=target-np.asarray(previous);distance=float(np.linalg.norm(delta))
    if distance<=1e-12:return dict(preferredDistance=0.,directionalWidth=None,movement=0.,precision=0.,value=0.,actualSeconds=seconds,preferredPoint=target.tolist())
    if seconds<=0:return None
    direction=delta/distance;forward=[];backward=[]
    for k in (0,1):
        if direction[k]>1e-12:forward.append((bounds[2*k+1]-target[k])/direction[k]);backward.append((target[k]-bounds[2*k])/direction[k])
        elif direction[k]<-1e-12:forward.append((bounds[2*k]-target[k])/direction[k]);backward.append((target[k]-bounds[2*k+1])/direction[k])
    width=min(forward,default=math.inf)+min(backward,default=math.inf)
    if width<=0:return None
    available=max(parameters['timeFloor'],seconds);movement=distance/parameters['movementReference']/available;precision=math.log2(1+distance/width)/available if math.isfinite(width) else 0.
    return dict(preferredDistance=distance,directionalWidth=float(width) if math.isfinite(width) else None,movement=movement,precision=precision,value=movement+precision,actualSeconds=seconds,preferredPoint=target.tolist())


def measure(source,plan,text,local,parameters):
    geometry=SourceGeometry(source,text,parameters);bad=set(local.get('invalidContacts',[]));usable=[c for c in plan['contacts'] if c['id'] not in bad];contacts={c['id']:c for c in usable};objects=geometry.objects;hits=defaultdict(list);origin=source.get('timeOriginMs',0.)
    dirty=local['dirtyIntervals'];unknown=local['unlocalized'];evidence=local['evidence'];starts=np.asarray([e['startMs']-origin for e in evidence]);ends=np.asarray([e['endMs']-origin for e in evidence]);known=np.asarray([e['values']['aim'] is not None for e in evidence]);n=len(known)
    parent={k:k for k in objects}
    def find(k):
        while parent[k]!=k:parent[k]=parent[parent[k]];k=parent[k]
        return k
    for edge in source.get('connections',[]):
        if edge['from'] in parent and edge['to'] in parent:parent[find(edge['to'])]=find(edge['from'])
    for h in plan['report'].get('judgmentHits',[]):hits[h['contact']].append(h)
    groups={};validation=[]
    for c in usable:
        rows=[]
        for h in sorted(hits[c['id']],key=lambda x:x['timeMs']):
            if rows and abs(rows[-1]['timeMs']-h['timeMs'])<1e-7:rows[-1]['hits'].append(h)
            else:rows.append(dict(timeMs=h['timeMs'],hits=[h]))
        for g in rows:
            g['sourceIds']=sorted({h['source'] for h in g['hits']});g['judgmentIds']=[h['judgment'] for h in g['hits']];g['arcOnly']=all(objects.get(s,{}).get('kind')=='arc' for s in g['sourceIds']);g['domains']={find(s) for s in g['sourceIds'] if s in objects and objects[s]['kind']=='arc'}
            bounds=geometry.intersection(g['sourceIds'],g['timeMs']);p=point(c,g['timeMs']);eps=parameters['geometryTolerance']
            g['acceptedGeometry']=bounds is not None and bounds[0]-eps<=p[0]<=bounds[1]+eps and bounds[2]-eps<=p[1]<=bounds[3]+eps
            if not g['acceptedGeometry']:validation.append(dict(contact=c['id'],timeMs=g['timeMs']+origin,sources=g['sourceIds'],reason='saved-hit-not-in-frozen-source-envelope'))
        groups[c['id']]=rows
    for failure in validation:
        t=failure['timeMs']-origin;known&=~((starts<t+2000)&(ends>t-2000))
    def observed(a,b):
        lo,hi=min(a,b),max(a,b);selected=(starts<=hi)&(ends>lo);ix=int(np.clip(np.searchsorted(ends,b,side='right'),0,n-1))
        return not unknown and bool(known[ix] and known[selected].all()) and not any(lo<=d['endMs'] and hi>=d['startMs'] for d in dirty)
    contact_entries=[];partition_entries=[];spans=[];by_finger=defaultdict(list)
    for c in usable:by_finger[c['finger']].append(c)
    def make_entry(previous,current,prior,goal,kind):
        a=prior['timeMs'];b=goal['timeMs'];bounds=geometry.intersection(goal['sourceIds'],b);position=point(previous,a);seconds=(b-a)/1000
        load=entry_load(position,bounds,seconds,parameters) if bounds is not None else None
        previous_sources=prior.get('sourceIds',[]);previous_time=a
        if not previous_sources and previous['id'] in groups and groups[previous['id']]:
            last=groups[previous['id']][-1];previous_sources=last['sourceIds'];previous_time=last['timeMs']
        reference=geometry.reference(goal['sourceIds'],b) if bounds is not None else None
        previous_reference=geometry.reference(previous_sources,previous_time) if previous_sources else None
        preferred=preferred_load(previous_reference,bounds,reference,seconds,parameters) if bounds is not None and previous_reference is not None else None
        return dict(startMs=a+origin,endMs=b+origin,previousContact=previous['id'],contact=current['id'],previousContactIds=previous.get('rawContactIds',[previous['id']]),contactIds=current.get('rawContactIds',[current['id']]),previousSources=previous_sources,previousSourceTimeMs=previous_time+origin,previousPreferredPoint=previous_reference.tolist() if previous_reference is not None else None,sourceIds=goal['sourceIds'],judgmentIds=goal['judgmentIds'],
            bounds=[float(v) if math.isfinite(v) else None for v in bounds] if bounds is not None else None,kind=kind,
            observed=bool(observed(a,b) and goal['acceptedGeometry'] and load is not None),load=load,preferredLoad=preferred)
    phase_contacts=[]
    for finger,cs in by_finger.items():
        cs.sort(key=lambda c:c['startMs'])
        for index,c in enumerate(cs):
            gs=groups[c['id']]
            if index and gs:
                previous=cs[index-1]
                contact_entries.append(make_entry(previous,c,dict(timeMs=previous['endMs']),gs[0],'contact-release-to-consumption'))
        actors=[];actor_groups={}
        for c in cs:
            path=[dict(timeMs=c['startMs'],point=point(c,c['startMs']).tolist())]+[p for p in c['path'] if c['startMs']<p['timeMs']<c['endMs']]+[dict(timeMs=c['endMs'],point=point(c,c['endMs']).tolist())]
            join=bool(actors and abs(actors[-1]['endMs']-c['startMs'])<=parameters['joinBoundaryMsTolerance'] and c.get('pressSource') is None and
                      np.linalg.norm(point(actors[-1],actors[-1]['endMs'])-point(c,c['startMs']))<=parameters['geometryTolerance'])
            if join:
                actor=actors[-1];actor['endMs']=c['endMs'];actor['path']+=path;actor['rawContactIds'].append(c['id']);actor_groups[actor['id']]+=groups[c['id']]
            else:
                actor=dict(c,id=f'phase-{finger}-{len(actors)}',path=path,rawContactIds=[c['id']]);actors.append(actor);actor_groups[actor['id']]=list(groups[c['id']])
        last_group=None;last_contact=None
        for c in actors:
            contacts[c['id']]=c;phase_contacts.append(dict(id=c['id'],rawContactIds=c['rawContactIds'],startMs=c['startMs']+origin,endMs=c['endMs']+origin));gs=[]
            for group in sorted(actor_groups[c['id']],key=lambda g:g['timeMs']):
                if gs and abs(gs[-1]['timeMs']-group['timeMs'])<1e-7:
                    old=gs[-1];gs[-1]=dict(old,sourceIds=sorted(set(old['sourceIds'])|set(group['sourceIds'])),judgmentIds=old['judgmentIds']+group['judgmentIds'],
                        arcOnly=old['arcOnly'] and group['arcOnly'],domains=old['domains']|group['domains'],acceptedGeometry=old['acceptedGeometry'] and group['acceptedGeometry'])
                else:gs.append(group)
            for g in gs:
                if last_group is not None:
                    continuous=(last_contact['id']==c['id'] and last_group['arcOnly'] and g['arcOnly'] and bool(last_group['domains']&g['domains']))
                    same_hold=(last_contact['id']==c['id'] and last_group['sourceIds']==g['sourceIds'] and all(objects[s]['kind']=='hold' for s in g['sourceIds']))
                    if continuous:
                        a,b=last_group['timeMs'],g['timeMs']
                        if b>a:
                            if spans and spans[-1]['contact']==c['id'] and abs(spans[-1]['endMs']-a-origin)<1e-7:spans[-1]['endMs']=b+origin;spans[-1]['sourceIds']=sorted(set(spans[-1]['sourceIds'])|set(g['sourceIds']))
                            else:spans.append(dict(startMs=a+origin,endMs=b+origin,contact=c['id'],sourceIds=sorted(set(last_group['sourceIds'])|set(g['sourceIds']))))
                    elif not same_hold:partition_entries.append(make_entry(last_contact,c,last_group,g,'source-obligation-transition'))
                last_group=g;last_contact=c
    arc=np.zeros(n);arc_known=known.copy();arc_ledger=[]
    for span in spans:
        c=contacts[span['contact']];a,b=span['startMs']-origin,span['endMs']-origin
        for i in np.flatnonzero((starts<b)&(ends>a)):
            lo=max(a,starts[i]);hi=min(b,ends[i]);t=(lo+hi)/2;left=max(a,t-parameters['velocityHalfMs']);right=min(b,t+parameters['velocityHalfMs']);p=point(c,t)
            v=(point(c,right)-point(c,left))/max(1e-12,(right-left)/1000)
            l=max(a,t-parameters['accelerationHalfMs']);r=min(b,t+parameters['accelerationHalfMs']);dl=(t-l)/1000;dr=(r-t)/1000
            acc=2*((point(c,r)-p)/dr-(p-point(c,l))/dl)/(dl+dr) if dl>1e-12 and dr>1e-12 else np.zeros(2)
            normal=abs(v[0]*acc[1]-v[1]*acc[0])/(np.linalg.norm(v)+1e-9)
            value=math.log2(1+np.linalg.norm(v)/parameters['targetWidth'])+parameters['normalAccelerationWeight']*math.log2(1+normal)
            arc[i]+=value*(hi-lo)/(ends[i]-starts[i]);valid=observed(lo,hi)
            if not valid:arc_known[i]=False
            arc_ledger.append(dict(frame=int(i),startMs=lo+origin,endMs=hi+origin,contact=c['id'],contactIds=c['rawContactIds'],sourceIds=span['sourceIds'],value=float(value),fraction=float((hi-lo)/(ends[i]-starts[i])),observed=valid))
    def aim_clip(entries,a,b,preferred=False):
        selected=(ends+origin>a)&(starts+origin<b)
        if not selected.any() or not known[selected].all():return dict(value=None,reason='unresolved-local-context')
        es=[e for e in entries if a<=e['endMs']<b]
        field='preferredLoad' if preferred else 'load'
        if any(not e['observed'] or e[field] is None for e in es):return dict(value=None,reason='unresolved-source-entry')
        values=[e[field]['value'] for e in es];return dict(value=tail(values,np.ones(len(values)),parameters['tailFraction'],parameters['minimumSupportActions']),reason=None,entries=len(es))
    def arc_clip(a,b):
        dt=np.maximum(0,np.minimum(ends+origin,b)-np.maximum(starts+origin,a))/1000;selected=dt>0
        if not selected.any() or not arc_known[selected].all():return dict(value=None,reason='unresolved-local-control')
        return dict(value=tail(arc[selected],dt[selected],parameters['tailFraction'],parameters['minimumSupportSeconds']),reason=None)
    return dict(version=VERSION,parameters=parameters,contactEntries=contact_entries,partitionEntries=partition_entries,controlSpans=spans,phaseContacts=phase_contacts,arcLedger=arc_ledger,arcValues=arc.tolist(),arcKnown=arc_known.tolist(),geometryFailures=validation,
        contactAim=lambda a,b:aim_clip(contact_entries,a,b),partitionAim=lambda a,b:aim_clip(partition_entries,a,b),
        contactPreferredAim=lambda a,b:aim_clip(contact_entries,a,b,True),partitionPreferredAim=lambda a,b:aim_clip(partition_entries,a,b,True),arc=arc_clip)
