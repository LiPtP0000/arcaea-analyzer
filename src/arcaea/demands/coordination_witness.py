"""Counterfactual event-geometry audit on copied paths, without solving B.

This is a measurement study, not a complete definition of coordination.
The continuous relative-velocity proxy and crossing state are kept fixed so
the only changed factor is which known position an event observes.
"""
import numpy as np

VERSION='fixed-path-coordination-geometry/1'
PARAMETERS=dict(eventRecencyMs=300.,velocityHalfWindowMs=10.,velocityDenominatorFloor=.1,
                relativeVelocityWeight=.5,relativeVelocitySaturation=1.)


def position(contact,time):
    ts=np.asarray([p['timeMs'] for p in contact['path']])
    ps=np.asarray([p['point'] for p in contact['path']])
    return np.asarray([np.interp(time,ts,ps[:,k]) for k in range(2)])


def series(plan,starts,ends,parameters,geometry):
    if geometry not in ('contact-start','current-time'):raise ValueError('Unknown event geometry')
    starts=np.asarray(starts);ends=np.asarray(ends);mid=(starts+ends)/2;n=len(mid)
    count=np.zeros((n,2));points=np.zeros((n,2,2));vel=np.zeros((n,2,2));contacts=plan['contacts']
    for c in contacts:
        h=0 if c['finger'].startswith('L.') else 1
        ids=np.flatnonzero((mid>=c['startMs'])&(mid<c['endMs']))
        ts=np.asarray([p['timeMs'] for p in c['path']]);ps=np.asarray([p['point'] for p in c['path']])
        if not len(ts):continue
        for k in range(2):
            points[ids,h,k]+=np.interp(mid[ids],ts,ps[:,k])
            half=parameters['velocityHalfWindowMs']
            vel[ids,h,k]+=(np.interp(mid[ids]+half,ts,ps[:,k])-np.interp(mid[ids]-half,ts,ps[:,k]))/(2*half/1000)
        count[ids,h]+=1
    points=np.divide(points,count[:,:,None],out=np.zeros_like(points),where=count[:,:,None]>0)
    both=(count[:,0]>0)&(count[:,1]>0);cross=np.maximum(0,points[:,0,0]-points[:,1,0])
    norm=np.linalg.norm(vel,axis=2)
    relative=np.linalg.norm(vel[:,0]-vel[:,1],axis=1)/(norm.sum(1)+parameters['velocityDenominatorFloor'])
    continuous=both*(cross+parameters['relativeVelocityWeight']*relative*np.minimum(parameters['relativeVelocitySaturation'],np.minimum(norm[:,0],norm[:,1])))
    result=continuous.copy();last=[None,None];previous_cross=0.;events=[]
    for c in sorted(contacts,key=lambda c:c['startMs']):
        h=0 if c['finger'].startswith('L.') else 1;last[h]=c;t=c['startMs']
        if last[1-h] is None or t-last[1-h]['endMs']>parameters['eventRecencyMs']:continue
        if geometry=='contact-start':p=[np.asarray(v['path'][0]['point']) for v in last]
        else:p=[position(v,min(t,v['endMs'])) for v in last]
        crossed=max(0.,p[0][0]-p[1][0]);value=crossed+abs(crossed-previous_cross)
        ix=int(np.clip(np.searchsorted(ends,t,side='right'),0,n-1));result[ix]=max(result[ix],value)
        events.append(dict(frame=ix,timeMs=float(t),contactIds=[v['id'] for v in last],points=[v.tolist() for v in p],
                           crossed=float(crossed),previousCross=float(previous_cross),value=float(value),
                           otherContactAlreadyReleased=bool(t>last[1-h]['endMs'])))
        previous_cross=crossed
    return dict(values=result,continuous=continuous,events=events)
