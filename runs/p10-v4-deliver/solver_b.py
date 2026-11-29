"""P10 label-free probes and bounded native replay; no parameter scans.

Native children receive only AFF, actual contacts and preregistered rules.
"""
from common import *
from bisect import bisect_left,bisect_right
import math,copy,resource
DIR=OUT/'phase1_solver_b'
ENGINE=DIR/'build/analyzer-engine'

def position(c,t):
    path=c['path'];ts=[q['timeMs'] for q in path];j=bisect_right(ts,t)
    if j==0:return path[0]['point']
    if j==len(path):return path[-1]['point']
    a,b=path[j-1],path[j];u=(t-a['timeMs'])/(b['timeMs']-a['timeMs'])
    return [x+u*(y-x) for x,y in zip(a['point'],b['point'])]
def distance(a,b):return math.hypot(a[0]-b[0],a[1]-b[1])

def probes(plan,source):
    contacts=sorted(plan['contacts'],key=lambda c:(c['startMs'],c['id']))
    by={h:[c for c in contacts if c['finger'][0]==h] for h in 'LR'}
    hand_times={h:[c['startMs'] for c in by[h]] for h in 'LR'}
    last={};fast=0;idle=[];near=[];large=0;foldbacks=0;events=[]
    arcs=[o for o in source['objects'] if o['kind']=='arc' and not o.get('auxiliary')]
    # Conservative blocker exclusion: no live colored Arc in the entire event
    # window. This deliberately undercounts rather than asserting dye legality.
    for c in contacts:
        if c['pressSource'] is None:continue
        f=c['finger'];h=f[0];other='R' if h=='L' else 'L';t=c['startMs'];xy=position(c,t);events.append((t,h,xy,c['id']))
        previous=last.get(f);last[f]=c
        if previous is None:continue
        dt=t-previous['startMs']
        if not 0<dt<130:continue
        fast+=1;a=previous['endMs'];b=c['endMs'];op=by[other];k=bisect_right(hand_times[other],t)-1
        prev=op[k] if k>=0 else None
        reach=distance(position(prev,prev['endMs']),xy) if prev else 0.
        free=all(q['endMs']<=a+1e-7 or q['startMs']>=b-1e-7 for q in op)
        blockers=any(o['timeMs']<=b+8 and o['endMs']>=a-8 for o in arcs)
        available=t-(prev['endMs'] if prev else a)
        reachable=reach<=1.25 and (reach<1e-10 or available>0 and reach/(available/1000)<=8.)
        row=dict(previous=previous['id'],contact=c['id'],timeMs=t,dtMs=dt,hand=h,point=xy,otherReach=reach,availableMs=available)
        if free and reachable and not blockers:idle.append(row)
        if distance(position(previous,previous['startMs']),xy)<.15 and reach>.65:near.append(row)
    for i,(t,h,xy,cid) in enumerate(events):
        if i and h!=events[i-1][1] and 0<t-events[i-1][0]<130 and distance(xy,events[i-1][2])>.65:large+=1
        if i>=2 and h==events[i-2][1] and h!=events[i-1][1] and t-events[i-2][0]<260 and distance(xy,events[i-1][2])>.65 and distance(xy,events[i-2][2])<.15:foldbacks+=1
    # Crossing duty among times with both hands physically down; no invented
    # airborne position or visual-rate gate.
    start=min((c['startMs'] for c in contacts),default=0);end=max((c['endMs'] for c in contacts),default=0)
    times=np.arange(start,end+1,25.);pos={};active={}
    for h in 'LR':
        xs=np.full(len(times),np.nan)
        for c in by[h]:
            if c['finger']!=h+'.index':continue
            ix=np.flatnonzero((times>=c['startMs'])&(times<=c['endMs']))
            if len(ix):xs[ix]=np.interp(times[ix],[p['timeMs'] for p in c['path']],[p['point'][0] for p in c['path']])
        pos[h]=xs;active[h]=np.isfinite(xs)
    both=active['L']&active['R'];cross=both&(pos['L']>pos['R']+.05)
    return dict(fastRepeatCount=fast,idlePseudoJackCount=len(idle),idlePseudoJackRate=len(idle)/fast if fast else 0.,actionCount=len(events),largeCrossHandCount=large,foldbackCount=foldbacks,crossingSamples=int(cross.sum()),bothDownSamples=int(both.sum()),crossingDuty=float(cross.sum()/max(1,both.sum())),trueNearJackCount=len(near),idleEvents=idle,trueNearJackEvents=near)

def replay_pass(plan):
    r=plan['report'];return r['status']=='valid' and r['coverage']>=1.-1e-12 and not r['issues'] and not r['sourceIssues'] and not r['timelineAudit']['ambiguities'] and plan.get('fingerPolicy',{}).get('fingerScopeSupported',False)

def native(command,row,plan,profile,tag):
    temp=DIR/'scratch';temp.mkdir(exist_ok=True);inp=temp/'plan.json';out=temp/'result.json';err=temp/'stderr.log'
    # Keep only replay-relevant input, not nested historical alternatives.
    payload={k:plan[k] for k in ('format','contacts','timeOriginMs') if k in plan}
    write(inp,payload);env=dict(os.environ,ARCAEA_RULES_DIR=str(DIR/'profiles'/profile))
    cmd=[str(ENGINE),command,str(Path(row['folder'])/'chart.aff'),str(inp)]
    def limits():
        resource.setrlimit(resource.RLIMIT_CORE,(0,0));resource.setrlimit(resource.RLIMIT_FSIZE,(64*1024**2,64*1024**2));resource.setrlimit(resource.RLIMIT_AS,(3*1024**3,3*1024**3))
    started=time.monotonic()
    with out.open('w') as output,err.open('w') as errors:
        p=subprocess.Popen(cmd,stdout=output,stderr=errors,env=env,start_new_session=True,preexec_fn=limits)
        registration=dict(pid=p.pid,pgid=p.pid,startTicks=process_start_ticks(p.pid),ownerPid=os.getpid(),ownerStartTicks=process_start_ticks(os.getpid()),active=True,started=time.time(),command=cmd,tag=tag)
        write(DIR/'active-native.json',registration)
        try:code=p.wait(timeout=180)
        except BaseException:
            os.killpg(p.pid,signal.SIGTERM)
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
            write(DIR/'active-native.json',dict(registration,active=False,ended=time.time()))
            raise
        write(DIR/'active-native.json',dict(registration,active=False,ended=time.time()))
    if code:raise RuntimeError(f'Native exit {code}: {tag}; no automatic retry')
    result=read(out);return result,time.monotonic()-started
