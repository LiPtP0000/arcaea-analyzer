"""P9 isolated experiment utilities. All writes stay below this run directory."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[key]='1'
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import gzip, subprocess, signal, time
ROOT=Path(__file__).resolve().parents[2]
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'src'))
from arcaea.common import json_codec as json
import numpy as np
from scipy.stats import spearmanr
GROUPS=['density','bonus','burst','endurance','aim','technique','arc','coordination','rhythm','visual']
BENCHMARKS=['testify:beyond','tempestissimo:beyond','extradimensional:eternal','designant:future','sayonarahatsukoi:future','vexaria:future','invertedworld:eternal','nullapophenia:future','gengaozo:future','redandblue:beyond']
def read(path):
    path=Path(path)
    with (gzip.open(path,'rt') if path.suffix=='.gz' else path.open()) as f:return json.load(f)
def write(path,value):
    path=Path(path).resolve();assert path.is_relative_to(OUT)
    path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_name(path.name+'.partial')
    body=json.dumps(value,ensure_ascii=False,allow_nan=False,indent=None if path.suffix=='.gz' else 2)+'\n'
    if path.suffix=='.gz':
        with gzip.open(temp,'wt') as f:f.write(body)
    else:temp.write_text(body)
    temp.replace(path)
def group_for(key):
    if key in ('input_rate','occupation_two'):return 'density'
    for prefix,group in [('bonus','bonus'),('multi','bonus'),('tech','technique'),('visual','visual'),('arc','arc'),('coord','coordination'),('rhythm','rhythm'),('aim','aim')]:
        if key.startswith(prefix):return group
    return {'burst_same_finger':'burst'}.get(key,key)
def guard():
    info={q.split(':')[0]:int(q.split()[1])*1024 for q in Path('/proc/meminfo').read_text().splitlines() if q.startswith(('MemTotal:','MemAvailable:','SwapTotal:','SwapFree:'))}
    available,total=info['MemAvailable'],info['MemTotal']
    cg=Path('/sys/fs/cgroup')/Path('/proc/self/cgroup').read_text().strip().split('::')[-1].lstrip('/')
    for directory in [cg,*cg.parents]:
        if not str(directory).startswith('/sys/fs/cgroup'):continue
        limit,current=directory/'memory.max',directory/'memory.current'
        if limit.exists() and limit.read_text().strip()!='max':
            cap=int(limit.read_text());total=min(total,cap)
            if current.exists():available=min(available,cap-int(current.read_text()))
    assert available>=max(2*1024**3,.15*total),'WSL memory floor'
    assert not info['SwapTotal'] or 1-info['SwapFree']/info['SwapTotal']<.9,'WSL swap floor'
def terminate_tree(process):
    # Native replay workers may own separate sessions. Capture descendants
    # before terminating parents, and terminate only this task's groups.
    parents={}
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():continue
        try:
            fields=(path/'stat').read_text().rsplit(')',1)[1].split();parents[int(path.name)]=int(fields[1])
        except (OSError,ValueError,IndexError):pass
    descendants={process.pid};changed=True
    while changed:
        added={pid for pid,parent in parents.items() if parent in descendants}-descendants
        changed=bool(added);descendants.update(added)
    groups=set()
    for pid in descendants:
        try:groups.add(os.getpgid(pid))
        except ProcessLookupError:pass
    groups.discard(os.getpgrp())
    for pgid in groups:
        try:os.killpg(pgid,signal.SIGTERM)
        except ProcessLookupError:pass
    try:process.wait(timeout=5)
    except subprocess.TimeoutExpired:pass
    for pgid in groups:
        try:os.killpg(pgid,signal.SIGKILL)
        except ProcessLookupError:pass
    process.wait()
def process_start_ticks(pid):
    try:return int((Path('/proc')/str(pid)/'stat').read_text().rsplit(')',1)[1].split()[19])
    except (OSError,ValueError,IndexError):return None
def cleanup_registered_native(owner_pid,owner_ticks):
    registry=OUT/'phase1_solver_b/active-native.json'
    if not registry.exists():return False
    r=read(registry)
    if not r.get('active') or r.get('ownerPid')!=owner_pid or r.get('ownerStartTicks')!=owner_ticks:return False
    pid=r['pid'];ticks=r.get('startTicks')
    if ticks is None or process_start_ticks(pid)!=ticks:return False
    command=(Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0')[0].decode()
    if command!=r['command'][0] or not Path(command).resolve().is_relative_to(OUT):raise RuntimeError('Owned native PID identity mismatch; manual review required')
    pgid=os.getpgid(pid);assert pgid==r['pgid'] and pgid!=os.getpgrp()
    os.killpg(pgid,signal.SIGTERM);deadline=time.monotonic()+5
    while process_start_ticks(pid)==ticks and time.monotonic()<deadline:time.sleep(.05)
    if process_start_ticks(pid)==ticks:
        try:os.killpg(pgid,signal.SIGKILL)
        except ProcessLookupError:pass
    write(OUT/'audits/owned-native-cleanup.json',dict(ownerPid=owner_pid,pid=pid,pgid=pgid,startTicks=ticks,reason='Registered native survived its worker'))
    return True
def child(args,log,env=None):
    guard();command=[sys.executable,'-s','-B','-X','faulthandler',*map(str,args)]
    log=Path(log);log.parent.mkdir(parents=True,exist_ok=True)
    if (Path(args[0]).name=='extract_b1.py' or len(args)>1 and Path(args[0]).name in ('evaluate.py','audit_legacy_folds.py') and args[1]=='run'):
        progress=OUT/'progress.log'
        if progress.is_symlink():progress.unlink()
        if not progress.exists():progress.symlink_to(log.resolve().relative_to(OUT))
    with log.open('w') as f:
        p=subprocess.Popen(command,stdout=f,stderr=subprocess.STDOUT,start_new_session=True,env=env)
        owner_ticks=process_start_ticks(p.pid)
        write(OUT/'active-process.json',dict(pid=p.pid,pgid=p.pid,started=time.time(),command=command,log=str(log)))
        try:
            while True:
                try:code=p.wait(timeout=20);break
                except subprocess.TimeoutExpired:
                    guard();assert log.stat().st_size<8*1024**2,'log budget'
        except BaseException:
            terminate_tree(p)
            cleanup_registered_native(p.pid,owner_ticks)
            raise
    leftover=cleanup_registered_native(p.pid,owner_ticks)
    if leftover:raise RuntimeError(f'Worker left a native process; cleaned and stopped: {log}')
    if code:raise RuntimeError(f'Child exit {code}: {log}; no automatic retry')
def metrics(rows,p):
    p=np.asarray(p);y=np.array([r['community'] if r['community'] is not None else r['official'] for r in rows]);e=p-y
    cm=np.array([r['community'] is not None for r in rows]);out={}
    masks={'all':np.ones(len(rows),bool),'community':cm,'officialOnly':~cm,'<9':y<9,'9–9.9':(y>=9)&(y<10),'10–10.6':(y>=10)&(y<10.7),'10.7–10.9':(y>=10.7)&(y<11),'≥11':y>=11}
    for name,m in masks.items():
        a=e[m];yy=y[m];pp=p[m]
        out[name]=dict(n=int(m.sum()),mae=float(abs(a).mean()),rmse=float(np.sqrt((a*a).mean())),bias=float(a.mean()),p95=float(np.quantile(abs(a),.95)),extremeCount=int((abs(a)>.43).sum()),range=float(np.ptp(a)),spearman=float(spearmanr(pp,yy).statistic) if np.ptp(pp)>0 and np.ptp(yy)>0 else None) if m.any() else dict(n=0)
    out['communityRange']=float(np.ptp(e[cm]))
    return out
