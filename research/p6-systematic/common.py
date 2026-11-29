"""P6 offline dependencies and explicit frozen-development input boundary."""
from pathlib import Path
import sys, os, time, copy, csv, json
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'research/p5-pruned-candidate'))
import pruned as p5
s, f, ind, r = p5.s, p5.f, p5.ind, p5.r
OUT = ROOT/'runs/p6-systematic'
P5 = ROOT/'runs/p5-pruned-candidate'
GROUPS, RADAR, LABELS = r.GROUPS, r.RADAR, r.LABELS

def setup():
    rows, parent = p5.p4.setup()
    assert [q['id'] for q in rows] == s.read(P5/'protocol.json')['ids']
    assert sum(q['community'] is not None for q in rows) == 156
    assert sum(q['community'] is not None and q['community'] >= 11 for q in rows) == 18
    p5.VARIANTS.update(s.read(P5/'variants.json'))
    p5.configure()
    return rows, parent

def inputs(features, ids, train):
    return p5.inputs(features, ids, train, 'unregularized')

def write(name, value):
    s.write(OUT/name, value)

def csvwrite(name, rows):
    if not rows:
        return
    (OUT/name).parent.mkdir(parents=True, exist_ok=True)
    with (OUT/name).open('w') as stream:
        w = csv.DictWriter(stream, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)

def table(headers, rows):
    return ['| '+' | '.join(headers)+' |', '|'+'|'.join(['---']*len(headers))+'|'] + [
        '| '+' | '.join(str(v).replace('|', '/') for v in row)+' |' for row in rows]

def title(row):
    return row['title']+' '+dict(past='PST',present='PRS',future='FTR',beyond='BYD',eternal='ETR',inscribed='INS')[row['id'].split(':')[1]]

def process(stage):
    OUT.mkdir(parents=True, exist_ok=True)
    write('process-'+stage+'.json', dict(pid=os.getpid(), pgid=os.getpgrp(), started=time.time(), command=sys.argv))

def guard():
    s.guard_resources()
    # Effective memory includes finite limits of every visible cgroup ancestor.
    available = int(next(x.split()[1] for x in Path('/proc/meminfo').read_text().splitlines() if x.startswith('MemAvailable:')))*1024
    total = int(next(x.split()[1] for x in Path('/proc/meminfo').read_text().splitlines() if x.startswith('MemTotal:')))*1024
    group = Path('/sys/fs/cgroup')/Path('/proc/self/cgroup').read_text().strip().split('::')[-1].lstrip('/')
    for directory in [group, *group.parents]:
        if not str(directory).startswith('/sys/fs/cgroup'): continue
        limit = directory/'memory.max'; current = directory/'memory.current'
        if limit.exists() and limit.read_text().strip() != 'max':
            cap=int(limit.read_text()); total=min(total,cap)
            if current.exists(): available=min(available,cap-int(current.read_text()))
    if available < max(2*1024**3, .15*total):
        raise RuntimeError('P6 resource floor reached; do not restart without checking process tree')

def frames(cid):
    with np.load(r.p2.OUT/'frames'/(cid.replace(':','--')+'.npz')) as z:
        old={k:z[k] for k in z.files}
    with np.load(ROOT/'runs/p3-axis-rebuild/frames'/(cid.replace(':','--')+'.npz')) as z:
        tech={str(k):z['x'][:,i] for i,k in enumerate(z['keys']) if str(k) in ('tech_side','tech_crowd')}
    return old, tech
