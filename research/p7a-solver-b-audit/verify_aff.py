"""Revalidate all original AFF targets, including snapshot symlinks outside repo."""
from audit import *
ids=read(ROOT/'runs/p5-pruned-candidate/protocol.json')['ids'];result=[]
for i,cid in enumerate(ids):
    if i%50==0:guard()
    folder=SNAP/cid.replace(':','--');path=folder/'chart.aff';events=parse_aff(path.read_text());raw=raw_objects(events);s=read(folder/'source.json.gz');objects=[q for q in s['objects'] if not q['auxiliary']]
    assert len(raw)==len(objects)
    for a,b in zip(raw,objects):
        assert a['sourceIndex']==b['sourceIndex'] and a['kind']==b['kind'] and abs(a['timeMs']-b['timeMs']-s['timeOriginMs'])<1e-6
        assert abs(a['endMs']-b['endMs']-s['timeOriginMs'])<1e-6
        if a['kind']!='sky':assert np.linalg.norm(np.asarray(a['point'])-b['point'])<1e-8
    result.append(dict(id=cid,aff_path=str(path.resolve()),raw_source_objects=len(raw),matched=True))
write('raw_aff_revalidation.json',dict(charts=result,count=len(result),contentHashesUsed=False))
write('aff_read_write_audit.json',dict(reads=READS,writes=sorted(set(WRITES))))
print('raw AFF semantic revalidation',len(result),'charts')
