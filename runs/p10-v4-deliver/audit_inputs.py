from common import *
import copy
from arcaea.app.pipeline import native
sys.path.insert(0,str(ROOT/'runs/p8e-release'))
from physical_extract import extract
from arcaea.demands.independent import quality
from arcaea.common.chart_scope import included

def main():
    old=read(ROOT/'runs/designant-preview/preview-inputs.json');new=copy.deepcopy(old)
    new['charts']=[c for c in new['charts'] if included(c['id'])]
    raw=read(ROOT/'runs/p9-v2-ab/phase0_baseline/b0-raw.json.gz');changes={}
    for c in new['charts']:
        cid=c['id'];changes[cid]={}
        for mode,r in c['previews'].items():
            folder=OUT/'designant'/cid.replace(':','--')/mode;folder.mkdir(parents=True,exist_ok=True)
            previous=Path(r['input']);aff=folder/'chart.aff';aff.write_text((previous/'chart.aff').read_text())
            source=native('judgment',aff,work=OUT/'workers')
            plan=native('check',aff,plan=read(previous/'execution.json.gz'),work=OUT/'workers')
            facts=native('aff-reading',aff,work=OUT/'workers')
            q=quality({},plan);assert q['usable'];q.update(missingPlan=False,physicalClean=True,legalityStatus=plan['report']['status'])
            measured=extract(plan,source,facts)
            for name,value in [('source.json.gz',source),('execution.json.gz',plan),('aff-reading.json.gz',facts),('evidence.json.gz',read(previous/'evidence.json.gz'))]:write(folder/name,value)
            r.update(input=str(folder.resolve()),raw=measured['p8d'],quality=q,audit=measured['audit'],sourceJudgments=len(source['judgments']),scoreCount=source['scoreCount'])
            write(folder/'measured.json',r)
            changes[cid][mode]=dict(featureChanges={k:dict(before=raw.get(cid,{}).get(k),after=v) for k,v in r['raw'].items() if raw.get(cid,{}).get(k)!=v},judgments=len(source['judgments']),scoreCount=source['scoreCount'],replayValid=True)
            print('REFRESH',cid,mode,flush=True)
        assert c['previews']['normal']['scoreCount']==c['previews']['anomaly']['scoreCount']
        raw[cid]=c['previews']['normal']['raw']
    rows=read(ROOT/'runs/p9-v2-ab/phase0_baseline/rows.json');splits=read(ROOT/'runs/p9-v2-ab/phase0_baseline/splits_728_3x8.json');ids=[r['id'] for r in rows]
    # Only Future/Beyond Designant are admitted to inputs or previews.
    assert len(rows)==728 and set(ids)<=set(raw)
    for c in new['charts']:
        if c['id'] not in ids:raw.pop(c['id'],None)
    manifest=read(ROOT/'runs/p9-v2-ab/phase1_solver_b/inputs-label-free.json')
    for r in manifest['rows']:
        if r['id'].startswith('designant:'):r['folder']=str((OUT/'designant'/r['id'].replace(':','--')/'normal').resolve())
    write(OUT/'preview-inputs.json',new);write(OUT/'designant-audit.json',changes)
    by_id={c['id']:c for c in new['charts']}
    for r in rows:
        if r['id'] in by_id:r.update(quality=by_id[r['id']]['previews']['normal']['quality'],inputMode='normal')
        else:r['inputMode']='authored'
    write(OUT/'dataset-728.json',rows)
    development={r['id'] for r in read(ROOT/'runs/p8e-release/development-rows.json')}
    tests={r['id'] for r in read(ROOT/'runs/p8e-release/confirm-rows.json')}
    assert len(development)==610 and len(tests)==118 and not development&tests
    keep=[r['id'] in development for r in rows];rows=[r for r in rows if r['id'] in development]
    splits.update(ids=[r['id'] for r in rows],assignments=[[f for f,t in zip(a,keep) if t] for a in splits['assignments']],families={r['id']:r['group'] for r in rows},counts=None,disclosure='Original 610 development OOF; 118 excluded from all fits and candidate selection')
    write(OUT/'test-ids.json',sorted(tests))
    for name,value in [('rows',rows),('splits_610_3x8',splits)]:write(OUT/f'phase0_baseline/{name}.json',value)
    write(OUT/'phase0_baseline/b0-raw.json.gz',raw)
    write(OUT/'phase1_solver_b/inputs-label-free.json',manifest)
    write(OUT/'raw/Base-P10.json.gz',raw);write(OUT/'raw/Ref-P8D-clean.json.gz',raw)
    write(OUT/'raw/Original-P8D.json.gz',read(ROOT/'runs/p9-v2-ab/phase0_baseline/b0-raw.json.gz'))
    spec=dict(read(ROOT/'runs/p9-v2-ab/phase2_model_a/specifications.json')['M1_LOG'],dropOccupation=True)
    write(OUT/'phase2_model_a/specifications.json',{'Base-P10':spec})
    write(OUT/'state.json',dict(phase1='complete baseline input audit; physical candidates not evaluated'))
    write(OUT/'phase1_solver_b/B1_FROZEN.json',dict(baseline=True))
if __name__=='__main__':main()
