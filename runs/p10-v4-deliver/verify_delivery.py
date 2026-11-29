"""Final numerical, split, preview and protected-archive checks; no hashes."""
from common import *
from arcaea.app.independent_frontend import selected_snapshot
from arcaea.model import independent as ind
from arcaea.model.input_transform import transform_raw
from arcaea.demands.physical_updates import apply_updates
from physical import motor,candidates

def main():
    snapshot=selected_snapshot(index_aff=False);model=snapshot.model;delivery=read(OUT/'delivery-audit.json');lock=read(OUT/'FINAL_FROZEN.json');deployment=ROOT/delivery['snapshot'];expected=read(OUT/'full-predictions.json');training=set(model['trainingIds']);tests=set(model['testIds']);assert len(training)==610 and len(tests)==118 and not training&tests
    assert set(training)=={r['id'] for r in read(ROOT/'runs/p8e-release/development-rows.json')};assert set(tests)=={r['id'] for r in read(ROOT/'runs/p8e-release/confirm-rows.json')}
    assert model['trainingRows']==model['preprocessing']['trainingCount']==610
    maximum=max(abs(snapshot.point(cid)['estimate']-p) for cid,p in zip(expected['ids'],expected['pred']));assert maximum<1e-12
    frozen={r['id']:r for r in read(deployment/'frozen-features.json.gz')['rows']}
    for cid in training:
        if cid in snapshot.preview_inputs:
            assert snapshot.rows[cid]['features']==frozen[cid]['features']
            assert (Path(snapshot.contract[cid]['input'])/'chart.aff').read_text().startswith('DesignantMode:normal\n')
    assert len(snapshot.rows)==730 and len(snapshot.preview_inputs)==6
    import model_runtime as original_runtime
    original_model=read(OUT/f'evaluation/{lock["selected"]}/model.json');preview_raw={c['id']:c for c in read(deployment/'preview-inputs.json')['charts']};preview_error=0.
    for cid,modes in snapshot.preview_inputs.items():
        for mode,row in modes.items():
            point=snapshot.preview_point(cid,mode)
            raw=preview_raw[cid]['previews'][mode]['raw'];reference=float(original_runtime.forward({cid:raw},[cid],original_model)['predictions'][0]);preview_error=max(preview_error,abs(reference-point['estimate']));assert preview_error<1e-12
            assert point['officialComparable']==(mode=='normal');assert row['quality']['usable']
            folder=Path(row['input']);aff=(folder/'chart.aff').read_text();assert aff.startswith('DesignantMode:'+mode+'\n')
            source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz');data=motor.canonical(plan,{o['id']:o['kind'] for o in source['objects']});v,_=candidates(plan,source)
            assert plan['report']['status']=='valid' and not plan['report']['issues'];assert not plan['report']['timelineAudit']['ambiguities']
            if mode=='normal':
                if cid in training:assert point['features']==snapshot.rows[cid]['features']
            assert point['modelVersion']==model['modelVersion']
    # Every selected fold contains only original development IDs and holds families out.
    rows=read(OUT/'phase0_baseline/rows.json');groups={r['id']:r['group'] for r in rows}
    for seed in range(3):
        seen=set()
        for fold in range(8):
            r=read(OUT/f'evaluation/{lock["selected"]}/cv/{seed}-{fold}.json.gz');a=set(r['trainingIds']);b=set(r['ids']);assert not a&b and a|b==training and not (a|b)&tests
            assert not {groups[c] for c in a}&{groups[c] for c in b};assert not seen&b;seen|=b
        assert seen==training
    changed=[]
    for name,record in read(OUT/'protected-before.json').items():
        path=ROOT/name
        if not path.is_file() or [path.stat().st_size,path.stat().st_mtime_ns]!=record:changed.append(name)
    assert not changed,changed
    audit=dict(passed=True,trainingRows=len(training),testRows=len(tests),allFitIdsExcludeTest=True,independentAFFCoordinates=True,productionPredictions=len(expected['ids']),previewModePairs=6,maxInferenceError=maximum,maxPreviewInferenceError=preview_error,protectedArchivesChanged=changed)
    write(OUT/'final-numerical-audit.json',audit);print(audit,flush=True)
if __name__=='__main__':main()
