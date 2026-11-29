"""Deliver the locked 610-only refit; test labels are opened only after lock."""
from common import *
import copy,shutil
from arcaea.common.runtime import atomic_json
from arcaea.app.pipeline import native as call
from arcaea.app.independent_frontend import read as load,Snapshot
from arcaea.model.input_transform import transform_raw
from arcaea.model import independent as ind
from arcaea.demands.independent import quality
from physical import candidates,extract,motor
from arcaea.demands.physical_updates import apply_updates
from solver_b import native,replay_pass

def save(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    if path.suffix=='.gz':
        with gzip.open(path,'wt') as f:json.dump(data,f,ensure_ascii=False,allow_nan=False)
    else:atomic_json(path,data)

def replay_quality(plan):
    q=quality({},plan);assert q['usable'];finger=plan['fingerPolicy']
    q.update(missingPlan=False,physicalClean=True,legalityStatus=plan['report']['status'],fingerPolicy={k:finger[k] for k in ('accepted','fingerScopeSupported','status')},distinctFingers=len({c['finger'] for c in plan['contacts']}),fingerCountUnit='contact episodes')
    for kind in ('thumb','middle','ring'):q[kind]=sum(c['finger'].endswith('.'+kind) for c in plan['contacts'])
    return q

def convert(m,old,version,selected):
    result=copy.deepcopy(old);state=m['preprocessing']
    for key in ('p8dSpecification','affExpectation','inputPreprocess','fitIterations','fitOptimality'):result.pop(key,None)
    for key in ('features','parameters','groupMapping','ridge','auxiliaryWeight','jointSolver','endpointConstraints','p9Specification'):result[key]=copy.deepcopy(m[key])
    for key in ('median','scale','observed'):result[key]=copy.deepcopy(state[key])
    result.update(normalization='log1-ratio',preprocessing=state,knots=state['knots'][0],upperSlopeFloor=state['floor'],modelVersion=version,featureVersion='dimensionless-potential/1',trainingRows=610,trainingIds=read(OUT/'phase0_baseline/splits_610_3x8.json')['ids'],testIds=read(OUT/'test-ids.json'),trainingScope='Fixed selected physics and M1-log1; original 610 development charts only. 118 original test charts excluded from all parameter/state fits; historical test set already opened, not blind.',evaluation=dict(kind='3 seeds x 8 held-family folds on 610 development charts',metrics=read(OUT/f'evaluation/{selected}/summary.json')['metrics'],limitations='Previously opened 118 test; development selection; bootstrap unadjusted for six preregistered candidates'),measurementSpecification={k:old['p8dSpecification'][k] for k in ('delta','airTauSeconds','airCutoffSeconds','arcTurnImpulse','arcDualWeight')},physicalSpecification=dict(burstThresholdSeconds=None,burstPower=None,aimGateNps=None,solver=None),publicationEligible=False)
    result.update(missingPolicy=state['missingPolicy'],imputationStatistic=state['missingPolicy'],knotPolicy=state['knotPolicy'],disabledAxes=[key for key,observed in zip(m['features'],state['observed']) if not observed],constraintViolation=m['jointSolver']['primalViolation'],regularizationSpecification=dict(upperSlopePenalty=.02,upperSlopePenaltyGroups=['arc'],ridge=.1,endpointMeanTolerance=.1))
    result.pop('regularizer',None);result.pop('research',None)
    for part in selected.split('+'):
        if part.startswith('B1f'):result['physicalSpecification']['solver']=dict(name='b1_recalibrated',repeatMultiplier=4.,movingRepeatMultiplier=1.,fastCurve='quad',tauOn=.09,tauOff=.18 if part.endswith('18') else .16)
        if part.startswith('burst_'):result['physicalSpecification'].update(burstThresholdSeconds=int(part.split('_')[1])/1000,burstPower=1.5)
        if part.startswith('aim_gate'):result['physicalSpecification']['aimGateNps']=3.5 if part.endswith('35') else 4.5
    return result

def main(version,snapshot_name,baseline_name):
    guard();assert not (ROOT/'models'/version).exists(),'Use a new model ID';lock=read(OUT/'FINAL_FROZEN.json');selected=lock['selected'];m=read(OUT/f'evaluation/{selected}/model.json');assert m['trainingRows']==610 and m['preprocessing']['trainingCount']==610
    previous=read(ROOT/'models/active.json')['modelVersion'];old=read(OUT/'original-online-model.json') if (OUT/'original-online-model.json').exists() else read(ROOT/f'models/{previous}/model.json');model=convert(m,old,version,selected)
    save(OUT/'original-online-model.json',old)
    raw=read(OUT/f'raw/{selected}.json.gz');rows=read(OUT/'dataset-728.json');ids=[r['id'] for r in rows];trainids=set(model['trainingIds']);testids=set(model['testIds']);assert len(trainids)==610 and len(testids)==118 and not trainids&testids and trainids|testids==set(ids)
    from model_runtime import forward
    runtime_result=forward(raw,ids,m);expected=runtime_result['predictions']
    training_mask=np.array([cid in trainids for cid in ids])
    for axis in model['presentation']['axes']:
        values=np.asarray(runtime_result['channels'])[training_mask,GROUPS.index(axis)];positive=values[values>1e-12]
        model['presentation']['quantiles'][axis]=np.quantile(positive,np.array(model['presentation']['percentileKnots'])/100).tolist() if len(positive) else None
    ff=[transform_raw(raw[c],model) for c in ids];pred=ind.predict(ff,model);error=float(abs(expected-pred).max());assert error<1e-12
    oldsnap=ROOT/'runs/a-deployment-728-parta-v2';contract={r['id']:r for r in read(oldsnap/'contract.json')['rows']};coordmodel=read(oldsnap/'model.json');coordinates={r['id']:r.get('affIndependentDemandIndex',ind.point_details(r['features'],coordmodel)['affIndependentDemandIndex']) for r in read(oldsnap/'frozen-features.json.gz')['rows']}
    dest=OUT/snapshot_name;dest.mkdir(exist_ok=True);frozen=[];output_contract=[];preview_ids={c['id'] for c in read(OUT/'preview-inputs.json')['charts']};manifest=read(OUT/'phase1_solver_b/inputs-label-free.json')['rows'];bpart=next((p for p in lock['parts'] if p.startswith('B1f')),None)
    for i,row in enumerate(manifest):
        cid=row['id'];folder=Path(row['folder']);source=read(folder/'source.json.gz');newrow=dict(contract[cid]);newrow['featureArtifact']=str(oldsnap/newrow['featureArtifact'])
        if bpart:
            target=dest/'inputs'/cid.replace(':','--');target.mkdir(parents=True,exist_ok=True)
            for file in ('chart.aff','source.json.gz'):shutil.copy2(folder/file,target/file)
            shutil.copy2(OUT/f'phase1_solver_b/candidates/{bpart}/{cid.replace(":","--")}.json.gz',target/'execution.json.gz');folder=target
        if bpart:checked,_=native('check',dict(id=cid,folder=str(folder)),read(folder/'execution.json.gz'),bpart,'production replay '+cid)
        else:checked=call('check',folder/'chart.aff',plan=read(folder/'execution.json.gz'),work=OUT/'workers')
        assert replay_pass(checked)
        if cid in preview_ids:
            evidence=read(Path(row['folder'])/'evidence.json.gz');feature=dest/'features'/f'{cid.replace(":","--")}.json.gz';save(feature,evidence);newrow['featureArtifact']=str(feature.resolve())
        newrow.update(input=str(folder.resolve()),quality=replay_quality(checked));output_contract.append(newrow);frozen.append(dict(id=cid,features=transform_raw(raw[cid],model),affIndependentDemandIndex=coordinates[cid]))
        if (i+1)%50==0:print('PRODUCTION REPLAY',i+1,flush=True)
    # Retain every selected ordinary/anomaly mode pair. Selected physical modules are applied to both modes.
    previews=read(OUT/'preview-inputs.json')
    for chart in previews['charts']:
        cid=chart['id']
        for mode,r in chart['previews'].items():
            folder=Path(r['input']);source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz')
            if bpart:
                rr=dict(id=cid,folder=str(folder));plan,_=native('roles',rr,plan,bpart,'preview '+cid+' '+mode);plan,_=native('check',rr,plan,bpart,'preview replay '+cid+' '+mode);assert replay_pass(plan)
                folder=dest/'previews'/cid.replace(':','--')/mode;folder.mkdir(parents=True,exist_ok=True)
                for file in ('chart.aff','source.json.gz','aff-reading.json.gz','evidence.json.gz'):shutil.copy2(Path(r['input'])/file,folder/file)
                save(folder/'execution.json.gz',plan);r['input']=str(folder.resolve())
            physical=extract(plan,source,read(folder/'aff-reading.json.gz'))['p8d'];extra,_=candidates(plan,source)
            for part in lock['parts']:
                if part.startswith('burst_'):physical['burst_same_finger']=extra[part]
                if part.startswith('aim_gate'):physical['aim_pure']=extra[part]
            if cid in ids and mode=='normal':
                for k in ['bonus_event',*[k for k in model['features'] if k!='bonus_instant']]:
                    assert abs(physical[k]-raw[cid][k])<1e-10,(cid,k,physical[k],raw[cid][k])
            verified=apply_updates(extract(plan,source,read(folder/'aff-reading.json.gz'))['p8d'],motor.canonical(plan,{o['id']:o['kind'] for o in source['objects']}),motor,model['physicalSpecification'])
            assert verified==physical,'Production physical kernel differs from frozen experiment'
            r['raw']=physical;r['quality']=replay_quality(plan)
    save(dest/'preview-inputs.json',previews);save(dest/'model.json',model);save(dest/'contract.json',dict(format='frozen-eight-load-deployment/1',rows=output_contract));save(dest/'frozen-features.json.gz',dict(rows=frozen))
    output=ROOT/'models'/version;save(output/'model.json',model);save(output/'deployment.json',dict(format='independent-a-frontend-selection/1',snapshot=str(dest.relative_to(ROOT))))
    baseline=ROOT/'runs/baselines'/baseline_name;assert not baseline.exists(),'Baseline snapshots are append-only'
    save(baseline/'model.json',model);save(baseline/'rows.json',read(OUT/'phase0_baseline/rows.json'));save(baseline/'raw-features.json',{cid:raw[cid] for cid in sorted(trainids)});save(baseline/'historical-oof.json',read(OUT/f'evaluation/{selected}/summary.json'));save(baseline/'full-fit-predictions.json',dict(ids=ids,pred=pred.tolist()));save(baseline/'metrics.json',dict(OOF=read(OUT/f'evaluation/{selected}/summary.json')['metrics'],inferenceMaxError=error,trainingRows=610,testRows=118));save(baseline/'feature-definitions.json',dict(physical=model['physicalSpecification'],normalization='log2(1+x/q90_positive_train)',fitter=model['p9Specification']));save(baseline/'config.json',dict(selected=selected,protocol=read(OUT/'PREREGISTERED.json')))
    for seed in range(3):
        for fold in range(8):save(baseline/f'cv/{seed}-{fold}.json.gz',read(OUT/f'evaluation/{selected}/cv/{seed}-{fold}.json.gz'))
    (baseline/'README.md').write_text('# '+baseline_name+'\n\nAppend-only normalized baseline. Final fit and preprocessing use original 610 development charts only; original 118 retained for post-lock testing. 24 family folds and 3000-draw paired intervals are development evidence, not blind confirmation. No hashes or release gates.\n')
    for file in baseline.rglob('*'):
        if file.is_file():file.chmod(0o444)
    baseline_error=float(abs(np.array(read(baseline/'full-fit-predictions.json')['pred'])-pred).max());assert baseline_error<1e-12
    # Model is locked before testing. Never revise candidate selection using this result.
    tests=[r for r in rows if r['id'] in testids];test_ix=[i for i,cid in enumerate(ids) if cid in testids];test_metrics=metrics(tests,pred[test_ix]);save(OUT/'final-test.json',dict(locked=lock,metrics=test_metrics,ids=[ids[i] for i in test_ix],pred=pred[test_ix].tolist(),selectionUse=False))
    save(OUT/'full-predictions.json',dict(ids=ids,pred=pred.tolist(),trainingIds=sorted(trainids),testIds=sorted(testids)))
    save(OUT/'delivery-audit.json',dict(modelVersion=version,selected=selected,training=610,test=118,productionPredictions=728,previews=2*len(previews['charts']),previewCharts=len(previews['charts']),snapshot=str(dest.relative_to(ROOT)),inferenceMaxError=error,baselineMaxError=baseline_error,replays=728,optionalModeReplays=2*len(previews['charts']),baseline=str(baseline.relative_to(ROOT)),testMetrics=test_metrics))
    if model['physicalSpecification']['solver']:
        rule=read(ROOT/'rules/execution.json');rule['solverProfile']=model['physicalSpecification']['solver'];save(ROOT/'rules/execution.json',rule)
    cfg=read(ROOT/'config/frontend-a.json');cfg.pop('additionalInputs',None);cfg['previewInputs']=str((dest/'preview-inputs.json').relative_to(ROOT));save(ROOT/'config/frontend-a.json',cfg);save(ROOT/'models/active.json',dict(modelVersion=version))
    superseded=OUT/'superseded-models'/previous;superseded.parent.mkdir(exist_ok=True);shutil.move(str(ROOT/'models'/previous),str(superseded))
    print('DELIVERED',version,selected,'max error',error,flush=True)
if __name__=='__main__':
    import argparse,re
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--version',required=True);parser.add_argument('--snapshot',required=True);parser.add_argument('--baseline',required=True);args=parser.parse_args()
    if any(not re.fullmatch(r'[A-Za-z0-9._-]+',value) or value in ('.','..') for value in (args.version,args.snapshot,args.baseline)):parser.error('Invalid artifact ID')
    main(args.version,args.snapshot,args.baseline)
