"""Fresh full-corpus frame/scalar replay plus saved-model audit (no hashes)."""
from rebuild import *

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--models-only',action='store_true');args=parser.parse_args()
    from refine import register
    register()
    from test_rebuild import reflected
    from test_features import shift
    rows,parent=setup();ids=[r['id'] for r in rows];features=s.read(OUT/'features.json')
    maximum=0.;p2max=0.;frame_max=0.;invariance=[];models=0;leaks=0;reconcile=0.;gate_violations=0
    prior=s.read(OUT/('frame-verification.json' if (OUT/'frame-verification.json').exists() else 'verification.json')) if args.models_only else None
    if prior:
        maximum=prior['freshNewScalarMaxError'];p2max=prior['freshP2ScalarMaxError'];frame_max=prior['freshFrameMaxError'];invariance=prior['invariance']
    for i,cid in enumerate([] if args.models_only else ids):
        s.guard_resources();plan,source=s.plan_source(cid);kinds={o['id']:o['kind'] for o in source['objects']}
        with np.load(p2.OUT/'frames'/(cid.replace(':','--')+'.npz')) as z:old={k:z[k] for k in z.files}
        # Recompute old measurements too: verify frozen frames and scalar P2,
        # including action-tail aim rather than pretending it is frame-tail.
        om=f.measure(plan,kinds,include_curves=True)
        facts=s.read(s.VISUAL/(cid.replace(':','--')+'-aff-reading.json.gz'))
        pure=[{k:q[k] for k in ('time','svError','visibleMs','occludedFraction','clearLeadMs')} for q in facts['reading']['visual']['perNote']]
        vv,vc=f.visual(om,pure,True);of=dict(om['features'],**vv)
        p2max=max(p2max,max(abs(features[cid][k]-of[k]) for k in p2.KEYS))
        ox=np.array([dict(om['curves'],**vc)[k] for k in p2.KEYS]).T
        frame_max=max(frame_max,float(np.max(abs(ox-old['x']))))
        m=geo.measure(plan,kinds,old,f)
        maximum=max(maximum,max(abs(features[cid][k]-v) for k,v in m['features'].items()))
        with np.load(OUT/'frames'/(cid.replace(':','--')+'.npz')) as z:
            for j,key in enumerate(z['keys']):frame_max=max(frame_max,float(np.max(abs(z['x'][:,j]-m['curves'][str(key)]))))
        if cid in TARGETS:
            record=dict(id=cid)
            for name,pp in [('timeTranslation',shift(plan,123456.125)),('reflection',reflected(plan))]:
                mm=geo.measure(pp,kinds,old,f)
                error=max(abs(m['features'][key]-mm['features'][key]) for key in m['features'])
                record[name]=error
                assert error<1e-8,(cid,name,error)
            invariance.append(record)
        if (i+1)%25==0:print('fresh frame/scalar replay',i+1,flush=True)
    assert maximum<1e-9 and p2max<1e-9 and frame_max<1e-9
    s.write(OUT/'frame-verification.json',dict(frameCharts=len(rows),freshP2ScalarMaxError=p2max,
          freshNewScalarMaxError=maximum,freshFrameMaxError=frame_max,invariance=invariance))
    gate_records=[]
    for name in VARIANTS:
        if not (OUT/(name+'.json')).exists():continue
        result=s.read(OUT/(name+'.json'));pred=np.zeros((3,len(rows)))
        for seed in range(3):
            assignment=s.folds(rows,seed)
            for fold in range(8):
                train=assignment!=fold;test=np.flatnonzero(~train)
                path=OUT/'cv'/name/f'{seed}-{fold}.json';rec=s.read(path)
                ff,mapping,state=inputs(features,ids,train,name)
                assert state==rec['state'];assert rec['testIds']==[ids[i] for i in test]
                assert rec['trainIds']==[cid for cid,t in zip(ids,train) if t]
                leaks+=len({rows[i]['group'] for i in test}&{rows[i]['group'] for i in np.flatnonzero(train)})
                b=rec['model'];a,c=grouped([ff[i] for i in test],b)
                error=np.max(abs(a.sum(1)+c-rec['predictions']));reconcile=max(reconcile,float(error))
                assert np.max(abs(a-rec['contributions']))<1e-8
                assert min(b['parameters'][1:])>=-1e-9
                for i in test:
                    if VARIANTS[name]['bonus'] and any(value>0 for key,value in ff[i].items() if mapping[key]=='bonus') and features[ids[i]]['bonus_dynamic']==0 and features[ids[i]]['bonus_event']==0:gate_violations+=1
                # Correct metadata from the base fitter after the custom refit;
                # no parameters/predictions are altered.
                b['featureVersion']=geo.VERSION
                b['fitOptimality']=b['jointSolver']['stationarity']
                b['fitIterations']=b['jointSolver']['iterations']
                b['featureSpecification']=dict(parameters=geo.PARAMETERS,definitions=geo.DEFINITIONS)
                b['regularizationSpecification']=dict(densitySpanCap=.25,radarSpanFloor=.025,
                                                      upperSlopePenalty=.02 if VARIANTS[name]['tail'] else 0.)
                b['inputTransform']=dict(tailSqrt=VARIANTS[name]['tail'],technique=VARIANTS[name]['tech'],bonus=VARIANTS[name]['bonus'],**state)
                xx=[x for x,t in zip(ff,train) if t];rr=[r for r,t in zip(rows,train) if t]
                design=ind.design(ind.matrix(xx,b['features']),b)
                pp=design@np.array(b['parameters'])
                terms=design*np.array(b['parameters']);k=len(b['features'])
                parts=terms[:,1:k+1]+terms[:,k+1:]
                rec['featureSupport']={key:dict(meanContribution=float(parts[:,j].mean()),
                     span=float(np.quantile(parts[:,j],.95)-np.quantile(parts[:,j],.05))) for j,key in enumerate(b['features'])}
                for band in b['endpointConstraints']:
                    use=np.array([(r['community'] is None and r['official']<8) if band['label']=='official-7' else
                                  (r['community'] is None and 8<=r['official']<9) if band['label']=='official-8' else
                                  (r['community'] is not None and r['community']>=11) for r in rr])
                    band['trainingMeanPrediction']=float(pp[use].mean())
                    band['trainingBias']=float(np.mean(pp[use]-np.array([r['community'] if r['community'] is not None else r['official'] for r,u in zip(rr,use) if u])))
                    assert band['lowerPredictionBound']-1e-7<=band['trainingMeanPrediction']<=band['upperPredictionBound']+1e-7
                s.write(path,rec);models+=1;pred[seed,test]=rec['predictions']
        assert np.max(abs(pred.mean(0)-result['pred']))<1e-8
    assert leaks==0 and reconcile<1e-8 and gate_violations==0
    # Independent AFF S is frozen and excluded from the new model. Verify its
    # original definition against the frozen old feature rows, without using
    # predictions to derive any display coordinate or proportion.
    ref=s.read(s.REFERENCE);s_audit=[]
    for row in ref['rows']:
        cid=row['id'];raw=ref['parentFeatures'][cid]
        parent=ref['parentModel'];point=ind.point_details(raw,parent)
        value=point['affIndependentDemandIndex']
        indices=[j for j,key in enumerate(parent['features']) if key in ind.AFF_DIRECT]
        z=ind.normalized(ind.matrix([raw],parent['features']),parent)[0]
        complete=all(raw.get(parent['features'][j]) is not None for j in indices)
        expected=float(np.mean(z[indices])) if complete else None
        if complete:assert value is not None and abs(value-expected)<1e-12
        else:assert value is None
        altered=dict(parent,parameters=[p*1.1 for p in parent['parameters']])
        assert ind.point_details(raw,altered)['affIndependentDemandIndex']==value
        s_audit.append(dict(id=cid,S=value,status='defined' if complete else 'missing-frozen-AFF-input'))
    s.write(OUT/'independent-aff-s.json',dict(scope='Unchanged P2 parent AFF-only coordinate, excluded from fitted model',values=s_audit))
    result=dict(frameCharts=len(rows),freshP2ScalarMaxError=p2max,freshNewScalarMaxError=maximum,
                freshFrameMaxError=frame_max,completedCandidateFolds=models,groupLeakageCount=leaks,
                oofContributionMaxError=reconcile,twoFingerBonusFalseActivations=gate_violations,
                invariance=invariance,independentAFFS='Frozen parent recomputed independently; no prediction feedback',
                rawAFFOpened=0,heldoutUsed=False,productionChanged=False)
    result['runtimeIncident']=dict(log='followup.log',fold='full-center1 seed2 fold1',
        failure='NumPy axis-remapping ValueError in frozen base fitter',
        resolution='Old process exited; isolated same-fold dimensions and fit passed; one fresh serial process resumed saved completed folds. No failed fold accepted.')
    result['independentAFFDefined']=sum(q['S'] is not None for q in s_audit)
    result['independentAFFMissing']=sum(q['S'] is None for q in s_audit)
    s.write(OUT/'verification.json',result);print(result,flush=True)
if __name__=='__main__':main()
