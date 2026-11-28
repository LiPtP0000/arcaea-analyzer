"""Offline A construct, isolation and constrained-combination checks."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
import sys
import subprocess
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
import numpy as np
from arcaea.demands.independent import DEFAULTS,HAND,history_increment,measure,quality,tail,_rhythm,apply_aff_reading,musical_rhythm,local_multi
from arcaea.model.independent import _canonical_aff,fit_model,predict,explain


def fixture(count=32,gap=250,distance=.5,width=1.):
    objects=[];contacts=[];hits=[]
    for i in range(count):
        t=i*gap;point=[distance*(i%4),0.];finger='L.index' if i%2==0 else 'R.index'
        objects.append(dict(id='o'+str(i),kind='tap',timeMs=t,endMs=t,point=point,width=width,
                            onsetBpm=120.,group=0,auxiliary=False))
        contacts.append(dict(id='c'+str(i),finger=finger,startMs=t,endMs=t+1,path=[dict(timeMs=t,point=point),dict(timeMs=t+1,point=point)]))
        hits.append(dict(contact='c'+str(i),source='o'+str(i),timeMs=t))
    source=dict(objects=objects,connections=[],timeOriginMs=0)
    plan=dict(contacts=contacts,report=dict(counts=dict(error=0,risk=0),coverage=1.,timelineAudit=dict(ambiguities=[]),judgmentHits=hits),fingerPolicy=dict(accepted=True,status='two-index-witness',certificates=[]))
    return source,plan,'AudioOffset:0\n-\ntiming(0,120,4);\n'


class IndependentConstructs(unittest.TestCase):
    def calc(self,*args,**kw):
        s,p,text=fixture(*args,**kw);return measure(s,p,text,quality({},p))

    def test_absence_is_real_zero(self):
        result=self.calc(count=0)
        self.assertTrue(all(v==0 for v in result['features'].values()))

    def test_unreliable_hands_stay_missing(self):
        s,p,text=fixture();p['report']['counts']['error']=1
        result=measure(s,p,text,quality({},p))
        self.assertTrue(all(result['features'][k] is None for k in HAND))
        self.assertGreater(result['features']['density'],0)

    def test_density_is_not_position(self):
        close=self.calc(distance=.05);far=self.calc(distance=1.)
        self.assertEqual(close['features']['density'],far['features']['density'])
        self.assertLess(close['features']['aim'],far['features']['aim'])

    def test_precision_and_effective_time(self):
        wide=self.calc(width=2);narrow=self.calc(width=.2);fast=self.calc(gap=125)
        self.assertLess(wide['features']['aim'],narrow['features']['aim'])
        self.assertLess(self.calc()['features']['aim'],fast['features']['aim'])

    def test_stationary_actions_no_aim(self):
        self.assertEqual(self.calc(distance=0)['features']['aim'],0)

    def test_same_density_duration_changes_fatigue(self):
        short=self.calc(count=40);long=self.calc(count=240)
        self.assertAlmostEqual(short['features']['density'],long['features']['density'])
        self.assertLess(short['features']['endurance'],long['features']['endurance'])

    def test_rest_recovers_history(self):
        spec=DEFAULTS;dt=np.full(200,.25);busy=np.full(200,12.);challenge=np.ones(200)
        tired=history_increment(busy,challenge,dt,spec)
        rested=busy.copy();rested[80:160]=0
        recovered=history_increment(rested,challenge,dt,spec)
        self.assertLess(recovered[165],tired[165])
        self.assertTrue(np.all(tired[:12]<1e-12))

    def test_history_needs_local_challenge(self):
        x=history_increment(np.full(100,12.),np.zeros(100),np.full(100,.25),DEFAULTS)
        self.assertEqual(float(x.max()),0)

    def test_single_outlier_support(self):
        self.assertEqual(tail([100],[.25]),6.25)
        self.assertEqual(tail([100]*16,[.25]*16),100)

    def test_repeated_segment_preserves_density_and_aim_scale(self):
        a=self.calc(count=32);b=self.calc(count=64)
        self.assertAlmostEqual(a['features']['density'],b['features']['density'])
        self.assertAlmostEqual(a['features']['aim'],b['features']['aim'],places=2)

    def test_regular_rhythm_zero_and_reordering(self):
        regular=np.arange(80)*250.;ends=np.arange(250,20001,250)
        self.assertEqual(float(_rhythm(regular,np.full(80,120.),ends,2000).max()),0)
        gaps=np.tile([125,375],40);predictable=np.r_[0,np.cumsum(gaps)]
        rng=np.random.default_rng(31);rng.shuffle(gaps);reordered=np.r_[0,np.cumsum(gaps)]
        a=_rhythm(predictable,np.full(len(predictable),120.),ends,2000)
        b=_rhythm(reordered,np.full(len(reordered),120.),ends,2000)
        self.assertGreater(b.mean(),a.mean())

    def test_supported_musical_context_and_uniform_rate_change(self):
        anchors=[dict(time=0,bpm=120,beat=0)];gaps=np.tile([125.,250.,125.,500.],30);times=np.r_[0,np.cumsum(gaps)];ends=np.arange(500,times[-1]+1,250)
        a=musical_rhythm(times,anchors,ends)
        rng=np.random.default_rng(7);rng.shuffle(gaps);random=musical_rhythm(np.r_[0,np.cumsum(gaps)],anchors,ends)
        self.assertLess(a.mean(),random.mean())
        b=musical_rhythm(times*2,[dict(time=0,bpm=60,beat=0)],ends*2)
        np.testing.assert_allclose(a,b,atol=1e-10)
        regular=musical_rhythm(np.arange(100)*250,anchors,np.arange(250,24751,250))
        self.assertEqual(float(regular.max()),0.)

    def test_visual_only_change(self):
        s,p,text=fixture();q=quality({},p);a=measure(s,p,text,q)
        b=measure(s,p,text+'timing(2000,15,4);\n',q)
        self.assertGreater(b['features']['reading'],a['features']['reading'])
        for k in ('density','aim','burst','coordination','endurance'):
            self.assertEqual(a['features'][k],b['features'][k])

    def test_recognition_budget_zero_and_lost_clear_lead(self):
        record=self.calc();facts=dict(executionSearchUsed=False,timeOriginMs=0,reading=dict(visual=dict(perNote=[dict(time=1000,group=0,id=0,clearLeadMs=1000)]),lateRows=[dict(time=1000,group=0,slow=0.,sv=0.)]))
        clear=apply_aff_reading(copy.deepcopy(record),facts,DEFAULTS)
        self.assertEqual(clear['features']['reading'],0)
        facts['reading']['visual']['perNote'][0]['clearLeadMs']=100
        hidden=apply_aff_reading(copy.deepcopy(record),facts,DEFAULTS)
        self.assertGreater(hidden['features']['reading'],0)
        for axis in set(record['features'])-{'reading'}:self.assertEqual(clear['features'][axis],hidden['features'][axis])

    def test_quality_is_not_difficulty(self):
        s,p,text=fixture();q=quality({},p);a=measure(s,p,text,q)
        q['executionWeight']=.001;b=measure(s,p,text,q)
        self.assertEqual(a['features'],b['features'])

    def test_sparse_multi_span_precision_and_sustained_occupation(self):
        def multi(distance=1.,width=1.,duration=0.):
            s,p,text=fixture(count=5,gap=0,distance=distance,width=width)
            fingers=['L.index','R.index','L.middle','R.middle','L.ring']
            for i,(o,c) in enumerate(zip(s['objects'],p['contacts'])):
                c['finger']=fingers[i]
                if duration:
                    o.update(kind='hold',endMs=duration);c['endMs']=duration;c['path'][-1]['timeMs']=duration
            p['fingerPolicy']['certificates']=[dict(startMs=0,endMs=duration,extraBeyondTwo=3,sources=[o['id'] for o in s['objects']])]
            return measure(s,p,text,quality({},p))['features']
        sparse=multi();self.assertGreater(sparse['multi_required'],0);self.assertGreater(sparse['multi'],0)
        self.assertLess(multi(distance=.1)['multi'],sparse['multi'])
        self.assertLess(sparse['multi'],multi(width=.1)['multi'])
        self.assertLess(sparse['multi'],multi(duration=3000)['multi'])

    def test_local_multi_preserves_unknown_other_hand_demands(self):
        s,p,text=fixture(count=5,gap=0)
        for c,f in zip(p['contacts'],['L.index','R.index','L.middle','R.middle','L.ring']):c['finger']=f
        p['fingerPolicy']['certificates']=[dict(id='proof',startMs=0,endMs=0,extraBeyondTwo=3,sources=[o['id'] for o in s['objects']],downSources=[o['id'] for o in s['objects']])]
        p['fingerPolicy']['extraEpisodes']=[dict(certificates=['proof'],status='necessary-chord-certified')]
        p['report']['counts']['error']=1;p['report']['issues']=[dict(startMs=10000,endMs=10001)]
        r=measure(s,p,text,quality({},p));self.assertIsNone(r['features']['multi'])
        audit=local_multi(r,s,p,DEFAULTS,apply=True)
        self.assertTrue(audit['allKnownEpisodesReplayed']);self.assertGreater(r['features']['multi'],0)
        self.assertIsNone(r['features']['aim']);self.assertEqual(r['quality']['tier'],'unreliable')
        p['report']['issues']=[dict(startMs=0,endMs=1)]
        r=measure(s,p,text,quality({},p));audit=local_multi(r,s,p,DEFAULTS,apply=True)
        self.assertFalse(audit['allKnownEpisodesReplayed']);self.assertIsNone(r['features']['multi'])

    def test_dedup_translation_and_mirror(self):
        a='AudioOffset:0\n-\ntiming(0,120,4);\n(100,1);\n(300,2);\n'
        b='AudioOffset:0\n-\ntiming(1000,120,4);\n(1100,4);\n(1300,3);\n'
        self.assertEqual(_canonical_aff(a),_canonical_aff(b))


class IndependentLearning(unittest.TestCase):
    def test_candidate_formula_catalog_reads_explicit_scales_and_weights(self):
        root=Path(__file__).resolve().parents[2]
        program="""import fs from 'node:fs';
        import {modelFormulas} from './formula-catalog.mjs';
        const t=JSON.parse(fs.readFileSync('config/formulas.json'));
        const b={format:'independent-a-model/1',featureVersion:t.independentA.featureVersion,
          modelVersion:'formula-fixture',features:['density'],parameters:[7,2],scale:[8],median:[3],
          method:'additive',aggregation:'tail',ridge:.1,auxiliaryWeight:.2,formulas:{}};
        const first=modelFormulas(b,t);b.parameters[1]=3;b.scale[0]=9;
        const second=modelFormulas(b,t);
        if(first.reference.density!==8||second.reference.density!==9)throw Error('Scale not read from candidate');
        if(JSON.stringify(first.relation)===JSON.stringify(second.relation))throw Error('Coefficient not read from candidate');
        const expected=t.independentA.demands.filter(d=>d.id!=='multi_geometry'||b.formulas.multiGeometry);
        if(first.aspects.length!==expected.length)throw Error('Missing demand definitions for the explicit candidate');
        if(first.aspects.some(d=>d.id==='multi_geometry'))throw Error('Undeclared geometry added to an older explicit candidate');
        const normalization=first.relation.find(c=>c.id==='independent-a-normalization').equations[0];
        if(normalization.includes(String.fromCharCode(92).repeat(2)+'ln'))throw Error('Doubled TeX command rendered as a row break');
        if(!normalization.includes(String.fromCharCode(92)+'ln'))throw Error('Missing normalization logarithm operator');
        """
        subprocess.run(['node','--single-threaded','--input-type=module','-e',program],cwd=root,check=True,capture_output=True,timeout=20)

    def test_training_only_scaling_and_missing_marginalisation(self):
        values=[dict(density=1,aim=2),dict(density=2,aim=4),dict(density=100000,aim=None)]
        rows=[dict(community=8.,official=8.,quality=dict(executionWeight=1)),dict(community=9.,official=9.,quality=dict(executionWeight=1)),dict(community=12.,official=12.,quality=dict(executionWeight=1))]
        b=fit_model(values,rows,np.array([True,True,False]),['density','aim'])
        self.assertEqual(b['median'],[1.5,3.]);self.assertLess(b['scale'][0],2)
        self.assertTrue(all(v>=0 for v in b['parameters'][1:]));self.assertIsNone(values[-1]['aim'])

    def test_missing_hand_with_zero_median_is_not_filled_as_zero(self):
        rows=[dict(community=8.+i*.2,official=8.+i*.2,quality=dict(executionWeight=1)) for i in range(4)]
        values=[dict(density=i+1,aim=a) for i,a in enumerate([0.,0.,2.,None])]
        b=fit_model(values,rows,np.array([True,True,True,False]),['density','aim'])
        self.assertGreater(b['median'][1],0.)
        for v in values[:3]:v['aim']=0.
        b=fit_model(values,rows,np.array([True,True,True,False]),['density','aim'])
        self.assertIn('aim',b['disabledAxes']);self.assertNotEqual(b['median'][1],0.)

    def test_combination_monotonicity_and_contribution_accounting(self):
        values=[dict(density=i,aim=i/2) for i in range(1,20)]
        rows=[dict(community=7+i*.2,official=7+i*.2,quality=dict(executionWeight=1)) for i in range(1,20)]
        for kind in ('additive','spline','specialist'):
            b=fit_model(values,rows,np.ones(len(rows),bool),['density','aim'],kind=kind)
            prediction=predict(values,b);self.assertTrue((np.diff(prediction)>=-1e-12).all())
            from arcaea.model.independent import design,matrix
            parts=design(matrix(values,b['features']),b)*np.asarray(b['parameters'])
            np.testing.assert_allclose(parts.sum(1),prediction,atol=1e-12)




class StructuralExplainability(unittest.TestCase):
    def bundle(self,method='spline'):
        return dict(features=['density','aim'],method=method,median=[2.,3.],scale=[4.,8.],observed=[True,True],parameters=[7.,2.,3.,.5,1.],aggregation='tail',upperSlopeFloor=.2)

    def test_analytical_sensitivity_matches_normalized_coordinate_derivative(self):
        from arcaea.model.independent import point_details
        for method in ('spline','convex-spline','floored-spline'):
            b=self.bundle(method)
            for z in (.4,1.,1.5):
                values={key:float(np.expm1(z*np.log1p(b['scale'][i]))) for i,key in enumerate(b['features'])}
                point=point_details(values,b)
                for i,key in enumerate(b['features']):
                    shifted=dict(values);shifted[key]=float(np.expm1((z+1e-6)*np.log1p(b['scale'][i])))
                    finite=(predict([shifted],b)[0]-predict([values],b)[0])/1e-6
                    self.assertAlmostEqual(point['localSensitivity'][key],finite,places=6)
                self.assertAlmostEqual(sum(point['marginalShares'].values()),1.)
                self.assertAlmostEqual(point['intercept']+point['observedDemandContributionSum']+point['imputedPopulationContributionSum'],point['estimate'])

    def test_s_is_aff_only_and_zero_marginal_shares_are_null(self):
        from arcaea.model.independent import point_details,grouped_s_trends
        b=self.bundle();a=point_details(dict(density=2.,aim=None),b);c=point_details(dict(density=2.,aim=100.),b)
        self.assertEqual(a['affIndependentDemandIndex'],c['affIndependentDemandIndex'])
        b['parameters']=[99.,0.,0.,0.,0.];zero=point_details(dict(density=2.,aim=None),b)
        self.assertEqual(zero['affIndependentDemandIndex'],a['affIndependentDemandIndex'])
        self.assertEqual(zero['marginalShares'],dict(density=None,aim=None));self.assertFalse(zero['marginalShareDefined'])
        groups=grouped_s_trends([zero])['groups'];self.assertEqual(groups[0]['definedShareCount'],0)
        self.assertIsNone(groups[0]['marginalShares']['density'])
        self.assertIsNone(point_details(dict(density=None,aim=3.),b)['affIndependentDemandIndex'])

    def test_trace_join_matches_original_nested_scan_with_boundaries_and_unsorted_inputs(self):
        from arcaea.model.independent import join_trace
        rng=np.random.default_rng(72);origin=1234
        contacts=[dict(id=str(i),finger='L.index',startMs=int(a),endMs=int(a+d)) for i,(a,d) in enumerate(zip(rng.integers(-10,500,80),rng.integers(0,200,80)))]
        hits=[dict(timeMs=int(t),judgment=str(i)) for i,t in enumerate(rng.integers(0,510,120))]
        hits.extend([dict(timeMs=0,judgment='left-edge'),dict(timeMs=100,judgment='right-edge')])
        plan=dict(timeOriginMs=origin,contacts=contacts,report=dict(judgmentHits=hits))
        windows=[dict(startMs=a+origin,endMs=b+origin) for a,b in [(0,100),(100,200),(200,300),(25,60),(25,350),(400,500)]]
        join_trace(windows,plan,'explained')
        for e in windows:
            a,b=e['startMs']-origin,e['endMs']-origin
            expected=[dict(id=c['id'],finger=c['finger'],startMs=c['startMs']+origin,endMs=c['endMs']+origin) for c in contacts if c['startMs']<b and c['endMs']>a]
            self.assertEqual(e['contacts'],expected)
            self.assertEqual(e['judgments'],[h['judgment'] for h in hits if a<=h['timeMs']<b])

    def test_expectation_uses_only_training_aff_features_and_never_changes_raw_nulls(self):
        from arcaea.model.independent import fit_model,normalized,matrix
        features=[dict(density=float(i),aim=float(2*i)) for i in range(1,10)]+[dict(density=6.,aim=None)]
        rows=[dict(community=8.+i*.2,official=8.,quality=dict(executionWeight=1.)) for i in range(10)]
        train=np.arange(10)<8
        b=fit_model(features,rows,train,['density','aim'],imputation='aff-linear')
        changed=copy.deepcopy(features);changed[-2]['aim']=1e6
        labels=copy.deepcopy(rows)
        for r in labels:r['community']=99.;r['quality']['executionWeight']=.5
        c=fit_model(changed,labels,train,['density','aim'],imputation='aff-linear')
        self.assertEqual(b['affExpectation'],c['affExpectation'])
        self.assertFalse(b['affExpectation']['labelsUsed']);self.assertFalse(b['affExpectation']['missingnessIndicators'])
        self.assertGreater(normalized(matrix([features[-1]],b['features']),b)[0,1],0)
        self.assertIsNone(features[-1]['aim'])

    def test_coarse_interval_residual_and_floor_with_independent_nodes(self):
        from arcaea.model.independent import target_residual,point_details
        rows=[dict(community=None,official=7.3,quality=dict(executionWeight=1.)) for _ in range(4)]
        np.testing.assert_allclose(target_residual(np.array([6.,7.,7.8,9.]),rows,True),[-1.,0.,0.,1.])
        values=[dict(density=float(i)) for i in range(1,21)]
        rows=[dict(community=8.+i*.1,official=8.+i*.1,quality=dict(executionWeight=1.)) for i in range(20)]
        for kind,alpha in [('convex-spline',1.),('floored-spline',.2)]:
            b=fit_model(values,rows,np.ones(20,bool),['density'],kind=kind,knot_quantile=.75,anchor_references=dict(density=2.),interval_official=True)
            raw_knot=np.expm1(b['knots'][0]*np.log1p(b['scale'][0]))
            self.assertAlmostEqual(raw_knot,np.quantile(np.arange(1,21),.75));self.assertGreater(b['knots'][0],1.)
            point=point_details(dict(density=100.),b)
            self.assertGreaterEqual(point['upperSlopes']['density']+1e-12,alpha*point['lowSlopes']['density'])
            self.assertGreater(point['upperSlopes']['density'],0.)

    def test_joint_interval_expectation_fit_ignores_validation_labels(self):
        from arcaea.model.joint_combination_study import fit_joint
        values=[dict(density=float(i+1),aim=float(i+1)*.7 if i%4 else None) for i in range(30)]
        rows=[dict(community=8.+i*.1 if i>7 else None,official=7.5 if i<=7 else 8.+i*.1,quality=dict(executionWeight=.75)) for i in range(30)]
        train=np.arange(30)%5!=0
        parent=dict(anchorReferences={},method='floored-spline',qualityWeighted=True,endpointBound=None)
        options=dict(interval_official=True,imputation='aff-linear',knot_quantile=.75)
        b=fit_joint(values,rows,train,['density','aim'],parent,**options)
        changed=copy.deepcopy(rows)
        for i,use in enumerate(train):
            if not use:changed[i].update(community=-999.,official=999.)
        c=fit_joint(values,changed,train,['density','aim'],parent,**options)
        np.testing.assert_allclose(b['parameters'],c['parameters'],atol=1e-9)
        self.assertEqual(b['affExpectation'],c['affExpectation'])

    def test_structural_study_refuses_heldout_before_opening_features(self):
        from unittest.mock import patch
        from arcaea.model.structural_development import run
        with tempfile.TemporaryDirectory() as temp:
            with patch('arcaea.model.structural_development.read',return_value=dict(rows=[dict(split='heldout')])) as reader:
                with self.assertRaises(ValueError):run(Path(temp),Path(temp)/'output',replicates=1)
                self.assertEqual(reader.call_count,1)


if __name__=='__main__':unittest.main()
