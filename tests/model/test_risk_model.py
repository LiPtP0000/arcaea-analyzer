"""Risk exposure, zero mechanisms, history recovery and analytic derivatives."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import copy,sys,unittest
from pathlib import Path
import numpy as np
ROOT=PROJECT_ROOT;sys.path.insert(0,str(ROOT/'src'))
import arcaea.common.json_codec as json
from arcaea.model.formulas import PHYSICAL,encode,history,raw_axes,packed,forward_encoded,initial_parameters,summarize,work_power,note_window_rhythm,active_arc_moments,joint_onset_pattern
from arcaea.model.fit_native import RiskForward

SPEC=json.loads((ROOT/'config/model.json').read_bytes())

def trajectory(seconds=40,work=24,rate=6):
    n=int(seconds*4);times=np.arange(n)*250.
    d={k:np.zeros((n,3 if k=='multi' else 2)) for k in ('exposure','presses','rate','occupied','aimDistance','aimPressure','aimCount','movement','cross','arcSpeed','arcTurn','coordination','rhythm','multi','reading','work')}
    d.update(time=times,end=times+250)
    d['work'][:]=work;d['rate'][:]=rate;d['exposure'][:]=rate*.25;d['presses'][:]=rate*.25
    d['axisExposure']=np.repeat(d['exposure'][:,:,None],8,axis=2)
    return d

class RiskModelTest(unittest.TestCase):
    def test_smooth_aim_keeps_finite_demand_and_responds_to_time_and_distance(self):
        from tests.demands.test_extraction import measure
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        text='AudioOffset:0\n-\ntiming(0,120,4);'+''.join(f'({i*300},{i%4+1});' for i in range(24))
        record=measure(text);bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['formulas'].update(aimWidthMode='centred-target',aimPrecisionMode='target-type',aimResponse='capacity-ratio',aimCapacity=20.,aimTimeExponent=0.)
        normal=native_score(record,bundle)
        self.assertGreater(normal['features']['aim'],0)
        for kind in ('time','distance'):
            changed=copy.deepcopy(record)
            for key in ('ledger','mirrorLedger'):
                if key not in changed['risk']:continue
                for row in changed['risk'][key]['aimAcquisitions']:row[3 if kind=='time' else 7]*=2
            result=native_score(changed,bundle)
            if kind=='time':self.assertLess(result['features']['aim'],normal['features']['aim'])
            else:self.assertGreater(result['features']['aim'],normal['features']['aim'])
            expected=forward_encoded(packed(encode(changed),m['formulas'],m['reference'],m['total']),m['parameters'])
            self.assertAlmostEqual(result['estimate'],expected,places=9)
        zero=measure('AudioOffset:0\n-\ntiming(0,120,4);'+''.join(f'({i*300},1);' for i in range(24)))
        self.assertEqual(native_score(zero,bundle)['features']['aim'],0)

    def test_split_multi_initialization_preserves_aff_scores_and_classification(self):
        from tests.demands.test_extraction import measure
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        # Three separated non-released colors have an independent necessary-
        # contact bound. Two Holds plus mid keys can use index excursions.
        record=measure('AudioOffset:0\n-\ntiming(0,120,4);'+''.join(
            f'arc(0,4000,{x},{x},s,1,1,{color},none,false);' for color,x in enumerate((0,.5,1))))
        self.assertTrue(record['risk']['requiresMultiFinger'])
        bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel'];m['formulas']['multiControlMode']='paired-independent-rate'
        before=native_score(record,bundle)
        m['formulas']['multiAnchoredWeight']=m['formulas']['multiWeights'][1]*m['formulas'].get('multiActivationSeconds',.2)
        after=native_score(record,bundle)
        self.assertAlmostEqual(before['features']['multi'],after['features']['multi'],places=10)
        self.assertAlmostEqual(before['estimate'],after['estimate'],places=10)
        for weight in (0.,1.):
            m['formulas']['multiAnchoredWeight']=weight
            actual=native_score(record,bundle);expected=forward_encoded(packed(encode(record),m['formulas'],m['reference'],m['total']),m['parameters'])
            self.assertAlmostEqual(actual['estimate'],expected,places=9)

    def test_split_anchored_control_does_not_change_continuous_motion(self):
        data=trajectory(2);data['multi'][:,0]=1
        data['ledger']=dict(contacts=np.empty((0,2)),transfers=np.empty((0,5)),reading=np.empty((0,5)),multiSamples=np.array([[0,2,1,1,.5,0,1]],dtype=float),multiAnchored=np.empty(0))
        formula=dict(SPEC['formulas'],multiControlMode='paired-independent-rate',multiAnchoredWeight=0.)
        without,_=raw_axes(data,formula);with_weight,_=raw_axes(data,dict(formula,multiAnchoredWeight=2.))
        np.testing.assert_allclose(without[:,:,6],with_weight[:,:,6],rtol=0,atol=0)
        data['ledger']['multiAnchored']=np.array([250,500,750]);data.pop('pairedMultiRateParts')
        activated,_=raw_axes(data,dict(formula,multiAnchoredWeight=2.))
        self.assertGreater(float(activated[:,:,6].max()),float(without[:,:,6].max()))

    def test_new_aim_and_split_multi_keep_empty_aff_zero(self):
        from tests.demands.test_extraction import measure
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        record=measure('AudioOffset:0\n-\ntiming(0,120,4);');bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['formulas'].update(aimWidthMode='centred-target',aimResponse='capacity-ratio',aimCapacity=0.,multiControlMode='paired-independent-rate',multiAnchoredWeight=0.)
        self.assertEqual(native_score(record,bundle)['estimate'],0)
        self.assertEqual(forward_encoded(packed(encode(record),m['formulas'],m['reference'],m['total']),m['parameters']),0)

    def test_completed_folds_are_reused_only_when_their_predictions_reconcile(self):
        from unittest.mock import patch
        from arcaea.model.training import cross_validate
        labels=np.linspace(8.1,10.8,12);charts=[dict(official=v) for v in labels];outer=np.arange(12)%2;inner=np.arange(12)%3
        def fitted(converter,labels,mask,ridge,**kwargs):return dict(parameters=[.1],ridge=ridge,success=True,projectedGradient=0.)
        def converter(pars):return labels+pars[0]
        with patch('arcaea.model.training.fit',side_effect=fitted):original=cross_validate(converter,charts,[.01],outer,inner,nested=False)
        with patch('arcaea.model.training.fit',side_effect=AssertionError('A completed fold must not be refitted')):
            resumed=cross_validate(converter,charts,[.01],outer,inner,nested=False,completed_folds=original['folds'])
        np.testing.assert_array_equal(original['predictions'],resumed['predictions'])
        altered=copy.deepcopy(original['folds']);altered[0]['fit']['parameters']=[.2]
        with self.assertRaises(ValueError):cross_validate(converter,charts,[.01],outer,inner,nested=False,completed_folds=altered)

    def test_same_pair_multi_motion_matches_independent_aff_scoring(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        record=measure(fixture(events=55));bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['formulas']['multiControlMode']='paired-independent-rate'
        actual=native_score(record,bundle)
        expected=forward_encoded(packed(encode(record),m['formulas'],m['reference'],m['total']),m['parameters'])
        self.assertAlmostEqual(actual['estimate'],expected,places=9)
        self.assertAlmostEqual(actual['baseContribution']+sum(actual['contributions'].values()),actual['estimate'],places=9)

    def test_outer_initialization_does_not_enter_inner_validation_fits(self):
        from unittest.mock import patch
        from arcaea.model.training import cross_validate
        labels=np.linspace(8.1,10.8,12);charts=[dict(official=v) for v in labels]
        outer=np.arange(12)%2;inner=np.arange(12)%3;calls=[]
        def fitted(converter,labels,mask,ridge,**kwargs):
            calls.append((mask.copy(),kwargs.get('initial')))
            return dict(parameters=[.1],success=True,projectedGradient=0.)
        def converter(pars):return labels+pars[0]
        with patch('arcaea.model.training.fit',side_effect=fitted):
            cross_validate(converter,charts,[.01],outer,inner,fold_initials={0:[.2],1:[.3]})
        self.assertEqual(sum(start is not None for mask,start in calls),2)
        for mask,start in calls:
            if start is not None:np.testing.assert_array_equal(mask,outer!=(0 if start==[.2] else 1))
            else:self.assertLess(mask.sum(),6)

    def test_fixed_axis_shapes_preserve_the_declared_axes_and_parameter_count(self):
        from arcaea.model.training import fit,conversion_bounds
        total=dict(axisWeightBounds=[.25,4],enduranceWeightBounds=[.25,2],compoundBounds=[1,1],riskExponentBounds=[1,8],continuousRiskExposureBounds=[.25,16],curvatureMode='per-axis',mechanismExponentBoundsByAxis={'reading':[1,1],'multi':[1,1]})
        def converter(parameters,gradient=False):
            prediction=np.array([7+parameters[0]])
            jac=np.zeros((1,len(parameters)));jac[0,0]=1
            return (prediction,jac) if gradient else prediction
        result=fit(converter,np.array([8.]),np.array([True]),.001,parameter_bounds=conversion_bounds(total))
        self.assertTrue(result['success'])
        self.assertEqual(result['fixedParameterIndices'],[8,18,19])
        self.assertEqual(result['freeParameterCount'],17)
        self.assertEqual(result['parameters'][18:20],[1,1])

    def test_nested_ridge_selection_excludes_numerically_failed_fits(self):
        from unittest.mock import patch
        from arcaea.model.training import cross_validate
        labels=np.linspace(8.1,10.8,12);charts=[dict(official=v) for v in labels]
        outer=np.arange(12)%2;inner=np.arange(12)%3;events=[]
        def fitted(converter,labels,mask,ridge,**kwargs):
            return dict(parameters=[0. if ridge==.001 else .2],success=ridge!=.001,projectedGradient=.01 if ridge==.001 else 0.)
        def converter(pars):return labels+pars[0]
        with patch('arcaea.model.training.fit',side_effect=fitted):
            result=cross_validate(converter,charts,[.001,.01],outer,inner,fit_jobs=2,
                selection_progress=lambda *event:events.append(event))
        self.assertEqual(result['selectedRidges'],[.01,.01])
        self.assertEqual(len(events),12)
        for row in result['folds']:
            self.assertFalse(row['selection'][0]['eligible'])
            self.assertTrue(row['selection'][1]['eligible'])

    def test_typed_opportunities_do_not_multiply_arc_by_unrelated_presses(self):
        from arcaea.model.formulas import typed_tasks
        data=trajectory(2);data['ledger']={'motion':np.array([[0,2000,0,2.,0.]])}
        data['exposure']=data['presses']+np.array([.25,0.])
        q=np.zeros((8,2,8));q[:,:,3]=2.;zero=np.zeros((8,2));total=dict(densityOccupationWeight=.15)
        pars=np.asarray(initial_parameters());pars[1]=0
        before=typed_tasks(data,q,zero,zero,total)
        changed=copy.deepcopy(data);changed['presses']*=5;changed['exposure']=changed['presses']+np.array([.25,0.])
        after=typed_tasks(changed,q,zero,zero,total)
        self.assertAlmostEqual(forward_encoded([before],pars),forward_encoded([after],pars),places=12)
        np.testing.assert_allclose(RiskForward([[before],[after]])(pars),[forward_encoded([before],pars)]*2,atol=1e-12)

    def test_arc_control_scope_preserves_mass_and_excludes_unrelated_presses(self):
        from arcaea.model.formulas import arc_control_tasks
        data=trajectory(2);data['exposure']=data['presses']+np.array([.25,0.])
        q=np.zeros((8,2,8));q[:,:,3]=2.;zero=np.zeros((8,2));pars=np.array(initial_parameters());pars[1]=0
        original=(q,zero,zero,data['exposure'],data['exposure']-data['presses']);scoped=arc_control_tasks(data,q,zero,zero)
        self.assertEqual(float(original[3].sum()),float(scoped[3].sum()))
        self.assertEqual(float(original[4].sum()),float(scoped[4].sum()))
        self.assertLess(forward_encoded([scoped],pars),forward_encoded([original],pars))
        changed=copy.deepcopy(data);changed['exposure']+=4*changed['presses'];changed['presses']*=5
        more=arc_control_tasks(changed,q,zero,zero)
        self.assertAlmostEqual(forward_encoded([scoped],pars),forward_encoded([more],pars),places=12)
        q[:,:,3]=0;q[:,:,2]=1
        unchanged=arc_control_tasks(data,q,zero,zero)
        self.assertAlmostEqual(forward_encoded([unchanged],pars),forward_encoded([(q,zero,zero,original[3],original[4])],pars),places=12)

    def test_arc_control_scope_matches_aff_scoring_and_axis_derivatives(self):
        self.check_anchored_response_aff('power',task_mode='arc-control')

    def test_typed_opportunities_do_not_multiply_rhythm_by_extra_holding(self):
        from arcaea.model.formulas import typed_tasks
        data=trajectory(2);data['ledger']={'motion':np.empty((0,5))}
        q=np.zeros((8,2,8));q[:,:,4]=1.5;zero=np.zeros((8,2));total=dict(densityOccupationWeight=.15)
        pars=np.asarray(initial_parameters());pars[1]=0
        before=typed_tasks(data,q,zero,zero,total)
        changed=copy.deepcopy(data);changed['exposure']+=.25
        after=typed_tasks(changed,q,zero,zero,total)
        self.assertAlmostEqual(forward_encoded([before],pars),forward_encoded([after],pars),places=12)
        repeated=[tuple(np.concatenate((a,a)) for a in after)]
        self.assertAlmostEqual(forward_encoded(repeated,pars,details=True)['risk'],2*forward_encoded([after],pars,details=True)['risk'])

    def test_typed_tasks_match_independent_aff_scoring_and_sensitivities(self):
        self.check_anchored_response_aff('power',task_mode='typed')
        self.check_anchored_response_aff('power','presence-severity','independent',task_mode='typed')

    def test_band_mean_constraints_have_correct_jacobian_without_held_label_leakage(self):
        from arcaea.model.training import BandBiasConstraint
        labels=np.array([7.3,8.2,8.5,9.4,11.5,10.]);training=np.array([True]*5+[False]);edges=[7,8,9,10,11]
        constraint=BandBiasConstraint(labels,training,edges,.05);design=np.c_[np.ones(6),np.arange(6)/5]
        prediction=labels+design@np.array([.1,.2]);values,jac=constraint(prediction,design)
        for k in range(2):
            numeric=(constraint(prediction+design[:,k]*1e-6,design)[0]-constraint(prediction-design[:,k]*1e-6,design)[0])/2e-6
            np.testing.assert_allclose(jac[:,k],numeric,atol=1e-9)
        labels[-1]=12.;second=BandBiasConstraint(labels,training,edges,.05)
        np.testing.assert_allclose(values,second(prediction,design)[0])
        self.assertEqual([r['lower'] for r in constraint.describe(prediction)['bands']],[8.,9.,11.])

    def test_constrained_stationarity_checks_multiplier_sign_and_feasibility(self):
        from arcaea.model.training import constrained_stationarity
        residual,violation=constrained_stationarity(np.array([1.]),np.array([-2.]),[(-5,5)],np.array([0.]),np.array([[-1.]]))
        self.assertEqual(residual,0);self.assertEqual(violation,0)
        residual,_=constrained_stationarity(np.array([0.]),np.array([-4.]),[(-5,5)],np.array([1.]),np.array([[-1.]]))
        self.assertEqual(residual,4)
        _,violation=constrained_stationarity(np.array([1.1]),np.array([-1.8]),[(-5,5)],np.array([-.1]),np.array([[-1.]]))
        self.assertAlmostEqual(violation,.1)

    def test_constrained_fit_honours_training_band_means(self):
        from arcaea.model.training import fit
        x=np.array([-.5,0,.2,1,1.2,2.2,2.4,3.4,3.6]);labels=8+x;labels[0]=7.3
        def converter(pars,gradient=False):
            pred=pars[0]+pars[1]*x;jac=np.zeros((len(x),len(pars)));jac[:,0]=1;jac[:,1]=x
            return (pred,jac) if gradient else pred
        result=fit(converter,labels,np.ones(len(x),dtype=bool),1.,maxiter=200,
            parameter_bounds=dict(axes=(.25,15),endurance=(.5,2),compound=(0,1),riskExponent=(1,4),continuous=(.25,16)),
            band_edges=[7,8,9,10,11],band_bias_tolerance=.02)
        self.assertTrue(result['success'],result)
        from arcaea.common import json_codec as standard_json
        standard_json.dumps(result,allow_nan=False)
        self.assertIsInstance(result['freeParameterCount'],int)
        self.assertEqual(result['stationarityKind'],'inequality-kkt')
        self.assertLessEqual(result['constraintViolation'],1e-6)
        self.assertTrue(all(abs(row['bias'])<=.020001 for row in result['trainingBandCalibration']['bands']))

    def test_independent_density_response_has_correct_gradients_and_aff_scores(self):
        for multi in ('power','presence-severity'):
            self.check_anchored_response_gradients('power',multi,'independent')
            self.check_anchored_response_aff('power',multi,'independent')

    def test_multi_presence_and_severity_have_separate_costs_and_correct_gradients(self):
        self.check_anchored_response_gradients('power','presence-severity')
        self.check_anchored_response_aff('power','presence-severity')
        pars=np.r_[initial_parameters(),np.ones(6)];charts=[]
        for level in (0,.01,1,4):
            q=np.zeros((1,2,8));q[:,:,6]=level
            charts.append([(q,np.zeros((1,2)),np.zeros((1,2)),np.ones((1,2)),np.zeros((1,2)))])
        actual=RiskForward(charts,curvature_mode='per-axis',multi_response='presence-severity')(pars)
        cost=np.sqrt(pars[11]*np.expm1(actual/pars[10])/2)
        np.testing.assert_allclose(cost,[0,.505,1,2.5],atol=1e-12)

    def test_formula_order_margin_stops_rewarding_already_separated_pairs(self):
        from arcaea.model.training import ordinal_pair_loss
        settings=dict(pairLoss='squared-hinge',rankingMargin=.02,rankingTemperature=.08,tieTolerance=.08,tieScale=.2)
        self.assertEqual(ordinal_pair_loss(.03,'left',settings),0)
        self.assertEqual(ordinal_pair_loss(.8,'left',settings),0)
        self.assertEqual(ordinal_pair_loss(-.03,'right',settings),0)
        self.assertGreater(ordinal_pair_loss(-.3,'left',settings),ordinal_pair_loss(-.1,'left',settings))
        self.assertEqual(ordinal_pair_loss(.04,'tie',settings),0)
        settings['pairLoss']='bounded-hinge'
        self.assertEqual(ordinal_pair_loss(.03,'left',settings),0)
        self.assertEqual(ordinal_pair_loss(-.3,'left',settings),1)
        self.assertEqual(ordinal_pair_loss(-30.,'left',settings),1)
        self.assertLess(ordinal_pair_loss(-.01,'left',settings),1)

    def test_finite_slope_cost_has_zero_anchor_bounded_origin_and_monotone_severity(self):
        pars=np.r_[initial_parameters(),np.ones(6)];pars[18:20]=.25
        charts=[];levels=[0,1e-12,.001,1,4]
        for level in levels:
            q=np.zeros((1,2,8));q[:,:,6]=level;zero=np.zeros((1,2))
            charts.append([(q,zero,zero,np.ones((1,2)),zero)])
        actual=RiskForward(charts,curvature_mode='per-axis',finite_slope_axes=('multi','reading'))(pars)
        response=np.sqrt(pars[11]*np.expm1(actual/pars[10])/2)
        self.assertEqual(response[0],0);self.assertAlmostEqual(response[3],1)
        self.assertLess(response[1]/levels[1],2)
        self.assertTrue(np.all(np.diff(response)>0));self.assertLess(response[-1],levels[-1])

    def test_finite_slope_axes_match_reference_gradients(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        rng=np.random.default_rng(397);q=rng.uniform(.01,2,(7,2,8));q[:,:,1]=0;q[0]=0
        zero=np.zeros((7,2));branches=[(q,np.ones((7,2))*.4,np.ones((7,2))*.2,np.ones((7,2)),np.ones((7,2))*.3)]
        pars=np.r_[initial_parameters(),np.ones(6)];pars[18:20]=.25
        for axes in (('multi',),('multi','reading')):
            converter=RiskForward([branches],curvature_mode='per-axis',coupling='local-load',finite_slope_axes=axes)
            actual,jac=converter(pars,True)
            self.assertAlmostEqual(actual[0],forward_encoded(branches,pars,curvature_mode='per-axis',coupling='local-load',finite_slope_axes=axes),places=10)
            for k in range(len(pars)):
                left=pars.copy();right=pars.copy();left[k]-=1e-5;right[k]+=1e-5
                np.testing.assert_allclose(jac[:,k],(converter(right)-converter(left))/2e-5,atol=1e-7,rtol=1e-6)
    def test_finite_slope_axes_match_aff_sensitivities(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        pars=np.r_[initial_parameters(),np.ones(6)];pars[18:20]=.25
        record=measure(fixture(events=55));bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['parameters']=pars.tolist();m['total'].update(curvatureMode='per-axis',finiteSlopeAxes=['multi','reading'])
        actual=native_score(record,bundle)
        expected=forward_encoded(packed(encode(record),m['formulas'],m['reference'],m['total']),pars,curvature_mode='per-axis',finite_slope_axes=('multi','reading'))
        self.assertAlmostEqual(actual['estimate'],expected,places=9)
        for k,axis in ((6,'multi'),(7,'reading')):
            values=[]
            for amount in (1-1e-5,1+1e-5):
                changed=copy.deepcopy(record);changed['riskAxisScales']=[1.]*8;changed['riskAxisScales'][k]=amount
                values.append(native_score(changed,bundle)['estimate'])
            self.assertAlmostEqual(actual['axisScaleDerivative'][axis],(values[1]-values[0])/2e-5,places=6)

    def test_spatial_predictability_is_distinct_from_tempo_and_mirror_labels(self):
        from arcaea.demands.spatial_native import evaluate
        rng=np.random.default_rng(498);times=np.arange(160)*125.
        regular=np.c_[times,np.arange(160)%4,np.zeros((160,2)),np.ones(160)]
        random=regular.copy();random[:,1:4]=rng.integers(-2,3,(160,3))
        queries=np.arange(0,20001,250.)
        self.assertTrue(np.all(evaluate(regular,queries)==0))
        actual=evaluate(random,queries)
        np.testing.assert_allclose(actual,evaluate(random,queries,reference=True),atol=1e-12)
        self.assertGreater(actual[-1],.5)
        mirrored=random.copy();mirrored[:,1]*=-1
        np.testing.assert_allclose(actual,evaluate(mirrored,queries),atol=1e-12)
        slowed=random.copy();slowed[:,0]*=2
        np.testing.assert_allclose(actual,evaluate(slowed,queries*2),atol=1e-12)

    def test_spatial_reading_matches_aff_and_preserves_rhythm_under_layout_changes(self):
        from tests.demands.test_extraction import measure
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        rng=np.random.default_rng(87);lanes=rng.integers(1,5,100);bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['formulas'].update(readingLeadMode='recognition-budget',readingMemoryCredit=.35,readingSpatialWeight=.7)
        readings=[];rhythms=[]
        for layout in (lanes,5-lanes,np.arange(100)%4+1):
            text='AudioOffset:0\n-\ntiming(0,120,4);\n'+'\n'.join(f'({i*125},{lane});' for i,lane in enumerate(layout))
            record=measure(text);actual=native_score(record,bundle)
            expected=forward_encoded(packed(encode(record),m['formulas'],m['reference'],m['total']),m['parameters'])
            self.assertAlmostEqual(actual['estimate'],expected,places=9)
            readings.append(actual['features']['reading']);rhythms.append(actual['features']['rhythm'])
        self.assertGreater(readings[0],.1);self.assertAlmostEqual(readings[0],readings[1],places=10)
        self.assertEqual(readings[2],0)
        np.testing.assert_allclose(rhythms,rhythms[0],atol=1e-12)

    def test_reading_budget_credits_earlier_clear_time_and_preserves_occlusion_order(self):
        data=trajectory(1);formula=dict(SPEC['formulas'],readingLeadMode='recognition-budget',readingMemoryCredit=.25,readingArcWeight=1.,readingSVWeight=.4)
        data['ledger']=dict(transfers=np.empty((0,5)),reading=np.array([[0,0,100,0,.25,1600]],dtype=float))
        values,_=raw_axes(data,formula)
        self.assertAlmostEqual(values[0,0,7],.25)
        formula['readingMemoryCredit']=.5;values,_=raw_axes(data,formula)
        self.assertEqual(values[0,0,7],0)  # Target was already identifiable.
        values_by_occlusion=[]
        for occlusion in np.linspace(0,1,21):
            data['ledger']['reading'][0,4]=occlusion
            values_by_occlusion.append(raw_axes(data,formula)[0][0,0,7])
        self.assertTrue(np.all(np.diff(values_by_occlusion)>=0))
        data['ledger']['reading'][0,4]=.25;data['ledger']['reading'][0,3]=.3
        self.assertAlmostEqual(raw_axes(data,formula)[0][0,0,7],.12)
        data['ledger']['reading']=data['ledger']['reading'][:,:5]
        with self.assertRaisesRegex(ValueError,'Visible-time'):raw_axes(data,formula)

    def test_reading_budget_matches_independent_aff_score_and_requires_visible_evidence(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        import subprocess
        record=measure(fixture(events=70));bundle=risk_fixture_bundle();model=bundle['predictor']['riskModel']
        model['formulas'].update(readingLeadMode='recognition-budget',readingMemoryCredit=.35)
        actual=native_score(record,bundle)
        expected=forward_encoded(packed(encode(record),model['formulas'],model['reference'],model['total']),model['parameters'])
        self.assertAlmostEqual(actual['estimate'],expected,places=10)
        for name in ('ledger','mirrorLedger'):
            if name in record['risk']:
                for row in record['risk'][name]['reading']:del row[5:]
        with self.assertRaises(subprocess.CalledProcessError):native_score(record,bundle)

    def test_anchored_response_preserves_units_and_has_native_parameter_gradients(self):
        for mode in ('power','anchored-hinge','shifted-power','linear-tail-power','anchor-spline'):self.check_anchored_response_gradients(mode)

    def check_anchored_response_gradients(self,response_mode,multi_response='power',density_curvature='linear'):
        rng=np.random.default_rng(327);q=rng.uniform(.05,2.5,(9,2,8));q[:,:,1]=0;q[0]=0
        branches=[(q,rng.uniform(.1,1,(9,2)),rng.uniform(0,.4,(9,2)),np.ones((9,2)),np.full((9,2),.3))]
        pars=np.r_[initial_parameters()[:13],rng.uniform(.4,2.5,21)] if response_mode=='anchor-spline' else np.r_[initial_parameters(),[1.3,.7,1.6,.5,2.,.8]]
        pars[9]=2.7;pars[13]=1.8;q[1,0,0]=.019
        if density_curvature=='independent':pars=np.r_[pars,1.4]
        for aggregation in ('sum','exposure-mean'):
            for coupling in ('risk-mixture','local-load'):
                pars[1]=1.3 if coupling=='local-load' else .8
                for combination in ('local-compound','separate-mechanisms'):
                    eta=.5 if aggregation=='sum' else 0.
                    converter=RiskForward([branches],aggregation,coupling,density_curvature,combination,'shared','per-axis',response_mode,eta,multi_response)
                    prediction,jac=converter(pars,True)
                    expected=forward_encoded(branches,pars,aggregation=aggregation,coupling=coupling,combination=combination,curvature_mode='per-axis',mechanism_response=response_mode,exposure_normalization_power=eta,multi_response=multi_response,density_curvature=density_curvature)
                    self.assertAlmostEqual(prediction[0],expected,places=10)
                    for k in range(len(pars)):
                        left=pars.copy();right=pars.copy();left[k]-=1e-5;right[k]+=1e-5
                        numeric=(converter(right)-converter(left))/2e-5
                        np.testing.assert_allclose(jac[:,k],numeric,atol=1e-7,rtol=1e-6)
        pars[13:]=1
        if multi_response=='power':self.assertAlmostEqual(forward_encoded(branches,np.r_[pars[:13],np.ones(7)],coupling='local-load',curvature_mode='per-axis'),forward_encoded(branches,pars,coupling='local-load',curvature_mode='per-axis',mechanism_response=response_mode,density_curvature=density_curvature),places=12)

    def test_anchored_response_matches_aff_scores_and_axis_sensitivities(self):
        for mode in ('power','anchored-hinge','shifted-power','linear-tail-power','anchor-spline'):self.check_anchored_response_aff(mode)

    def check_anchored_response_aff(self,response_mode,multi_response='power',density_curvature='linear',task_mode='unified'):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        record=measure(fixture(events=55));bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['parameters']=[*m['parameters'][:13],*([1.3,.7,1.6]*7)] if response_mode=='anchor-spline' else [*m['parameters'],1.3,.7,1.6,.5,2.,.8]
        m['parameters'][13]=1.8
        if density_curvature=='independent':m['parameters'].append(1.4)
        m['total'].update(curvatureMode='per-axis',mechanismResponse=response_mode,fatigueCoupling='local-load',basicTaskCost=.8,exposureNormalizationPower=.5,multiResponse=multi_response,densityCurvature=density_curvature)
        m['total']['taskExposureMode']=task_mode
        for k,axis in enumerate(m['reference']):m['reference'][axis]=1.137+.113*k
        for normalization in (('linear',) if multi_response!='power' else ('linear','log-unit')):
            m['total']['normalization']=normalization
            actual=native_score(record,bundle)
            expected=forward_encoded(packed(encode(record),m['formulas'],m['reference'],m['total']),m['parameters'],curvature_mode='per-axis',mechanism_response=response_mode,coupling='local-load',details=True,exposure_normalization_power=.5,multi_response=multi_response,density_curvature=density_curvature)
            for key in ('estimate','risk','freshRisk','fatigueExtraRisk'):self.assertAlmostEqual(actual[key],expected[key],places=9)
            self.assertAlmostEqual(actual['baseContribution']+sum(actual['contributions'].values()),actual['estimate'],places=10)
            for k,axis in enumerate(('burst','endurance','aim','arc','rhythm','coordination','multi','reading')):
                estimates=[]
                for amount in (1-1e-5,1+1e-5):
                    changed=copy.deepcopy(record);changed['riskAxisScales']=[1.]*8;changed['riskAxisScales'][k]=amount
                    estimates.append(native_score(changed,bundle)['estimate'])
                self.assertAlmostEqual(actual['axisScaleDerivative'][axis],(estimates[1]-estimates[0])/2e-5,places=6,msg=axis)

    def test_anchor_spline_zero_reference_and_global_monotonicity(self):
        rng=np.random.default_rng(193);pars=np.r_[initial_parameters()[:13],np.exp(rng.uniform(-2,3,21))]
        def branch(level):
            q=np.full((1,2,8),level);q[:,:,1]=0
            return [(q,np.zeros((1,2)),np.zeros((1,2)),np.ones((1,2)),np.zeros((1,2)))]
        native=RiskForward([branch(0),branch(1)],curvature_mode='per-axis',mechanism_response='anchor-spline')
        output,jac=native(pars,True)
        np.testing.assert_allclose(jac[:,13:],0,atol=1e-12)
        self.assertEqual(output[0],0)
        expected=forward_encoded(branch(1),np.r_[pars[:13],np.ones(7)],curvature_mode='per-axis')
        self.assertAlmostEqual(output[1],expected,places=12)
        levels=np.r_[0,np.geomspace(1e-8,50,80)]
        ordered=RiskForward([branch(v) for v in levels],curvature_mode='per-axis',mechanism_response='anchor-spline')(pars)
        self.assertTrue(np.all(np.diff(ordered)>0))

    def test_fractional_exposure_keeps_raw_task_mass_separate_from_control_cost(self):
        q=np.zeros((5,2,8));base=np.ones((5,2));h=np.zeros_like(base);exposure=np.full_like(base,2.);control=np.ones_like(base)
        branches=[(q,base,h,exposure,control)];pars=np.asarray(initial_parameters());pars[12]=3.
        plain=forward_encoded(branches,pars,details=True)
        half=forward_encoded(branches,pars,details=True,exposure_normalization_power=.5)
        full=forward_encoded(branches,pars,details=True,exposure_normalization_power=1.)
        self.assertAlmostEqual(half['risk'],plain['risk']/20**.5)
        self.assertAlmostEqual(full['risk'],plain['risk']/20)
        repeated=[tuple(np.concatenate((part,part)) for part in branches[0])]
        repeated_half=forward_encoded(repeated,pars,details=True,exposure_normalization_power=.5)
        self.assertAlmostEqual(repeated_half['risk']/half['risk'],2**.5)
        for bad in (-.1,1.1,float('nan')):
            with self.assertRaises(ValueError):RiskForward([branches],exposure_normalization_power=bad)
            with self.assertRaises(ValueError):forward_encoded(branches,pars,exposure_normalization_power=bad)

    def test_basic_execution_cost_is_exposure_gated_and_matches_aff_scorer(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        for text in ('AudioOffset:0\n-\ntiming(0,120,4);',fixture(events=45)):
            record=measure(text);bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
            m['total']['basicTaskCost']=1.3
            for normalization in ('linear','log-unit'):
                m['total']['normalization']=normalization
                expected=forward_encoded(packed(encode(record),m['formulas'],m['reference'],m['total']),m['parameters'])
                actual=native_score(record,bundle)
                self.assertAlmostEqual(actual['estimate'],expected,places=10)
                if len(record['risk']['rows'])==0:self.assertEqual(actual['estimate'],0)

    def test_band_balanced_interval_objective_has_correct_gradient(self):
        from arcaea.model.training import IntervalObjective
        labels=np.array([7.3,8.2,9.4,9.6,10.8,11.7,12.])
        prediction=np.array([7.5,8.5,9.21,9.9,10.4,11.3,100.])
        training=np.array([True]*6+[False])
        for loss in ('squared','huber'):
            objective=IntervalObjective(labels,training,loss,.2,[7,8,9,10,11],2.,.5)
            value,gradient=objective(prediction)
            for k in range(len(prediction)):
                left=prediction.copy();right=prediction.copy();left[k]-=1e-6;right[k]+=1e-6
                numeric=(objective(right)[0]-objective(left)[0])/2e-6
                self.assertAlmostEqual(gradient[k],numeric,places=7)
            self.assertEqual(gradient[0],0)  # Inside the coarse 7.x interval.
            self.assertEqual(gradient[-1],0)

    def test_training_balance_ignores_held_song_labels(self):
        from arcaea.model.training import IntervalObjective
        labels=np.array([8.,9.,9.,11.,8.]);training=np.array([True]*4+[False])
        first=IntervalObjective(labels,training,band_edges=[7,8,9,10,11],band_bias_penalty=1,band_weight_power=1)
        labels[-1]=12.
        second=IntervalObjective(labels,training,band_edges=[7,8,9,10,11],band_bias_penalty=1,band_weight_power=1)
        self.assertEqual(first.description,second.description)
        prediction=np.array([8.2,9.1,9.4,10.8,100.])
        self.assertEqual(first(prediction)[0],second(prediction)[0])
        np.testing.assert_array_equal(first(prediction)[1],second(prediction)[1])

    def test_coarse_interval_boundary_is_not_coupled_to_band_mean_bias(self):
        from arcaea.model.training import IntervalObjective
        objective=IntervalObjective(np.array([7.3,7.5,8.1]),np.ones(3,dtype=bool),
            band_edges=[7,8],band_bias_penalty=4)
        prediction=np.array([8.,8.3,8.3]);_,gradient=objective(prediction)
        left=prediction.copy();right=prediction.copy();left[0]-=1e-6;right[0]+=1e-6
        self.assertLess(abs((objective(right)[0]-objective(left)[0])/2e-6-gradient[0]),1e-6)
        self.assertEqual(objective.description['calibratedBands'],[dict(lower=8.,n=1)])

    def test_equal_band_weighting_preserves_each_bands_total_weight(self):
        from arcaea.model.training import IntervalObjective
        labels=np.r_[np.full(10,9.),11.];prediction=np.r_[np.full(10,9.1),10.6]
        training=np.ones(len(labels),dtype=bool)
        objective=IntervalObjective(labels,training,band_edges=[7,8,9,10,11],band_weight_power=1)
        self.assertAlmostEqual(objective(prediction)[0],(.1**2+.4**2)/2)
        regular=IntervalObjective(labels,training)
        self.assertAlmostEqual(regular(prediction)[0],np.mean((prediction-labels)**2))

    def test_smooth_load_retains_moderate_long_work_and_native_parity(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        f=dict(SPEC['formulas'],enduranceReadout='state',fatigueDriver='saturating-power',fatigueResponse='absolute',
            fatigueGraceMode='capacity',fatigueDynamics='asymmetric',fatigueRecoverySeconds=3,
            fatigueThreshold=.65,fatigueTauSeconds=30,freshWindowSeconds=3)
        short=trajectory(3,work=6,rate=6);long=trajectory(40,work=6,rate=6)
        self.assertEqual(float(raw_axes(short,f)[1].max()),0)
        self.assertGreater(float(raw_axes(long,f)[1].max()),0)
        np.testing.assert_allclose(history(long,f),history(long,f,reference=True),atol=1e-12)
        record=measure(fixture(events=80));bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel'];m['formulas'].update(f)
        expected=summarize(encode(record),f);actual=native_score(record,bundle)
        self.assertAlmostEqual(actual['features']['endurance'],expected['intensity']['endurance'],places=10)
        predicted=forward_encoded(packed(encode(record),f,m['reference'],m['total']),m['parameters'])
        self.assertAlmostEqual(actual['estimate'],predicted,places=10)

    def test_recovery_ablation_preserves_loading_and_holds_state_during_rest(self):
        f=dict(SPEC['formulas'],fatigueDriver='excess-fraction',fatigueResponse='absolute',
            fatigueDynamics='asymmetric',fatigueRecoverySeconds=5,freshWindowSeconds=0)
        d=trajectory(30,work=24,rate=24)
        for key in ('work','rate','exposure','presses'):d[key][40:60]=0
        normal=history(d,f);held=history(d,dict(f,fatigueMode='hold-on-recovery'))
        np.testing.assert_allclose(normal[:40],held[:40],atol=1e-12)
        np.testing.assert_allclose(held[40:60],np.repeat(held[39:40],20,axis=0),atol=1e-12)
        self.assertLess(float(normal[59,0]),float(held[59,0]))
        self.assertLessEqual(float(held.max()),1)

    def test_capacity_state_recovers_on_rest_and_ignores_three_second_bursts(self):
        formula=dict(SPEC['formulas'],enduranceReadout='state',fatigueDriver='excess-fraction',fatigueResponse='absolute',
            fatigueGraceMode='capacity',workWindowMode='task-continuous',fatigueThreshold=.4,
            fatigueDynamics='asymmetric',fatigueTauSeconds=30,fatigueRecoverySeconds=5,freshWindowSeconds=3)
        short=trajectory(3,work=24,rate=24)
        _,values=raw_axes(short,formula);np.testing.assert_array_equal(values,0)
        peaks=[]
        for rest in (0,1,2,4,8,16):
            instant=np.r_[np.full(100,24.),np.zeros(rest),np.full(60,24.)]
            data=trajectory(len(instant)/4,work=0,rate=0)
            data['rate'][:]=np.convolve(instant,np.ones(8)/8,'full')[:len(instant),None]
            data['work'][:]=data['rate'];data['exposure'][:]=(instant[:,None]>0);data['presses'][:]=data['exposure']
            _,state=raw_axes(data,formula);peaks.append(float(state[data['exposure']>0].max()))
        self.assertTrue(all(b<=a+1e-12 for a,b in zip(peaks,peaks[1:])),peaks)

    def test_task_continuity_distinguishes_hand_alternation_from_full_rest(self):
        dense=trajectory(40,work=4,rate=4);alternating=copy.deepcopy(dense)
        alternating['presses'][:]=0;alternating['presses'][::2,0]=2;alternating['presses'][1::2,1]=2
        alternating['exposure'][:]=alternating['presses'];alternating['work'][:]=np.where(alternating['exposure']>0,4,0)
        formula=dict(SPEC['formulas'],workWindowMode='task-continuous',fatigueDynamics='asymmetric',fatigueRecoverySeconds=5,fatigueThreshold=.2)
        np.testing.assert_allclose(history(dense,formula),history(alternating,formula),rtol=0,atol=1e-12)
        alternating['exposure'][-20:]=0;alternating['presses'][-20:]=0
        state=history(alternating,formula);self.assertLess(float(state[-1,0]),float(state[-21,0]))

    def test_windowed_effort_does_not_recover_between_equivalent_tap_bins(self):
        dense=trajectory(40,work=4,rate=4);sparse=copy.deepcopy(dense)
        sparse['presses'][::2]*=2;sparse['presses'][1::2]=0;sparse['exposure'][:]=sparse['presses']
        sparse['work'][1::2]=0
        formula=dict(SPEC['formulas'],workWindowMode='continuous-estimate',fatigueThreshold=.2,
            fatigueDynamics='asymmetric',fatigueRecoverySeconds=5)
        np.testing.assert_allclose(work_power(dense,formula),work_power(sparse,formula),rtol=0,atol=1e-12)
        np.testing.assert_allclose(history(dense,formula),history(sparse,formula),rtol=0,atol=1e-12)
        self.assertLess(float(history(sparse,dict(formula,workWindowMode='active-only'))[-1,0]),float(history(sparse,formula)[-1,0]))

    def test_arc_work_uses_the_same_continuous_two_second_window(self):
        data=trajectory(4,work=0,rate=0);data['presses'][:]=0;data['exposure'][:]=0
        data['ledger']=dict(motion=np.array([[0,1000,0,2,0]],dtype=float))
        formula=dict(SPEC['formulas'],workWindowMode='continuous-estimate',workArcWeight=1)
        values=work_power(data,formula)
        self.assertAlmostEqual(float(values[3,0]),4)
        self.assertAlmostEqual(float(values[7,0]),4)
        self.assertAlmostEqual(float(values[11,0]),0)
        np.testing.assert_array_equal(values[:,1],0)

    def test_joint_hand_patterns_distinguish_mixed_roles_from_regular_alternation(self):
        times=np.arange(0,4000,200.)
        alternating=np.array([(t,i%2) for i,t in enumerate(times)])
        synchronous=np.array([(t,h) for t in times for h in (0,1)])
        mixed=np.array([(t,h) for i,t in enumerate(times) for h in ((0,1) if i%2 else (0,))])
        ends=np.arange(250,4001,250.)
        np.testing.assert_array_equal(joint_onset_pattern(alternating,ends,0),0)
        np.testing.assert_array_equal(joint_onset_pattern(synchronous,ends,0),0)
        self.assertGreater(float(joint_onset_pattern(mixed,ends,0)[-1]),0)

    def test_fatigue_reference_changes_units_without_changing_raw_mechanisms(self):
        data=trajectory(40);formula=dict(SPEC['formulas'],enduranceReadout='state',fatigueResponse='relative')
        units={axis:1. for axis in ('burst','endurance','aim','arc','rhythm','coordination','multi','reading')};units['endurance']=.25
        total=SPEC['total'];raw=packed([data],formula,units,total)[0]
        normalized=packed([data],formula,units,dict(total,fatigueNormalization='reference'))[0]
        np.testing.assert_array_equal(raw[0],normalized[0])
        np.testing.assert_allclose(normalized[2],raw[2]/.25,rtol=0,atol=1e-12)
        parameters=np.array(initial_parameters());parameters[1]=.8
        converted=parameters.copy();converted[1]*=.25
        self.assertAlmostEqual(forward_encoded([raw],parameters,coupling='local-load'),forward_encoded([normalized],converted,coupling='local-load'),places=12)

    def test_accumulated_reserve_has_zero_short_burst_and_recovers(self):
        formula=dict(SPEC['formulas'],enduranceReadout='state',fatigueActivation='state-reserve',fatigueResponse='relative',fatigueThreshold=.2)
        values,_=raw_axes(trajectory(3),formula);np.testing.assert_array_equal(values[:,:,1],0)
        data=trajectory(120);_,uninterrupted=raw_axes(data,formula)
        self.assertGreater(float(uninterrupted[-1,0]),float(uninterrupted[40,0]))
        data['exposure'][160:]=0;data['presses'][160:]=0
        _,rested=raw_axes(data,formula)
        self.assertLess(float(rested[-1,0]),float(rested[160,0]))
        self.assertTrue(np.all((rested>=0)&(rested<1)))

    def test_recognition_budget_does_not_erase_arrival_prediction_error(self):
        data=trajectory(1);data['reading'][:,0]=.05
        formula=dict(SPEC['formulas'],readingThreshold=.1,readingSVWeight=.5)
        values,_=raw_axes(data,formula);np.testing.assert_array_equal(values[:,:,7],0)
        data['reading'][:,1]=.2;values,_=raw_axes(data,formula)
        np.testing.assert_allclose(values[:,:,7],.1,atol=1e-12)
        data['reading'][:,0]=.3;data['reading'][:,1]=0
        values,_=raw_axes(data,formula);np.testing.assert_allclose(values[:,:,7],.2,atol=1e-12)

    def test_axis_curves_match_the_independent_aff_scoring_path(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        record=measure(fixture(events=35));branches=encode(record);bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['parameters']=[*m['parameters'],1.1,.6,1.4,.9,1.2,.5]
        m['total'].update(curvatureMode='per-axis',fatigueCoupling='local-load')
        actual=native_score(record,bundle)
        expected=forward_encoded(packed(branches,m['formulas'],m['reference'],m['total']),m['parameters'],coupling='local-load',curvature_mode='per-axis')
        self.assertAlmostEqual(actual['estimate'],expected,places=10)
        self.assertAlmostEqual(actual['baseContribution']+sum(actual['contributions'].values()),actual['estimate'],places=10)

    def test_parallel_inner_fits_preserve_held_song_predictions(self):
        from arcaea.model.training import cross_validate
        rng=np.random.default_rng(903);packed_charts=[]
        for i in range(12):
            q=rng.uniform(.1,1.5,(4,2,8));q[:,:,1]=0
            packed_charts.append([(q,rng.uniform(.2,1,(4,2)),np.full((4,2),.1),np.ones((4,2)),np.full((4,2),.2))])
        converter=RiskForward(packed_charts);parameters=np.array(initial_parameters());parameters[10]=2.1;parameters[11]=.2
        labels=converter(parameters);charts=[dict(official=float(y)) for y in labels]
        # This checks scheduling equivalence of identifiable calibration fits;
        # failed-ridge exclusion is exercised separately with a failing fit.
        options=dict(fit_options={'maxiter':100,'parameter_bounds':dict(axes=(1,1),endurance=(1,1),compound=(.25,.25),riskExponent=(2,2),continuous=(1,1),mechanismExponent=(1,1))})
        serial=cross_validate(converter,charts,[.01],np.arange(12)%3,np.arange(12)%2,fit_jobs=1,**options)
        parallel=cross_validate(converter,charts,[.01],np.arange(12)%3,np.arange(12)%2,fit_jobs=2,**options)
        np.testing.assert_allclose(serial['predictions'],parallel['predictions'],rtol=0,atol=1e-10)
        self.assertEqual(serial['selectedRidges'],parallel['selectedRidges'])
        for jobs in (1,2):
            result=cross_validate(converter,charts,[.01],np.arange(12)%3,np.arange(12)%2,
                fit_jobs=jobs,nested=False,fixed_ridges=[.01]*3,**options)
            if jobs==1:fixed=result
            else:
                np.testing.assert_allclose(fixed['predictions'],result['predictions'],rtol=0,atol=1e-10)
                self.assertEqual(fixed['selectedRidges'],result['selectedRidges'])

    def test_axis_specific_conversion_curves_preserve_native_gradients(self):
        rng=np.random.default_rng(388);q=rng.uniform(.05,2,(7,2,8));q[:,:,1]=0;q[0,:,:]=0
        charts=[[(q,rng.uniform(.1,1,(7,2)),rng.uniform(0,1,(7,2)),np.ones((7,2)),np.full((7,2),.3))]]
        pars=np.r_[initial_parameters(),[1.1,.6,1.4,.9,1.2,.5]];pars[9]=2.7;pars[13]=.7
        for coupling in ('risk-mixture','local-load'):
            pars[1]=.8 if coupling=='risk-mixture' else 1.4
            native=RiskForward(charts,'sum',coupling,'linear','local-compound','shared','per-axis')
            actual,jac=native(pars,True)
            expected=forward_encoded(charts[0],pars,coupling=coupling,curvature_mode='per-axis')
            np.testing.assert_allclose(actual,[expected],rtol=1e-12,atol=1e-12)
            for k in range(20):
                low=pars.copy();high=pars.copy();low[k]-=1e-5;high[k]+=1e-5
                np.testing.assert_allclose(jac[:,k],(native(high)-native(low))/2e-5,rtol=3e-5,atol=3e-6,err_msg=str(k))

    def test_active_arc_intensity_does_not_include_surrounding_idle_time(self):
        coarse=trajectory(.25);coarse['ledger']={'motion':np.array([[0,50,0,10,2],[50,100,0,20,3]],dtype=float)}
        means,seconds=active_arc_moments(coarse)
        self.assertAlmostEqual(float(seconds[0,0]),.1)
        np.testing.assert_allclose(means[0,0],[15,2.5,40],atol=1e-12)
        shifted=copy.deepcopy(coarse);shifted['ledger']['motion'][:,:2]+=125
        moved,mass=active_arc_moments(shifted)
        np.testing.assert_allclose(moved,means,atol=1e-12);np.testing.assert_allclose(mass,seconds,atol=1e-12)
        overlapping=copy.deepcopy(coarse);overlapping['ledger']['motion'][1,:2]=[0,50]
        values,coverage=active_arc_moments(overlapping)
        self.assertAlmostEqual(float(coverage[0,0]),.05)
        np.testing.assert_allclose(values[0,0],[30,5,80],atol=1e-12)

    def test_separate_risk_control_has_the_same_independent_analytic_gradient(self):
        rng=np.random.default_rng(761);q=rng.uniform(.1,2,(9,2,8));q[:,:,1]=0
        data=[[(q,rng.uniform(.1,2,(9,2)),rng.uniform(0,1,(9,2)),np.ones((9,2)),np.full((9,2),.2))]]
        pars=np.array(initial_parameters());pars[1]=.8;pars[9]=2.3;pars[13]=.7
        for coupling in ('risk-mixture','local-load'):
            native=RiskForward(data,'sum',coupling,'shared','separate-mechanisms');values,jac=native(pars,True)
            expected=forward_encoded(data[0],pars,coupling=coupling,density_curvature='shared',combination='separate-mechanisms')
            np.testing.assert_allclose(values,[expected],rtol=1e-12,atol=1e-12)
            for k in range(14):
                lo=pars.copy();hi=pars.copy();lo[k]-=1e-5;hi[k]+=1e-5
                np.testing.assert_allclose(jac[:,k],(native(hi)-native(lo))/2e-5,rtol=3e-5,atol=3e-6,err_msg=str(k))

    def test_frozen_study_inputs_preserve_predictions_and_reject_changed_coordinates(self):
        import tempfile
        from arcaea.model import cache as risk_encoding
        data=trajectory(8);formula=copy.deepcopy(SPEC['formulas']);units={a:1 for a in ('burst','endurance','aim','arc','rhythm','coordination','multi','reading')}
        encoded=[packed([data],formula,units,SPEC['total'])];summary=[summarize([data],formula)]
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'inputs.npz'
            risk_encoding.save(path,['fixture'],encoded,summary,[{'id':'fixture'}],formula,units,SPEC['total'])
            loaded=risk_encoding.load(path,['fixture'],formula,units,SPEC['total'])
            self.assertEqual(loaded[1],summary)
            self.assertEqual(forward_encoded(encoded[0],initial_parameters()),forward_encoded(loaded[0][0],initial_parameters()))
            self.assertIsNone(risk_encoding.load(path,['another'],formula,units,SPEC['total']))
            self.assertIsNone(risk_encoding.load(path,['fixture'],dict(formula,fatigueThreshold=100),units,SPEC['total']))
            changed=dict(SPEC['total'],normalization='linear' if SPEC['total']['normalization']=='log-unit' else 'log-unit')
            self.assertIsNone(risk_encoding.load(path,['fixture'],formula,units,changed))

    def test_local_fatigue_native_calibration_gradient_and_monotonicity(self):
        rng=np.random.default_rng(91);charts=[]
        for size in (0,4,9):
            q=rng.uniform(.05,2,(size,2,8));q[:,:,1]=0
            exposure=rng.uniform(.2,2,(size,2));control=exposure*.3
            charts.append([(q,rng.random((size,2)),rng.random((size,2)),exposure,control)])
        parameters=np.array(initial_parameters());parameters[1]=1.6;parameters[9]=2.3;parameters[12]=2.1;parameters[13]=1.2
        for aggregation in ('sum','exposure-mean'):
            density='shared' if aggregation=='sum' else 'linear'
            cognitive='linear' if aggregation=='sum' else 'shared'
            native=RiskForward(charts,aggregation,'local-load',density,'local-compound',cognitive);actual,jac=native(parameters,True)
            expected=[forward_encoded(c,parameters,aggregation=aggregation,coupling='local-load',density_curvature=density,cognitive_curvature=cognitive) for c in charts]
            np.testing.assert_allclose(actual,expected,rtol=1e-12,atol=1e-12)
            for index in range(14):
                lo=parameters.copy();hi=parameters.copy();lo[index]-=1e-5;hi[index]+=1e-5
                numeric=(native(hi)-native(lo))/2e-5
                np.testing.assert_allclose(jac[:,index],numeric,rtol=3e-5,atol=3e-6,err_msg=str(index))
        values=[]
        for reading in np.linspace(0,5,31):
            q=np.zeros((1,2,8));q[:,:,2]=2;q[:,:,7]=reading
            values.append(forward_encoded([(q,np.ones((1,2)),np.ones((1,2)),np.ones((1,2)))],parameters,coupling='local-load'))
        self.assertTrue(np.all(np.diff(values)>=0))

    def test_phrase_rhythm_clears_old_complexity_after_a_rest(self):
        onsets=np.array([0,100,250,450,800,3000,4000,5000],dtype=float);tempo=np.array([[0,120,0.]])
        old=note_window_rhythm(onsets,tempo,np.array([5001.]))
        fresh=note_window_rhythm(onsets,tempo,np.array([5001.]),phrase=True)
        self.assertGreater(float(old.max()),0)
        np.testing.assert_array_equal(fresh,0)

    def test_rhythm_kernel_matches_independent_reference_including_boundaries(self):
        rng=np.random.default_rng(918);notes=np.r_[0,np.cumsum(rng.choice([125,250,375,500,2000],120))].astype(float)
        tempo=np.array([[0,120,0],[10000,180,20]],dtype=float)
        for queries in (notes,notes[8:31]+.01,np.arange(0,4000,40,dtype=float)):
            for phrase in (False,True):
                for include_last in (False,True):
                    actual=note_window_rhythm(notes,tempo,queries,include_last,phrase)
                    expected=note_window_rhythm(notes,tempo,queries,include_last,phrase,reference=True)
                    np.testing.assert_allclose(actual,expected,rtol=1e-12,atol=1e-12)

    def test_phrase_rhythm_does_not_treat_bpm_notation_as_difficulty(self):
        onsets=np.arange(40,dtype=float)*250;queries=onsets+1
        eighths=note_window_rhythm(onsets,np.array([[0,120,0.]]),queries,phrase=True)
        sixteenths=note_window_rhythm(onsets,np.array([[0,60,0.]]),queries,phrase=True)
        self.assertEqual(float(eighths[-1].sum()),0)
        np.testing.assert_array_equal(eighths,sixteenths)
        slowed=note_window_rhythm(onsets*2,np.array([[0,30,0.]]),queries*2,phrase=True)
        np.testing.assert_allclose(sixteenths,slowed,rtol=0,atol=1e-12)

    def test_validation_summary_treats_seven_as_interval(self):
        from arcaea.model.training import ranking
        r=ranking([7.2,8.5],[7.8,8.6])
        self.assertAlmostEqual(r['mae'],.05)
        self.assertAlmostEqual(r['recordedPointMAE'],.35)
        self.assertAlmostEqual(r['reference8Plus']['mae'],.1)

    def test_shared_curvature_preserves_zero_and_human_unit(self):
        def predict(level,curvature):
            q=np.full((1,2,8),level);q[:,:,1]=0
            branch=(q,np.ones((1,2)),np.zeros((1,2)),np.ones((1,2)),np.zeros((1,2)))
            p=initial_parameters();p[13]=curvature
            return forward_encoded([branch],p)
        for level in (0.,1.):self.assertAlmostEqual(predict(level,.5),predict(level,2.))
        self.assertLess(predict(.25,2.),predict(.25,1.))
        self.assertGreater(predict(2.,2.),predict(2.,1.))

    def test_note_count_rhythm_is_invariant_to_tempo_rescaling(self):
        onsets=np.r_[0,np.cumsum(np.tile([250,125,125,500],20))]
        anchors=np.array([[0,120,0.]])
        a=note_window_rhythm(onsets,anchors,onsets+1)
        b=note_window_rhythm(onsets*2,np.array([[0,60,0.]]),(onsets+1)*2)
        np.testing.assert_allclose(a,b,atol=1e-12)

    def test_note_count_rhythm_has_no_regular_pattern_floor(self):
        anchors=np.array([[0,120,0.]])
        onsets=np.arange(0,16001,500.)
        np.testing.assert_array_equal(note_window_rhythm(onsets,anchors,onsets+1),np.zeros((len(onsets),2)))
        thirds=np.arange(60)*500/3
        value=note_window_rhythm(thirds,anchors,thirds+1)[-1]
        self.assertGreater(value[0],.8);self.assertAlmostEqual(value[1],0)

    def test_ordinal_training_does_not_let_one_large_inversion_erase_signal(self):
        from arcaea.model.training import ordinal_pair_loss
        settings=SPEC['formulaCalibration']
        def loss(delta):return (4*ordinal_pair_loss(delta,'left',settings)+ordinal_pair_loss(100*delta,'right',settings))/5
        self.assertLess(loss(.2),loss(0))
        self.assertLess(loss(.2),loss(-.2))

    def test_endurance_separates_accumulating_work_from_current_challenge(self):
        easy=trajectory();hard=copy.deepcopy(easy);hard['arcSpeed'][:]=20
        f=copy.deepcopy(SPEC['formulas']);f.update(enduranceReadout='physical',fatigueChallengeReferences={a:1 for a in ('burst','aim','arc','coordination','multi')},fatigueDensityReference=4,fatigueOccupationWeight=.15)
        np.testing.assert_array_equal(history(easy,f),history(hard,f))
        a,_=raw_axes(easy,f);b,_=raw_axes(hard,f)
        self.assertGreater(float(b[:,:,1].max()),float(a[:,:,1].max()))

    def test_fatigue_mixture_is_monotone_across_dominant_axis_changes(self):
        q=np.zeros((1,2,8));q[:,:,0]=1;q[:,:,7]=1.5
        branch=(q,np.zeros((1,2)),np.ones((1,2)),np.ones((1,2)),np.zeros((1,2)))
        changed=tuple(v.copy() for v in branch);changed[0][:,:,7]+=.1
        pars=np.array(initial_parameters());pars[8]=.1;pars[9]=1
        for weight in (.5,1.):
            pars[1]=weight
            self.assertGreater(forward_encoded([changed],pars),forward_encoded([branch],pars))
        pars[1]=1.01
        with self.assertRaises(ValueError):forward_encoded([branch],pars)
        with self.assertRaises(RuntimeError):RiskForward([[branch]])(pars)

    def test_native_axis_scale_derivatives_match_aff_perturbations(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        r=measure(fixture(events=35));bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['formulas'].update(fatigueThreshold=.01,burstThreshold=1,burstRateMode='supported-press',enduranceSummary='peak',workMovementWeight=.7,workArcWeight=.2)
        m['formulas'].update(enduranceReadout='physical',fatigueChallengeReferences=m['reference'],fatigueDensityReference=4,fatigueOccupationWeight=.15)
        m['parameters'][1]=.8
        m['parameters'][13]=1.4
        for aggregation,normalization,coupling in (('sum','linear','risk-mixture'),('exposure-mean','log-unit','risk-mixture'),('sum','log-unit','local-load')):
            m['parameters'][1]=1.6 if coupling=='local-load' else .8
            m['total'].update(riskAggregation=aggregation,normalization=normalization,fatigueCoupling=coupling);actual=native_score(r,bundle)
            for k,axis in enumerate(('burst','endurance','aim','arc','rhythm','coordination','multi','reading')):
                estimates=[]
                for amount in (1-1e-5,1+1e-5):
                    changed=copy.deepcopy(r);changed['riskAxisScales']=[1.]*8;changed['riskAxisScales'][k]=amount
                    estimates.append(native_score(changed,bundle)['estimate'])
                numeric=(estimates[1]-estimates[0])/2e-5
                self.assertAlmostEqual(actual['axisScaleDerivative'][axis],numeric,places=6,msg=axis)

    def test_supported_burst_is_not_diluted_by_surrounding_rest(self):
        from tests.demands.test_extraction import measure
        text='AudioOffset:0\n-\ntiming(0,120,4);\n'+''.join(f'({i*50},{1 if i%2==0 else 4});' for i in range(8))+'(3000,1);'
        branches=encode(measure(text));f=copy.deepcopy(SPEC['formulas']);f['burstThreshold']=6
        for d in branches:
            f['burstRateMode']='window-2s';q,_=raw_axes(d,f);self.assertEqual(float(q[:,:,0].max()),0)
            f['burstRateMode']='supported-press';q,_=raw_axes(d,f);self.assertGreater(float(q[:,:,0].max()),0)

    def test_short_burst_has_partial_support_and_rest_does_not_change_it(self):
        from arcaea.model.formulas import supported_burst_loads
        def load(times):return supported_burst_loads(np.c_[times,np.zeros(len(times))],3.,3.)[:,2]
        self.assertEqual(load([0])[0],0)
        self.assertGreater(load([0,100]).min(),0)
        self.assertGreater(load([0,100,200]).min(),load([0,100]).max())
        self.assertGreater(load([0,100,200,300]).min(),load([0,100,200]).max())
        np.testing.assert_allclose(load([0,100,200,3000])[:3],load([0,100,200]))
        np.testing.assert_allclose(load([10000,10100,10200]),load([0,100,200]))

    def test_repaired_burst_and_target_precision_match_independent_aff_scoring(self):
        from tests.demands.test_extraction import measure
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        text='AudioOffset:0\n-\ntiming(0,120,4);\n'+''.join(f'({i*70},{1 if i%2==0 else 4});' for i in range(7))+'(3000,1);'
        record=measure(text);bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['formulas'].update(burstRateMode='weighted-support',aimWidthMode='target-width',aimPrecisionMode='target-type')
        # A projected acquisition scales distance and width together. Its old
        # extra inverse-scale metadata must no longer create a second penalty.
        before=native_score(record,bundle)
        changed=copy.deepcopy(record)
        for name in ('ledger','mirrorLedger'):
            if name not in changed['risk']:continue
            for row in changed['risk'][name]['aimAcquisitions']:
                row[2]*=2/3;row[4]*=2/3;row[5]*=1.5;row[7]*=2/3
        actual=native_score(changed,bundle)
        self.assertAlmostEqual(actual['estimate'],before['estimate'],places=10)
        for case in (record,changed):
            actual=native_score(case,bundle)
            expected=forward_encoded(packed(encode(case),m['formulas'],m['reference'],m['total']),m['parameters'])
            self.assertAlmostEqual(actual['estimate'],expected,places=9)
            self.assertAlmostEqual(actual['baseContribution']+sum(actual['contributions'].values()),actual['estimate'],places=10)

    def test_geometric_arc_control_matches_aff_and_motion_subdivision(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        record=measure(fixture(events=55));bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        m['formulas'].update(arcControlMode='geometric-turns',arcTimeMode='active-control')
        actual=native_score(record,bundle)
        expected=forward_encoded(packed(encode(record),m['formulas'],m['reference'],m['total']),m['parameters'])
        self.assertAlmostEqual(actual['estimate'],expected,places=9)
        self.assertAlmostEqual(actual['baseContribution']+sum(actual['contributions'].values()),actual['estimate'],places=9)
        empty=measure('AudioOffset:0\n-\ntiming(0,120,4);')
        self.assertEqual(native_score(empty,bundle)['estimate'],0)
        changed=copy.deepcopy(record)
        for name in ('ledger','mirrorLedger'):
            if name not in changed['risk']:continue
            ledger=changed['risk'][name];motion=[];precision=[]
            for row,pressure in zip(ledger['motion'],ledger['motionPrecision']):
                a,b,*tail=row;middle=(a+b)/2
                motion.extend(([a,middle,*tail],[middle,b,*tail]));precision.extend((pressure,pressure))
            ledger['motion']=motion;ledger['motionPrecision']=precision
        self.assertAlmostEqual(native_score(changed,bundle)['estimate'],actual['estimate'],places=9)

    def test_geometric_arc_turns_reject_stationary_angular_jitter(self):
        data=trajectory(1);data['ledger']=dict(transfers=np.empty((0,5)),reading=np.empty((0,5)),
            motion=np.array([[0,1000,0,0,999.]]),motionPrecision=np.ones(1),arcCorners=np.array([[500.,0,0]]))
        formula=dict(SPEC['formulas'],arcControlMode='geometric-turns',arcTimeMode='active-control')
        raw,_=raw_axes(data,formula);np.testing.assert_array_equal(raw[:,:,3],0)

    def test_endurance_peak_describes_hardest_loaded_task(self):
        d=trajectory();f=copy.deepcopy(SPEC['formulas']);f['enduranceSummary']='rms'
        average=summarize([d],f)['intensity']['endurance'];f['enduranceSummary']='peak'
        peak=summarize([d],f)['intensity']['endurance'];self.assertGreater(peak,average)

    def test_work_units_can_separate_equal_raw_load_by_mechanism(self):
        pressing=trajectory(work=12,rate=12);moving=trajectory(work=12,rate=2)
        moving['movement'][:]=10
        f=copy.deepcopy(SPEC['formulas']);f['workMovementWeight']=.2;f['fatigueThreshold']=.3
        self.assertGreater(float(history(pressing,f)[-1,0]),float(history(moving,f)[-1,0]))
        self.assertGreater(float(work_power(pressing,f)[0,0]),float(work_power(moving,f)[0,0]))
        moving['exposure'][:]=0
        self.assertEqual(float(work_power(moving,f).max()),0)

    def test_fixed_fatigue_coefficient_does_not_fail_stationarity(self):
        from arcaea.model.training import fit
        def converter(parameters,gradient=False):
            prediction=np.array([7+parameters[0]+parameters[1]])
            jacobian=np.zeros((1,len(parameters)));jacobian[0,:2]=1
            return (prediction,jacobian) if gradient else prediction
        bounds=dict(axes=(.25,4),endurance=(1,1),compound=(0,1),riskExponent=(1,8),continuous=(.25,16))
        result=fit(converter,np.array([8.]),np.array([True]),.001,parameter_bounds=bounds)
        self.assertTrue(result['success'],result)
        self.assertLess(result['projectedGradient'],1e-4)
        self.assertEqual(result['parameters'][1],1)
        self.assertAlmostEqual(result['parameters'][0],.25)

    def test_calibration_coordinates_have_correct_native_gradient(self):
        from arcaea.model.training import calibration_coordinates,decode_coordinates,coordinate_jacobian
        q=np.ones((5,2,8));q[:,:,1]=0
        converter=RiskForward([[(q,np.ones((5,2)),np.ones((5,2))*.2,np.ones((5,2)),np.ones((5,2))*.4)]] )
        parameters=np.array(initial_parameters());parameters[10:12]=[.7,.01]
        x=calibration_coordinates(parameters);np.testing.assert_allclose(decode_coordinates(x),parameters)
        _,native=converter(parameters,True);jac=coordinate_jacobian(native,parameters,x)
        for k in (10,11,12):
            a=x.copy();b=x.copy();a[k]-=1e-5;b[k]+=1e-5
            numeric=(converter(decode_coordinates(b))-converter(decode_coordinates(a)))/2e-5
            np.testing.assert_allclose(jac[:,k],numeric,atol=1e-7,rtol=1e-6)

    def test_arc_entries_are_control_tasks_without_fresh_press_density(self):
        from tests.demands.test_extraction import measure
        header='AudioOffset:0\n-\ntiming(0,120,4);\n'
        bodies=['arc(0,4000,0,1,s,1,1,0,none,false);',
                ''.join(f'arc({i*500},{(i+1)*500},{i/8},{(i+1)/8},s,1,1,0,none,false);' for i in range(8)),
                'arc(0,3000,0,0.5,s,1,1,0,none,false);arc(3005,6005,0.5,1,s,1,1,0,none,false);']
        for body in bodies:
            r=measure(header+body)
            for d in encode(r):
                self.assertEqual(float(d['presses'].sum()),1)
                self.assertEqual(float(d['rate'].max()),.5)
                self.assertGreater(float(d['exposure'].sum()),0)
                q,_=raw_axes(d,SPEC['formulas']);self.assertEqual(float(q[:,:,0].max()),0)

    def test_repeated_nonbinary_subdivision_retains_intrinsic_cost(self):
        d=trajectory(4);d['rhythm'][:,0]=1;d['rhythm'][:,1]=0
        for weight in (0,.5,2):
            f=copy.deepcopy(SPEC['formulas']);f['rhythmVariationWeight']=weight
            q,_=raw_axes(d,f);np.testing.assert_array_equal(q[:,:,4],np.ones((16,2)))

    def test_aff_native_python_parity_and_contribution_reconciliation(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        bundle=risk_fixture_bundle();m=bundle['predictor']['riskModel']
        for text in ('AudioOffset:0\n-\ntiming(0,120,4);',fixture(events=35)):
            r=measure(text)
            for normalization,continuous,movement,constraint,aggregation in (('linear',1.,1.,1.,'sum'),('log-unit',4.3,.23,1.7,'sum'),('linear',2.,.6,.4,'exposure-mean')):
                m['total']['normalization']=normalization;m['parameters'][12]=continuous
                m['parameters'][13]=1.3 if aggregation=='exposure-mean' else 1.
                m['formulas']['workMovementWeight']=movement;m['formulas']['workConstraintWeight']=constraint
                m['formulas']['workArcWeight']=movement/2 if aggregation=='exposure-mean' else movement
                m['formulas']['burstRateMode']='supported-press' if aggregation=='exposure-mean' else 'window-2s'
                m['formulas']['enduranceSummary']='peak' if aggregation=='exposure-mean' else 'rms'
                m['formulas']['rhythmWindowMode']='notes-32' if aggregation=='exposure-mean' else 'window-4s'
                m['formulas'].update(enduranceReadout='physical' if aggregation=='exposure-mean' else 'work',fatigueChallengeReferences=m['reference'],fatigueDensityReference=4,fatigueOccupationWeight=.15)
                m['total']['riskAggregation']=aggregation
                branches=encode(r);expected=forward_encoded(packed(branches,m['formulas'],m['reference'],m['total']),m['parameters'],details=True,aggregation=aggregation)
                raw=summarize(branches,m['formulas']);actual=native_score(r,bundle)
                for key in ('estimate','risk','freshRisk','fatigueExtraRisk','baseRisk','baseEquivalent'):
                    self.assertAlmostEqual(actual[key],expected[key],places=9,msg=key)
                self.assertAlmostEqual(actual['baseContribution']+sum(actual['contributions'].values()),actual['estimate'],places=10)
                for axis,value in actual['singleAxisEquivalent'].items():
                    self.assertAlmostEqual(value,expected['singleAxisEquivalent'][axis],places=9)
                    self.assertAlmostEqual(actual['features'][axis],raw['intensity'][axis],places=10)
                    self.assertAlmostEqual(actual['burden'][axis],raw['burden'][axis],places=9)

    def test_additional_head_forms_match_independent_aff_scorer(self):
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        record=measure(fixture(events=35));branches=encode(record)
        bundle=risk_fixture_bundle();model=bundle['predictor']['riskModel']
        model['formulas'].update(enduranceReadout='state',enduranceSummary='peak',
            fatigueThreshold=.02,fatigueTauSeconds=8,
            arcControlMode='normal-acceleration',readingLeadMode='occlusion-union',rhythmWindowMode='notes-32',multiControlMode='independent-rate',aimWidthMode='target-width',coordinationMode='hand-patterns')
        model['formulas']['arcTimeMode']='active-control'
        model['formulas'].update(aimResponse='deadline',aimCapacity=2)
        model['formulas']['readingThreshold']=.03
        for dynamics in ('single','asymmetric'):
            model['formulas'].update(fatigueDynamics=dynamics,fatigueRecoverySeconds=3)
            model['formulas']['fatigueResponse']='relative' if dynamics=='asymmetric' else 'absolute'
            model['formulas']['fatigueActivation']='state-reserve' if dynamics=='asymmetric' else 'load-threshold'
            model['formulas']['coordJointWeight']=.35 if dynamics=='asymmetric' else 0.
            model['formulas']['fatigueLoadExponent']=1 if dynamics=='asymmetric' else 2
            model['formulas']['fatigueDriver']='excess-fraction' if dynamics=='single' else 'excess-power'
            model['formulas']['fatigueGraceMode']='capacity' if dynamics=='single' else 'lag'
            model['formulas']['workWindowMode']='task-continuous' if dynamics=='single' else 'continuous-estimate'
            model['formulas']['readingThresholdMode']='event' if dynamics=='asymmetric' else 'window'
            model['total']['fatigueNormalization']='reference' if dynamics=='asymmetric' else 'raw'
            model['reference']['endurance']=.27
            model['formulas']['rhythmWindowMode']='phrase-32' if dynamics=='asymmetric' else 'notes-32'
            for coupling in ('risk-mixture','local-load'):
                model['total']['fatigueCoupling']=coupling;model['parameters'][1]=1.6 if coupling=='local-load' else 1
                density='shared' if coupling=='local-load' else 'linear';model['total']['densityCurvature']=density
                cognitive='linear' if coupling=='local-load' else 'shared';model['total']['cognitiveCurvature']=cognitive
                model['formulas']['aimWidthMode']=('centred-target' if dynamics=='asymmetric' else 'precision-width') if coupling=='local-load' else 'target-width'
                model['formulas']['aimPrecisionWeight']=.7
                expected=summarize(branches,model['formulas']);actual=native_score(record,bundle)
                for axis in expected['intensity']:
                    self.assertAlmostEqual(actual['features'][axis],expected['intensity'][axis],places=10,msg=axis)
                predicted=forward_encoded(packed(branches,model['formulas'],model['reference'],model['total']),model['parameters'],coupling=coupling,density_curvature=density,cognitive_curvature=cognitive)
                self.assertAlmostEqual(actual['estimate'],predicted,places=10)
                if model['formulas']['fatigueActivation']=='state-reserve':
                    self.assertGreaterEqual(actual['estimateIncrement'],0)
                else:self.assertGreater(actual['estimateIncrement'],0)
                self.assertAlmostEqual(actual['contributions']['endurance'],actual['estimate']-actual['freshEstimate'],places=12)
                self.assertAlmostEqual(actual['baseContribution']+sum(actual['contributions'].values()),actual['estimate'],places=10)

    def test_asymmetric_recovery_retains_the_full_variable_hazard(self):
        data=trajectory(40);formula=dict(SPEC['formulas'],fatigueDynamics='asymmetric',fatigueTauSeconds=30,fatigueRecoverySeconds=5)
        np.testing.assert_allclose(history(data,formula),history(data,dict(formula,fatigueDynamics='single')),rtol=1e-12,atol=1e-12)
        data['presses'][80:]=0;data['exposure'][80:]=0
        fast=history(data,formula);slow=history(data,dict(formula,fatigueDynamics='single'))
        self.assertLess(float(fast[-1].max()),float(slow[-1].max()))
        short=trajectory(3)
        np.testing.assert_array_equal(history(short,formula),0)

    def test_relative_fatigue_separates_duration_from_load_and_recovers(self):
        formula=dict(SPEC['formulas'],enduranceReadout='state',fatigueResponse='relative',fatigueThreshold=.2)
        short=trajectory(3);long=trajectory(40)
        q,_=raw_axes(short,formula);np.testing.assert_array_equal(q[:,:,1],0)
        q,h=raw_axes(long,formula)
        self.assertGreater(float(h[-1,0]),float(h[40,0]))
        stronger=copy.deepcopy(long);stronger['rate']*=4;stronger['work']*=4
        _,scaled=raw_axes(stronger,formula)
        self.assertLess(float(scaled[-1,0]/h[-1,0]),1.1)
        rested=trajectory(120);rested['exposure'][160:]=0;rested['presses'][160:]=0
        _,recovered=raw_axes(rested,formula)
        self.assertLess(float(recovered[-1,0]),float(recovered[160,0]))
        self.assertTrue(np.all((recovered>=0)&(recovered<1)))

    def test_accelerated_fatigue_matches_independent_nonuniform_reference(self):
        from arcaea.demands.history_native import integrate
        rng=np.random.default_rng(41);data=trajectory(20);n=len(data['time'])
        data['end']=np.cumsum(rng.uniform(40,400,n));data['time']=np.r_[0,data['end'][:-1]]
        data['work'][:]=rng.uniform(0,50,(n,2));data['exposure'][20:30]=0
        for recovery in (3,12,30):
            for fresh in (0,3,5.33):
                for exponent,driver in ((1,'excess-power'),(2,'excess-power'),(2,'excess-fraction')):
                    formula=dict(SPEC['formulas'],fatigueDynamics='asymmetric',fatigueTauSeconds=30,fatigueRecoverySeconds=recovery,freshWindowSeconds=fresh,fatigueLoadExponent=exponent,fatigueDriver=driver,fatigueResponse='absolute')
                    expected=history(data,formula,reference=True)
                    actual=integrate(work_power(data,formula),np.r_[data['time'][0],data['end']],formula['workReference'],formula['fatigueThreshold'],30,recovery,fresh,exponent,driver)
                    self.assertIsNotNone(actual,'Build the separate label-free history evaluator')
                    np.testing.assert_allclose(actual,expected,rtol=1e-12,atol=1e-12)

    def test_normal_acceleration_rejects_stationary_angle_jitter(self):
        data=trajectory(4);data['arcTurn'][:]=1000;data['arcSpeed'][:]=0
        formula=dict(SPEC['formulas'],arcControlMode='normal-acceleration')
        values,_=raw_axes(data,formula)
        np.testing.assert_array_equal(values[:,:,3],0)

    def test_target_acceptance_width_changes_aim_without_an_aim_floor(self):
        data=trajectory(1)
        data['ledger']=dict(transfers=np.empty((0,5)),reading=np.empty((0,5)),
            aimAcquisitions=np.array([[0,0,1,.2,.5,1,0,1],[0,1,1,.2,.5,1,2,1]],dtype=float))
        formula=dict(SPEC['formulas'],aimWidthMode='target-width')
        values,_=raw_axes(data,formula)
        self.assertGreater(float(values[0,0,2]),float(values[0,1,2]))
        formula['aimWidthMode']='centred-target';centred,_=raw_axes(data,formula)
        self.assertGreater(float(centred[0,0,2]),float(centred[0,1,2]))
        formula.update(aimWidthMode='precision-width',aimPrecisionWeight=0)
        nested,_=raw_axes(data,formula)
        np.testing.assert_allclose(nested,values,rtol=0,atol=1e-12)
        formula['aimPrecisionWeight']=1
        precise,_=raw_axes(data,formula)
        self.assertGreater(float(precise[0,0,2]),float(nested[0,0,2]))
        self.assertAlmostEqual(float(precise[0,1,2]),float(nested[0,1,2]))
        data['ledger']['aimAcquisitions'][:,2]=0
        data['ledger']['aimAcquisitions'][:,7]=0
        stationary,_=raw_axes(data,formula)
        np.testing.assert_array_equal(stationary[:,:,2],0)

    def test_aim_deadline_margin_has_a_natural_zero_for_sufficient_time(self):
        data=trajectory(1)
        data['ledger']=dict(transfers=np.array([[0,0,1,.4,1],[0,1,1,2,1]],dtype=float),reading=np.empty((0,5)))
        formula=dict(SPEC['formulas'],aimResponse='deadline',aimCapacity=3,aimTimeExponent=0)
        values,_=raw_axes(data,formula)
        self.assertEqual(float(values[0,0,2]),0)
        self.assertAlmostEqual(float(values[0,1,2]),.7)
        formula['aimCapacity']=0;unthresholded,_=raw_axes(data,formula)
        self.assertAlmostEqual(float(unthresholded[0,0,2]),1)
        self.assertAlmostEqual(float(unthresholded[0,1,2]),1)

    def test_different_hand_patterns_are_separate_from_regular_alternation(self):
        data=trajectory(4);formula=dict(SPEC['formulas'],coordinationMode='hand-patterns')
        left=np.arange(0,4000,500,dtype=float);right=np.arange(250,4000,500,dtype=float)
        data['ledger']=dict(transfers=np.empty((0,5)),reading=np.empty((0,5)),
            coordContacts=np.r_[np.c_[left,np.zeros(len(left))],np.c_[right,np.ones(len(right))]])
        alternating,_=raw_axes(data,formula);np.testing.assert_array_equal(alternating[:,:,5],0)
        right=np.arange(0,4000,250,dtype=float)
        data['ledger']['coordContacts']=np.r_[np.c_[left,np.zeros(len(left))],np.c_[right,np.ones(len(right))]];data.pop('coordTempo')
        independent,_=raw_axes(data,formula)
        self.assertGreater(float(independent[-1,:,5].max()),0)

    def test_independent_finger_speed_has_severity_while_parallel_speed_does_not(self):
        data=trajectory(1);data['multi'][:,0]=1
        data['ledger']=dict(contacts=np.empty((0,2)),transfers=np.empty((0,5)),reading=np.empty((0,5)),
            multiSamples=np.array([[0,1,1,1,.5,0]],dtype=float),multiAnchored=np.empty(0))
        formula=dict(SPEC['formulas'],multiControlMode='independent-rate')
        slow,_=raw_axes(data,formula)
        data['ledger']['multiSamples'][:,4]=1;data.pop('multiRateParts')
        fast,_=raw_axes(data,formula)
        self.assertGreater(float(fast[0,0,6]),float(slow[0,0,6]))
        data['ledger']['multiSamples'][:,3]=0;data.pop('multiRateParts')
        parallel,_=raw_axes(data,formula)
        np.testing.assert_allclose(parallel[:,:,6],formula['multiWeights'][0])

    def test_independent_activation_rate_keeps_its_time_unit_when_refined(self):
        data=trajectory(4);data['multi'][:,0]=1
        data['ledger']=dict(contacts=np.empty((0,2)),transfers=np.empty((0,5)),reading=np.empty((0,5)),
            multiSamples=np.empty((0,6)),multiAnchored=np.array([0,250,500,1000,3500],dtype=float))
        refined={k:np.repeat(v,2,axis=0) for k,v in data.items() if k!='ledger'};refined['ledger']=data['ledger']
        midpoint=(data['time']+data['end'])/2
        refined['time']=np.c_[data['time'],midpoint].ravel();refined['end']=np.c_[midpoint,data['end']].ravel()
        for key in ('presses','exposure','axisExposure'):refined[key]/=2
        formula=dict(SPEC['formulas'],multiControlMode='independent-rate')
        original,_=raw_axes(data,formula);finer,_=raw_axes(refined,formula)
        np.testing.assert_allclose(original[:,:,6],finer[1::2,:,6],rtol=0,atol=1e-12)
        data['multi'][-1]=0;data.pop('multiRateParts')
        stopped,_=raw_axes(data,formula);self.assertEqual(float(stopped[-1,:,6].max()),0)

    def test_partial_occlusion_is_retained_without_late_recognition(self):
        data=trajectory(1)
        data['ledger']=dict(contacts=np.empty((0,2)),transfers=np.empty((0,5)),
            reading=np.array([[0,0,1000,0,.4],[250,0,1000,0,0]],dtype=float))
        previous,_=raw_axes(data,SPEC['formulas'])
        revised,_=raw_axes(data,dict(SPEC['formulas'],readingLeadMode='occlusion-union'))
        np.testing.assert_array_equal(previous[:,:,7],0)
        self.assertGreater(float(revised[0,0,7]),0)

    def test_native_rejects_invalid_exposure_and_semantics(self):
        import subprocess
        from tests.demands.test_extraction import measure,fixture
        from tests.app.test_environment import score as native_score
        from tests.common.test_support import risk_fixture_bundle
        r=measure(fixture(events=8));b=risk_fixture_bundle()
        bad=copy.deepcopy(r);bad['risk']['rows'][0]['exposure'][0]=-1
        with self.assertRaises(subprocess.CalledProcessError):native_score(bad,b)
        bad=copy.deepcopy(r);bad['risk']['version']='unknown'
        with self.assertRaises(subprocess.CalledProcessError):native_score(bad,b)

    def test_instantaneous_multi_is_not_lost_to_zero_duration(self):
        from tests.demands.test_extraction import measure
        r=measure('AudioOffset:0\n-\ntiming(0,120,4);\n(0,1);(0,2);(0,3);')
        self.assertTrue(r['risk']['requiresMultiFinger'])
        d=encode(r)[0];self.assertGreater(float(d['exposure'].sum()),0)
        self.assertGreater(float(d['multi'].max()),0)

    def test_regular_alternation_has_zero_coordination_and_stationary_aim(self):
        from tests.demands.test_extraction import measure
        text='AudioOffset:0\n-\ntiming(0,120,4);\n'+''.join(f'({t},{1 if i%2==0 else 4});' for i,t in enumerate(range(0,4001,125)))
        r=measure(text)
        for d in encode(r):
            self.assertEqual(float(d['coordination'].max()),0)
            self.assertEqual(float(d['aimDistance'].max()),0)

    def test_native_values_and_analytic_gradients(self):
        rng=np.random.default_rng(4286);charts=[]
        for n in (0,1,17,101):
            branches=[]
            for _ in range(2):
                q=rng.random((n,2,8));q[:,:,1]=0
                exposure=rng.random((n,2));branches.append((q,rng.random((n,2)),rng.random((n,2)),exposure,exposure*rng.random((n,2))))
            charts.append(branches)
        for aggregation in ('sum','exposure-mean'):
            native=RiskForward(charts,aggregation);pars=np.array(initial_parameters());pars[9]=2.3;pars[1]=.8;pars[13]=1.4
            actual,jac=native(pars,True)
            expected=np.array([forward_encoded(c,pars,aggregation=aggregation) for c in charts])
            np.testing.assert_allclose(actual,expected,atol=1e-12,rtol=1e-12)
            for k in range(14):
                left=pars.copy();right=pars.copy();step=1e-5
                left[k]-=step;right[k]+=step
                numeric=(native(right)-native(left))/(2*step)
                np.testing.assert_allclose(jac[:,k],numeric,atol=1e-7,rtol=1e-6)

    def test_exposure_mean_repetition_changes_only_fatigue(self):
        q=np.ones((4,2,8));q[:,:,1]=0
        branch=(q,np.ones((4,2)),np.zeros((4,2)),np.ones((4,2)),np.zeros((4,2)))
        repeated=tuple(np.concatenate([v,v],axis=0) for v in branch)
        p=initial_parameters()
        self.assertAlmostEqual(forward_encoded([branch],p,aggregation='exposure-mean'),forward_encoded([repeated],p,aggregation='exposure-mean'))
        loaded=list(repeated);loaded[2]=np.ones((8,2))*.5
        self.assertGreater(forward_encoded([tuple(loaded)],p,aggregation='exposure-mean'),forward_encoded([repeated],p,aggregation='exposure-mean'))

    def test_short_burst_has_no_accumulated_history(self):
        for seconds in (0,1,2.75,3):
            self.assertEqual(float(history(trajectory(seconds),SPEC['formulas']).max(initial=0)),0)

    def test_low_load_is_exactly_zero(self):
        f=SPEC['formulas'];d=trajectory(80,work=f['workReference']*f['fatigueThreshold'])
        self.assertEqual(float(history(d,f).max()),0)
        d['work']*=.5;self.assertEqual(float(history(d,f).max()),0)

    def test_identical_content_repetition_increases_risk_without_fatigue(self):
        f=SPEC['formulas'];refs={axis:1 for axis in ('burst','endurance','aim','arc','rhythm','coordination','multi','reading')}
        a=packed([trajectory(10,work=0)],f,refs,SPEC['total'])
        b=packed([trajectory(20,work=0)],f,refs,SPEC['total'])
        pars=initial_parameters();x=forward_encoded(a,pars,details=True);y=forward_encoded(b,pars,details=True)
        self.assertAlmostEqual(y['freshRisk'],2*x['freshRisk']);self.assertGreater(y['estimate'],x['estimate'])
        self.assertEqual(x['fatigueExtraRisk'],0)

    def test_recovery_and_repetition(self):
        for dynamics in ('single','asymmetric'):
            f=dict(SPEC['formulas'],fatigueDynamics=dynamics,fatigueRecoverySeconds=5);d=trajectory();h=history(d,f)
            self.assertTrue(np.all(np.diff(h[:,0])>=-1e-12))
            rest=trajectory();rest['work'][40:100]=0
            hr=history(rest,f);self.assertLess(hr[99,0],h[99,0]);self.assertLess(hr[-1,0],h[-1,0])

    def test_sampling_refinement_preserves_exposure_and_risk(self):
        rng=np.random.default_rng(42);q=rng.random((11,2,8));q[:,:,1]=0
        b=rng.random((11,2));h=rng.random((11,2));e=rng.random((11,2))
        original=[(q,b,h,e)]
        refined=[(np.repeat(q,2,axis=0),np.repeat(b,2,axis=0),np.repeat(h,2,axis=0),np.repeat(e/2,2,axis=0))]
        a=forward_encoded(original,initial_parameters(),details=True);c=forward_encoded(refined,initial_parameters(),details=True)
        for key in ('risk','freshRisk','fatigueExtraRisk','estimate','baseRisk'):self.assertAlmostEqual(a[key],c[key],places=10)

    def test_fatigue_does_not_amplify_reading_or_rhythm(self):
        q=np.zeros((1,2,8));q[:,:,4]=2;q[:,:,7]=3
        a=forward_encoded([(q,np.zeros((1,2)),np.ones((1,2))*10,np.ones((1,2)))],initial_parameters(),details=True)
        self.assertEqual(a['fatigueExtraRisk'],0)

    def test_empty_risk_and_axis_equivalents_exclude_base(self):
        z=forward_encoded([],initial_parameters(),details=True);self.assertEqual(z['estimate'],0)
        q=np.zeros((1,2,8));r=forward_encoded([(q,np.ones((1,2)),np.zeros((1,2)),np.ones((1,2)))],initial_parameters(),details=True)
        self.assertGreater(r['baseEquivalent'],0);self.assertTrue(all(v==0 for v in r['singleAxisEquivalent'].values()))

if __name__=='__main__':unittest.main()
