"""Isolation, fold-safe scaling and trajectory parity for endurance controls."""
import copy,sys,unittest
import numpy as np
from tests.common.test_support import ROOT
from tests.demands.test_extraction import measure,fixture
sys.path.insert(0,str(ROOT/'src'))
from arcaea.demands.endurance_study import ControlledDesign,calibration_diagnostics,evaluate_arm,experiment_arms,paired_difference,summarize_trajectory
from arcaea.model.folds import song_group
from arcaea.common.runtime import AXES


def design_fixture():
    rng=np.random.default_rng(41);n=45;records=[]
    for i in range(n):
        values={axis:float(v) for axis,v in zip(AXES,rng.uniform(.1,2.,8))}
        records.append(dict(features=values,components={f'endurance.tau{t}':values['endurance']*(t/30) for t in (12,30,60)}))
    low=dict(definition=[dict(feature=a,start=0,end=None,axis=i) for i,a in enumerate(AXES)],reference={a:2. for a in AXES},enduranceTauSeconds=30)
    extras={name:{t:np.linspace(.01,.3,n) for t in (12,30,60)} for name in ('counterfactual','contact-only','no-recovery')};extras['density']=np.linspace(1.,8.,n)
    return ControlledDesign(records,low,extras,{12:.2,30:.3,60:.4})


class ControlledEnduranceTest(unittest.TestCase):
    def test_declared_factorial_and_all_component_omissions(self):
        arms=experiment_arms();self.assertEqual(len(arms),32);self.assertEqual(len({a['id'] for a in arms}),32)
        d=design_fixture();mask=np.arange(45)<30
        for mode in ('legacy','counterfactual'):
            arm=next(a for a in arms if a['id']==mode);x,meta=d.matrix(arm,30,mask)
            for col,definition in enumerate(meta['columns']):
                if definition['axis']!='endurance':np.testing.assert_array_equal(x[:,col],d.base[:,col])
        arm=next(a for a in arms if a['id']=='counterfactual-omit-aim');x,meta=d.matrix(arm,30,mask)
        self.assertFalse(any(c['axis']=='aim' for c in meta['columns']));self.assertEqual(x.shape[1],8)
        intercept=next(a for a in arms if a['id']=='intercept-only');x,meta=d.matrix(intercept,None,mask);np.testing.assert_array_equal(x,np.ones((45,1)))

    def test_scaling_uses_training_only_and_anchor_control_is_separate(self):
        d=design_fixture();mask=np.arange(45)<30;arm=next(a for a in experiment_arms() if a['id']=='counterfactual')
        before,meta=d.matrix(arm,30,mask);d.extras['counterfactual'][30][-1]=1000.;after,other=d.matrix(arm,30,mask)
        self.assertEqual(meta['references'],other['references']);np.testing.assert_array_equal(before[mask],after[mask])
        fixed=copy.deepcopy(arm);fixed['scale']='anchor';_,meta=d.matrix(fixed,30,mask);self.assertEqual(meta['references']['endurance'],.3)

    def test_counterfactual_summary_matches_native_for_each_tau_and_mirror(self):
        r=measure(fixture(events=40))
        for tau in (12,30,60):
            self.assertAlmostEqual(summarize_trajectory(r,tau),r['components'][f'endurance.tau{tau}'],places=12)
            self.assertGreaterEqual(summarize_trajectory(r,tau,'no-recovery'),summarize_trajectory(r,tau)-1e-12)

    def test_nested_fit_uses_every_song_fold_and_calibration_reports_counts(self):
        d=design_fixture();charts=[dict(song_id=f'ablation-{i}') for i in range(45)];outer=np.array([song_group(c['song_id']) for c in charts]);inner=np.array([song_group(c['song_id'],3,'global-weight-inner') for c in charts]);y=8.+d.base[:,1]*.4+d.base[:,3]*.2
        arm=next(a for a in experiment_arms() if a['id']=='legacy');result=evaluate_arm(d,arm,y,outer,inner,dict(taus=[30],ridges=[.01],outerFolds=5,innerFolds=3))
        self.assertEqual(len(result['folds']),5);self.assertEqual(len(result['predictions']),45);self.assertTrue(np.isfinite(result['predictions']).all())
        diag=calibration_diagnostics([7.5,8.,9.,11.],[7.5,8.,9.,11.]);self.assertEqual(diag['slope8Plus'],1.);self.assertEqual(diag['bands'][-1]['n'],1)
        ci=paired_difference(charts,np.ones(45),np.ones(45),20);self.assertEqual(ci['delta'],0.);self.assertEqual(ci['low'],0.);self.assertEqual(ci['high'],0.)
