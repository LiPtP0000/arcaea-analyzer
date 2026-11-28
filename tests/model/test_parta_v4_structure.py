"""Study adapter contracts, grouped leakage checks and production reproduction."""
import copy,unittest,tempfile
from pathlib import Path
from arcaea.common.runtime import atomic_json
from arcaea.model.parta_v4_integrate import merge_caches,freeze_inputs
from unittest.mock import patch
import numpy as np
from arcaea.model.parta_v4_cv import data,folds,transform,fit_predict,metrics
from arcaea.model.parta_v4_explain import explain,LOADS

class V4StructureTests(unittest.TestCase):
    def point(self):
        return dict(estimate=12.,intercept=2.,axisContributions=dict(density=4.,occupation=1.,arc=2.,trajectory=1.,multi=2.),localSensitivity=dict(density=9.,occupation=4.,arc=1.,trajectory=2.,multi=3.),affIndependentDemandIndex=7.,imputedPopulationAxes=['multi'])
    def test_base_excluded_from_shares_and_ledger_exact(self):
        p=explain(self.point());self.assertEqual(set(p['loads']),set(LOADS));self.assertEqual(p['baseBlock']['contribution'],5.)
        self.assertEqual(p['loads']['arc']['marginalShare'],.5);self.assertEqual(p['loads']['multi']['marginalShare'],.5)
        self.assertEqual(p['reconciliationError'],0.);self.assertEqual(p['imputedPopulationAxes'],['multi'])
    def test_zero_peer_slope_undefined_even_with_nonzero_base(self):
        p=self.point();p['localSensitivity']={k:0. if k not in ('density','occupation') else v for k,v in p['localSensitivity'].items()}
        r=explain(p);self.assertFalse(r['marginalShareDefined']);self.assertTrue(all(v['marginalShare'] is None for v in r['loads'].values()))
    def test_unknown_role_and_bad_accounting_rejected(self):
        p=self.point();p['axisContributions']['unmapped']=1.
        with self.assertRaises(ValueError):explain(p)
        p=self.point();p['estimate']+=1.
        with self.assertRaises(ValueError):explain(p)
    def test_s_comes_from_reference_and_not_final_prediction(self):
        p=self.point();q=copy.deepcopy(p);q['affIndependentDemandIndex']=3.;q['estimate']=999.
        self.assertEqual(explain(p,q)['affIndependentDemandIndex'],3.)
    def test_group_partitions_match_shared_harness_and_no_song_leakage(self):
        rows=[dict(group=f'song{i//2}') for i in range(100)];a=folds(rows,3)
        self.assertTrue(all(a[i]==a[i+1] for i in range(0,100,2)))
        groups=np.unique([r['group'] for r in rows]);perm=np.random.default_rng(3).permutation(len(groups));expected={u:i%8 for i,u in zip(range(len(groups)),groups[perm])}
        self.assertEqual(a.tolist(),[expected[r['group']] for r in rows])
    def test_density_cap_training_only_and_unknown_combined_stays_unknown(self):
        ff={'a':dict(density=1.,arc=1.,trajectory=1.),'b':dict(density=3.,arc=None,trajectory=2.),'val':dict(density=1e10,arc=1.,trajectory=1.)};saved=copy.deepcopy(ff)
        f,keys,state=transform(ff,['density','arc','trajectory'],['a','b'],dict(densityCap=.5,combineArc=True))
        self.assertEqual(state['densityCap'],2.);self.assertEqual(f['val']['density'],2.);self.assertIsNone(f['b']['arc']);self.assertEqual(keys,['density','arc']);self.assertEqual(ff,saved)
    def test_only_training_rows_and_values_reach_production_optimizer(self):
        rows=[dict(id='train',group='a'),dict(id='val',group='b',community=-1e9)]
        ff={'train':dict(density=1.),'val':dict(density=1e9)}
        parent=dict(features=['density'],anchorReferences={})
        with patch('arcaea.model.parta_v4_cv.fit_joint',return_value=dict(jointSolver={})) as fitting,patch('arcaea.model.parta_v4_cv.point_details',return_value=dict(estimate=0.)):
            fit_predict(rows,ff,parent,[True,False])
            self.assertEqual(fitting.call_args.args[0],[dict(density=1.)])
            self.assertEqual(fitting.call_args.args[1],[rows[0]])
    def test_provisional_cache_skipped_empty_recommendation_respected_and_unknown_override_rejected(self):
        base={'a':dict(reading=1.)}
        with tempfile.TemporaryDirectory() as tmp,patch('arcaea.model.parta_v4_integrate.ROOT',Path(tmp)):
            path=Path(tmp)/'runs/parta-v4-studies/reading/features.json'
            cache=dict(format='parta-v4-features/1',status='provisional',features={'a':dict(reading_v4=2.)},definitions=dict(reading_v4='new'),recommendedReplacements=dict(reading='reading_v4'))
            atomic_json(path,cache)
            f,used,skipped,_=merge_caches(base,['reading']);self.assertFalse(used);self.assertTrue(skipped);self.assertEqual(f,base)
            cache.update(status='complete',recommendedReplacements={});atomic_json(path,cache)
            self.assertFalse(merge_caches(base,['reading'])[1])
            self.assertEqual(merge_caches(base,['reading'],dict(reading='reading_v4'))[0]['a']['reading'],2.)
            with self.assertRaises(ValueError):merge_caches(base,['reading'],dict(reading='absent'))
    def test_resume_uses_actual_input_values_not_only_feature_alias(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory=Path(tmp);inputs=dict(features={'a':dict(reading=1.)},definition='same alias')
            freeze_inputs(directory,inputs);freeze_inputs(directory,copy.deepcopy(inputs))
            changed=copy.deepcopy(inputs);changed['features']['a']['reading']=2.
            with self.assertRaisesRegex(ValueError,'input values changed'):freeze_inputs(directory,changed)
            self.assertEqual((directory/'inputs.json').read_text().count('1.0'),1)
    def test_explicit_swaps_resolve_across_all_caches_and_report_partial_missing(self):
        base={'a':dict(reading=1.,coordination=1.)}
        with tempfile.TemporaryDirectory() as tmp,patch('arcaea.model.parta_v4_integrate.ROOT',Path(tmp)):
            folder=Path(tmp)/'runs/parta-v4-studies'
            for study,feature in [('reading','reading_v4'),('hand','coordination_rate_R3')]:
                atomic_json(folder/study/'features.json',dict(format='parta-v4-features/1',features={'a':{feature:2.}},definitions={feature:'definition'}))
            swaps=dict(reading='reading_v4',coordination='coordination_rate_R3')
            result=merge_caches(base,['reading','hand'],swaps)
            self.assertEqual(result[0]['a'],dict(reading=2.,coordination=2.))
            with self.assertRaisesRegex(ValueError,'reading_v4'):merge_caches(base,['hand'],swaps)
    def test_added_subfeature_stays_in_eight_loads_and_base_excluded(self):
        point=self.point();point['estimate']+=1.;point['axisContributions']['hardcarry_rate_N16']=1.;point['localSensitivity']['hardcarry_rate_N16']=3.
        with self.assertRaises(ValueError):explain(point)
        payload=explain(point,role_map=dict(hardcarry_rate_N16='burst'))
        self.assertEqual(len(payload['loads']),8);self.assertEqual(payload['baseBlock']['contribution'],5.)
        self.assertEqual(payload['loads']['burst']['contribution'],1.);self.assertAlmostEqual(payload['loads']['burst']['marginalShare'],1/3)
        self.assertEqual(payload['reconciliationError'],0.)
        with self.assertRaises(ValueError):explain(point,role_map=dict(hardcarry_rate_N16='ninth'))
        with self.assertRaises(ValueError):explain(self.point(),role_map=dict(density='burst'))
    def test_atomic_recommendation_keeps_addition_and_rejects_unknown_role(self):
        base={'a':dict(aim=1.,burst=1.)}
        with tempfile.TemporaryDirectory() as tmp,patch('arcaea.model.parta_v4_integrate.ROOT',Path(tmp)):
            path=Path(tmp)/'runs/parta-v4-studies/hand/features.json'
            cache=dict(format='parta-v4-features/1',status='complete',features={'a':dict(aim_new=2.,hardcarry=3.)},definitions=dict(aim_new='new aim',hardcarry='new subload'),recommendedReplacements=dict(aim='aim_new'),selectedAdditions=['hardcarry'],additionRoles=dict(hardcarry='burst'))
            atomic_json(path,cache);result=merge_caches(base,['hand'])
            self.assertEqual(result[0]['a']['hardcarry'],3.);self.assertEqual(result[1]['hardcarry']['role'],'burst')
            cache['additionRoles']={};atomic_json(path,cache)
            with self.assertRaisesRegex(ValueError,'addition role'):merge_caches(base,['hand'])
    def test_production_fixed_split_reproduces_original_parent_and_retrain(self):
        rows,f,p,old,op=data();mask=np.array([r['split']=='train' for r in rows])
        for ff,parent,expected in [(f,p,.16763431762879422),(old,op,.18985729764722864)]:
            _,points=fit_predict(rows,ff,parent,mask)
            m=metrics([r for r,t in zip(rows,mask) if not t],[p['estimate'] for p,t in zip(points,mask) if not t])
            self.assertAlmostEqual(m['community']['mae'],expected,places=8)
if __name__=='__main__':unittest.main()
