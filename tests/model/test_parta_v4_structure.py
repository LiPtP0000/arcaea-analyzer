"""Study adapter contracts, grouped leakage checks and production reproduction."""
import copy,unittest,tempfile
from pathlib import Path
from arcaea.common.runtime import atomic_json
from arcaea.model.parta_v4_integrate import merge_caches,freeze_inputs
from unittest.mock import patch
import numpy as np
from arcaea.model.parta_v4_cv import folds,transform,fit_predict,metrics
from arcaea.model.parta_v4_explain import explain,LOADS

class V4StructureTests(unittest.TestCase):
    def point(self):
        return dict(estimate=12.,intercept=2.,axisContributions=dict(density=4.,occupation=1.,arc=2.,trajectory=1.,multi=2.),localSensitivity=dict(density=9.,occupation=4.,arc=1.,trajectory=2.,multi=3.),affIndependentDemandIndex=7.,imputedPopulationAxes=['multi'])
    def test_group_partitions_match_shared_harness_and_no_song_leakage(self):
        rows=[dict(group=f'song{i//2}') for i in range(100)];a=folds(rows,3)
        self.assertTrue(all(a[i]==a[i+1] for i in range(0,100,2)))
        groups=np.unique([r['group'] for r in rows]);perm=np.random.default_rng(3).permutation(len(groups));expected={u:i%8 for i,u in zip(range(len(groups)),groups[perm])}
        self.assertEqual(a.tolist(),[expected[r['group']] for r in rows])
    def test_only_training_rows_and_values_reach_production_optimizer(self):
        rows=[dict(id='train',group='a'),dict(id='val',group='b',community=-1e9)]
        ff={'train':dict(density=1.),'val':dict(density=1e9)}
        parent=dict(features=['density'],anchorReferences={})
        with patch('arcaea.model.parta_v4_cv.fit_joint',return_value=dict(jointSolver={})) as fitting,patch('arcaea.model.parta_v4_cv.point_details',return_value=dict(estimate=0.)):
            fit_predict(rows,ff,parent,[True,False])
            self.assertEqual(fitting.call_args.args[0],[dict(density=1.)])
            self.assertEqual(fitting.call_args.args[1],[rows[0]])
    def test_production_fixed_split_recovers_analytic_signal_without_validation_labels(self):
        # Historical experiment folders are disposable. A known monotone signal
        # checks the actual optimizer, rather than requiring archived P4 outputs.
        rows=[];features={}
        values=np.linspace(.05,4.,100)
        for i,x in enumerate(values):
            cid=f'fixture{i}:future';target=8.+2.*np.log1p(x)
            rows.append(dict(id=cid,group=f'song{i//2}',split='validation' if (i//2)%5==0 else 'train',
                             community=target if i%3 else None,official=target,quality=dict(executionWeight=1.)))
            features[cid]=dict(density=float(x))
        parent=dict(features=['density'],anchorReferences={},method='floored-spline',qualityWeighted=False,endpointBound=.1)
        mask=np.array([r['split']=='train' for r in rows])
        model,points=fit_predict(rows,features,parent,mask)
        # An independent normal-equation solution includes the production ridge,
        # so this checks numerical correctness without arbitrary MAE targets.
        scale=np.quantile(values[mask],.9);knot=np.log1p(np.quantile(values[mask],.75))/np.log1p(scale)
        z=np.log1p(values)/np.log1p(scale);hinge=np.maximum(0.,z-knot)
        basis=np.column_stack([np.ones(len(rows)),np.minimum(z,knot)+.2*hinge,hinge])
        y=8.+2.*np.log1p(values);weights=np.array([1. if r['community'] is not None else .05 for r in rows])[mask]
        weights/=weights.sum();x=basis[mask]
        expected=np.linalg.solve(x.T@(weights[:,None]*x)+np.diag([0.,.1/mask.sum(),.1/mask.sum()]),x.T@(weights*y[mask]))
        self.assertTrue(np.all(expected[1:]>0.))
        for selected in ([r['community'] is None and 8<=r['official']<9 for r in rows],
                         [r['community'] is not None and r['community']>=11 for r in rows]):
            selected=mask&np.array(selected)
            self.assertLess(abs(np.mean((basis@expected-y)[selected])),.1)
        np.testing.assert_allclose([p['estimate'] for p in points],basis@expected,atol=1e-5,rtol=0.)
        changed=copy.deepcopy(rows)
        for row,training in zip(changed,mask):
            if not training:row.update(community=-1e9,official=-1e9)
        repeated,_=fit_predict(changed,features,parent,mask)
        np.testing.assert_array_equal(model['parameters'],repeated['parameters'])
if __name__=='__main__':unittest.main()
