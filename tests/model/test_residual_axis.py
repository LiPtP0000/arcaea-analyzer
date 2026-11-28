"""Residual-only learning must preserve zeros, units and training isolation."""
import copy,sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.model.residual_axis import fit
from arcaea.model.independent_refine import fit_balanced
from arcaea.model.independent import predict


class ResidualAxisTests(unittest.TestCase):
    def data(self):
        f=[dict(density=(i+1)/10,geometry=(i%7)/3) for i in range(60)];r=[]
        for i in range(60):
            y=7+(i+1)/10;r.append(dict(official=y,community=y if y>=9 else None,quality=dict(executionWeight=.75)))
        t=np.arange(60)%5!=0;b=fit_balanced(f,r,t,['density'],{},endpoint_bound=.1)
        return f,r,t,b

    def test_zero_new_demand_preserves_every_base_prediction_and_coefficient(self):
        f,r,t,b=self.data();q=fit(f,r,t,b,['geometry'],{},linear=True);g=[dict(x,geometry=0.) for x in f]
        np.testing.assert_allclose(predict(g,q),predict(g,b),atol=1e-12);self.assertEqual(q['stageParameters'][:2],[0.,1.]);self.assertEqual(q['parameters'][1],b['parameters'][1])

    def test_single_slope_matches_weighted_closed_form_without_endpoints(self):
        f,r,t,b=self.data();b['endpointBound']=None;bp=predict(f,b)
        for i,row in enumerate(r):row.update(official=float(bp[i]+.3*np.log1p(f[i]['geometry'])),community=float(bp[i]+.3*np.log1p(f[i]['geometry'])))
        q=fit(f,r,t,b,['geometry'],{},linear=True);scale=q['scale'][-1];z=np.log1p([x['geometry'] for x in f])/np.log1p(scale);w=t/t.sum();res=np.asarray([x['community'] for x in r])-bp
        expected=np.dot(w*z,res)/(np.dot(w*z,z)+b['ridge']/t.sum());self.assertAlmostEqual(q['stageParameters'][2],expected);self.assertEqual(q['stageParameters'][2],q['stageParameters'][3])

    def test_negative_residual_cannot_create_negative_difficulty_term(self):
        f,r,t,b=self.data();bp=predict(f,b);b['endpointBound']=None
        for i,row in enumerate(r):row.update(community=float(bp[i]-1),official=float(bp[i]-1))
        q=fit(f,r,t,b,['geometry'],{},linear=True);self.assertLess(abs(q['stageParameters'][2]),1e-10);np.testing.assert_allclose(predict(f,q),bp,atol=1e-10)

    def test_validation_values_and_labels_do_not_change_fit_or_scales(self):
        f,r,t,b=self.data();q=fit(f,r,t,b,['geometry'],{},linear=False);ff=copy.deepcopy(f);rr=copy.deepcopy(r)
        for i,use in enumerate(t):
            if not use:ff[i]['geometry']=999;rr[i].update(community=-999,official=999)
        changed=fit(ff,rr,t,b,['geometry'],{},linear=False);self.assertEqual(q['scale'],changed['scale']);self.assertEqual(q['median'],changed['median']);np.testing.assert_allclose(q['parameters'],changed['parameters'],atol=1e-12)

    def test_training_endpoint_bounds_still_apply_and_no_axis_control_is_exact(self):
        f,r,t,b=self.data();q=fit(f,r,t,b,['geometry'],{},linear=False)
        self.assertTrue(all(abs(x['trainingBias'])<=.1000001 for x in q['endpointConstraints']));control=fit(f,r,t,b,[],{})
        np.testing.assert_allclose(predict(f,control),predict(f,b),atol=0.)

    def test_missing_population_remains_nonzero_without_marking_observed_zero(self):
        f,r,t,b=self.data()
        for i,x in enumerate(f):x['geometry']=None if i%3==0 else (1. if i%7==0 else 0.)
        q=fit(f,r,t,b,['geometry'],{},linear=True);self.assertGreater(q['median'][-1],0.);self.assertIsNone(f[0]['geometry'])


if __name__=='__main__':unittest.main()
