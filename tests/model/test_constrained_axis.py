"""Small convex calibration certificates, independent solver and leakage."""
from pathlib import Path
import sys
import unittest
import copy
import numpy as np
from scipy.optimize import minimize,LinearConstraint
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.model.constrained_axis import quadratic,fit
from arcaea.model.independent_refine import fit_balanced
from arcaea.model.independent import predict,design,matrix


class SmallQPTests(unittest.TestCase):
    def test_binding_bound_and_redundant_constraints_have_valid_certificate(self):
        x,c=quadratic([[2.]],[-2.],[[-1.],[-1.]],[0.,0.]);self.assertAlmostEqual(x[0],0.);self.assertLess(c['relativeStationarity'],1e-10);self.assertLessEqual(c['maximumPrimalViolation'],1e-10)

    def test_random_strictly_convex_cases_match_an_independent_iterative_solver(self):
        rng=np.random.default_rng(6601)
        for _ in range(12):
            m=rng.normal(size=(4,4));h=m.T@m+np.eye(4);b=rng.normal(size=4)*10;a=rng.normal(size=(9,4));feasible=rng.normal(size=4);d=a@feasible+rng.uniform(.1,2.,9)
            x,c=quadratic(h,b,a,d)
            r=minimize(lambda v:float(.5*v@h@v-b@v),feasible,jac=lambda v:h@v-b,method='SLSQP',constraints=[LinearConstraint(a,-np.inf,d)],options=dict(ftol=1e-11,maxiter=1000))
            self.assertTrue(r.success);self.assertAlmostEqual(float(.5*x@h@x-b@x),r.fun,places=7);self.assertLess(c['relativeStationarity'],1e-8)

    def test_dimension_limit_and_no_solution_do_not_spawn_unbounded_search(self):
        with self.assertRaises(ValueError):quadratic(np.eye(7),np.zeros(7),np.eye(7),np.zeros(7))
        with self.assertRaises(ValueError):quadratic([[2.]],[0.],[[1.],[-1.]],[0.,-1.])


class JointAxisTests(unittest.TestCase):
    def data(self):
        features=[dict(density=(i+1)/10,aim=(i%7)**2/10,arc=(i%11)/5) for i in range(60)];rows=[]
        for i in range(60):
            y=7+(i+1)/10;rows.append(dict(official=y,community=y if y>=9 else None,quality=dict(executionWeight=.75)))
        train=np.arange(60)%5!=0;base=fit_balanced(features,rows,train,['density'],{},endpoint_bound=.1)
        return features,rows,train,base

    def test_joint_basis_flattens_and_preserves_other_axis_ratios(self):
        f,r,t,base=self.data();b=fit(f,r,t,base,['aim','arc'],{});offset,gain,*terms=b['stageParameters']
        normal=dict(method='spline',median=b['median'][-2:],scale=b['scale'][-2:],observed=b['observed'][-2:]);z=design(matrix(f,['aim','arc']),normal)
        np.testing.assert_allclose(predict(f,b),offset+gain*predict(f,base)+z[:,1:]@np.asarray(terms),atol=1e-10)
        self.assertAlmostEqual(b['parameters'][1],gain*base['parameters'][1]);self.assertTrue(all(abs(v['trainingBias'])<=.1000001 for v in b['endpointConstraints']))
        self.assertLess(b['stageSolver']['feasibleBaseInitialViolation'],1e-7)

    def test_validation_values_and_labels_do_not_change_fit_or_preprocessing(self):
        f,r,t,base=self.data();b=fit(f,r,t,base,['aim','arc'],{});ff=copy.deepcopy(f);rr=copy.deepcopy(r)
        for i,use in enumerate(t):
            if not use:ff[i].update(aim=99999,arc=99999);rr[i].update(official=-999,community=999)
        changed=fit(ff,rr,t,base,['aim','arc'],{})
        self.assertEqual(b['scale'],changed['scale']);self.assertEqual(b['median'],changed['median']);np.testing.assert_allclose(b['parameters'],changed['parameters'],atol=1e-9)

    def test_base_only_control_and_missing_zero_median_axis_are_explicit(self):
        f,r,t,base=self.data();b=fit(f,r,t,base,[],{});self.assertEqual(b['features'],['density'])
        for i,row in enumerate(f):row['aim']=None if i%3==0 else (1. if i%7==0 else 0.)
        b=fit(f,r,t,base,['aim'],{});self.assertGreater(b['median'][-1],0.)
        self.assertIsNone(f[0]['aim'])


if __name__=='__main__':unittest.main()
