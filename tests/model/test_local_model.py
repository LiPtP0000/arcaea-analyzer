"""Counterfactual semantics, native parity, allocation and fitting gradients."""
import copy, sys, tempfile, unittest
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
from tests.demands.test_extraction import measure,fixture
from tests.app.test_environment import score
from tests.common.test_support import ROOT,local_fixture_bundle as model_bundle
sys.path.insert(0,str(ROOT/'src'))
from arcaea.model.local import aggregate,encode,fatigue,forward,fit,make_bundle
HEADER='AudioOffset:0\n-\ntiming(0,180,4);\n'

class LocalModelTest(unittest.TestCase):
    def test_native_batch_values_and_gradients_match_reference_on_ties_and_partial_bins(self):
        from arcaea.model.local_native import PackedForward
        rng=np.random.default_rng(842)
        charts=[]
        for n in (0,1,37,131):
            branches=[]
            for _ in range(2):
                x=rng.random((n,8));ratio=rng.random((n,8));d=rng.choice([0.,.001,.25,1.],n)
                if n:
                    x[:min(n,5)]=x[0];ratio[:min(n,5)]=ratio[0];d[-1]=.00001
                branches.append((x,d,ratio))
            charts.append(branches)
        charts.append([])
        packed=PackedForward(charts)
        for p in (1,4):
            for pars in (np.r_[7.,np.full(8,.4)],np.r_[7.,np.zeros(8)],np.r_[7.,[.3,2.,0.,.5,.2,.8,0.,.1]]):
                expected,jac=forward(charts,pars,p,True);actual,native_jac=packed(pars,p,True)
                np.testing.assert_allclose(actual,expected,atol=1e-12,rtol=1e-12)
                np.testing.assert_allclose(native_jac,jac,atol=1e-12,rtol=1e-12)

    def test_three_second_burst_is_zero(self):
        for duration in (0,1000,2999,3000):
            text=HEADER+''.join(f'({t},1);' for t in range(0,duration+1,125))
            r=measure(text)
            for tau in (12,30,60):self.assertAlmostEqual(r['components'][f'endurance.tau{tau}'],0,places=12)

    def test_zero_mechanisms_and_empty_chart(self):
        r=measure(HEADER)
        self.assertTrue(all(v==0 for v in r['features'].values()))
        self.assertEqual(score(r,model_bundle())['fatigueIncrement'],0)
        r=measure(HEADER.replace('180','120')+''.join(f'({t},1);' for t in range(0,2001,500)))
        for axis in ('aim','arc','rhythm','coordination','multi'):self.assertAlmostEqual(r['features'][axis],0,places=9)

    def test_weighted_work_includes_movement_without_recounting_actions(self):
        low=measure(HEADER+''.join(f'({t},1);' for t in range(0,10001,250)))
        high=measure(HEADER+''.join(f'({t},{[1,3,2,4][i%4]});' for i,t in enumerate(range(0,10001,250))))
        a=max(sum(r['power']) for r in low['local']['rows']);b=max(sum(r['power']) for r in high['local']['rows'])
        self.assertGreater(b,a)

    def test_uniform_aff_density_changes_burst_not_persistence(self):
        header=HEADER.replace('180','120')
        slow,fast=[measure(header+''.join(f'({t},1);' for t in range(0,40001,step))) for step in (250,125)]
        self.assertGreater(fast['features']['burst'],slow['features']['burst'])
        self.assertEqual(slow['features']['aim'],0);self.assertEqual(fast['features']['aim'],0)
        # Reassignment and 250ms sampling introduce a small startup phase error;
        # doubling stationary density must not double persistence.
        for tau in (12,30,60):
            self.assertLess(abs(fast['components'][f'endurance.tau{tau}']-slow['components'][f'endurance.tau{tau}']),.003)

    def test_normalized_trajectory_scale_invariance(self):
        rows=[dict(time=i*250,end=(i+1)*250,power=[2.,1.],contactPower=[2.,1.]) for i in range(200)]
        before=fatigue(rows,30,'contact-only')
        for r in rows:r['contactPower']=[x*3 for x in r['contactPower']]
        np.testing.assert_allclose(before,fatigue(rows,30,'contact-only'),atol=1e-12)

    def test_native_python_parity_and_reconciliation(self):
        r=measure(fixture(events=40));b=model_bundle()
        # Exercise the scoring function above the display floor, independently
        # of the selected model's fitted intercept and decay time.
        b['predictor']['lowModel']['parameters'][0]=8.
        tau=b['predictor']['localModel']['tauSeconds']
        with tempfile.TemporaryDirectory(dir=ROOT/'runtime') as f:
            for p in (1,4):
                b['predictor']['localModel']['exponent']=p
                path=Path(f)/'model.json';path.write_text(json.dumps(b));native=score(r,path)
                encoded=[encode(r,b['predictor']['localModel']['reference'],tau)]
                expected=max(7,float(forward(encoded,b['predictor']['lowModel']['parameters'],p)[0]))
                self.assertAlmostEqual(native['estimate'],expected,places=10)
                self.assertAlmostEqual(native['intercept']+sum(native['contributions'].values())+native['scaleAdjustment'],native['estimate'],places=10)
                self.assertGreaterEqual(native['fatigueIncrement'],0)
                clean=copy.deepcopy(b);clean['predictor']['lowModel']['parameters'][2]=0;path.write_text(json.dumps(clean))
                self.assertAlmostEqual(score(r,path)['estimate'],native['freshEstimate'],places=10)

    def test_fit_gradient_and_zero_axis(self):
        r=measure(fixture(events=28));b=model_bundle();encoded=[encode(r,b['predictor']['localModel']['reference'])]
        pars=np.r_[7.,np.full(8,.4)]
        for exponent in (1,4):
            _,jac=forward(encoded,pars,exponent,True)
            for j in range(9):
                plus=pars.copy();minus=pars.copy();plus[j]+=1e-5;minus[j]-=1e-5
                numeric=(forward(encoded,plus,exponent)-forward(encoded,minus,exponent))/(2e-5)
                np.testing.assert_allclose(jac[:,j],numeric,atol=1e-6,rtol=1e-4)
        rows=[encode(measure(fixture(seed=i,events=20)),b['predictor']['localModel']['reference']) for i in range(4)]
        result=fit(rows,[8.,8.4,9.,9.3],ridge=.01)
        self.assertTrue(np.isfinite(result['parameters']).all())

    def test_invalid_fatigue_and_ownership_are_rejected(self):
        import subprocess
        r=measure(fixture(events=12));b=model_bundle();refs=b['demandReferences'];tau=b['predictor']['localModel']['tauSeconds']
        for key,value in [('fatigue',-1.),('handShares',2.)]:
            changed=copy.deepcopy(r)
            if key=='fatigue':changed['local']['rows'][0]['fatigue'][str(tau)][0]=value
            else:changed['local']['rows'][0]['handShares'][0]=value
            with self.assertRaises(ValueError):encode(changed,refs,tau)
            with self.assertRaises(subprocess.CalledProcessError):score(changed,b)

    def test_tail_uses_duration_and_ignores_rest(self):
        self.assertEqual(aggregate([1,3,999],[1,1,0]),3)
        self.assertEqual(aggregate([],[]),0)
        with self.assertRaises(ValueError):aggregate([1],[float('nan')])
