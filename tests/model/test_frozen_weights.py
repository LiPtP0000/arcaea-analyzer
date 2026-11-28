"""Frozen-basis fit must preserve interval labels, constraints and native hinges."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from pathlib import Path
import sys
import unittest
ROOT=PROJECT_ROOT
sys.path.insert(0,str(ROOT/'src'))
import numpy as np
from arcaea.model.linear import basis,fit,predict,metrics

class FrozenWeightsTest(unittest.TestCase):
    def test_basis_uses_frozen_reference_and_component_hinges(self):
        low=dict(reference=dict(aim=3,**{'arc.turn':7}),definition=[dict(feature='aim',start=0,end=None),dict(feature='arc.turn',start=.2,end=.7)])
        records=[dict(features=dict(aim=3),components={'arc.turn':7}),dict(features=dict(aim=0),components={'arc.turn':0})]
        np.testing.assert_allclose(basis(records,low),[[1,1,.5],[1,0,0]])
    def test_fit_recovers_positive_slopes_and_does_not_penalize_intercept(self):
        x=np.c_[np.ones(40),np.linspace(0,1,40)];labels=x@np.array([8.,3.])
        model=fit(x,labels,0);np.testing.assert_allclose(model['parameters'],[8,3],atol=1e-7)
        self.assertGreaterEqual(fit(x,labels[::-1],.001)['parameters'][1],0)
        self.assertTrue(np.all(np.diff(predict(x,model['parameters']))>=0))
    def test_coarse_labels_are_intervals_not_fake_precise_points(self):
        report=metrics([7.1,7.9,8.5],[7.8,7.2,8.5]);self.assertEqual(report['intervalMAE'],0)
        self.assertGreater(report['recordedPointMAE'],0)
        for labels in ([6.9],[float('nan')]):
            with self.assertRaises(ValueError):fit([[1,1]],labels,0)
        with self.assertRaises(ValueError):fit([[1,1]],[8.5],-.1)

if __name__=='__main__':unittest.main()
