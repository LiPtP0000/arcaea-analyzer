from arcaea.common.paths import ROOT as PROJECT_ROOT
import copy, sys, unittest
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
import torch
from unittest.mock import patch
ROOT=PROJECT_ROOT;sys.path.insert(0,str(ROOT/'src'))
from arcaea.model.augmentation import note_events,EVENT_DIM
from arcaea.model.experiments import ResidualModel,ARMS
from arcaea.model.total_calibration import fit_calibration,calibrate
from arcaea.common.runtime import initialize
from tests.model.test_total import fixture

class TotalExperimentTest(unittest.TestCase):
    def test_event_content_order_and_metadata_invariance(self):
        source,_=fixture();first=note_events(source)
        other=copy.deepcopy(source);other.update(title='different',constant=12.5,difficulty='past');other['events'].reverse()
        for event in other['events']:event.update(title='other',constant=7.1,difficulty='eternal')
        with patch('arcaea.model.augmentation.json.dumps',side_effect=AssertionError('No float-to-JSON sort keys')):
            np.testing.assert_array_equal(first,note_events(other))
        self.assertEqual(first.shape[1],EVENT_DIM)
        # Co-timed distinct contacts remain individual tokens, not a mean packet.
        self.assertEqual(len(first),len(source['events'])+sum(len(e.get('taps',[])) for e in source['events'] if e['kind']=='arc'))

    def test_calibration_learns_prediction_mapping_with_interval_targets(self):
        p=np.linspace(8.,11.,40);y=1.1*p-.7
        fitted=fit_calibration('affine',p,y)
        self.assertLess(np.mean(abs(calibrate(fitted,p)-y)),.002)
        iso=fit_calibration('isotonic',p,y);self.assertTrue(np.all(np.diff(calibrate(iso,p))>=0))
        coarse=fit_calibration('affine',[7.2,7.8],[7.,7.])
        self.assertLess(np.max(abs(calibrate(coarse,[7.2,7.8])-[7.2,7.8])),.001)

    def test_residual_arms_padding_and_gradient(self):
        initialize();torch.manual_seed(17)
        for arm in ARMS:
            model=ResidualModel(arm,width=8,dropout=0);torch.nn.init.normal_(model.head[-1].weight,std=.1);model.eval()
            events=torch.randn(2,13,EVENT_DIM);mask=torch.tensor([[True]*9+[False]*4,[True]*13]);batch=dict(summary=torch.randn(2,417),events=events,event_mask=mask,baseline=torch.randn(2))
            output=model(batch);padded={**batch,'events':torch.nn.functional.pad(events,(0,0,0,7)),'event_mask':torch.nn.functional.pad(mask,(0,7))}
            torch.testing.assert_close(output,model(padded),atol=1e-6,rtol=1e-6);output.square().mean().backward()
            self.assertTrue(all(p.grad is not None and torch.isfinite(p.grad).all() for p in model.parameters()));self.assertLess(sum(p.numel() for p in model.parameters()),1_000_000)

if __name__=='__main__':unittest.main()
