"""Training-only normalization and removal of redundant endurance predictors."""
import copy
import importlib.util
import unittest
from tests.common.test_support import ROOT, local_fixture_bundle as model_bundle

from arcaea.model import sustained as module


class SustainedFitTest(unittest.TestCase):
    def test_reference_excludes_validation_values(self):
        rows=[dict(features=dict(endurance=2)),dict(features=dict(endurance=200))]
        result=module.training_reference(dict(reference={}),rows,[True,False])
        self.assertEqual(result['reference']['endurance'],2)

    def test_selection_is_neutral_and_does_not_mutate_inputs(self):
        rows=[dict(features=dict(endurance=99),components={'endurance.tau12':2},visualContext=dict(side=0))]
        before=copy.deepcopy(rows);selected=module.selected_records(rows,12)
        self.assertEqual(rows,before);self.assertEqual(selected[0]['features']['endurance'],2)
        self.assertNotIn('visualContext',selected[0])

    def test_single_endurance_predictor_and_omission(self):
        source=model_bundle()
        self.assertEqual(sum(d['axis']==1 for d in module.structure(source)['definition']),1)
        self.assertEqual(sum(d['axis']==1 for d in module.structure(source,True)['definition']),0)
