"""A small research report leaves the active report untouched."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from arcaea.common import json_codec as json
from pathlib import Path
import sys
import tempfile
import unittest
ROOT=PROJECT_ROOT
sys.path.insert(0,str(ROOT/'src'))
from arcaea.model.explain import build
from arcaea.common.runtime import AXES
from tests.common.test_support import model_bundle
from tests.demands.test_extraction import measure, FIXTURE

class ResearchExplanationTest(unittest.TestCase):
    def test_research_requires_separate_output_directory(self):
        with self.assertRaises(ValueError):build(model_file=Path('unused.json'))

    def test_report_isolated_from_active_assets(self):
        active=json.loads((ROOT/'models/active.json').read_text())['modelVersion']
        protected=ROOT/'data/reference/model-explanations'/f'{active}.json'
        before=protected.read_bytes() if protected.exists() else None
        with tempfile.TemporaryDirectory(dir=ROOT/'runtime') as folder:
            directory=Path(folder);bundle=model_bundle()
            bundle['modelVersion']='next-model'
            if bundle['predictor']['method']=='calibrated-risk':bundle['predictor']['riskModel']['parameters'][10]*=1.001
            else:bundle['predictor']['lowModel']['parameters'][0]+=.01
            model=directory/'candidate.json';model.write_text(json.dumps(bundle))
            rows=[dict(measure(FIXTURE),id='fixture')]
            records=directory/'records.json';records.write_text(json.dumps(dict(rows=rows)))
            artifact=build(model_file=model,output_dir=directory/'explanation',records_file=records)
            self.assertEqual(artifact['modelVersion'],'next-model');self.assertEqual(len(artifact['points']),1)
            self.assertEqual(artifact['formulas']['modelVersion'],'next-model')
            self.assertNotIn('sourceStamp',artifact);self.assertNotIn('predictorHash',artifact)
        self.assertEqual(protected.read_bytes() if protected.exists() else None,before)
