"""Scalar research manifests cannot masquerade as semantic aspect predictions."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from arcaea.common import json_codec as json
from pathlib import Path
import sys,tempfile,unittest
from unittest.mock import patch
ROOT=PROJECT_ROOT;sys.path.insert(0,str(ROOT/'src'))
import torch
from tests.model.test_total import fixture
from arcaea.model.total_encoding import tensors
from arcaea.model.total_networks import TotalDifficultyModel
from arcaea.model.total_inference import source_semantics
from arcaea.common.runtime import atomic_json,digest,initialize
from arcaea.app.inference import Runtime

class TotalInferenceTest(unittest.TestCase):
    def test_typed_runtime_without_source_semantics_guards(self):
        initialize()
        with tempfile.TemporaryDirectory(dir=ROOT/'runtime',prefix='total-inference-') as folder:
            state=Path(folder);candidate=state/'jobs/model';candidate.mkdir(parents=True);artifacts=state/'artifacts';artifacts.mkdir()
            event,physical=fixture();data=tensors(event,physical)
            atomic_json(artifacts/'event.json',event);atomic_json(artifacts/'physical.json',physical)
            model=TotalDifficultyModel('resnet',len(data['summary']),12,73,width=16,sequence_width=16,depth=2)
            torch.save(model.state_dict(),candidate/'weights.pt')
            member=dict(spec=model.spec,normalizer=dict(summary=dict(mean=[0]*len(data['summary']),scale=[1]*len(data['summary']))),baseline=None,weights='weights.pt',weightsSha256=digest(candidate/'weights.pt'),mixtureWeight=1.)
            manifest=dict(format='arcaea-total-candidate/1',modelRole='total-difficulty',featureVersion='total-tensors/1',modelSourceSemantics=source_semantics(),measurementCoreHash='fixture',members=[member])
            atomic_json(candidate/'manifest.json',manifest)
            runtime=Runtime(state,'cpu');request=dict(manifest=str(candidate/'manifest.json'),inputs=[dict(eventArtifact=str(artifacts/'event.json'),physicalArtifact=str(artifacts/'physical.json'))])
            runtime.total_input_limit=1
            with patch('arcaea.model.total_encoding.tensors',wraps=tensors) as encode:
                result=runtime.predict(request);self.assertEqual(result,runtime.predict(request));self.assertEqual(encode.call_count,1)
                physical['features']['burst']+=1;atomic_json(artifacts/'physical.json',physical)
                runtime.predict(request);self.assertEqual(encode.call_count,2);self.assertEqual(len(runtime.total_inputs),1)
                self.assertLessEqual(runtime.total_input_bytes,runtime.total_input_bytes_limit)
            self.assertEqual(result['modelRole'],'total-difficulty');self.assertGreaterEqual(result['predictedConstants'][0],7);self.assertNotIn('axes',result);self.assertNotIn('rawOutputs',result)
            physical['affSha256']='changed';atomic_json(artifacts/'physical.json',physical)
            self.assertEqual(runtime.predict(request)['modelRole'],'total-difficulty')
            manifest['modelRole']='aspects';atomic_json(candidate/'manifest.json',manifest)
            with self.assertRaises(ValueError):runtime.predict(request)

if __name__=='__main__':unittest.main()
