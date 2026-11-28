"""Independent scalar regression must preserve provenance and split boundaries."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import copy
from arcaea.common import json_codec as json
from pathlib import Path
import sys,tempfile,unittest
ROOT=PROJECT_ROOT;sys.path.insert(0,str(ROOT/'src'))
import numpy as np
import torch
from arcaea.model.total_encoding import tensors,PARTS,arc_location
from arcaea.model.total_training import partition,loss_interval,batch_records,Inputs,standardize,train_total,assemble
from arcaea.model.total_inference import TotalPredictor
from arcaea.model.total_networks import TotalDifficultyModel,FAMILIES
from arcaea.common.runtime import AXES,initialize


def fixture():
    event=dict(format='arcaea-event-measurements/1',affSha256='a'*64,coreHash='fixture',startMs=0,durationMs=4000,binMs=100,values=[[1.,0,0,0,0,0,0,1000,0,0,0,0]]*40,events=[dict(kind='tap',time=i*200,end=i*200,lane=i%4+1,noinput=False,group=0) for i in range(20)])
    physical=dict(affSha256='a'*64,coreHash='fixture',features={a:1. for a in AXES},components={p:1. for p in PARTS})
    return event,physical

class TotalInputsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):initialize()
    def test_metadata_does_not_enter_tensors_and_sky_position_is_interpolated(self):
        event,physical=fixture();a=tensors(event,physical)
        event.update(title='leak',official=12,level='12',song_id='x');physical.update(official=0)
        b=tensors(event,physical)
        for key in a:np.testing.assert_array_equal(a[key],b[key])
        self.assertEqual(arc_location(dict(time=0,end=1000,x0=0,x1=1,y0=0,y1=1,curve='s'),500),(.5,.5))
        for key, value in tensors({**event,'affSha256':'wrong'},physical).items():np.testing.assert_array_equal(value,a[key])
    def test_song_auxiliary_groups_do_not_cross_partitions(self):
        rows=[dict(id=f'{g}:{k}',group=g,outer=o,inner=i,primary=k==0) for g,o,i in [('a',0,0),('b',1,0),('c',1,1)] for k in [0,1]]
        tr,va=partition(rows,0,0);self.assertEqual(set(tr),{'c:0','c:1'});self.assertEqual(va,['b:0'])
        bad=copy.deepcopy(rows);bad[-1]['group']='b'
        with self.assertRaises(ValueError):partition(bad,0,0)
    def test_interval_loss_preserves_low_auxiliary_labels(self):
        value=loss_interval(torch.tensor([[7.2],[3.],[8.]]),torch.tensor([7.8,3.,9.]),'mae')
        np.testing.assert_allclose(value.numpy(),[0,0,1])
    def test_four_scalar_models_backward_and_padding_invariance(self):
        data=tensors(*fixture());state={k:dict(mean=[0]* (data[k].shape[0] if k=='measurements' else data[k].shape[-1]),scale=[1]* (data[k].shape[0] if k=='measurements' else data[k].shape[-1])) for k in data}
        batch=batch_records([data],state,'cpu')
        for family in FAMILIES:
            model=TotalDifficultyModel(family,len(data['summary']),12,73,width=16,sequence_width=16,depth=2,dropout=0)
            value=model(batch);self.assertEqual(value.shape,(1,4 if family=='batchensemble' else 1));value.mean().backward();self.assertTrue(torch.isfinite(value).all())
            model.eval();padded={k:v.clone() for k,v in batch.items()};padded['measurements']=torch.nn.functional.pad(batch['measurements'],(0,20),value=123);padded['measurement_mask']=torch.nn.functional.pad(batch['measurement_mask'],(0,20));padded['events']=torch.nn.functional.pad(batch['events'],(0,0,0,20),value=123);padded['event_mask']=torch.nn.functional.pad(batch['event_mask'],(0,20))
            torch.testing.assert_close(model(batch),model(padded),atol=1e-5,rtol=1e-5)
    def test_job_resume_uses_only_training_normalizer_and_keeps_same_partition(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'runtime',prefix='total-test-') as folder:
            state=Path(folder);directory=state/'studies/test';directory.mkdir(parents=True);data=tensors(*fixture());rows=[]
            for i in range(8):
                path=directory/f'{i}.npz';np.savez_compressed(path,**{k:v*(i+1) for k,v in data.items()})
                rows.append(dict(id=str(i),group=str(i),outer=i%3,inner=i%2,primary=True,label=8+i/10,tensor=path.name,shapes={k:list(v.shape) for k,v in data.items()}))
            manifest=directory/'dataset.json';manifest.write_text(json.dumps(dict(featureVersion='total-tensors/1',datasetSha256='test',rows=rows)))
            cfg=dict(family='resnet',head='direct',width=16,sequence_width=16,depth=2,dropout=.1,lr=.001,weight_decay=.01,loss='huber',aux_weight=.25,pretrain=False)
            output=state/'jobs/a';output.mkdir(parents=True)
            request=dict(dataset=str(manifest),state=str(state),config=cfg,outer=0,inner=0,epochs=1,device='cpu')
            a=train_total(request,output);self.assertNotIn('manifest',a)
            b=train_total({**request,'epochs':2,'resume':a['checkpoint']},state/'jobs/b');self.assertEqual(b['epochs'],2)
            with self.assertRaises(ValueError):train_total({**request,'outer':1,'resume':a['checkpoint']},state/'jobs/c')
            published=assemble(dict(state=str(state),coreHash='fixture',datasetSha256='test',encoderSourceHash='fixture',members=[dict(member=a['member'],weight=1.)]),state/'jobs/published')
            predictor=TotalPredictor(published['manifest']);prediction=predictor.predict_tensors([data]);self.assertEqual(len(prediction),1);self.assertGreaterEqual(prediction[0],7)
            manifest=Path(published['manifest']);value=json.loads(manifest.read_text());value['members'][0]['weights']='../a/weights.pt';manifest.write_text(json.dumps(value))
            with self.assertRaises(ValueError):TotalPredictor(manifest)

if __name__=='__main__':unittest.main()
