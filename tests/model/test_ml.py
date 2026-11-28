"""Framework checks use synthetic fixtures, never user labels or release models."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from arcaea.common import json_codec as json
import os
from pathlib import Path
import sys
import tempfile
import unittest

os.environ['CUBLAS_WORKSPACE_CONFIG'] = ':4096:8'
for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
ROOT = PROJECT_ROOT
sys.path.insert(0, str(ROOT / 'src'))

import numpy as np
import torch
from arcaea.model.encoding import EVENT_DIM, Normalizer, collate, encode, song_group
from arcaea.model.networks import ARCHITECTURES, AspectModel
from arcaea.common.runtime import initialize


def fixture(length=40):
    return dict(format='arcaea-event-measurements/1', durationMs=length * 100,
                binMs=100, values=[[float(i % 3), 0, 0, 0, 0, 0, 0, 100, 0, 0, 0, 0]
                                  for i in range(length)],
                events=[dict(kind='tap', time=i * 100, end=i * 100, lane=i % 4 + 1,
                             noinput=False) for i in range(length)], groups=[])


class NetworksTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        initialize()

    def test_native_encoding_keeps_duration_and_simultaneity(self):
        raw = fixture()
        raw['events'].append(dict(kind='tap', time=0, end=0, lane=4))
        first = encode(raw)
        raw['events'].reverse()
        second = encode(raw)
        np.testing.assert_allclose(first['events'], second['events'])
        self.assertEqual(first['events'].shape, (40, EVENT_DIM))
        self.assertEqual(first['measurements'].shape, (12, 40))

    def test_training_only_normalizer(self):
        train = encode(fixture())
        normalizer = Normalizer().fit([train])
        state = json.dumps(normalizer.state)
        test = {key: value * 100 for key, value in train.items()}
        normalizer.apply(test)
        self.assertEqual(state, json.dumps(normalizer.state))

    def test_all_architectures_train_and_ignore_padding(self):
        left, right = encode(fixture(40)), encode(fixture(47))
        normalizer = Normalizer().fit([left, right])
        for name in ARCHITECTURES:
            with self.subTest(architecture=name):
                model = AspectModel(name, len(left['summary']), 12, EVENT_DIM, 16, .1)
                batch = collate([left, right], normalizer)
                output = model(batch)
                self.assertEqual(output.shape, (2, 8))
                loss = output.square().mean()
                loss.backward()
                self.assertTrue(all(p.grad is not None and torch.isfinite(p.grad).all()
                                    for p in model.parameters()))
                optimizer = torch.optim.AdamW(model.parameters())
                optimizer.step()
                model.eval()
                with torch.no_grad():
                    one = model(collate([left], normalizer))[0]
                    paired = model(batch)[0]
                torch.testing.assert_close(one, paired, atol=2e-6, rtol=2e-6)

    def test_song_split_is_stable(self):
        self.assertEqual(song_group('same-song'), song_group('same-song'))
        self.assertEqual(len({song_group(f'song{i}') for i in range(100)}), 5)

    def test_pairwise_candidate_training_ignores_official_metadata(self):
        import sqlite3
        from arcaea.common.runtime import AXES,DEFINITION_VERSION,atomic_json
        from arcaea.model.mechanism_training import train
        with tempfile.TemporaryDirectory(dir=ROOT/'runtime',prefix='pairwise-test-') as folder:
            state=Path(folder);artifacts=state/'artifacts';artifacts.mkdir()
            charts=[dict(id=k,song_id='synthetic-song',title='Synthetic',sha=k*64,official=9+i)
                    for i,k in enumerate(('a','b'))]
            with sqlite3.connect(state/'analyzer.sqlite3') as database:
                database.execute('CREATE TABLE artifacts(input_sha TEXT,stage TEXT,dependency_sha TEXT,path TEXT,created INTEGER)')
                for i,chart in enumerate(charts):
                    path=artifacts/(chart['id']+'.json');atomic_json(path,fixture(40+i*7))
                    database.execute('INSERT INTO artifacts VALUES(?,?,?,?,0)',(chart['sha'],'event-measurements','fixture-core',str(path)))
            tasks=[];annotations=[]
            for axis in AXES:
                for index in range(4):
                    task_id=f'{axis}-{index}'
                    refs=[dict(chartId=c['id'],sha=c['sha'],startMs=0,endMs=3000) for c in charts]
                    tasks.append(dict(id=task_id,payload=dict(id=task_id,axis=axis,definitionVersion=DEFINITION_VERSION,left=refs[0],right=refs[1])))
                    annotations.append(dict(payload=dict(taskId=task_id,definitionVersion=DEFINITION_VERSION,answer='left')))
            request=dict(state=str(state),charts=charts,coreHash='fixture-core',tasks=tasks,annotations=annotations,
                         architecture='mlp',width=16,dropout=.1,epochs=1,device='cpu',seed=17)
            first=state/'first';second=state/'second';first.mkdir();second.mkdir()
            result=train(request,first)
            self.assertEqual(result['status'],'candidate');self.assertFalse(result['publicationEligible'])
            charts[0]['official']=-999;charts[1]['official']=999
            train(request,second)
            left=torch.load(first/'weights.pt',weights_only=True);right=torch.load(second/'weights.pt',weights_only=True)
            for name in left:torch.testing.assert_close(left[name],right[name],rtol=0,atol=0)
            self.assertFalse(json.loads((first/'manifest.json').read_text())['scaleCalibrated'])
            from arcaea.model.mechanism_training import compare
            for axis in AXES:
                payload=next(t['payload'] for t in tasks if t['payload']['axis']==axis)
                for index in range(4,12):
                    task_id=f'{axis}-{index}';tasks.append(dict(id=task_id,payload={**payload,'id':task_id}))
                    annotations.append(dict(payload=dict(taskId=task_id,definitionVersion=DEFINITION_VERSION,answer='left')))
            comparison=compare(request,state/'comparison')
            self.assertEqual(comparison['status'],'insufficient-labels');self.assertTrue(comparison['missingCells'])


    def test_frozen_total_fit_is_monotone_and_keeps_coarse_labels(self):
        from arcaea.model.total_fit import fit,predict
        from arcaea.common.runtime import AXES
        rows=[dict(features={k:(i+1)*(j+1)/20 for j,k in enumerate(AXES)},constant=7.5 if i<4 else 8+i/10)
              for i in range(16)]
        model=fit(rows)
        self.assertTrue(all(slope>=0 for slope in model['parameters'][1:]))
        first=predict(model,rows[6])
        harder=dict(features={k:v*1.1 for k,v in rows[6]['features'].items()})
        self.assertGreaterEqual(predict(model,harder),first)
        self.assertEqual(model['loss'],'interval-squared-error')


if __name__ == '__main__':
    unittest.main()
