"""Background classification, isolated API persistence, cache and scoring parity."""
import copy
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from tests.demands.test_extraction import measure
from tests.app.test_http import NativeServer, AFF
from tests.common.test_support import ROOT, model_path,model_bundle
import arcaea.common.json_codec as json
BINARY = os.environ.get('ANALYZER_TEST_BINARY', str(ROOT/'build/current/analyzer-server'))


def score(record, model=None):
    with tempfile.TemporaryDirectory(dir=ROOT/'runtime') as folder:
        path = Path(folder)/'record.json'; path.write_text(json.dumps(record))
        if isinstance(model,dict):
            target=Path(folder)/'model.json';target.write_text(json.dumps(model));model=target
        command = [BINARY,'score-record','--input',str(path),'--model',str(model or model_path())]
        return json.loads(subprocess.check_output(command,cwd=ROOT,text=True,stderr=subprocess.PIPE))


class EnvironmentScoreTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.record = measure('AudioOffset:0\n-\ntiming(0,75,4);'+''.join(f'({i*200},{i%4+1});' for i in range(64)))

    def test_sides_mapping_and_reconciliation(self):
        neutral = score(self.record)
        risk=model_bundle()['predictor']['method']=='calibrated-risk'
        for side, factor in ((0,1.1),(1,1.),(2,1.1),(3,1.1),(4,1.)):
            record = copy.deepcopy(self.record); record['visualContext'] = dict(side=side)
            result = score(record)
            self.assertEqual(result['readingFactor'],1 if risk else factor)
            self.assertAlmostEqual(result['baseEstimate'],neutral['estimate'])
            self.assertGreaterEqual(result['estimate'],result['baseEstimate'])
            self.assertAlmostEqual(result['scoreOffset']+sum(result['contributions'].values()),result['estimate'])
            for axis in ('burst','endurance','aim','arc','rhythm','coordination','multi'):
                self.assertEqual(result['effectiveFeatures'][axis],neutral['effectiveFeatures'][axis])


    def test_background_alias_conflict_and_override(self):
        for background, expected in (('pack-light','light'),('pack_conflict','dark'),('lephon','light'),('darklephon','dark'),('testify','light'),('epilogue','light'),('unrecognized','unknown')):
            record = dict(self.record, visualContext=dict(background=background))
            self.assertEqual(score(record)['visualContext']['readingClass'],expected)
        context = dict(background='base_light',side=1)
        self.assertEqual(score(dict(self.record,visualContext=context))['visualContext']['readingClass'],'unknown')
        self.assertEqual(score(dict(self.record,visualContext=dict(context,readingClass='dark',source='manual')))['visualContext']['readingClass'],'dark')

    def test_unknown_and_zero_reading_have_no_adjustment(self):
        self.assertEqual(score(self.record)['backgroundAdjustment'],0)
        record = copy.deepcopy(self.record);record['features']['reading']=0
        if 'local' in record:
            for key in ('rows','mirrorRows'):
                for row in record['local'].get(key,[]):row['loads'][7]=0
        for key in record['components']:
            if key.startswith('reading.'):record['components'][key]=0
        self.assertEqual(score(dict(record,visualContext=dict(readingClass='light')))['backgroundAdjustment'],0)

    def test_correction_is_not_written_back_and_semantics_are_checked(self):
        record=copy.deepcopy(self.record);record['visualContext']=dict(readingClass='light')
        before=copy.deepcopy(record)
        self.assertEqual(score(record),score(record));self.assertEqual(record,before)
        if model_bundle()['predictor']['method']=='calibrated-risk':record['risk']['version']='wrong-semantics'
        else:record['featureVersion']='wrong-semantics'
        with self.assertRaises(subprocess.CalledProcessError):score(record)

    def test_nonnegative_axis_changes_and_independent_aff_scoring(self):
        baseline=score(self.record)['estimate']
        for axis in ('burst','endurance','aim','arc','rhythm','coordination','multi','reading'):
            record=copy.deepcopy(self.record);record['features'][axis]*=1.1
            if model_bundle()['predictor']['method']=='calibrated-risk':
                factors=[1.]*8;factors[('burst','endurance','aim','arc','rhythm','coordination','multi','reading').index(axis)]=1.1;record['riskAxisScales']=factors
            for key in record['components']:
                if key.startswith(axis+'.'):record['components'][key]*=1.1
            self.assertGreaterEqual(score(record)['estimate']+1e-10,baseline,axis)
        with tempfile.TemporaryDirectory(dir=ROOT/'runtime') as folder:
            root=Path(folder);(root/'config').mkdir()
            config=json.loads((ROOT/'config/app.json').read_text());config.update(corpus='missing',catalog='missing')
            (root/'config/app.json').write_text(json.dumps(config));(root/'single.aff').write_text(AFF)
            result=json.loads(subprocess.check_output([BINARY,'features','--root',str(root),'--file',str(root/'single.aff'),'--compact','yes','--reading-background','light'],text=True))
            self.assertEqual(score(result)['visualContext']['readingClass'],'light')
            (root/'rows.json').write_text(json.dumps(dict(rows=[dict(result,id='independent')])))
            evidence=json.loads(subprocess.check_output([BINARY,'model-evidence','--root',str(root),'--input',str(root/'rows.json'),'--model',str(model_path())],text=True))
            self.assertGreaterEqual(evidence['independent']['demandIndex'],0)
            self.assertFalse(list(root.rglob('*.sqlite3')))


class EnvironmentApiTest(NativeServer):
    def test_classification_persists_and_analysis_cache_separates_contexts(self):
        chart=self.call('charts',dict(aff=AFF,title='Context',difficulty='custom',visualContext=dict(readingClass='light',source='manual')))
        listed=next(c for c in self.call('charts')['charts'] if c['id']==chart['id'])
        self.assertEqual(listed['visualContext']['readingClass'],'light')
        a=self.call('analyses',dict(aff=AFF,visualContext=dict(side=0)))
        b=self.call('analyses',dict(aff=AFF,visualContext=dict(side=1)))
        if model_bundle()['predictor']['method']=='calibrated-risk':
            import math
            import numpy as np
            from arcaea.model.formulas import encode,raw_axes,work_power
            trace=a['scored']['riskSeries']
            self.assertTrue(trace)
            self.assertEqual([r['time'] for r in trace],sorted(r['time'] for r in trace))
            for point in trace:
                self.assertEqual(point['intensity'],max(point['endurance']))
                self.assertGreaterEqual(point['riskIncrement'],0)
                self.assertAlmostEqual(point['freshRisk']+point['riskIncrement'],point['fatiguedRisk'],places=10)
                for key in ('power','history','endurance'):
                    self.assertEqual(len(point[key]),2)
                    self.assertTrue(all(math.isfinite(v) and v>=0 for v in point[key]))
            measured=measure(AFF);branch=encode(measured)[0]
            formulas=model_bundle()['predictor']['riskModel']['formulas'];raw,expected_history=raw_axes(branch,formulas)
            np.testing.assert_allclose([r['history'] for r in trace],expected_history,rtol=1e-10,atol=1e-12)
            np.testing.assert_allclose([r['power'] for r in trace],work_power(branch,formulas),rtol=1e-10,atol=1e-12)
            np.testing.assert_allclose([r['time'] for r in trace],branch['end']+measured.get('timeOriginMs',0),rtol=0,atol=1e-9)
            np.testing.assert_allclose([r['endurance'] for r in trace],np.where(branch['exposure']>0,raw[:,:,1],0),rtol=1e-10,atol=1e-12)
            self.assertNotIn('riskSeries',score(measured))
        self.assertNotEqual(a['analysisId'],b['analysisId'])
        self.assertEqual(a['scored']['baseEstimate'],b['scored']['baseEstimate'])
        record=measure(AFF);record['visualContext']=dict(side=0)
        self.assertAlmostEqual(a['scored']['estimate'],score(record)['estimate'])
