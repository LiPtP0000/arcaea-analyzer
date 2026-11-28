"""Label isolation, compact resumability and temporal construct checks."""
import copy
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np
from arcaea.common import json_codec as json
from arcaea.model.recompute_728 import provenance,load_checkpoint,fit_training,export_rows,compact_quality,run
from arcaea.model.temporal_cooccurrence import simultaneous,AXES


class Recompute728Tests(unittest.TestCase):
    def fixtures(self):
        items=[dict(id=f'song{i}:future',song_id=f'song{i}',path=f'/fixture/{i}.aff') for i in range(728)]
        rows=[dict(id=r['id'],group=r['song_id'],split='train' if i<510 else 'validation',official=8.,community=8.5,quality=dict(executionWeight=1.)) for i,r in enumerate(items[:610])]
        base=dict(features=['density'],method='floored-spline',scale=[2.],median=[1.],observed=[True],parameters=[7.,1.,.2],upperSlopeFloor=.2,featureVersion='fixture',formulas={},inputScopes={},multiScope='',anchorReferences={},qualityWeighted=True,endpointBound=None)
        extracted={r['id']:dict(chartId=r['id'],features=dict(density=1.+i/1000),quality=dict(executionWeight=1.),extractionSeconds=.01,bArtifacts={}) for i,r in enumerate(items)}
        return items,dict(rows=rows),base,extracted

    def test_partition_provenance_refuses_sealed_or_overlapping_contract(self):
        items,c,_,_=self.fixtures();self.assertEqual(len(provenance(items,c)),610)
        c['rows'][0]['split']='heldout'
        with self.assertRaises(ValueError):provenance(items,c)

    def test_fit_only_receives_510_training_rows_even_when_validation_changes(self):
        items,c,b,e=self.fixtures();meta=provenance(items,c)
        with patch('arcaea.model.recompute_728.fit_joint',return_value=dict(b)) as fit:
            result=fit_training(e,meta,b);self.assertEqual(len(fit.call_args.args[0]),510)
            self.assertTrue(all(r['split']=='train' for r in fit.call_args.args[1]));self.assertEqual(len(result['trainingChartIds']),510)
        del e[items[0]['id']]
        with self.assertRaises(ValueError):fit_training(e,meta,b)

    def test_export_has_728_predictions_with_sealed_labels_null_and_exact_accounting(self):
        items,c,b,e=self.fixtures();rows=export_rows(items,e,provenance(items,c),b)
        self.assertEqual(len(rows),728);self.assertEqual(sum(r['split']=='heldout' for r in rows),118)
        for r in rows:
            self.assertAlmostEqual(r['predictedConstant'],r['intercept']+r['observedDemandContributionSum']+r['imputedPopulationContributionSum'])
            if r['split']=='heldout':self.assertIsNone(r['official']);self.assertIsNone(r['community'])

    def test_interrupted_checkpoint_discards_only_incomplete_last_line(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'features.jsonl';path.write_bytes(b'{"chartId":"one"}\n{"chartId":')
            self.assertEqual(list(load_checkpoint(path,{'one'})),['one']);self.assertTrue(path.read_bytes().endswith(b'\n'))
            path.write_bytes(b'broken\n{"chartId":"one"}\n')
            with self.assertRaises(ValueError):load_checkpoint(path,{'one'})

    def test_temporal_feature_rewards_coincident_peaks_and_is_monotone(self):
        def frames(same):
            return [dict(startMs=i*250,endMs=(i+1)*250,values={k:float(i==0 if same else i==j%2) for j,k in enumerate(AXES)}) for i in range(2)]
        spec=dict(tailFraction=.2,minimumSupportSeconds=.25);scales={k:1. for k in AXES}
        self.assertGreater(simultaneous(frames(True),scales,spec),simultaneous(frames(False),scales,spec))
        f=frames(True);a=simultaneous(f,scales,spec);f[0]['values']['density']+=1
        self.assertGreaterEqual(simultaneous(f,scales,spec),a)
        f[0]['values']['density']=None;self.assertIsNone(simultaneous(f,scales,spec))

    def test_quality_payload_is_bounded_without_discarding_issue_counts(self):
        q=compact_quality(dict(issues=[dict(rule='T001',reason='x'*2000)]*1000,dyeAmbiguities=[],fingerPolicy=dict(status='unknown',controlLocks=list(range(10000)))))
        self.assertEqual(q['issues']['count'],1000);self.assertEqual(q['fingerPolicy']['controlLocks'],10000)
        self.assertLess(len(json.dumps(q)),2000)

    def test_full_export_and_resume_stay_compact(self):
        items,c,b,e=self.fixtures()
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);br=d/'b';br.mkdir()
            for path,value in [(d/'manifest.json',items),(d/'contract.json',c),(d/'base.json',b),(br/'manifest.json',dict(id='fixture',rows=[dict(id=r['id'],artifacts={}) for r in items]))]:path.write_text(json.dumps(value))
            args=SimpleNamespace(workers=1,manifest=d/'manifest.json',contract=d/'contract.json',base_model=d/'base.json',b_run=br,out=d/'out',limit=0)
            with patch('arcaea.model.recompute_728.extract_one',side_effect=lambda item,*_:e[item['id']]),patch('arcaea.model.recompute_728.fit_training',return_value=b),patch('builtins.print'):
                summary=run(args);self.assertTrue(summary['complete']);self.assertLess(summary['bytes'],10*1024**2)
            args.limit=5
            with patch('arcaea.model.recompute_728.extract_one') as extraction,patch('arcaea.model.recompute_728.fit_training',return_value=b):
                run(args);extraction.assert_not_called()


class FlooredJointRegressionTests(unittest.TestCase):
    def test_explicit_kind_keeps_positive_upper_slope_and_passes_kkt(self):
        from arcaea.model.joint_combination_study import fit_joint
        from arcaea.model.independent import point_details
        values=[dict(density=float(i+1)) for i in range(40)]
        rows=[dict(community=8.+np.log1p(i+1),official=9.,quality=dict(executionWeight=1.)) for i in range(40)]
        parent=dict(method='spline',anchorReferences={},qualityWeighted=True,endpointBound=None)
        b=fit_joint(values,rows,np.ones(40,bool),['density'],parent,kind='floored-spline',upper_slope_floor=.35,knot_quantile=.75)
        self.assertEqual(b['method'],'floored-spline');self.assertEqual(b['upperSlopeFloor'],.35)
        self.assertLess(b['jointSolver']['relativeStationarity'],2e-5)
        self.assertGreater(point_details(dict(density=100.),b)['upperSlopes']['density'],0.)
