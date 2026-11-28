"""Retraining must isolate changed coordination from labels and other axes."""
import copy
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from arcaea.model.coordination_retrain import development_rows,extract_one,fit_training,prediction_rows,revised_parent,worst
from arcaea.model.independent import write_gz
from tests.demands.test_coordination_irregular import fixture


class CoordinationRetrainTests(unittest.TestCase):
    def rows(self):
        return [dict(id=f'chart-{i}',group=f'family-{i}',split='train' if i<510 else 'validation',
                     official=10.,community=10.,quality=dict(executionWeight=.75)) for i in range(610)]

    def parent(self):
        return dict(format='independent-a-model/1',features=['coordination'],method='floored-spline',
                    parameters=[8.,1.,.1],scale=[1.],median=[.5],observed=[True],knots=[1.],
                    upperSlopeFloor=.35,knotQuantile=.75,ridge=.1,auxiliaryWeight=.05,
                    anchorReferences=dict(coordination=999.,aim=2.),qualityWeighted=False,endpointBound=.1,
                    featureVersion='fixture',inputScopes={},multiScope='',
                    formulas=dict(coordinationMemory=dict(method='old'),coordinationDependency=dict(method='old')))

    def test_development_contract_rejects_sealed_duplicate_and_cross_split_family(self):
        rows=self.rows();self.assertEqual(len(development_rows(dict(rows=rows))),610)
        for change in ('sealed','duplicate','group'):
            rows=self.rows()
            if change=='sealed':rows[0]['split']='heldout'
            elif change=='duplicate':rows[1]['id']=rows[0]['id']
            else:rows[-1]['group']=rows[0]['group']
            with self.assertRaises(ValueError):development_rows(dict(rows=rows))

    def test_new_descriptor_removes_spatial_terms_and_old_scale_anchor(self):
        parent=self.parent();saved=copy.deepcopy(parent);new=revised_parent(parent)
        self.assertNotIn('coordinationMemory',new['formulas'])
        self.assertNotIn('coordinationDependency',new['formulas'])
        self.assertIn('coordinationIrregular',new['formulas'])
        self.assertNotIn('coordination',new['anchorReferences'])
        self.assertEqual(new['anchorReferences']['aim'],2.)
        self.assertEqual(parent,saved)

    def test_only_training_vectors_and_labels_reach_joint_fitting(self):
        rows=self.rows();features={r['id']:dict(coordination=i/1000) for i,r in enumerate(rows)}
        parent=self.parent()
        for r in rows[510:]:r['community']=-1e20;features[r['id']]['coordination']=1e20
        with patch('arcaea.model.coordination_retrain.fit_joint',return_value=copy.deepcopy(parent)) as fitting:
            model=fit_training(features,rows,parent)
            self.assertEqual(len(fitting.call_args.args[0]),510)
            self.assertTrue(all(r['split']=='train' for r in fitting.call_args.args[1]))
            self.assertEqual(fitting.call_args.kwargs['upper_slope_floor'],.35)
            self.assertEqual(len(model['trainingChartIds']),510)
            self.assertFalse(model['finalHeldoutLabelsUsed'])
        del features['chart-0']
        with self.assertRaises(ValueError):fit_training(features,rows,parent)

    def test_error_ranking_uses_absolute_error_and_retains_signed_direction_and_split(self):
        rows=[dict(chartId='low',split='train',community=10.,absoluteError=2.,residual=-2.),
              dict(chartId='high',split='validation',community=10.,absoluteError=1.5,residual=1.5),
              dict(chartId='unknown',split='validation',community=None,absoluteError=None,residual=None)]
        self.assertEqual([r['chartId'] for r in worst(rows)],['low','high'])
        self.assertEqual(worst(rows,'validation')[0]['residual'],1.5)

    def test_prediction_accounting_is_exact_and_missing_labels_stay_missing(self):
        rows=[dict(id='one',title='One',split='train',community=10.),dict(id='two',split='validation',community=None)]
        result=prediction_rows(rows,{'one':dict(coordination=0.),'two':dict(coordination=1.)},self.parent(),dict(one=9.,two=10.))
        self.assertEqual(result[0]['coordinationContribution'],0.)
        self.assertIsNone(result[1]['absoluteError'])
        self.assertLess(max(r['contributionReconciliationError'] for r in result),1e-12)

    def test_frozen_extraction_changes_only_coordination_and_its_timeline(self):
        source,plan,local=fixture(range(0,5500,500),range(250,5500,500))
        plan['report']['status']='valid';plan['fingerPolicy']=dict(accepted=True,extraEpisodes=[])
        base=dict(version='old',features=dict(density=3.,coordination=9.),quality=dict(usable=True),
                  evidence=[dict(f,values=dict(density=3.,coordination=9.)) for f in local['evidence']])
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp);snapshot=folder/'snapshot';output=folder/'output'
            write_gz(snapshot/'features/example.json.gz',base)
            write_gz(snapshot/'inputs/example/source.json.gz',source)
            write_gz(snapshot/'inputs/example/execution.json.gz',plan)
            record,old=extract_one(dict(id='example'),snapshot,output,revised_parent(self.parent()))
            self.assertEqual(old['coordination'],9.)
            self.assertEqual(record['features'],dict(density=3.,coordination=0.))
            self.assertTrue(all(f['values']['coordination']==0 for f in record['evidence']))
            self.assertTrue(all(f['values']['density']==3 for f in record['evidence']))

    def test_cli_retraining_uses_explicit_contract_and_selected_model_by_default(self):
        from arcaea.app.cli import parser
        args=parser().parse_args(['a-study','retrain-coordination','--directory','runs/new',
                                  '--contract','runs/contract.json','--limit','1'])
        self.assertEqual(args.action,'retrain-coordination')
        self.assertIsNone(args.model)
        self.assertEqual(args.contract,Path('runs/contract.json'))
