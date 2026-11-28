"""Coordination explanations must reconcile the actual sampled formula."""
import copy
from pathlib import Path
import unittest
import tempfile
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np

from arcaea.demands.coordination_dependency import PARAMETERS, measure as dependency
from arcaea.demands.coordination_memory import measure as memory
from arcaea.model.coordination_trace import comparison, factor_plan, main, tail_weights, trace
from arcaea.common.runtime import atomic_json
from arcaea.model.independent import write_gz
from tests.demands.test_coordination_dependency import data


class CoordinationTraceTests(unittest.TestCase):
    def model(self):
        return dict(features=['coordination'], method='floored-spline', median=[1.],
                    scale=[2.], observed=[True], knots=[1.], upperSlopeFloor=.2,
                    parameters=[0.,2.,.1], formulas=dict(
                        coordinationDependency=dict(PARAMETERS,variant='spatial-phase'),
                        coordinationMemory=dict(PARAMETERS,variant='visible-context')))

    def test_fractional_tail_uses_common_duration_weights(self):
        weights=tail_weights([8.,6.,4.,0.],[1.,2.,1.,6.],.2,4.)
        np.testing.assert_allclose(weights,[.25,.5,.25,0.])
        self.assertEqual(float(weights@np.array([8.,6.,4.,0.])),6.)
        with self.assertRaises(ValueError):tail_weights([1.,np.nan],[1.,1.],.2,4.)

    def test_frame_and_tail_parts_reconstruct_the_current_measurement(self):
        source,plan,local=data(range(0,5500,500),range(250,5500,500))
        for c in plan['contacts']:
            if c['startMs']%1000==0:
                for p in c['path']:p['point'][0]=.9 if c['finger'][0]=='L' else .1
        model=self.model();result=trace(source,plan,local,model,dict(coordination=0.))
        expected=memory(source,plan,local,dependency(source,plan,local),model['formulas']['coordinationMemory'])['aggregate']({},'visible-context')['value']
        self.assertAlmostEqual(result['raw'],expected)
        self.assertAlmostEqual(sum(result['components'].values()),expected)
        self.assertLess(result['frameReconciliationMaxError'],1e-12)
        self.assertGreater(result['components']['phase'],0.)
        self.assertGreater(result['components']['cross'],0.)

    def test_deployed_phase_exposes_the_rejected_regular_alternation_zero_point(self):
        # Negative control for the deployed formula. The irregular-timing
        # candidate separately requires even alternation to be exactly zero.
        source,plan,local=data(range(0,5500,500),range(250,5500,500))
        alternating=trace(source,plan,local,self.model(),dict(coordination=0.))
        self.assertAlmostEqual(alternating['raw'],1.)
        self.assertEqual(alternating['components']['cross'],0.)
        source,plan,local=data(range(0,5500,500),range(0,5500,500))
        synchronous=trace(source,plan,local,self.model(),dict(coordination=0.))
        self.assertEqual(synchronous['raw'],0.)

    def test_y_coordinates_do_not_enter_the_current_coordination_formula(self):
        source,plan,local=data(range(0,5500,500),range(250,5500,500))
        first=trace(source,plan,local,self.model(),dict(coordination=0.))
        moved=copy.deepcopy(plan)
        for c in moved['contacts']:
            c['path'][0]['point'][1]=-10.
            c['path'][1]['point'][1]=20.
        second=trace(source,moved,local,self.model(),dict(coordination=0.))
        self.assertEqual(first['raw'],second['raw'])
        self.assertEqual(first['components'],second['components'])

    def test_recent_only_positions_are_reported_separately_from_live_overlap(self):
        source,plan,local=data(range(0,5500,500),range(250,5500,500))
        for c in plan['contacts']:
            for p in c['path']:p['point'][0]=.8 if c['finger'].startswith('L.') else .2
        result=trace(source,plan,local,self.model(),dict(coordination=0.))
        self.assertGreater(result['spatialTailFromRecentOnlyHands'],0.)
        self.assertLessEqual(result['spatialTailFromRecentOnlyHands'],
                             result['components']['cross']+result['components']['change']+1e-12)
        self.assertTrue(any(f['winningEvent'] and f['winningEvent']['recentOnlyHands'] for f in result['frames']))

    def test_unknown_support_is_not_decomposed_as_zero(self):
        source,plan,local=data(range(0,5500,500),range(250,5500,500))
        local['evidence'][3]['values']['coordination']=None
        result=trace(source,plan,local,self.model(),dict(coordination=0.))
        self.assertIsNone(result['raw']);self.assertIsNone(result['components'])
        self.assertFalse(result['observed'])
        self.assertTrue(all(f['tailWeight'] is None for f in result['frames']))

    def test_tail_switch_is_distinguished_from_changed_local_values(self):
        before=dict(raw=4.,contribution=2.,components=dict(cross=4.),frames=[
            dict(startMs=0,endMs=1,total=0.,tailWeight=0.),dict(startMs=1,endMs=2,total=4.,tailWeight=1.)])
        after=dict(raw=3.,contribution=1.,components=dict(cross=3.),frames=[
            dict(startMs=0,endMs=1,total=3.,tailWeight=1.),dict(startMs=1,endMs=2,total=2.,tailWeight=0.)])
        result=comparison(before,after)
        self.assertEqual(result['fixedBaselineTailChange'],-2.)
        self.assertEqual(result['tailSelectionChange'],1.)
        self.assertEqual(result['rawChange'],-1.)

    def test_factor_hybrids_do_not_mix_roles_and_geometry_or_rewrite_clocks(self):
        _,before,_=data([0,500],[250,750]);after=copy.deepcopy(before)
        after['contacts'][0]['finger']='R.index'
        after['contacts'][0]['path'][0]['point']=[.4,.5]
        roles=factor_plan(before,after,'roles-only')
        geometry=factor_plan(before,after,'geometry-only')
        self.assertEqual(roles['contacts'][0]['path'],before['contacts'][0]['path'])
        self.assertEqual(geometry['contacts'][0]['finger'],before['contacts'][0]['finger'])
        self.assertEqual(before['contacts'][0]['path'][0]['point'],[.2,0.])
        after['contacts'][0]['endMs']+=1
        with self.assertRaises(ValueError):factor_plan(before,after,'roles-only')

    def test_cli_trace_requires_saved_run_chart_and_output(self):
        from arcaea.app.cli import parser
        args=parser().parse_args(['execution','coordination-trace','--run','runs/example',
                                  '--chart-id','example:future','--output','runs/trace.json'])
        self.assertEqual(args.action,'coordination-trace')
        self.assertEqual(args.output,Path('runs/trace.json'))

    def test_chart_outside_saved_development_audit_is_rejected_before_native(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp);atomic_json(folder/'protocol.json',dict(chartIds=['allowed']))
            args=SimpleNamespace(run=folder,chart_id='sealed')
            with patch('arcaea.model.coordination_trace.native') as worker:
                with self.assertRaisesRegex(ValueError,'outside the saved development'):
                    main(args)
                worker.assert_not_called()

    def test_failed_fresh_baseline_cannot_produce_a_successful_comparison(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp);chart=folder/'charts/example';chart.mkdir(parents=True)
            timeline=folder/'snapshot/features';timeline.mkdir(parents=True)
            atomic_json(folder/'protocol.json',dict(chartIds=['example'],rules=dict(rule=1),
                        frozenModel=dict(method='floored-spline'),baselineSnapshot=str(folder/'snapshot')))
            atomic_json(chart/'result.json',dict(status='complete',selected='baseline',
                        candidates=[dict(name='baseline',features={},planFile='plan.json.gz',metrics=dict(risks=[]))]))
            write_gz(folder/'plan.json.gz',dict(contacts=[]));write_gz(chart/'source.json.gz',{})
            write_gz(timeline/'example.json.gz',dict(evidence=[]))
            args=SimpleNamespace(run=folder,chart_id='example',output=folder/'trace.json',timeout=1)
            with patch('arcaea.model.coordination_trace.rule_definitions',return_value=dict(rule=1)), \
                 patch('arcaea.model.coordination_trace.native',return_value={}), \
                 patch('arcaea.model.coordination_trace.replay_metrics',return_value=dict(legal=False,risks=[])):
                with self.assertRaisesRegex(ValueError,'Baseline failed fresh replay'):
                    main(args)
            self.assertFalse(args.output.exists())
