"""Execution alternatives must not buy low A scores by losing obligations."""
import copy
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

from arcaea.common.runtime import atomic_json
from arcaea.model.independent import read
from arcaea.execution.sensitivity import (
    BURDENS, bare, dominates, main, physical_signature, reference_actions,
    operator_profiles, replay_metrics, select_candidate, summarize,
)
from tests.judgment.test_source import chart, engine
from tests.execution.test_schedule import contact


class SensitivitySelectionTests(unittest.TestCase):
    def candidate(self, name, **changes):
        metrics = dict(legal=True, risks=['old-risk'], W=100., tail2s=10.,
                       sideExposure=2., motionEnergy=20., peakSpeed=4., contactPeak=2)
        metrics.update(changes)
        return dict(name=name, metrics=metrics)

    def test_selection_cannot_read_a_score_or_prefer_lower_difficulty(self):
        base = self.candidate('baseline')
        better = self.candidate('less-work', W=99.)
        worse = self.candidate('lower-a-score', W=101.)
        for c, score in [(base, 10.), (better, 12.), (worse, 1.)]:
            c['prediction'] = score
        self.assertIs(select_candidate([base, worse, better]), better)
        for c in (base, better, worse):
            c['prediction'] = -c['prediction']
        self.assertIs(select_candidate([base, worse, better]), better)

    def test_a_gain_cannot_compensate_for_any_worsened_burden_or_new_risk(self):
        base = self.candidate('baseline')
        for burden in BURDENS:
            changes = dict(W=90., motionEnergy=10.)
            changes[burden] = base['metrics'][burden] + 1.
            bad = self.candidate('trade-off', **changes)
            self.assertIs(select_candidate([base, bad]), base, burden)
        for changes in [dict(legal=False), dict(risks=['different-risk'])]:
            bad = self.candidate('unacceptable', W=1., **changes)
            self.assertIs(select_candidate([base, bad]), base)
        self.assertIs(select_candidate([base, copy.deepcopy(base)]), base)

    def test_lower_motion_energy_is_a_witness_without_a_work_gain(self):
        base = self.candidate('baseline')
        smooth = self.candidate('smooth', motionEnergy=15.)
        self.assertTrue(dominates(smooth['metrics'], base['metrics']))
        self.assertIs(select_candidate([base, smooth]), smooth)

    def test_historical_search_reports_do_not_enter_a_new_replay(self):
        plan = dict(contacts=[dict(id='one', finger='L.index', startMs=0., endMs=8.,
                                   path=[dict(timeMs=0., point=[0., 0.]), dict(timeMs=8., point=[0., 0.])])],
                    report=dict(status='valid'), roleOptimization=dict(workBudget=1e12))
        fresh = bare(plan)
        self.assertEqual(set(fresh), {'format', 'contacts'})
        self.assertEqual(physical_signature(fresh), physical_signature(plan))
        fresh['contacts'][0]['finger'] = 'R.index'
        self.assertNotEqual(physical_signature(fresh), physical_signature(plan))

    def test_sealed_request_is_rejected_before_native_or_model_access(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            contract = folder / 'contract.json'
            atomic_json(contract, dict(rows=[dict(id=f'chart-{i}', split='train' if i < 510 else 'validation')
                                            for i in range(610)]))
            args = SimpleNamespace(output=folder/'out', contract=contract, chart_id=['sealed-chart'])
            with patch('arcaea.execution.sensitivity.native') as worker:
                with self.assertRaisesRegex(ValueError, 'outside the development'):
                    main(args)
                worker.assert_not_called()

    def test_summary_keeps_failures_and_single_execution_charts_in_denominator(self):
        complete = dict(chartId='one', status='complete', candidates=[self.candidate('baseline')],
                        selected='baseline', predictionRange=0., selectedPredictionChange=0.)
        result = summarize([complete, dict(chartId='two', status='failed')])
        self.assertEqual((result['requested'], result['complete'], result['failed']), (2, 1, 1))
        self.assertEqual(result['chartsWithDistinctAlternatives'], 0)

    def test_resume_reuses_evidence_and_refuses_a_changed_fixed_model(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            contract, model = folder/'contract.json', folder/'model.json'
            atomic_json(contract, dict(rows=[dict(id=f'chart-{i}', split='train' if i < 510 else 'validation',
                                                 community=-999.) for i in range(610)]))
            atomic_json(model, dict(format='fixture', parameter=1.))
            atomic_json(folder/'b/manifest.json', dict(rows=[dict(id='chart-0', path='/unused.aff')]))
            args = SimpleNamespace(output=folder/'out', contract=contract, model=model, run=folder/'b',
                                   chart_id=['chart-0'], references=None, timeout=1, limit=0, max_alternatives=0)
            result = dict(chartId='chart-0', split='train', status='complete',
                          candidates=[self.candidate('baseline')], selected='baseline',
                          predictionRange=0., selectedPredictionChange=0., attempts=[])
            with patch('arcaea.execution.sensitivity.audit_chart', return_value=result) as audit, patch('builtins.print'):
                self.assertEqual(main(args), 0)
                self.assertEqual(set(audit.call_args.args[0]), {'id', 'split'})
            with patch('arcaea.execution.sensitivity.audit_chart') as audit, patch('builtins.print'):
                self.assertEqual(main(args), 0)
                audit.assert_not_called()
            atomic_json(model, dict(format='fixture', parameter=2.))
            with self.assertRaisesRegex(ValueError, 'protocol differs'):
                main(args)

    def test_search_profiles_cannot_reprice_work_or_change_game_rules(self):
        from arcaea.app.pipeline import rule_definitions
        original = rule_definitions()
        with tempfile.TemporaryDirectory() as tmp:
            profiles = operator_profiles(Path(tmp))
            for path in profiles.values():
                rules = Path(read(path)['rules'])
                self.assertEqual(read(rules/'judgment.json'), original['judgment.json'])
                self.assertEqual(read(rules/'techniques.json'), original['techniques.json'])
                self.assertEqual(read(rules/'execution.json')['cost'], original['execution.json']['cost'])


class SensitivityNativeTests(unittest.TestCase):
    def fixture(self):
        text = chart('(0,1);arc(1000,1001,.5,.5,s,1,1,0,none,designant)[arctap(1000)];')
        source = engine('judgment', text)
        contacts = [contact(i, 'L.index' if i == 0 else 'R.index', o['timeMs'], o['timeMs']+8,
                            o['point'], o['id']) for i, o in enumerate(source['objects'])]
        return text, source, engine('check', text, plan=dict(format='execution-plan/2', contacts=contacts))

    def test_complete_fresh_replay_includes_zero_score_input(self):
        text, source, plan = self.fixture()
        self.assertTrue(replay_metrics(source, plan)['legal'])
        incomplete = bare(plan)
        incomplete['contacts'].pop()
        checked = engine('check', text, plan=incomplete)
        self.assertFalse(replay_metrics(source, checked)['legal'])
        # Even a successful-score claim must not hide a duplicated consumption.
        forged = copy.deepcopy(plan)
        forged['report']['timelineAudit']['physicalInputConsumptions'].append(
            copy.deepcopy(forged['report']['timelineAudit']['physicalInputConsumptions'][0]))
        self.assertFalse(replay_metrics(source, forged)['legal'])

    def test_reference_disagreement_remains_logical_role_evidence(self):
        _, source, plan = self.fixture()
        first = source['objects'][0]
        reference = dict(channelToLogicalHand=dict(mapping=dict(cyan='R')), clips=[dict(
            id='visible', chartId='fixture', split='development', actions=[dict(
                sourceKey=dict(kind=first['kind'], rawTimeMs=first['timeMs']+source['timeOriginMs'], point=first['point']),
                channel='cyan', evidence='frozen-observation')])])
        rows = reference_actions(source, plan, reference, 'fixture')
        self.assertEqual(rows[0]['status'], 'hand-conflict')
        self.assertEqual(rows[0]['expectedLogicalHand'], 'R')
        reference['clips'][0]['split'] = 'heldout'
        self.assertEqual(reference_actions(source, plan, reference, 'fixture'), [])
