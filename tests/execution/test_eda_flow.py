"""Independent physical signoff, with producer evidence treated as untrusted."""
import copy
from pathlib import Path
import unittest
from tests.judgment.test_source import chart, engine
from tests.execution.test_schedule import contact
from arcaea.execution.signoff_audit import native_signoff_complete


class EdaFlowTest(unittest.TestCase):
    def test_aff_end_to_end_preserves_real_chart_baseline(self):
        # This real AFF was already nominally executable before the refactor.
        # No historical contacts, supplied replay report or candidate labels
        # enter generation; verify the actual output on a fresh native replay.
        text=(Path(__file__).parents[1]/'fixtures/eda_baseline_sayonara.aff').read_text()
        source=engine('judgment',text)
        plan=engine('solve',text,settings=dict(beamWidth=12,workScale=1),timeout=180)
        payload={k:plan[k] for k in ('format','contacts','supplement','techniqueInvocations') if k in plan}
        checked=engine('check',text,plan=payload,timeout=180)
        report=checked['report'];quality=checked['executionQualityMeasurements']
        self.assertEqual(report['coverage'],1)
        self.assertEqual(report['issues'],[])
        self.assertEqual({h['judgment'] for h in report['judgmentHits']},{j['id'] for j in source['judgments']})
        self.assertEqual(report['timelineAudit']['ambiguities'],[])
        self.assertTrue(checked['fingerPolicy']['accepted'])
        self.assertTrue(checked['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(quality['motionReview']['yellowLineClear'])
        self.assertFalse(quality['touchAreaStability']['requiredForAcceptance'])
        self.assertEqual(plan['softwareAccepted'],native_signoff_complete(plan['signoff']))

    def test_congestion_override_keeps_native_hold_and_down_ledgers(self):
        text=chart('(1000,1);hold(1500,2300,2);(2700,4);(3200,3);')
        outcomes=[]
        for congestion in (False,True):
            plan=engine('solve',text,settings=dict(congestion=congestion))
            self.assertTrue(plan['search']['generationCompleted'])
            self.assertTrue(native_signoff_complete(plan['signoff']))
            stage=plan['flowStages']['draft']
            self.assertEqual(stage['realDiscreteInputs'],3)
            self.assertEqual(stage['activatedHolds'],1)
            self.assertEqual(stage['coverage'],1.)
            outcomes.append(stage)
        self.assertEqual(outcomes[0],outcomes[1])

    def test_initial_draft_routes_one_down_and_both_arc_heads_in_one_packet(self):
        text = chart('arc(1000,1001,0,0,s,1,1,0,none,true)[arctap(1000)];'
                     'arc(1000,1600,.18,.25,s,1,1,0,none,false);'
                     'arc(1000,1600,.85,.90,s,0,0,1,none,false);')
        draft = engine('solve', text, settings=dict(nativeDraftOnly=True, congestion=True))
        stages = draft['nativeInitialDraft']['search']['phraseStages']
        self.assertGreater(sum(s.get('pointLockPackets', 0) for s in stages), 0)
        report = engine('check', text, plan={k: draft[k] for k in ('format', 'contacts')})['report']
        self.assertEqual(report['coverage'], 1)
        self.assertEqual(report['issues'], [])
        self.assertEqual(len(report['timelineAudit']['physicalInputConsumptions']), 1)

    def test_initial_draft_keeps_an_uncontested_hold_intact(self):
        text = chart('hold(0,1000,2);arc(200,700,.1,.9,s,.385,.385,1,none,false);', bpm=240)
        draft = engine('solve', text, settings=dict(nativeDraftOnly=True, congestion=True))
        stages = draft['nativeInitialDraft']['search']['phraseStages']
        self.assertEqual(sum(s.get('holdHandoffsAdmitted', 0) for s in stages), 0)
        self.assertEqual(draft['flowStages']['draft']['activatedHolds'], 1)
        self.assertEqual(draft['flowStages']['draft']['coverage'], 1)

    def test_initial_draft_activates_two_holds_under_simultaneous_arcs(self):
        text = chart('hold(200,1800,2);hold(200,1800,3);'
                     'arc(200,1800,.25,.25,s,0,0,0,none,false);'
                     'arc(200,1800,.75,.75,s,0,0,1,none,false);')
        draft = engine('solve', text, settings=dict(nativeDraftOnly=True, congestion=True))
        self.assertEqual(draft['flowStages']['draft']['activatedHolds'], 2)
        self.assertEqual(draft['flowStages']['draft']['coverage'], 1)
        self.assertEqual({c['finger'] for c in draft['contacts']}, {'L.index', 'R.index'})

    def test_dual_nominal_protocol_and_missing_mirror_rejected(self):
        text=chart('(1000,1);')
        p=dict(format='execution-plan/2',contacts=[contact('actual','L.index',0,10,[-.25,0])])
        signed=engine('signoff',text,plan=p)['signoff']
        self.assertTrue(native_signoff_complete(signed))
        self.assertEqual(signed['actualScenarios'],2)
        del signed['scenarios'][-1]
        self.assertFalse(native_signoff_complete(signed))
        forged=copy.deepcopy(p)
        forged['report']=dict(status='valid',coverage=1,issues=[])
        forged['signoff']=dict(passed=True,complete=True)
        forged['softwareAccepted']=True
        for knot in forged['contacts'][0]['path']:knot['point']=[10,10]
        self.assertFalse(engine('signoff',text,plan=forged)['signoff']['passed'])
        independently_checked=engine('check',text,plan=forged)
        self.assertNotIn('signoff',independently_checked)
        self.assertNotIn('softwareAccepted',independently_checked)
        self.assertLess(independently_checked['report']['coverage'],1)

    def test_two_independent_domains_and_fixed_support(self):
        text=chart('(1000,1);(2000,4);')
        p=dict(format='execution-plan/2',contacts=[contact('left','L.index',0,10,[-.25,0]),contact('right','R.index',1000,1010,[1.25,0])])
        signed=engine('signoff',text,plan=dict(p,includeRobustnessDiagnostics=True))['signoff']
        self.assertTrue(native_signoff_complete(signed))
        self.assertEqual(signed['actualScenarios'],2)
        diagnostics=signed['robustnessDiagnostics']
        self.assertEqual(diagnostics['domainCount'],2)
        self.assertEqual(diagnostics['actualScenarios'],26)
        self.assertFalse(diagnostics['requiredForAcceptance'])
        self.assertTrue(all(s['touchArea']['fixedResponsibility'] for s in diagnostics['scenarios']))

    def test_malformed_claims_cannot_crash_or_certify_the_runner(self):
        from tests.common.signoff_support import protocol_report
        corruptions = {
            'domain': lambda report: report['scenarios'][0].update(domain={}),
            'permission': lambda report: report['scenarios'][0].pop('scope'),
            'physical_input': lambda report: report['scenarios'][0]['physicalInputs'].update(missingHoldActivations=['hold']),
            'view_index': lambda report: report['views']['mirror'].update(scenario=0),
            'joint_decision': lambda report: report.update(softwareAccepted=False),
        }
        for name, corrupt in corruptions.items():
            with self.subTest(name=name):
                report = protocol_report()
                corrupt(report)
                self.assertFalse(native_signoff_complete(report))

    def test_robustness_diagnostics_never_veto_valid_dual_nominal(self):
        from tests.common.signoff_support import protocol_report
        report=protocol_report()
        report['robustnessDiagnostics']=dict(requested=True,complete=False,passed=False,reason='diagnostic-timeout')
        for row in report['scenarios']:
            row['touchArea']=dict(minimumStability=0,failed=[{}],threshold=.995)
        self.assertTrue(native_signoff_complete(report))
