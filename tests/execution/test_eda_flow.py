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
        plan=engine('solve',text,settings=dict(beamWidth=12,workScale=1,deferTrajectoryRefinement=True),timeout=180)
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
        self.assertEqual(quality['touchAreaStability']['belowThresholdCount'],0)
        self.assertEqual(plan['softwareAccepted'],native_signoff_complete(plan['signoff']))

    def test_absolute_protocol_and_missing_corner_rejected(self):
        text=chart('(1000,1);')
        source=engine('judgment',text)
        p=dict(format='execution-plan/2',contacts=[contact('actual','L.index',0,10,[-.25,0])])
        signed=engine('signoff',text,plan=p)['signoff']
        self.assertTrue(native_signoff_complete(signed))
        self.assertEqual(signed['actualScenarios'],14)
        del signed['scenarios'][-1]
        self.assertFalse(native_signoff_complete(signed))
        forged=copy.deepcopy(p)
        forged['report']=dict(status='valid',coverage=1,issues=[])
        forged['signoff']=dict(passed=True,complete=True)
        for knot in forged['contacts'][0]['path']:knot['point']=[10,10]
        self.assertFalse(engine('signoff',text,plan=forged)['signoff']['passed'])

    def test_two_independent_domains_and_fixed_support(self):
        text=chart('(1000,1);(2000,4);')
        p=dict(format='execution-plan/2',contacts=[contact('left','L.index',0,10,[-.25,0]),contact('right','R.index',1000,1010,[1.25,0])])
        signed=engine('signoff',text,plan=p)['signoff']
        self.assertTrue(native_signoff_complete(signed))
        self.assertEqual(signed['domainCount'],2)
        self.assertEqual(signed['actualScenarios'],26)
        self.assertTrue(all(s['touchArea']['fixedResponsibility'] for s in signed['scenarios']))

    def test_malformed_claims_cannot_crash_or_certify_the_runner(self):
        from tests.common.signoff_support import protocol_report
        for mutation in ('domain','permission','threshold'):
            report=protocol_report()
            if mutation=='domain':report['scenarios'][0]['domain']={}
            elif mutation=='permission':report['scenarios'][0].pop('scope')
            else:report['scenarios'][0]['touchArea']['threshold']=0
            self.assertFalse(native_signoff_complete(report))
