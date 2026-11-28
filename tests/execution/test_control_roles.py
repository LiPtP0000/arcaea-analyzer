"""Conventional acquisition roles are Source-derived style, never necessity."""
import copy
import unittest
from tests.execution import test_roles
from tests.execution.test_schedule import contact
from tests.judgment.test_source import engine,chart

class ControlRolesTest(unittest.TestCase):
    settings=test_roles.RoleOptimizationTest.joint_settings

    def test_native_quality_ignores_claims_and_reconciles_source_hit_lateness(self):
        text=chart('hold(0,1000,1);');source=engine('judgment',text)
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',200,1000,[-.25,0])],executionQualityMeasurements=dict(continuousJudgmentLatenessSeconds=-99,colorRoles={'anchors':[{'preferredHand':'R'}]}))
        checked=engine('check',text,plan=seed);quality=checked['executionQualityMeasurements']
        ticks={j['id']:j for j in source['judgments']};objects={o['id']:o for o in source['objects']}
        independently=sum(max(0,h['timeMs']-ticks[h['judgment']]['timeMs'])/1000 for h in checked['report']['judgmentHits'] if objects[h['source']]['kind'] in ('arc','hold'))
        self.assertAlmostEqual(independently,.1);self.assertAlmostEqual(quality['continuousJudgmentLatenessSeconds'],independently)
        self.assertEqual(quality['continuousJudgmentsConsumed'],4)
        self.assertEqual(quality['colorRoles']['anchors'],[])
        self.assertTrue(quality['freshNativeLedgerRequired']);self.assertFalse(quality['wholeBOrNecessityAcceptance'])
        self.assertEqual(quality,engine('check',text,plan=checked)['executionQualityMeasurements'])

    def test_external_role_budget_ignores_forged_historical_work(self):
        text,seed=test_roles.RoleOptimizationTest().joint_fixture()
        with self.settings(role_changes={'freshInputBudget':{'enabled':True}}):
            clean=engine('roles',text,plan=seed)
            for claimed in (0,-1000):
                fake=copy.deepcopy(seed);fake['search']={'objective':{'minimumCandidateBurden':claimed}}
                actual=engine('roles',text,plan=fake)
                self.assertEqual(actual['contacts'],clean['contacts'])
                self.assertEqual(actual['report'],clean['report'])
                self.assertEqual(actual['measurements'],clean['measurements'])
                self.assertEqual(actual['inputBudgetProvenance']['ignoredHistoricalClaim'],claimed)

    def fixture(self,mirror=False,shift=0,reverse=False):
        lo,hi=(.75,0) if mirror else (.25,1)
        notes=[f'arc({shift},{1000+shift},{lo},{hi},s,1,1,0,none,false);']
        notes.extend(f'({10000+shift+i*80},{(1 if i%2 else 4) if mirror else (4 if i%2 else 1)});' for i in range(40))
        text=chart(''.join(reversed(notes) if reverse else notes));source=engine('judgment',text);cs=[]
        for o in source['objects']:
            if o['kind']=='arc':
                cs.append(contact(len(cs),'R.index' if mirror else 'L.index',0,1000,[lo,550/850],path=[dict(timeMs=0,point=[lo,550/850]),dict(timeMs=1000,point=[hi,550/850])]))
            else:cs.append(contact(len(cs),'L.index' if o['point'][0]<.5 else 'R.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        return text,dict(format='execution-plan/2',contacts=cs)

    def test_initial_control_side_survives_a_later_crossing(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,seed=self.fixture(**options)
            with self.settings(role_changes={'globalOrientation':{'enabled':True}}):side=engine('roles',text,plan=seed)
            with self.settings(role_changes={'globalOrientation':{'enabled':True,'colorContinuity':{'enabled':True}}}):chosen=engine('roles',text,plan=seed)
            original=engine('check',text,plan=seed)
            self.assertEqual(chosen['report'],original['report'])
            arc=next(c for c in chosen['contacts'] if c['endMs']-c['startMs']==1000)
            self.assertEqual(arc['finger'],'R.index' if options.get('mirror') else 'L.index')
            wrong=next(c for c in side['contacts'] if c['endMs']-c['startMs']==1000)
            self.assertNotEqual(wrong['finger'],arc['finger'])
            audit=chosen['roleOptimization']['globalOrientation']['colorContinuity'];measure=audit['after']
            self.assertEqual(measure['conventionDisagreements'],0);self.assertEqual(measure['sameColorHandovers'],0)
            self.assertEqual(measure['anchors'][0]['preferredHand'],'R' if options.get('mirror') else 'L')
            self.assertFalse(measure['legalityOrNecessityClaim'])
            self.assertLessEqual(chosen['measurements']['cost']['total'],chosen['roleOptimization']['minimumCandidateBurden']*1.03+1e-8)
            self.assertLessEqual(chosen['measurements']['tail2s'],chosen['roleOptimization']['globalOrientation']['fixedTailLimit']+1e-8)
            values.append((chosen['measurements']['cost']['total'],chosen['measurements']['tail2s']))
        for value in values[1:]:
            for a,b in zip(values[0],value):self.assertAlmostEqual(a,b,places=8)

    def test_same_side_initial_color_heads_do_not_create_a_hand_table(self):
        text=chart('arc(0,1000,0,0,s,1,1,0,none,false);arc(2000,3000,.2,.2,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[0,550/850]),contact(1,'R.index',2000,3000,[.2,550/850])])
        with self.settings(role_changes={'globalOrientation':{'enabled':True,'colorContinuity':{'enabled':True}}}):chosen=engine('roles',text,plan=seed)
        audit=chosen['roleOptimization']['globalOrientation']['colorContinuity']['after']
        self.assertEqual(len(audit['anchors']),2)
        self.assertTrue(all(a['status']=='unknown' and 'preferredHand' not in a for a in audit['anchors']))
        self.assertEqual(audit['conventionDisagreements'],0)
        self.assertFalse(chosen['roleOptimization']['globalOrientation']['colorContinuity']['usedBySearch'])
        with self.settings(role_changes={'globalOrientation':{'enabled':True}}):ordinary=engine('roles',text,plan=seed)
        self.assertEqual(chosen['contacts'],ordinary['contacts'])

    def test_auxiliary_geometry_and_forged_claims_cannot_manufacture_anchors(self):
        text=chart('timinggroup(noinput){arc(0,1000,0,0,s,1,1,0,none,false);};(500,1);')
        source=engine('judgment',text);tap=next(o for o in source['objects'] if o['kind']=='tap')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'R.index',0,1000,[0,550/850]),contact(1,'L.index',500,508,tap['point'],tap['id'])])
        forged=copy.deepcopy(seed);forged['contacts'][0]['sources']=['fake-arc'];forged['roleOptimization']={'globalOrientation':{'colorContinuity':{'preferred':{'0':'R'}}}}
        with self.settings(role_changes={'globalOrientation':{'enabled':True,'colorContinuity':{'enabled':True}}}):
            a=engine('roles',text,plan=seed);b=engine('roles',text,plan=forged)
        for chosen in (a,b):
            audit=chosen['roleOptimization']['globalOrientation']['colorContinuity']['after']
            self.assertTrue(all(e['status']=='unknown' for e in audit['anchors']))
            self.assertEqual(audit['conventionDisagreements'],0)
            self.assertFalse(audit['declaredRolesUsed'])
        self.assertEqual(a['report'],b['report'])

    def test_frozen_necessary_extras_remain_pinned(self):
        text,seed=test_roles.RoleOptimizationTest().frozen_fixture(zero_score=True)
        before=engine('check',text,plan=seed)
        with self.settings(role_changes={'frozenCertifiedExtras':{'enabled':True},'globalOrientation':{'enabled':True,'colorContinuity':{'enabled':True},'sustainedPosture':{'enabled':True}}}):after=engine('roles',text,plan=seed)
        self.assertEqual(after['report'],before['report'])
        self.assertEqual(after['fingerPolicy'],before['fingerPolicy'])
        self.assertEqual([c for c in after['contacts'] if c['finger'].endswith('middle')],[c for c in before['contacts'] if c['finger'].endswith('middle')])

    def test_style_disagreement_remains_legal_when_its_repair_exceeds_work_budget(self):
        text=chart('arc(0,1000,0,0,s,1,1,0,none,false);arc(2000,3000,1,1,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[0,550/850]),contact(1,'R.index',2000,3000,[1,550/850])])
        with self.settings(role_changes={'globalOrientation':{'enabled':True,'colorContinuity':{'enabled':True}}}):chosen=engine('roles',text,plan=seed)
        audit=chosen['roleOptimization']['globalOrientation']['colorContinuity']['after']
        self.assertEqual(chosen['report']['status'],'valid')
        self.assertEqual(chosen['fingerPolicy']['status'],'two-index-witness')
        self.assertEqual(audit['conventionDisagreements'],1)
        self.assertEqual(audit['sameColorHandovers'],1)
        self.assertFalse(audit['legalityOrNecessityClaim'])
