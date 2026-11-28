"""Actual shared-state admission permits base dye timing, preserves requirements."""
import copy
import unittest
from tests.execution import test_retime as retime_fixtures
from tests.execution.test_schedule import contact
from tests.judgment.test_source import chart,engine


class RetimeActualAdmissionTest(unittest.TestCase):
    settings=retime_fixtures.RetimeTest.settings

    def fixture(self,mirror=False,shift=0,reverse=False,unknown=False):
        x=.5 if unknown else .25
        flip=lambda v:1-v if mirror else v
        notes=[f'arc({900+shift},{2000+shift},{flip(x)},{flip(x)},s,1,1,0,none,false);',
            f'timinggroup(noinput){{arc({200+shift},{600+shift},100,100,s,1,1,1,none,false);}};']
        text=chart(''.join(reversed(notes) if reverse else notes));source=engine('judgment',text)
        origin=source['timeOriginMs'];target=next(o['point'] for o in source['objects'] if not o['auxiliary'])
        a=[flip(x-.5),target[1]];b=list(target)
        path=[dict(timeMs=t+shift-origin,point=a if t<=900 else b) for t in (0,100,900,1000,2200)]
        return text,dict(format='execution-plan/2',contacts=[contact(0,'R.index' if mirror else 'L.index',shift-origin,2200+shift-origin,a,path=path)])

    def test_base_dye_time_can_change_only_after_complete_actual_checks(self):
        text,seed=self.fixture();before=engine('check',text,plan=seed)
        self.assertEqual(before['report']['status'],'valid',before['report']['issues'])
        with self.settings():strict=engine('retime',text,plan=seed)
        self.assertEqual(strict['contacts'],seed['contacts'])
        self.assertTrue(any(a.get('reason')=='actual-full-report-changed' for a in strict['motionRetiming']['audit']))
        with self.settings(actualGameAdmission=dict(enabled=True),maximumReplayChecks=266):actual=engine('retime',text,plan=seed)
        self.assertEqual(actual['motionRetiming']['status'],'retimed',actual['motionRetiming'])
        self.assertNotEqual(before['report']['timelineAudit']['dye'],actual['report']['timelineAudit']['dye'])
        self.assertEqual(actual['report']['status'],'valid')
        self.assertEqual(actual['report']['timelineAudit']['physicalInputConsumptions'],before['report']['timelineAudit']['physicalInputConsumptions'])
        self.assertEqual({h['judgment'] for h in actual['report']['judgmentHits']},{h['judgment'] for h in before['report']['judgmentHits']})
        self.assertLess(actual['measurements']['ergonomics']['contactMotion']['allContacts']['energyCoordinateSquaredPerSecond'],before['measurements']['ergonomics']['contactMotion']['allContacts']['energyCoordinateSquaredPerSecond'])
        for alt in actual['motionRetiming']['admittedAlternatives']:
            p=copy.deepcopy(seed);p['contacts'][alt['contactIndex']]['path'][alt['knotIndex']]['timeMs']=alt['newDepartureMs']
            checked=engine('check',text,plan=p)
            self.assertEqual(checked['report']['status'],'valid')
            self.assertEqual(len(alt['finalHandProbes']),6)
            self.assertTrue(all(v['admissionPassed'] and v['actualAdmission']['valid'] for v in alt['finalHandProbes']))
            self.assertTrue(alt['actualAdmission']['actualFrozenExtrasPreserved'])
        independently=engine('check',text,plan=actual)
        for key in ('report','measurements','fingerPolicy','executionQualityMeasurements'):self.assertEqual(independently[key],actual[key])

    def test_fixed_anchors_mirror_translation_order_and_unknowns(self):
        energies=[]
        for mirror,shift,reverse in [(False,0,False),(True,2000,True),(False,4000,True)]:
            text,seed=self.fixture(mirror,shift,reverse)
            with self.settings(actualGameAdmission=dict(enabled=True),maximumReplayChecks=266):p=engine('retime',text,plan=seed)
            self.assertEqual(p['motionRetiming']['status'],'retimed')
            anchors=p['motionRetiming']['fixedInitialKnownColorHands']
            self.assertEqual([a['hand'] for a in anchors],['R' if mirror else 'L'])
            energies.append(p['measurements']['ergonomics']['contactMotion']['allContacts']['energyCoordinateSquaredPerSecond'])
        for e in energies[1:]:self.assertAlmostEqual(e,energies[0],places=9)
        text,seed=self.fixture(unknown=True)
        with self.settings(actualGameAdmission=dict(enabled=True),maximumReplayChecks=266):p=engine('retime',text,plan=seed)
        self.assertEqual(p['motionRetiming']['fixedInitialKnownColorHands'],[])

    def test_identical_old_margin_issue_does_not_prove_identical_full_window(self):
        text=chart('arc(0,100,.4,.6,s,1,1,0,none,false);arc(0,100,.5,.5,s,1,1,0,none,false);')
        path=[dict(timeMs=t,point=[x,550/850]) for t,x in [(0,.5),(1,.5),(5,.5),(10,.7)]]
        seed=dict(format='execution-plan/2',contacts=[contact(0,'R.index',0,10,[.5,550/850],path=path)])
        before=engine('check',text,plan=seed)
        self.assertTrue(any(i['rule']=='T003' for i in before['report']['issues']))
        with self.settings():strict=engine('retime',text,plan=seed)
        self.assertEqual(strict['report'],before['report'])
        self.assertNotEqual(strict['contacts'],before['contacts'])
        with self.settings(actualGameAdmission=dict(enabled=True),maximumReplayChecks=266):actual=engine('retime',text,plan=seed)
        self.assertEqual(actual['contacts'],before['contacts'])
        self.assertTrue(any(not a.get('actualAdmission',{}).get('noNewIssueOrCompleteMarginWitness',True) for a in actual['motionRetiming']['audit']))

    def test_frozen_extra_zero_score_unproved_policy_occupied_plateau_and_caps(self):
        for extra in ('necessary-zero','optional','six'):
            text,seed=retime_fixtures.RetimeTest().fixture(extra=extra);before=engine('check',text,plan=seed)
            with self.settings(actualGameAdmission=dict(enabled=True),maximumReplayChecks=266,allowUnresolvedExtraDiagnostic=True):p=engine('retime',text,plan=seed)
            self.assertEqual(p['report'],before['report'])
            self.assertEqual(p['fingerPolicy'],before['fingerPolicy'])
            self.assertEqual(p['contacts'][1:],before['contacts'][1:])
            self.assertLessEqual(p['motionRetiming']['replayChecks'],266)
            self.assertEqual(p['report']['timelineAudit']['physicalInputConsumptions'],before['report']['timelineAudit']['physicalInputConsumptions'])
        text,seed=retime_fixtures.RetimeTest().fixture(held=True)
        with self.settings(actualGameAdmission=dict(enabled=True),maximumReplayChecks=266):p=engine('retime',text,plan=seed)
        self.assertEqual(p['contacts'],seed['contacts'])
        text,seed=self.fixture()
        for nominal in (0,1):
            with self.settings(actualGameAdmission=dict(enabled=True),maximumReplayChecks=266,maximumNominalProposals=nominal):p=engine('retime',text,plan=seed)
            self.assertLessEqual(p['motionRetiming']['nominalProposals'],nominal)
            self.assertLessEqual(p['motionRetiming']['replayChecks'],266)
        with self.settings(actualGameAdmission=dict(enabled=True),maximumReplayChecks=1):p=engine('retime',text,plan=seed)
        self.assertEqual(p['contacts'],seed['contacts']);self.assertLessEqual(p['motionRetiming']['replayChecks'],1)
