"""Thumb-first generation is separate from physical identity and necessity proof."""
import copy
import os
from contextlib import contextmanager
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from arcaea.app.pipeline import configuration,rule_definitions
from arcaea.common import json_codec as json
from tests.judgment.test_source import chart,engine
from tests.execution.test_schedule import contact


class ThumbProfileTest(unittest.TestCase):
    @contextmanager
    def settings(self,extras=None,frozen=False):
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);rules=rule_definitions()
            if extras is not None:
                rules['execution.json']['profile']['extraFingers']=extras
                rules['execution.json']['profile']['defaultAuxiliaryFinger']=extras[0].split('.')[1]
                rules['execution.json']['profile']['preferenceSemantics']='tablet-two-index-custom-extra-order/1'
            if frozen:rules['execution.json']['search']['roleOptimization']['frozenCertifiedExtras'].update(enabled=True,diagnosticOnly={'enabled':True})
            for name,value in rules.items():(folder/name).write_text(json.dumps(value))
            config=configuration();config['rules']=str(folder);path=folder/'profile.json';path.write_text(json.dumps(config))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(path)):yield

    def test_fresh_three_four_and_five_inputs_use_default_thumbs(self):
        cases=[('(1000,1);(1000,2);(1000,4);',3),
               ('(1000,1);(1000,2);(1000,3);(1000,4);',4),
               ('(1000,1);(1000,2);(1000,3);(1000,4);arc(1000,1001,.5,.5,s,1,1,0,none,true)[arctap(1000)];',5)]
        for notes,total in cases:
            plan=engine('solve',chart(notes));helpers={c['finger'] for c in plan['contacts'] if 'index' not in c['finger']}
            self.assertEqual(plan['report']['status'],'valid',plan['report']['issues'])
            self.assertEqual(plan['report']['physicalContactPeak'],total)
            self.assertEqual(plan['fingerPolicy']['status'],'necessary-chord-certified')
            self.assertEqual(plan['inputProfile']['defaultAuxiliaryFinger'],'thumb')
            self.assertEqual(plan['inputProfile']['maximumSimultaneousContacts'],5)
            self.assertEqual(len(helpers),total-2)
            self.assertEqual(len(helpers&{'L.thumb','R.thumb'}),min(total-2,2))
            if total==5:self.assertEqual(len(helpers&{'L.middle','R.middle'}),1)
            self.assertFalse(any('ring' in f for f in helpers))
        six=engine('solve',chart(cases[-1][0]+'arc(1000,1001,0,0,s,1,1,0,none,true)[arctap(1000)];'))
        self.assertEqual(six['measurements']['sourceJudgments'],6)
        self.assertFalse(six['fingerPolicy']['accepted'])
        self.assertEqual(len(six['report']['timelineAudit']['physicalInputConsumptions']),6)
        self.assertFalse(six['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(any(i['rule']=='E004' for i in six['report']['issues']))

    def test_profile_changes_real_generation_and_keeps_explicit_legacy_work(self):
        values=[]
        for shift,lanes in [(0,[1,2,4]),(2000,[4,3,1]),(0,[4,1,2])]:
            text=chart(''.join(f'({shift},{lane});' for lane in lanes))
            thumb=engine('solve',text)
            with self.settings(['L.middle','R.middle','L.ring','R.ring']):middle=engine('solve',text)
            self.assertTrue(any('thumb' in c['finger'] for c in thumb['contacts']))
            self.assertTrue(any('middle' in c['finger'] for c in middle['contacts']))
            self.assertFalse(any('thumb' in c['finger'] for c in middle['contacts']))
            actual=engine('check',text,plan=middle)
            self.assertEqual(actual['contacts'],middle['contacts'])
            self.assertEqual(actual['report'],middle['report'])
            self.assertAlmostEqual(actual['measurements']['cost']['total'],middle['measurements']['cost']['total'],places=9)
            self.assertAlmostEqual(thumb['measurements']['cost']['total'],middle['measurements']['cost']['total'],places=9)
            # Compare the completion operator on genuinely mirrored input
            # calendars. The automatic partial seed itself has a recorded
            # pre-existing asymmetry (b121-behavior-diagnosis/result.json).
            source=engine('judgment',text);objects=sorted(source['objects'],key=lambda o:o['point'][0])
            cs=[contact(i,('L.index','R.index')[i],o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate((objects[0],objects[-1]))]
            completed=engine('complete',text,plan=dict(format='execution-plan/2',contacts=cs))
            self.assertEqual(completed['report']['status'],'valid')
            self.assertTrue(any('thumb' in c['finger'] for c in completed['contacts']))
            values.append(completed['measurements']['cost']['total'])
        for v in values[1:]:self.assertAlmostEqual(v,values[0],places=9)
        # This case has no three-down packet: certified general search, not
        # packet output renaming, must honor the same generation preference.
        text=chart('arc(0,2000,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);(1000,2);')
        plan=engine('solve',text)
        self.assertEqual(plan['fingerPolicy']['status'],'necessary-chord-certified')
        self.assertTrue(any('thumb' in c['finger'] for c in plan['contacts']))
        self.assertFalse(any('middle' in c['finger'] or 'ring' in c['finger'] for c in plan['contacts']))

    def test_distinct_thumb_calendar_does_not_authorize_optional_helpers(self):
        text=chart('(0,1);(0,4);')
        cs=[contact(0,'L.index',0,8,[-.25,0],'object-0'),contact(1,'L.thumb',0,8,[1.25,0],'object-1')]
        plan=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(plan['report']['status'],'valid')
        self.assertFalse(plan['fingerPolicy']['accepted']);self.assertEqual(plan['fingerPolicy']['certificates'],[])
        self.assertFalse(any(i['rule'] in ('E002','E005') for i in plan['report']['issues']))
        cs[0]['finger']='L.thumb'
        duplicate=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertTrue(any(i['rule']=='E005' for i in duplicate['report']['issues']))

    def test_zero_score_thumb_is_frozen_and_unknown_thumb_stays_unknown(self):
        from tests.execution.test_roles import RoleOptimizationTest
        for unknown in (False,True):
            text,template=RoleOptimizationTest().frozen_fixture(zero_score=True)
            seed=copy.deepcopy(template)
            for c in seed['contacts']:
                if c['finger']=='L.middle':c['finger']='L.thumb'
            if unknown:seed['contacts'][0]['finger']='L.thumb'
            original=engine('check',text,plan=seed)
            with self.settings(frozen=True):after=engine('roles',text,plan=seed)
            self.assertEqual(original['report'],after['report'])
            self.assertEqual(original['fingerPolicy'],after['fingerPolicy'])
            self.assertEqual([c for c in original['contacts'] if 'index' not in c['finger']],
                             [c for c in after['contacts'] if 'index' not in c['finger']])
            zero=[p for p in after['report']['timelineAudit']['physicalInputConsumptions'] if p['zeroScoreInput']]
            self.assertEqual(len(zero),1)
            if unknown:self.assertFalse(after['fingerPolicy']['accepted'])
            else:self.assertTrue(after['fingerPolicy']['accepted'])
