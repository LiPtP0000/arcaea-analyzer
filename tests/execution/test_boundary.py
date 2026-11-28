"""Observe actual full-clock state without authorizing independent segment joins."""
import os
from contextlib import contextmanager
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from arcaea.app.pipeline import configuration, rule_definitions
from arcaea.common import json_codec as json
from tests.judgment.test_source import chart, engine
from tests.execution.test_schedule import contact


class BoundaryStateTest(unittest.TestCase):
    @contextmanager
    def settings(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);rules=rule_definitions()
            rules['execution.json']['search']['boundaryObservation']['enabled']=True
            for name,value in rules.items():(folder/name).write_text(json.dumps(value))
            config=configuration();config['rules']=str(folder)
            profile=folder/'profile.json';profile.write_text(json.dumps(config))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(profile)):yield

    def observe(self,text,contacts,time):
        return engine('boundary-state',text,plan=dict(format='execution-plan/2',contacts=contacts,boundaryTimeMs=time))

    def assertPrefix(self,plan):
        observed=plan['boundaryObservation'];self.assertEqual(observed['status'],'observed-canonical-event')
        time=observed['timeMs'];report=plan['report'];history=observed['history']
        for key,expected in [('judgmentHits',report['judgmentHits']),
                             ('physicalInputConsumptions',report['timelineAudit']['physicalInputConsumptions']),
                             ('dye',report['timelineAudit']['dye']),('ambiguities',report['timelineAudit']['ambiguities'])]:
            self.assertEqual(history[key],[e for e in expected if e['timeMs']<=time+1e-7],key)
        self.assertFalse(observed['planningBoundaryComplete'])
        self.assertFalse(observed['costHistoryIncluded']);self.assertFalse(observed['compositionCertified'])
        return observed['state']

    def test_observation_is_disabled_by_default(self):
        text=chart('(0,1);');cs=[contact(0,'L.index',0,8,[-.25,0],'object-0')]
        plan=self.observe(text,cs,0)
        self.assertEqual(plan['boundaryObservation']['status'],'disabled-by-rule')
        self.assertEqual(plan['contacts'],cs)

    def test_fractional_existing_event_keeps_full_ledger_and_future_obligations(self):
        text=chart('(0,1);(1000,4);');cs=[contact(0,'L.index',-.25,7.75,[-.25,0],'object-0'),
            contact(1,'R.index',1000,1008,[1.25,0],'object-1')]
        before=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        with self.settings():
            plan=self.observe(text,cs,7.75)
            rejected=self.observe(text,cs,7.5)
        state=self.assertPrefix(plan)
        self.assertEqual(plan['report'],before['report']);self.assertEqual(plan['contacts'],cs)
        self.assertEqual(state['activeContacts'],[])
        self.assertEqual(state['futureContacts'],[cs[1]])
        self.assertEqual(state['consumedDiscreteSources'],['object-0'])
        self.assertEqual(state['unfinishedJudgments'][0]['source'],'object-1')
        self.assertFalse(state['unfinishedJudgments'][0]['expired'])
        self.assertEqual(state['fingerCarry'][0]['lastReleaseMs'],7.75)
        self.assertEqual(rejected['boundaryObservation']['status'],'not-a-canonical-full-clock-event')
        self.assertEqual(rejected['report'],before['report'])

    def test_cooldown_and_fractional_phase_match_the_original_replay(self):
        text=chart('arc(0,2000,0,0,s,1,1,0,none,false);')
        cs=[contact(0,'L.index',0,400.3,[0,550/850]),contact(1,'R.index',620.4,2000,[0,550/850])]
        with self.settings():
            early=self.observe(text,cs,620.4);late=self.observe(text,cs,1500)
        state=self.assertPrefix(early);later=self.assertPrefix(late)
        self.assertEqual(state['cooldowns'],[dict(color=0,expiresAtMs=1400.3)])
        self.assertEqual(state['colorHolders'],[])
        self.assertIsNone(state['activeContacts'][0]['actualColor'])
        self.assertEqual(later['cooldowns'],[])
        self.assertEqual(later['colorHolders'],[dict(color=0,contact='c1',finger='R.index')])
        self.assertEqual([e['timeMs'] for e in late['boundaryObservation']['history']['dye'] if e['kind']=='acquire' and e.get('contact')=='c1'],[1401])

    def test_group_protection_is_carried_until_the_actual_protected_up(self):
        text=chart('arc(0,400,0,0,s,1,1,0,none,false);arc(600,1000,1,1,s,1,1,0,none,false);')
        cs=[contact(0,'L.index',0,401,[0,550/850]),contact(1,'R.index',600,1000,[1,550/850])]
        with self.settings():plans=[self.observe(text,cs,t) for t in (400,401,600)]
        at_end,after_up,next_down=[self.assertPrefix(p) for p in plans]
        self.assertEqual(at_end['protectionTokens'],[dict(color=0,nextUpProtected=True,originSource='object-0')])
        self.assertEqual(after_up['protectionTokens'],[]);self.assertEqual(after_up['cooldowns'],[])
        self.assertEqual(next_down['colorHolders'],[dict(color=0,contact='c1',finger='R.index')])

    def test_matching_active_paths_do_not_erase_distinct_consumption_and_finger_history(self):
        text=chart('(0,1);(1000,4);(1500,1);')
        cs=[contact(0,'L.index',0,8,[-.25,0],'object-0'),contact(1,'R.index',1000,1008,[1.25,0],'object-1')]
        with self.settings():
            completed=self.observe(text,cs,1000);missing=self.observe(text,cs[1:],1000)
        done=self.assertPrefix(completed);unresolved=self.assertPrefix(missing)
        self.assertEqual(done['activeContacts'],unresolved['activeContacts'])
        self.assertNotEqual(done['consumedDiscreteSources'],unresolved['consumedDiscreteSources'])
        self.assertNotEqual(done['unfinishedJudgments'],unresolved['unfinishedJudgments'])
        self.assertNotEqual(done['fingerCarry'],unresolved['fingerCarry'])

    def test_noinput_geometry_stays_in_both_mirrored_boundary_states(self):
        for x in (0,1):
            text=chart(f'arc(0,1000,{x},{x},s,1,1,0,none,false);timinggroup(noinput){{arc(0,1000,{x},{x},s,1,1,1,none,false);}};')
            source=engine('judgment',text);cs=[contact(0,'L.index' if x==0 else 'R.index',0,1000,[x,550/850])]
            with self.settings():plan=self.observe(text,cs,700)
            state=self.assertPrefix(plan)
            auxiliary={o['id'] for o in source['objects'] if o['auxiliary']}
            self.assertTrue(auxiliary<=set(state['activeGeometrySources']))
            self.assertEqual(state['colorHolders'],[])
            self.assertEqual(state['consumedDiscreteSources'],[])
            self.assertFalse(auxiliary&{h['source'] for h in plan['report']['judgmentHits']})
