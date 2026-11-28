"""Recover Source judgments only inside actual idle-index windows."""
import unittest
from tests.judgment.test_source import engine,chart
from tests.execution.test_schedule import contact


class IdleWindowRecoveryTest(unittest.TestCase):
    def fixture(self,busy=False,thin=False,mirror=False,shift=0,reverse=False,long=False):
        lane=lambda x:5-x if mirror else x
        finish=3000 if long else 1500
        downs=[(0,1),(1,4),(finish,1),(finish+1,4)]
        notes=[f'({shift+t},{lane(x)});' for t,x in downs]
        notes.append(f'hold({shift+400},{shift+(401 if thin else 1800 if long else 1000)},{lane(2)});')
        text=chart(''.join(reversed(notes) if reverse else notes));source=engine('judgment',text);origin=source['timeOriginMs'];cs=[]
        for i,(t,x) in enumerate(downs):
            o=next(o for o in source['objects'] if o['kind']=='tap' and o['timeMs']==shift+t-origin)
            finger=('L.index' if x==1 else 'R.index') if not mirror else ('R.index' if x==1 else 'L.index')
            c=contact(i,finger,o['timeMs'],shift+finish-origin if busy and i<2 else o['timeMs']+8,o['point'],o['id']);c['sources']=[o['id']];cs.append(c)
        return text,source,dict(format='execution-plan/2',contacts=cs)

    def test_idle_index_recovers_full_source_windows_without_losing_downs(self):
        text,source,seed=self.fixture();before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='E001' for e in before['report']['issues']))
        self.assertLess(after['report']['counts']['error'],before['report']['counts']['error'])
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']}<={h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report']['counts']['risk'],0)
        self.assertEqual(after['report']['physicalContactPeak'],2)
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual(after['measurements']['sourceJudgments'],len(source['judgments']))
        self.assertEqual(after['measurements']['scoreCount'],source['scoreCount'])
        step=next(r for r in after['replayRepairs'] if r['method']=='idle-window-recovery')
        self.assertEqual(step['timingVariantsChecked'],9)
        witness=next(w for w in after['idleWindowRecoveryAudit'] if w['status']=='replay-admissible')
        self.assertEqual(len(witness['phaseVariants']),9)
        self.assertTrue(all(v['preservesLedgerAndMargins'] for v in witness['phaseVariants']))
        j=next(j for j in source['judgments'] if j['id']==witness['judgment'])
        self.assertEqual(witness['sourceWindows'],j['contactWindows'])
        for old in seed['contacts']:
            c=next(c for c in after['contacts'] if c['id']==old['id'])
            for key in ('finger','startMs','endMs','path','pressSource'):self.assertEqual(c[key],old[key])
        self.assertEqual(engine('check',text,plan=after)['report'],after['report'])

    def test_occupied_indices_do_not_become_free_from_declared_score_gaps(self):
        text,_,seed=self.fixture(busy=True);before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertFalse(after['idleWindowRecoveryAudit'])
        self.assertEqual(after['report']['status'],'valid')
        self.assertTrue(any(r['method'] in ('occupied-index-continuous-detour','UnifiedWindowPeriodicVisitsAndPolylineReturn','ShortArcCalendarObligationBatch') for r in after['replayRepairs']))
        self.assertFalse(any(r['method']=='idle-window-recovery' for r in after['replayRepairs']))

    def test_thin_window_uses_padded_replan_instead_of_edge_touch_recovery(self):
        text,source,seed=self.fixture(thin=True);after=engine('repair',text,plan=seed)
        self.assertEqual(after['report']['status'],'valid')
        self.assertTrue(any(r['method']=='local-window-replan' for r in after['replayRepairs']))
        self.assertFalse(after['report']['warnings'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        self.assertEqual(after['measurements']['sourceJudgments'],len(source['judgments']))
        self.assertFalse(any(r['method']=='idle-window-recovery' for r in after['replayRepairs']))

    def test_mirror_time_shift_and_statement_order_preserve_recovery(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,_,seed=self.fixture(**options);after=engine('repair',text,plan=seed)
            self.assertTrue(any(r['method']=='idle-window-recovery' for r in after['replayRepairs']))
            values.append((after['report']['coverage'],after['measurements']['cost']['total'],after['measurements']['tail2s']))
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)


class IdleGapFollowingTest(unittest.TestCase):
    def fixture(self,**kwargs):return IdleWindowRecoveryTest.fixture(self,long=True,**kwargs)

    def settings(self,enabled):
        from contextlib import contextmanager
        @contextmanager
        def configured():
            import os,tempfile
            from pathlib import Path
            from unittest.mock import patch
            from arcaea.app.pipeline import configuration,rule_definitions
            from arcaea.common import json_codec as json
            with tempfile.TemporaryDirectory() as temporary:
                folder=Path(temporary);decks=rule_definitions()
                decks['execution.json']['search']['replayRepair']['idleGapFollowing']['enabled']=enabled
                decks['execution.json']['search']['replayRepair']['idleWindowRecovery']['enabled']=False
                for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
                profile=configuration();profile['rules']=str(folder);path=folder/'profile.json';path.write_text(json.dumps(profile))
                with patch.dict(os.environ,ANALYZER_CONFIG=str(path)):yield
        return configured()

    def test_following_recovers_multiple_scores_and_preserves_all_opening_downs(self):
        for moving in (False,True):
            with self.subTest(moving=moving):
                text,s,seed=self.fixture()
                if moving:text=text.replace('hold(400,1800,2);','arc(400,1800,.25,.75,s,1,1,0,none,false);')
                with self.settings(False):old=engine('repair',text,plan=seed)
                with self.settings(True):
                    new=engine('repair',text,plan=seed);source=engine('judgment',text)
                    self.assertEqual(new['report']['status'],'valid',new['report']['issues'])
                    self.assertEqual(len(new['report']['judgmentHits']),len(source['judgments']))
                    self.assertLessEqual(new['report']['counts']['error'],old['report']['counts']['error'])
                    self.assertEqual(new['report']['counts']['risk'],0)
                    self.assertTrue(any(x['method']=='idle-gap-following' for x in new['replayRepairs']))
                    proof=next(x for x in new['idleGapFollowingAudit'] if x['status']=='replay-admissible')
                    self.assertEqual(len(proof['phaseVariants']),9)
                    self.assertTrue(all(x['preservesLedgerAndMargins'] for x in proof['phaseVariants']))
                    for original in seed['contacts']:
                        kept=next(c for c in new['contacts'] if c['id']==original['id'])
                        for key in ('finger','startMs','endMs','path','pressSource'):self.assertEqual(kept[key],original[key])
                    self.assertEqual(engine('check',text,plan=new)['report'],new['report'])

    def test_following_does_not_invent_an_idle_index_or_a_wide_window(self):
        for options in ({'busy':True},{'thin':True}):
            text,source,seed=self.fixture(**options)
            with self.settings(True):p=engine('repair',text,plan=seed)
            self.assertFalse(any(x['method']=='idle-gap-following' for x in p['replayRepairs']))
            self.assertEqual(p['measurements']['sourceJudgments'],len(source['judgments']))

    def test_following_mirror_time_and_statement_order(self):
        values=[]
        with self.settings(True):
            for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
                text,_,seed=self.fixture(**options);p=engine('repair',text,plan=seed)
                self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
                self.assertTrue(any(x['method']=='idle-gap-following' for x in p['replayRepairs']))
                values.append((p['report']['coverage'],p['measurements']['cost']['total'],p['measurements']['tail2s']))
        for value in values[1:]:
            for x,y in zip(value,values[0]):self.assertAlmostEqual(x,y,places=8)
