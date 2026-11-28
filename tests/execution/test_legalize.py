"""Detailed path legalization preserves complete physical input bookkeeping."""
import os,tempfile,unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch
from arcaea.app.pipeline import configuration,rule_definitions
from arcaea.common import json_codec as json
from tests.judgment.test_source import engine,chart
from tests.execution.test_schedule import contact


class LocalLegalizationTest(unittest.TestCase):
    @contextmanager
    def settings(self,enabled=True,polish=False,scoped=False):
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);decks=rule_definitions();decks['execution.json']['search']['pathLegalization']['enabled']=enabled;decks['execution.json']['search']['entryOptimization']['enabled']=True
            decks['execution.json']['search']['pathLegalization']['bridgePolish']['enabled']=polish
            decks['execution.json']['search']['pathLegalization']['frozenCertifiedExtras']['enabled']=scoped
            decks['execution.json']['search']['roleOptimization']['frozenCertifiedExtras']['enabled']=scoped
            for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
            profile=configuration();profile['rules']=str(folder);path=folder/'profile.json';path.write_text(json.dumps(profile))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(path)):yield

    def fixture(self,mirror=False,shift=0,reverse=False,absent=False,moving=False,extra=False,certified_extra=False,zero_extra=False):
        lane=lambda x:5-x if mirror else x
        notes=[f'({shift},{lane(1)});',f'({shift+1},{lane(4)});']
        notes.append(f'arc({shift+400},{shift+1000},0,1,s,1,1,0,none,false);' if moving else f'hold({shift+400},{shift+1000},{lane(2)});')
        for i in range(100):notes.append(f'({shift+2000+i*50},{lane(1 if i%2==0 else 4)});')
        if certified_extra:
            notes.extend(f'({shift+9000},{lane(k)});' for k in (2,4))
            if zero_extra:
                x=1 if mirror else 0;notes.append(f'arc({shift+9000},{shift+9001},{x},{x},s,1,1,0,none,designant)[arctap({shift+9000})];')
            else:notes.append(f'({shift+9000},{lane(1)});')
        text=chart(''.join(reversed(notes) if reverse else notes));s=engine('judgment',text);cs=[];origin=s['timeOriginMs']
        for o in s['objects']:
            if o['kind'] not in ('tap','sky'):continue
            raw=o['timeMs']+origin-shift;original=1 if raw==0 or raw>=2000 and round((raw-2000)/50)%2==0 else 4
            finger=('L.index' if original==1 else 'R.index') if not mirror else ('R.index' if original==1 else 'L.index')
            if extra and raw==0:finger='L.middle'
            if raw==9000:
                actual_lane=round((o['point'][0]+.75)*2);original_lane=5-actual_lane if mirror else actual_lane
                finger='L.middle' if o['kind']=='sky' or original_lane==1 else 'L.index' if original_lane==2 else 'R.index'
                if mirror:finger=('R' if finger[0]=='L' else 'L')+finger[1:]
            end=o['timeMs']+8 if raw>=2000 or absent else shift+1500+(1 if raw==1 else 0)-origin
            c=contact(len(cs),finger,o['timeMs'],end,o['point'],o['id']);c['sources']=[o['id']];cs.append(c)
        return text,s,dict(format='execution-plan/2',contacts=cs)

    def test_occupied_index_detour_recovers_scores_without_new_contacts(self):
        text,s,seed=self.fixture()
        with self.settings():
            before=engine('check',text,plan=seed);after=engine('legalize',text,plan=seed)
            self.assertEqual(after['pathLegalization']['appliedDetours'],1)
            self.assertLess(after['report']['counts']['error'],before['report']['counts']['error'])
            self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} < {h['judgment'] for h in after['report']['judgmentHits']})
            self.assertEqual(len(after['contacts']),len(before['contacts']))
            for a,b in zip(before['contacts'],after['contacts']):
                for key in ('id','startMs','endMs','pressSource'):self.assertEqual(a[key],b[key])
            self.assertEqual(after['measurements']['sourceJudgments'],len(s['judgments']))
            self.assertEqual(after['measurements']['scoreCount'],s['scoreCount'])
            self.assertEqual(after['report']['counts']['risk'],0)
            witness=next(x for x in after['pathLegalization']['audit'] if x['status']=='replay-admissible')
            trial=next(x for x in witness['roleTrials'] if x['accepted'])
            self.assertEqual(len(trial['phaseVariants']),9)
            self.assertTrue(all(x['valid'] for x in trial['phaseVariants']))
            self.assertEqual(engine('check',text,plan=after)['report'],after['report'])

    def test_disabled_absent_moving_and_extra_do_not_borrow_this_family(self):
        for args,enabled in (({},False),({'absent':True},True),({'moving':True},True),({'extra':True},True)):
            with self.subTest(args=args,enabled=enabled):
                text,s,seed=self.fixture(**args)
                with self.settings(enabled):p=engine('legalize',text,plan=seed)
                self.assertEqual(p['pathLegalization']['appliedDetours'],0)
                self.assertEqual(p['contacts'],engine('check',text,plan=seed)['contacts'])
                self.assertEqual(p['measurements']['sourceJudgments'],len(s['judgments']))

    def test_phase_portfolio_uses_one_initial_budget_and_preserves_inputs(self):
        text,s,seed=self.fixture()
        with self.settings():
            before=engine('check',text,plan=seed);after=engine('optimize',text,plan=seed)
            self.assertEqual(after['phaseOptimization']['selectedPhase'],'local-path-and-roles')
            self.assertLess(after['report']['counts']['error'],before['report']['counts']['error'])
            expected=before['measurements']['cost']['total']*rule_definitions()['execution.json']['cost']['burdenBudget']
            self.assertAlmostEqual(after['phaseOptimization']['fixedWorkBudget'],expected,places=8)
            self.assertLessEqual(after['measurements']['cost']['total'],expected+1e-7)
            self.assertEqual(after['measurements']['scoreCount'],s['scoreCount'])
            again=engine('optimize',text,plan=after)
            count=again.get('pathLegalization',{}).get('appliedDetours',0)+again.get('entryOptimization',{}).get('appliedSplits',0)+again.get('handoffOptimization',{}).get('appliedHandoffs',0)
            self.assertEqual(count,1)
            self.assertEqual(engine('check',text,plan=after)['report'],after['report'])

    def test_mirror_time_and_statement_order_preserve_legalization(self):
        values=[]
        with self.settings():
            for args in ({},{'mirror':True,'shift':2500},{'reverse':True}):
                text,_,seed=self.fixture(**args);p=engine('legalize',text,plan=seed)
                self.assertEqual(p['pathLegalization']['appliedDetours'],1)
                values.append((p['report']['counts']['error'],len(p['report']['judgmentHits']),p['measurements']['cost']['total']))
        for v in values[1:]:
            for x,y in zip(v,values[0]):self.assertAlmostEqual(x,y,places=8)

    def test_bridge_polish_slows_motion_without_changing_inputs_or_roles(self):
        text,s,seed=self.fixture()
        with self.settings():raw=engine('legalize',text,plan=seed)
        with self.settings(polish=True):
            p=engine('polish',text,plan=raw);again=engine('polish',text,plan=p)
            self.assertTrue(p['bridgePolish']['applied'])
            self.assertLess(p['bridgePolish']['peakSpeedAfter'],p['bridgePolish']['peakSpeedBefore'])
            self.assertLessEqual(p['measurements']['cost']['total'],raw['measurements']['cost']['total']+1e-7)
            self.assertEqual(p['measurements']['sourceJudgments'],len(s['judgments']))
            self.assertEqual(p['measurements']['scoreCount'],s['scoreCount'])
            self.assertTrue({h['judgment'] for h in raw['report']['judgmentHits']}<={h['judgment'] for h in p['report']['judgmentHits']})
            for a,b in zip(raw['contacts'],p['contacts']):
                for key in ('id','finger','startMs','endMs','pressSource'):self.assertEqual(a[key],b[key])
            accepted=[a for a in p['bridgePolish']['audit'] if a['accepted']]
            self.assertTrue(accepted)
            self.assertTrue(all(len(a['phaseVariants'])==9 and all(v['valid'] for v in a['phaseVariants']) for a in accepted))
            self.assertEqual(again['contacts'],p['contacts'])
            self.assertEqual(again['bridgePolish']['audit'],p['bridgePolish']['audit'])
            self.assertEqual(engine('check',text,plan=p)['report'],p['report'])

    def test_disabled_or_stale_bridge_recipe_is_not_trusted(self):
        text,_,seed=self.fixture()
        with self.settings():
            raw=engine('legalize',text,plan=seed);disabled=engine('polish',text,plan=raw)
        self.assertEqual(raw['contacts'],disabled['contacts'])
        proof=next(x for x in raw['pathLegalization']['audit'] if x['status']=='replay-admissible');proof['point']=[123,123]
        with self.settings(polish=True):stale=engine('polish',text,plan=raw)
        self.assertEqual(stale['contacts'],raw['contacts'])
        self.assertFalse(stale['bridgePolish']['applied'])

    def test_certified_extras_stay_present_during_all_final_path_phases(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2500},{'reverse':True},{'zero_extra':True}):
            text,s,seed=self.fixture(certified_extra=True,**options);before=engine('check',text,plan=seed)
            self.assertTrue(before['fingerPolicy']['fingerScopeSupported'])
            with self.settings(scoped=True,polish=True):after=engine('legalize',text,plan=seed)
            self.assertEqual(after['pathLegalization']['appliedDetours'],1)
            self.assertLess(after['report']['counts']['error'],before['report']['counts']['error'])
            ids={c['id'] for c in seed['contacts'] if c['finger'] not in ('L.index','R.index')}
            self.assertEqual([c for c in seed['contacts'] if c['id'] in ids],[c for c in after['contacts'] if c['id'] in ids])
            pins=lambda p:[h for h in p['report']['judgmentHits'] if h['contact'] in ids]
            self.assertEqual(pins(before),pins(after));self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
            self.assertEqual(before['fingerPolicy']['extraEpisodes'],after['fingerPolicy']['extraEpisodes'])
            self.assertIn('frozenExtraBoundary',after['pathLegalization'])
            self.assertIn('frozenExtraBoundary',after['bridgePolish'])
            for family in (after['pathLegalization']['audit'],after['bridgePolish']['audit']):
                # Each admitted recipe contains all nine complete-source phases.
                if family is after['pathLegalization']['audit']:
                    trials=[t for a in family for t in a.get('roleTrials',[]) if t.get('accepted')]
                else:trials=[a for a in family if a.get('accepted')]
                self.assertTrue(trials);self.assertTrue(all(len(t['phaseVariants'])==9 and all(v['valid'] for v in t['phaseVariants']) for t in trials))
            if not options.get('zero_extra'):values.append((after['report']['counts']['error'],len(after['report']['judgmentHits']),after['measurements']['cost']['total']))
        for v in values[1:]:
            for x,y in zip(values[0],v):self.assertAlmostEqual(x,y,places=8)

    def test_scoped_path_rejects_optional_extra_even_with_forged_policy(self):
        text,_,seed=self.fixture(certified_extra=True)
        ordinary=next(c for c in seed['contacts'] if c['startMs']==2000);ordinary['finger']='L.middle'
        seed['fingerPolicy']=dict(fingerScopeSupported=True,accepted=True,status='necessary-chord-certified')
        with self.settings(scoped=True):after=engine('legalize',text,plan=seed)
        self.assertEqual(after['contacts'],seed['contacts']);self.assertFalse(after['fingerPolicy']['fingerScopeSupported'])
        self.assertIn('necessity',after['pathLegalization']['skipReason'])

    def test_bridge_polish_mirror_time_and_event_order(self):
        values=[]
        with self.settings(polish=True):
            for args in ({},{'mirror':True,'shift':2500},{'reverse':True}):
                text,_,seed=self.fixture(**args);p=engine('legalize',text,plan=seed)
                self.assertTrue(p['bridgePolish']['applied'])
                values.append((p['bridgePolish']['peakSpeedAfter'],p['measurements']['cost']['total'],len(p['report']['judgmentHits'])))
        for v in values[1:]:
            for x,y in zip(v,values[0]):self.assertAlmostEqual(x,y,places=8)
