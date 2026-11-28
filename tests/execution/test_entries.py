"""A topology phase must be safe after the final global hand-role assignment."""
import copy,os,tempfile,unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch
from arcaea.app.pipeline import configuration,rule_definitions
from arcaea.common import json_codec as json
from arcaea.execution.explain import explain
from tests.judgment.test_source import engine,chart
from tests.execution.test_schedule import contact


class DeferredEntryTest(unittest.TestCase):
    @contextmanager
    def settings(self,enabled=True,scoped=False):
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);decks=rule_definitions();decks['execution.json']['search']['entryOptimization']['enabled']=enabled
            decks['execution.json']['search']['entryOptimization']['frozenCertifiedExtras']['enabled']=scoped
            decks['execution.json']['search']['roleOptimization']['frozenCertifiedExtras']['enabled']=scoped
            for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
            profile=configuration();profile['rules']=str(folder);path=folder/'profile.json';path.write_text(json.dumps(profile))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(path)):yield

    def fixture(self,mirror=False,shift=0,reverse=False,delay=1000,near=False,certified_extra=False):
        lane=lambda x:5-x if mirror else x;times=([20,60] if near else [])+list(range(200,1000,100))
        notes=[f'({shift},{lane(1)});',f'hold({shift+delay},{shift+2000},{lane(1)});']+[f'({shift+t},{lane(1 if near and t==60 else 4)});' for t in times]
        if certified_extra:notes.extend(f'({shift+3000},{lane(k)});' for k in (1,2,4))
        text=chart(''.join(reversed(notes) if reverse else notes));s=engine('judgment',text);origin=s['timeOriginMs'];t=shift-origin
        down=next(o for o in s['objects'] if o['kind']=='tap' and o['timeMs']==t);hold=next(o for o in s['objects'] if o['kind']=='hold')
        c=contact(0,'R.index' if mirror else 'L.index',t,t+2000,down['point'],down['id']);c['sources']=[down['id'],hold['id']];cs=[c]
        for time in times:
            o=next(o for o in s['objects'] if o['kind']=='tap' and o['timeMs']==t+time)
            c=contact(len(cs),'L.index' if mirror else 'R.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']);c['sources']=[o['id']];cs.append(c)
        if certified_extra:
            for o in s['objects']:
                if o['kind']!='tap' or o['timeMs']!=t+3000:continue
                actual_lane=round((o['point'][0]+.75)*2);original_lane=5-actual_lane if mirror else actual_lane
                finger='L.middle' if original_lane==1 else 'L.index' if original_lane==2 else 'R.index'
                if mirror:finger=('R' if finger[0]=='L' else 'L')+finger[1:]
                c=contact(len(cs),finger,o['timeMs'],o['timeMs']+8,o['point'],o['id']);c['sources']=[o['id']];cs.append(c)
        return text,s,dict(format='execution-plan/2',contacts=cs)

    def test_base_entry_topology_can_change_with_necessary_extras_frozen(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,source,seed=self.fixture(certified_extra=True,**options);before=engine('check',text,plan=seed)
            self.assertEqual(before['fingerPolicy']['status'],'necessary-chord-certified')
            with self.settings(scoped=True):after=engine('entries',text,plan=seed)
            self.assertEqual(after['entryOptimization']['appliedSplits'],1)
            self.assertEqual(after['report']['status'],'valid');self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments']))
            ids={c['id'] for c in seed['contacts'] if c['finger'] not in ('L.index','R.index')}
            self.assertEqual([c for c in seed['contacts'] if c['id'] in ids],[c for c in after['contacts'] if c['id'] in ids])
            pins=lambda p:[h for h in p['report']['judgmentHits'] if h['contact'] in ids]
            self.assertEqual(pins(before),pins(after));self.assertEqual(before['fingerPolicy']['extraEpisodes'],after['fingerPolicy']['extraEpisodes'])
            self.assertIn('frozenExtraBoundary',after['entryOptimization'])
            admitted=[a for a in after['entryOptimization']['audit'] if a['status']=='replay-admissible']
            self.assertTrue(admitted);self.assertTrue(all(len(a['phaseVariants'])==9 and all(v['valid'] for v in a['phaseVariants']) for a in admitted))
            self.assertLess(after['measurements']['cost']['total'],before['measurements']['cost']['total'])
            values.append((after['measurements']['cost']['total'],after['measurements']['tail2s']))
        for v in values[1:]:
            for x,y in zip(values[0],v):self.assertAlmostEqual(x,y,places=8)

    def test_topology_then_roles_reduces_pressure_and_keeps_every_source_input(self):
        text,s,seed=self.fixture()
        with self.settings():
            baseline=engine('roles',text,plan=seed);new=engine('entries',text,plan=seed)
            self.assertEqual(baseline['report']['status'],'valid',baseline['report']['issues'])
            self.assertEqual(new['report']['status'],'valid',new['report']['issues'])
            self.assertEqual(new['entryOptimization']['appliedSplits'],1)
            witness=next(x for x in new['entryOptimization']['audit'] if x['status']=='replay-admissible')
            self.assertEqual(len(witness['phaseVariants']),9)
            self.assertTrue(all(x['valid'] for x in witness['phaseVariants']))
            self.assertEqual(len(new['report']['judgmentHits']),len(s['judgments']))
            self.assertEqual(new['measurements']['sourceJudgments'],len(s['judgments']))
            self.assertEqual(new['measurements']['scoreCount'],s['scoreCount'])
            self.assertLess(new['measurements']['cost']['total'],baseline['measurements']['cost']['total'])
            self.assertLessEqual(new['measurements']['cost']['total'],new['entryOptimization']['fixedWorkBudget'])
            self.assertEqual(new['contacts'][0]['finger'],seed['contacts'][0]['finger'])
            self.assertEqual(new['contacts'][0]['startMs'],seed['contacts'][0]['startMs'])
            self.assertEqual(new['contacts'][0]['pressSource'],seed['contacts'][0]['pressSource'])
            self.assertEqual(len(new['contacts']),len(seed['contacts'])+1)
            self.assertEqual(engine('check',text,plan=new)['report'],new['report'])
            split_only=copy.deepcopy(new);old_roles={c['id']:c['finger'] for c in seed['contacts']}
            for c in split_only['contacts']:c['finger']=old_roles.get(c['id'],seed['contacts'][0]['finger'])
            split_only=engine('check',text,plan=split_only)
            self.assertGreater(split_only['measurements']['cost']['total'],baseline['measurements']['cost']['total'])
            old_explain=explain(s,baseline,baseline['report'],rule_definitions()['techniques.json']);new_explain=explain(s,new,new['report'],rule_definitions()['techniques.json'])
            self.assertLess(len(new_explain['unresolvedMotifs']),len(old_explain['unresolvedMotifs']))

    def test_disabled_incomplete_and_extra_parents_do_not_split(self):
        text,_,seed=self.fixture()
        with self.settings(False):p=engine('entries',text,plan=seed)
        self.assertEqual(p['contacts'],engine('check',text,plan=seed)['contacts'])
        self.assertEqual(p['entryOptimization']['appliedSplits'],0)
        for kind in ('incomplete','extra'):
            text,_,seed=self.fixture()
            if kind=='incomplete':seed['contacts'].pop()
            else:seed['contacts'][0]['finger']='L.middle'
            with self.settings():p=engine('entries',text,plan=seed)
            self.assertEqual(p['contacts'],engine('check',text,plan=seed)['contacts'])
            self.assertEqual(p['entryOptimization']['appliedSplits'],0)

    def test_immediate_control_has_no_deferred_gap(self):
        text,_,seed=self.fixture(delay=0)
        with self.settings():p=engine('entries',text,plan=seed)
        self.assertEqual(p['entryOptimization']['appliedSplits'],0)

    def test_lineage_limit_is_retained_after_repeated_calls(self):
        text,_,seed=self.fixture()
        with self.settings():
            first=engine('entries',text,plan=seed);second=engine('entries',text,plan=first);third=engine('entries',text,plan=second)
        self.assertEqual(first['entryOptimization']['appliedSplits'],1)
        for plan in (second,third):
            self.assertEqual(plan['contacts'],first['contacts'])
            self.assertEqual(plan['entryOptimization']['appliedSplits'],1)

    def test_final_role_map_endpoint_overlap_is_rejected(self):
        text,_,seed=self.fixture(near=True)
        with self.settings():p=engine('entries',text,plan=seed)
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        rejected=[x for x in p['entryOptimization']['audit'] if x['status']=='final-role-phase-rejected']
        self.assertTrue(rejected)
        self.assertTrue(any(not v['valid'] for x in rejected for v in x['phaseVariants']))
        self.assertEqual(p['entryOptimization']['appliedSplits'],0)

    def test_mirror_shift_and_content_order_preserve_coupled_optimisation(self):
        values=[]
        with self.settings():
            for args in ({},{'mirror':True,'shift':2500},{'reverse':True}):
                text,_,seed=self.fixture(**args);p=engine('entries',text,plan=seed)
                self.assertEqual(p['entryOptimization']['appliedSplits'],1)
                self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
                values.append((p['measurements']['cost']['total'],p['measurements']['tail2s'],len(p['report']['judgmentHits'])))
        for value in values[1:]:
            for x,y in zip(value,values[0]):self.assertAlmostEqual(x,y,places=8)
