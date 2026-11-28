import os,tempfile,unittest
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
from arcaea.app.pipeline import configuration,rule_definitions
from arcaea.common import json_codec as json
from tests.judgment.test_source import engine,chart
from tests.execution.test_schedule import contact


@contextmanager
def enabled(occupied=False):
    with tempfile.TemporaryDirectory() as tmp:
        folder=Path(tmp);decks=rule_definitions()
        decks['execution.json']['search']['discreteInputRecovery']['enabled']=True
        decks['execution.json']['search']['discreteInputRecovery']['occupiedControllers']['enabled']=occupied
        for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
        profile=dict(configuration(),rules=str(folder));file=folder/'profile.json';file.write_text(json.dumps(profile))
        with patch.dict(os.environ,ANALYZER_CONFIG=str(file)):yield


class DiscreteRecoveryTest(unittest.TestCase):
    def fixture(self,busy=False,optional=False,mirror=False,shift=0,reverse=False,necessary=False):
        lane=3 if mirror else 2;x=.75 if mirror else .25
        notes=[f'({shift+t*100},{lane});' for t in range(100)]
        if necessary:notes[:1]=[f'({shift},{5-k if mirror else k});' for k in (1,2,4)]
        notes.append(f'arc({shift+11000},{shift+11001},{x},{x},s,0,0,0,none,designant)[arctap({shift+11000})];')
        text=chart(''.join(reversed(notes) if reverse else notes));source=engine('judgment',text);cs=[]
        for i,o in enumerate(source['objects']):
            if o['kind']!='tap':continue
            f='L.index' if i%2==0 else 'R.index'
            if optional and not cs:f='L.middle'
            if necessary and o['timeMs']==0:
                f=('L.index','R.index','L.middle')[len(cs)]
            if mirror:f=('R.' if f.startswith('L.') else 'L.')+f.split('.')[1]
            cs.append(contact(i,f,o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        if busy:
            for f in ('L.index','R.index'):
                c=next(c for c in reversed(cs) if c['finger']==f);c['endMs']=11500;c['path'][-1]['timeMs']=11500
        return text,source,dict(format='execution-plan/2',contacts=cs)

    def test_zero_score_input_recovers_and_all_old_contacts_are_preserved(self):
        text,s,seed=self.fixture();before=engine('check',text,plan=seed)
        with enabled():after=engine('recover-inputs',text,plan=seed)
        self.assertEqual(after['discreteInputRecovery']['appliedEpisodes'],1)
        self.assertEqual(after['report']['status'],'valid')
        self.assertEqual(after['contacts'][:-1],seed['contacts'])
        self.assertEqual(len(after['report']['judgmentHits']),len(s['judgments']))
        self.assertEqual(after['measurements']['scoreCount'],before['measurements']['scoreCount'])
        witness=after['discreteInputRecovery']['audit'][-1]
        self.assertEqual(witness['scoreWeight'],0);self.assertEqual(len(witness['phaseVariants']),9)
        self.assertTrue(all(v['preservesLedgerAndBoundary'] for v in witness['phaseVariants']))
        self.assertEqual(engine('check',text,plan=after)['report'],after['report'])
        with enabled():again=engine('recover-inputs',text,plan=after)
        self.assertEqual(again['contacts'],after['contacts']);self.assertEqual(again['discreteInputRecovery'],after['discreteInputRecovery'])

    def test_occupied_indices_and_optional_finger_claim_cannot_authorize_recovery(self):
        for kw in (dict(busy=True),dict(optional=True)):
            text,_,seed=self.fixture(**kw)
            with enabled():after=engine('recover-inputs',text,plan=seed)
            self.assertEqual(after['contacts'],seed['contacts'])
            self.assertEqual(after['discreteInputRecovery']['appliedEpisodes'],0)

    def test_default_is_off_and_mirror_shift_order_preserve_enabled_result(self):
        text,_,seed=self.fixture();self.assertEqual(engine('recover-inputs',text,plan=seed)['contacts'],seed['contacts'])
        values=[]
        for kw in ({},dict(mirror=True,shift=2000),dict(reverse=True)):
            text,_,seed=self.fixture(**kw)
            with enabled():after=engine('recover-inputs',text,plan=seed)
            self.assertEqual(after['discreteInputRecovery']['appliedEpisodes'],1)
            values.append((after['report']['coverage'],after['measurements']['cost']['total']))
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)

    def test_source_certified_extra_is_frozen_through_every_new_down_variant(self):
        text,_,seed=self.fixture(necessary=True);before=engine('check',text,plan=seed)
        self.assertTrue(before['fingerPolicy']['fingerScopeSupported'])
        with enabled():after=engine('recover-inputs',text,plan=seed)
        self.assertEqual(after['discreteInputRecovery']['appliedEpisodes'],1)
        self.assertEqual(before['fingerPolicy']['extraEpisodes'],after['fingerPolicy']['extraEpisodes'])
        self.assertEqual(after['contacts'][:-1],seed['contacts'])

    def test_one_contact_cannot_consume_two_competing_zero_score_inputs(self):
        text,_,seed=self.fixture();text=text.replace('[arctap(11000)]','[arctap(11000),arctap(11000)]')
        source=engine('judgment',text)
        # Fabricated source declarations provide no consumption evidence.
        seed['contacts'][0]['sources']=[o['id'] for o in source['objects']]
        before=engine('check',text,plan=seed)
        with enabled():after=engine('recover-inputs',text,plan=seed)
        self.assertEqual(len(after['report']['judgmentHits']),len(before['report']['judgmentHits'])+1)
        self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments'])-1)
        self.assertEqual(after['report']['status'],'unresolved')


class OccupiedDiscreteRecoveryTest(unittest.TestCase):
    def fixture(self,mirror=False,shift=0,reverse=False,optional=False,colored=False):
        lane=lambda x:5-x if mirror else x
        # A large enough ordinary context uses the unchanged relative W cap.
        notes=[f'({shift+i*100},{lane(2)});' for i in range(100)]
        if colored:
            notes += [f'arc({shift+10500},{shift+12000},{.5*lane(k)-.75},{.5*lane(k)-.75},s,0,0,{i},none,false);' for i,k in enumerate((1,4))]
        else:notes += [f'hold({shift+10500},{shift+12000},{lane(k)});' for k in (1,4)]
        x=1.25 if mirror else -.25
        notes += [f'arc({shift+11000},{shift+11001},{x},{x},s,0,0,0,none,designant)[arctap({shift+11000})];']
        text=chart(''.join(reversed(notes) if reverse else notes));source=engine('judgment',text);cs=[]
        for i,o in enumerate(source['objects']):
            if o['kind'] not in ('tap','hold','arc') or o['auxiliary']:continue
            f=('L.index' if i%2==0 else 'R.index') if o['kind']=='tap' else ('L.index' if o['point'][0]<.5 else 'R.index')
            if mirror and o['kind']=='tap':f=('R.' if f.startswith('L.') else 'L.')+'index'
            c=contact(i,f,o['timeMs'],o['timeMs']+8 if o['kind']=='tap' else o['endMs']+100,o['point'],o['id'] if o['kind']=='tap' else None)
            c['sources']=[o['id']];cs.append(c)
        if optional:cs[0]['finger']='L.middle'
        return text,source,dict(format='execution-plan/2',contacts=cs)

    def test_release_color_free_hold_recovers_actual_zero_score_down(self):
        text,s,seed=self.fixture()
        with enabled():free=engine('recover-inputs',text,plan=seed)
        self.assertEqual(free['discreteInputRecovery']['appliedEpisodes'],0)
        with enabled(occupied=True):after=engine('recover-inputs',text,plan=seed)
        self.assertEqual(after['report']['status'],'valid')
        self.assertEqual(after['discreteInputRecovery']['appliedEpisodes'],1)
        witness=after['discreteInputRecovery']['audit'][-1]
        self.assertEqual(witness['family'],'occupied-controller-excursion')
        self.assertEqual(len(witness['phaseVariants']),9)
        self.assertEqual(len(after['report']['judgmentHits']),len(s['judgments']))
        for c in seed['contacts']:
            if c['id']!=witness['originalContact']:self.assertIn(c,after['contacts'])
        self.assertFalse(any(e['kind']=='cooldown-start' for e in after['report']['timelineAudit']['dye']))
        self.assertEqual(engine('check',text,plan=after)['report'],after['report'])

    def test_optional_extra_does_not_authorize_occupied_excursion(self):
        text,_,seed=self.fixture(optional=True)
        with enabled(occupied=True):after=engine('recover-inputs',text,plan=seed)
        self.assertEqual(after['contacts'],seed['contacts'])

    def test_unprotected_colored_control_cannot_be_lifted_like_a_hold(self):
        text,_,seed=self.fixture(colored=True)
        before=engine('check',text,plan=seed)
        with enabled(occupied=True):after=engine('recover-inputs',text,plan=seed)
        self.assertEqual(after['contacts'],seed['contacts'])
        self.assertEqual(after['report'],before['report'])
        self.assertTrue(after['discreteInputRecovery']['audit'])
        self.assertFalse(any(w['status']=='replay-admissible' for w in after['discreteInputRecovery']['audit']))

    def test_mirror_shift_and_statement_order_preserve_recovery(self):
        values=[]
        for kw in ({},dict(mirror=True,shift=4000),dict(reverse=True)):
            text,_,seed=self.fixture(**kw)
            with enabled(occupied=True):after=engine('recover-inputs',text,plan=seed)
            self.assertEqual(after['discreteInputRecovery']['appliedEpisodes'],1)
            values.append((after['report']['coverage'],after['measurements']['cost']['total']))
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)
