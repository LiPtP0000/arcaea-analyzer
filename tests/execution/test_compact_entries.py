"""A short carried down can release a controller with full final-role replay."""
import copy,os,tempfile,unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch
from arcaea.app.pipeline import configuration,rule_definitions
from arcaea.common import json_codec as json
from tests.execution.test_schedule import contact
from tests.judgment.test_source import engine,chart

class CompactEntriesTest(unittest.TestCase):
    @contextmanager
    def settings(self,compact=True,lateness=True,partial=True,two_hand=False,prefix_placement=False,head_entry=False):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);decks=rule_definitions();entry=decks['execution.json']['search']['entryOptimization'];entry['enabled']=True
            entry['shortCarry'].update(enabled=True,compactTiming={'enabled':compact},preferEarlierControl={'enabled':lateness},allowUnresolvedParent={'enabled':partial})
            entry['shortCarry']['twoHandOverlap']['enabled']=two_hand
            entry['shortCarry']['twoHandOverlap']['prefixPlacement']['enabled']=prefix_placement
            entry['shortCarry']['twoHandOverlap']['sourceHeadEntry']['enabled']=head_entry
            if two_hand:decks['execution.json']['search']['roleOptimization']['enabled']=False
            for name,d in decks.items():(root/name).write_text(json.dumps(d))
            config=configuration();config['rules']=str(root);profile=root/'profile.json';profile.write_text(json.dumps(config))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(profile)):yield

    def fixture(self,mirror=False,shift=0,reverse=False,missing=False):
        left,right=(4,1) if mirror else (1,4)
        notes=[f'hold({550+shift},{1000+shift},{right});',f'({600+shift},{left});']
        notes.extend(f'({10000+shift+i*80},{right if i%2 else left});' for i in range(40))
        if missing:notes.append(f'arc({3000+shift},{4000+shift},2,2,s,1,1,1,none,false);')
        text=chart(''.join(reversed(notes) if reverse else notes));s=engine('judgment',text);origin=s['timeOriginMs'];tap=next(o for o in s['objects'] if o['kind']=='tap' and o['timeMs']+origin==600+shift)
        x,y=tap['point'];end=1-x
        cs=[contact(0,'R.index' if mirror else 'L.index',tap['timeMs'],1000+shift-origin,tap['point'],tap['id'],path=[dict(timeMs=t-origin,point=[px,0]) for t,px in ((600+shift,x),(680+shift,x),(720+shift,end),(1000+shift,end))])]
        for o in s['objects']:
            if o['kind']=='tap' and o['id']!=tap['id']:cs.append(contact(len(cs),'L.index' if o['point'][0]<.5 else 'R.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        return text,s,dict(format='execution-plan/2',contacts=cs)

    def test_compact_bridge_changes_contact_structure_and_keeps_final_role_variants(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,s,seed=self.fixture(**options);before=engine('check',text,plan=seed)
            with self.settings(compact=False):legacy=engine('entries',text,plan=seed)
            with self.settings():chosen=engine('entries',text,plan=seed)
            self.assertEqual(legacy['entryOptimization']['appliedSplits'],0)
            audit=chosen['entryOptimization'];self.assertEqual(audit['appliedSplits'],1)
            self.assertEqual(chosen['report']['status'],'valid',chosen['report']['issues'])
            self.assertEqual({h['judgment'] for h in chosen['report']['judgmentHits']},{j['id'] for j in s['judgments']})
            witness=next(a for a in audit['audit'] if a['status']=='replay-admissible')
            self.assertEqual(len(witness['phaseVariants']),9)
            self.assertTrue(all(v['preservesActualLedgerAndBoundary'] for v in witness['phaseVariants']))
            self.assertGreater(witness['gapMs'],88);self.assertLess(witness['gapMs'],144)
            self.assertLess(audit['continuousLatenessAfterSeconds'],audit['continuousLatenessBeforeSeconds'])
            self.assertEqual(len(chosen['contacts']),len(seed['contacts'])+1)
            self.assertEqual(chosen['contacts'][0]['startMs'],seed['contacts'][0]['startMs'])
            self.assertEqual(engine('check',text,plan=chosen)['report'],chosen['report'])
            with self.settings():again=engine('entries',text,plan=chosen)
            self.assertEqual(again['contacts'],chosen['contacts']);self.assertEqual(again['entryOptimization'],chosen['entryOptimization'])
            values.append((chosen['measurements']['cost']['total'],chosen['measurements']['tail2s'],audit['continuousLatenessAfterSeconds']))
        for v in values[1:]:
            for a,b in zip(v,values[0]):self.assertAlmostEqual(a,b,places=8)

    def test_partial_parent_is_explicit_and_missing_source_stays_unresolved(self):
        text,s,seed=self.fixture(missing=True);old=engine('check',text,plan=seed)
        with self.settings(partial=False):blocked=engine('entries',text,plan=seed)
        self.assertEqual(blocked['contacts'],old['contacts'])
        with self.settings():new=engine('entries',text,plan=seed)
        self.assertEqual(new['entryOptimization']['appliedSplits'],1)
        self.assertTrue(new['entryOptimization']['partialParentDiagnostic'])
        self.assertEqual(new['report']['status'],'unresolved')
        self.assertEqual(new['report']['counts']['error'],old['report']['counts']['error'])
        self.assertEqual({h['judgment'] for h in new['report']['judgmentHits']},{h['judgment'] for h in old['report']['judgmentHits']})
        self.assertFalse(new['entryOptimization']['bAccepted'])

    def test_raw_lateness_is_seconds_and_invariant_under_aff_translation(self):
        values=[]
        for shift in (0,2000):
            text=chart(f'hold({shift},{shift+1000},1);')
            pair=[]
            for down in (0,200):
                seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',down,1000,[-.25,0])])
                with self.settings():p=engine('entries',text,plan=seed)
                self.assertEqual(p['report']['status'],'valid')
                pair.append(p['entryOptimization']['continuousLatenessBeforeSeconds'])
            self.assertAlmostEqual(pair[0],0);self.assertAlmostEqual(pair[1]-pair[0],.1)
            values.append(pair)
        self.assertEqual(values[0],values[1])

    def test_unnecessary_extra_episode_is_not_admitted_by_partial_mode(self):
        text,_,seed=self.fixture();seed['contacts'][0]['finger']='L.middle'
        with self.settings():p=engine('entries',text,plan=seed)
        self.assertEqual(p['entryOptimization']['appliedSplits'],0)
        self.assertEqual(p['contacts'],seed['contacts'])
        self.assertFalse(p['fingerPolicy']['accepted'])

    def test_zero_score_down_and_forged_declaration_use_actual_consumption(self):
        text,_,seed=self.fixture()
        text=text.replace('(600,1);','arc(600,601,-.25,-.25,s,0,0,0,none,designant)[arctap(600)];')
        source=engine('judgment',text);zero=next(o for o in source['objects'] if o['kind']=='sky')
        seed['contacts'][0]['pressSource']=next(o['id'] for o in source['objects'] if o['kind']=='tap')
        before=engine('check',text,plan=seed)
        self.assertIn(zero['id'],{h['source'] for h in before['report']['judgmentHits']})
        with self.settings():new=engine('entries',text,plan=seed)
        self.assertEqual(new['entryOptimization']['appliedSplits'],1)
        witness=next(a for a in new['entryOptimization']['audit'] if a['status']=='replay-admissible')
        self.assertEqual(witness['actualDiscreteSource'],zero['id'])
        self.assertIn(zero['id'],{h['source'] for h in new['report']['judgmentHits']})
        self.assertEqual(new['contacts'][0]['pressSource'],zero['id'])
        self.assertEqual({h['judgment'] for h in new['report']['judgmentHits']},{h['judgment'] for h in before['report']['judgmentHits']})

    def test_two_hand_calendar_pins_the_prefix_and_all_outside_inputs(self):
        text,_,seed=self.fixture();text+='(20000,1);(20000,4);';source=engine('judgment',text)
        for o in source['objects']:
            if o['kind']=='tap' and o['timeMs']+source['timeOriginMs']==20000:seed['contacts'].append(contact(len(seed['contacts']),'L.index' if o['point'][0]<.5 else 'R.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        with self.settings(two_hand=True):new=engine('entries',text,plan=seed)
        audit=new['entryOptimization'];self.assertEqual(audit['appliedSplits'],1,audit['audit'])
        witness=next(a for a in audit['audit'] if a['status']=='replay-admissible')
        self.assertTrue(witness['twoHandOverlap']);self.assertEqual(len(witness['phaseVariants']),9)
        self.assertTrue(all(v['preservesActualLedgerAndBoundary'] for v in witness['phaseVariants']))
        prefix=next(c for c in new['contacts'] if c['id']==witness['prefix']);suffix=next(c for c in new['contacts'] if c['id']==witness['suffix'])
        self.assertEqual(prefix['finger'],seed['contacts'][0]['finger']);self.assertNotEqual(prefix['finger'],suffix['finger'])
        self.assertGreater(prefix['endMs'],suffix['startMs'])
        self.assertTrue(all(k['point']==prefix['path'][0]['point'] for k in prefix['path']))
        region=set(new['compactCarryRegion']['contacts'])
        old={c['id']:c for c in seed['contacts']}
        self.assertTrue(all(c==old[c['id']] for c in new['contacts'] if c['id'] in old and c['id'] not in region))
        self.assertEqual(new['report']['physicalContactPeak'],2)
        self.assertEqual(new['report']['status'],'valid')
        self.assertEqual(engine('check',text,plan=new)['report'],new['report'])

    def descending_arc_fixture(self,mirror=False,shift=0,reverse=False,auxiliary=False):
        x=.25 if mirror else .75;lane=2 if mirror else 3
        notes=[f'({shift},{lane});',f'arc({shift},{shift+200},{0 if mirror else 1},.5,sisi,1,0,1,none,false);']
        notes.extend(f'({10000+shift+i*80},{(4 if i%2 else 1) if mirror else (1 if i%2 else 4)});' for i in range(40))
        notes.extend((f'({20000+shift},1);',f'({20000+shift},4);'))
        if auxiliary:notes.append(f'timinggroup(noinput){{timing({shift},225,4);arc({shift},{shift+1},{1-.95 if mirror else .95},{1-.95 if mirror else .95},s,0,0,0,none,false);timing({shift+1},0,4);}};')
        text=chart(''.join(reversed(notes) if reverse else notes),bpm=225);s=engine('judgment',text)
        tap=next(o for o in s['objects'] if o['kind']=='tap' and o['timeMs']==0);cs=[contact(0,'R.index' if mirror else 'L.index',0,200,[x,0],tap['id'])]
        for o in s['objects']:
            if o['kind']=='tap' and o['timeMs']>0:cs.append(contact(len(cs),'L.index' if o['point'][0]<.5 else 'R.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        return text,s,dict(format='execution-plan/2',contacts=cs)

    def test_geometry_feedback_resolves_all_final_role_phases(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,source,seed=self.descending_arc_fixture(**options)
            with self.settings(two_hand=True):unrefined=engine('entries',text,plan=seed)
            with self.settings(two_hand=True,prefix_placement=True):new=engine('entries',text,plan=seed)
            self.assertEqual(unrefined['entryOptimization']['appliedSplits'],0)
            self.assertTrue(any(a['status']=='final-role-phase-rejected' for a in unrefined['entryOptimization']['audit']))
            self.assertEqual(new['entryOptimization']['appliedSplits'],1,new['entryOptimization']['audit'])
            self.assertEqual(new['report']['status'],'valid',new['report']['issues'])
            self.assertEqual(len(new['report']['judgmentHits']),len(source['judgments']))
            proof=new['compactPrefixPlacement'];self.assertTrue(proof['fullSourceAvailability']);self.assertTrue(proof['auxiliaryGeometryIncluded']);self.assertFalse(proof['necessityClaim'])
            self.assertGreater(proof['point'][0],.75) if not options.get('mirror') else self.assertLess(proof['point'][0],.25)
            admitted=next(a for a in new['entryOptimization']['audit'] if a['status']=='replay-admissible');self.assertEqual(len(admitted['phaseVariants']),9)
            self.assertTrue(all(v['preservesActualLedgerAndBoundary'] for v in admitted['phaseVariants']))
            values.append((new['measurements']['cost']['total'],new['measurements']['tail2s']))
        for v in values[1:]:
            for a,b in zip(values[0],v):self.assertAlmostEqual(a,b,places=8)

    def test_post_tail_noinput_geometry_blocks_the_tempting_prefix(self):
        text,_,seed=self.descending_arc_fixture(auxiliary=True)
        with self.settings(two_hand=True,prefix_placement=True):p=engine('entries',text,plan=seed)
        self.assertEqual(p['entryOptimization']['appliedSplits'],0)
        self.assertTrue(any(a['status']=='prefix-color-clearance-unproven' for a in p['entryOptimization']['audit']))
        self.assertEqual(p['contacts'],seed['contacts'])

    def test_source_head_entry_keeps_the_centre_and_reduces_lateness(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,source,seed=self.descending_arc_fixture(**options)
            with self.settings(two_hand=True,prefix_placement=True,head_entry=True):p=engine('entries',text,plan=seed)
            audit=p['entryOptimization'];self.assertEqual(audit['appliedSplits'],1,audit['audit'])
            self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
            self.assertEqual(p['compactPrefixPlacement']['point'],seed['contacts'][0]['path'][0]['point'])
            self.assertAlmostEqual(audit['continuousLatenessAfterSeconds'],0)
            witness=next(a for a in audit['audit'] if a['status']=='replay-admissible')
            self.assertEqual(witness['entryMs'],0);self.assertEqual(len(witness['phaseVariants']),9)
            self.assertTrue(all(v['preservesActualLedgerAndBoundary'] for v in witness['phaseVariants']))
            self.assertEqual(len(p['report']['judgmentHits']),len(source['judgments']))
            prefix=next(c for c in p['contacts'] if c['id']==witness['prefix']);self.assertAlmostEqual(prefix['endMs']-prefix['startMs'],28)
            values.append((p['measurements']['cost']['total'],p['measurements']['tail2s']))
        for v in values[1:]:
            for a,b in zip(values[0],v):self.assertAlmostEqual(a,b,places=8)

    def test_source_head_entry_preserves_a_busy_opposite_hand_boundary(self):
        text,old_source,seed=self.descending_arc_fixture()
        text+='arc(-30,-29,0,0,s,1,1,0,none,true)[arctap(-30)];';source=engine('judgment',text);offset=old_source['timeOriginMs']-source['timeOriginMs']
        for c in seed['contacts']:
            c['startMs']+=offset;c['endMs']+=offset
            for k in c['path']:k['timeMs']+=offset
            c['pressSource']=next(o['id'] for o in source['objects'] if o['kind']=='tap' and abs(o['timeMs']-c['startMs'])<1e-6 and o['point']==c['path'][0]['point'])
        sky=next(o for o in source['objects'] if o['kind']=='sky');seed['contacts'].append(contact(len(seed['contacts']),'R.index',sky['timeMs'],sky['timeMs']+80,sky['point'],sky['id']))
        before=engine('check',text,plan=seed);self.assertEqual(before['report']['status'],'valid')
        with self.settings(two_hand=True,prefix_placement=True,head_entry=True):p=engine('entries',text,plan=seed)
        self.assertEqual(p['entryOptimization']['appliedSplits'],0)
        self.assertEqual(p['contacts'],before['contacts'])
        self.assertEqual(p['report'],before['report'])
