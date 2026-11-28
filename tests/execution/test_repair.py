"""Replay-directed track repairs preserve every existing physical/score hit."""
import math
import unittest
from tests.judgment.test_source import engine,chart
from tests.execution.test_schedule import contact


class TrackRepairTest(unittest.TestCase):
    def assert_window_ledger(self, text, seed):
        before=engine('check',text,plan=seed)
        after=engine('repair',text,plan=seed)
        fresh=engine('check',text,plan=after)
        self.assertEqual(after['report'],fresh['report'])
        hits=lambda p:{h['judgment'] for h in p['report']['judgmentHits']}
        inputs=lambda p:{h['source'] for h in p['report']['timelineAudit']['physicalInputConsumptions']}
        risks=lambda p:{w.get('judgment') for w in p['report']['warnings'] if w['rule']=='T002'}
        self.assertLessEqual(hits(before),hits(after))
        self.assertLessEqual(inputs(before),inputs(after))
        self.assertFalse((risks(after)&hits(before))-risks(before))
        peak=after['report']['physicalContactPeak'];old_peak=before['report']['physicalContactPeak']
        if peak>old_peak:
            used=[a for a in after.get('ergonomicCandidateAudit',[]) if a.get('usedInPlan')]
            self.assertTrue(used)
            self.assertTrue(all(a['ergonomicCost']<a['twoIndexCost'] and all(v['passed'] for v in a['phaseVariants']) for a in used))
            certs={c['id']:c for c in after['fingerPolicy']['certificates']}
            self.assertLessEqual(peak,max(certs[a['certificateId']]['minimumDistinctFingers'] for a in used))
            self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        else:self.assertLessEqual(peak,old_peak)
        self.assertFalse(any(e['rule']=='E005' for e in after['report']['issues']))
        return before,after

    def test_periodic_visits_extend_tail_and_preserve_hold(self):
        text=chart('hold(0,1800,1);arc(0,1700,0,0,s,1,1,0,none,false);')
        h=next(o for o in engine('judgment',text)['objects'] if o['kind']=='hold')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1500,h['point'],h['id'])])
        before,after=self.assert_window_ledger(text,seed)
        self.assertFalse(after['report']['issues'])
        self.assertGreater(after['contacts'][0]['endMs'],1500)
        proofs=[w for w in after['continuityRepairAudit'] if w.get('method')=='UnifiedWindowPeriodicVisitsAndPolylineReturn' and w.get('status')=='replay-admissible']
        self.assertTrue(proofs)
        self.assertTrue(all(len(w['phaseVariants'])==9 and all(v['passed'] for v in w['phaseVariants']) for w in proofs))

    def test_arc_return_preserves_neighbor_ground_hold_margin(self):
        text=chart('hold(0,1800,1);hold(0,1800,2);arc(0,1700,.75,.75,s,1,1,0,none,false);')
        holds=[o for o in engine('judgment',text)['objects'] if o['kind']=='hold']
        seed=dict(format='execution-plan/2',contacts=[contact(i,f,0,1800,h['point'],h['id']) for i,(f,h) in enumerate(zip(('L.index','R.index'),holds))])
        before,after=self.assert_window_ledger(text,seed)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))

    def test_constant_short_arc_region_with_real_down_predecessor(self):
        text=chart('(0,1);hold(100,700,1);'+''.join(
            f'arc({100+i*50},{138+i*50},{.1 if i%2==0 else .4},{.1 if i%2==0 else .4},s,1,1,0,none,false);' for i in range(6)))
        objects=engine('judgment',text)['objects'];tap=next(o for o in objects if o['kind']=='tap');hold=next(o for o in objects if o['kind']=='hold')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,90,tap['point'],tap['id']),contact(1,'L.index',91,700,hold['point'])])
        before,after=self.assert_window_ledger(text,seed)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
        self.assertTrue(any(c['pressSource']==tap['id'] and c['startMs']==0 for c in after['contacts']))

    def test_tail_extension_stops_before_next_same_finger_real_down(self):
        text=chart('hold(0,1800,1);arc(0,1700,0,0,s,1,1,0,none,false);(1700,4);')
        objects=engine('judgment',text)['objects'];hold=next(o for o in objects if o['kind']=='hold');tap=next(o for o in objects if o['kind']=='tap')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1500,hold['point'],hold['id']),contact(1,'L.index',1700,1708,tap['point'],tap['id'])])
        before,after=self.assert_window_ledger(text,seed)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
        ordered=sorted((c for c in after['contacts'] if c['finger']=='L.index'),key=lambda c:c['startMs'])
        self.assertTrue(all(a['endMs']<=b['startMs'] for a,b in zip(ordered,ordered[1:])))

    def test_touch_priority_short_contact_resolves_with_nine_replays(self):
        text=chart('(0,1);arc(100,100,-.2,-.2,s,1,1,0,none,true)[arctap(100)];'
                   'arc(100,100,.2,.2,s,1,1,0,none,true)[arctap(100)];'
                   'arc(101,1101,0,0,s,1,1,0,none,false);')
        objects=engine('judgment',text)['objects']
        skies=[o for o in objects if o['kind']=='sky']
        tap=next(o for o in objects if o['kind']=='tap')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',100,1200,skies[0]['point'],skies[0]['id']),
            contact(1,'R.index',100,108,skies[1]['point'],skies[1]['id']),
            contact(2,'R.index',0,8,tap['point'],tap['id'])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertEqual(before['report']['timelineAudit']['ambiguities'][0]['kind'],'simultaneous-touch-priority')
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['issues'])
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},
                             {h['judgment'] for h in after['report']['judgmentHits']})
        proof=next(w for w in after['continuityRepairAudit'] if w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(w['passed'] for w in proof['phaseVariants']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_hit_free_gap_split_recovers_tap_without_auxiliary(self):
        text=chart('arc(0,400,0,0,s,1,1,0,none,false);(650,1);'
                   'arc(900,1500,0,0,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1600,[0,550/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='E001' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        self.assertTrue(all(c['finger'] in ('L.index','R.index') for c in after['contacts']))
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},
                             {h['judgment'] for h in after['report']['judgmentHits']})
        proof=next(w for w in after['continuityRepairAudit'] if w['method']=='hit-free-discrete-gap-split' and w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(w['passed'] for w in proof['phaseVariants']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_protected_refresh_uses_geometry_without_declarations(self):
        text,_,seed=self.stale_owner_plan()
        seed['contacts'][1]['sources']=[]
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        proof=next(w for w in after['protectedRefreshAudit'] if w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)

    def test_adjacent_no_press_seam_preserves_full_ledger(self):
        text=chart('arc(0,100,0,.2,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',99,113,[.2,550/850]),
            contact(1,'L.index',114,200,[1,550/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertFalse(any(e['rule']=='T003' for e in after['report']['issues']))
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} <=
                        {h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_successor_chain_cannot_truncate_later_discrete_inputs(self):
        text=chart('arc(0,100,0,0,s,1,1,0,none,false);'
                   'arc(105,900,0,0,s,1,1,0,none,false);'+
                   ''.join(f'({t},1);({t},4);' for t in range(1200,4200,200)))
        plan=engine('solve',text,settings=dict(beamWidth=4))
        source=engine('judgment',text)
        taps={o['id'] for o in source['objects'] if o['kind']=='tap'}
        actual={h['source'] for h in plan['report']['judgmentHits']}
        self.assertLessEqual(taps,actual)
        self.assertEqual(plan['report'],engine('check',text,plan=plan)['report'])

    def test_boundary_acquisition_keeps_every_existing_tick(self):
        for start,end in [(480,1600),(500,1600),(0,520)]:
            with self.subTest(start=start,end=end):
                text=chart('(0,1);arc(500,1500,.5,.5,s,.35,.35,0,none,false);'
                           'arc(500,1500,.5,.5,s,.85,.85,1,none,false);')
                source=engine('judgment',text);tap=next(o for o in source['objects'] if o['kind']=='tap')
                cs=[contact(0,'L.index',start,end,[.5,(100+.35*450)/850]),
                    contact(1,'R.index',0,8,tap['point'],tap['id'])]
                seed=dict(format='execution-plan/2',contacts=cs)
                before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
                self.assertTrue(before['report']['timelineAudit']['ambiguities'])
                self.assertFalse(after['report']['timelineAudit']['ambiguities'])
                self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} <=
                                {h['judgment'] for h in after['report']['judgmentHits']})
                self.assertLessEqual(after['report']['counts']['risk'],before['report']['counts']['risk'])
                self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_stationary_shortcut_can_extend_a_no_required_down_start(self):
        text=chart('arc(0,100,0,.2,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',99,200,[.2,550/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertFalse(any(e['rule']=='T003' for e in after['report']['issues']))
        self.assertLess(after['contacts'][0]['startMs'],99)
        proof=next(w for w in after['continuityRepairAudit'] if w['method'] in ('shared-margin-start-extension','t003-stationary-to-tracking') and w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_ambiguity_gap_does_not_discard_later_hold_or_opening_input(self):
        text=chart('(0,2);arc(500,929,.49,0,so,1,1,0,none,false);'
                   'arc(500,929,.51,1,so,1,1,1,none,false);hold(1500,2500,2);',bpm=70)
        source=engine('judgment',text);tap=next(o for o in source['objects'] if o['kind']=='tap')
        path=[dict(timeMs=t,point=p) for t,p in [(0,tap['point']),(8,tap['point']),
             (500,[.5,550/850]),(929,[.5,550/850]),(1500,tap['point']),(2500,tap['point'])]]
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,2500,tap['point'],tap['id'],path)])
        import os,json,tempfile
        from pathlib import Path
        from unittest.mock import patch
        from arcaea.app.pipeline import configuration,rule_definitions
        # Isolate the presence operator by disabling the competing geometric
        # proposal family; all judgment, dye and margin laws stay identical.
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);decks=rule_definitions()
            decks['execution.json']['search']['replayRepair']['exclusiveAcquisition']['enabled']=False
            for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
            profile=folder/'profile.json';profile.write_text(json.dumps(dict(configuration(),rules=str(folder))))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(profile)):
                before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertTrue(after['report']['timelineAudit']['ambiguities'])
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} <=
                        {h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['contacts'][0]['pressSource'],tap['id'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_owner_release_preserves_independent_physical_input_ledger(self):
        for mirror in (False,True):
            text,_,seed=self.stale_owner_plan(mirror=mirror)
            before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
            inputs=lambda p:{e['source'] for e in p['report']['timelineAudit']['physicalInputConsumptions']}
            self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
            self.assertLessEqual(inputs(before),inputs(after))
            self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def stale_owner_plan(self,protection=True,hold_start=700,mirror=False,shift=0,reverse=False):
        x,y=(1,0) if mirror else (0,1);lane=4 if mirror else 1
        notes=[f'({shift},{lane});',f'arc({shift+100},{shift+(500 if protection else 2000)},{x},{x},s,1,1,1,none,false);',
               f'hold({shift+hold_start},{shift+2000},{lane});',f'arc({shift+1000},{shift+1600},{y},{y},s,1,1,1,none,false);']
        text=chart(''.join(reversed(notes) if reverse else notes));s=engine('judgment',text);origin=s['timeOriginMs']
        tap=next(o['id'] for o in s['objects'] if o['kind']=='tap');ground=1.25 if mirror else -.25
        path=[dict(timeMs=shift+t-origin,point=p) for t,p in [(0,[ground,0]),(8,[ground,0]),(100,[x,550/850]),(500,[x,550/850]),(700,[ground,0]),(2000,[ground,0])]]
        a=contact(0,'R.index' if mirror else 'L.index',shift-origin,shift+2000-origin,path[0]['point'],tap,path)
        a['sources']=[o['id'] for o in s['objects'] if o['kind']!='arc' or o['timeMs']==shift+100-origin]
        b=contact(1,'L.index' if mirror else 'R.index',shift+1000-origin,shift+1600-origin,[y,550/850]);b['sources']=[o['id'] for o in s['objects'] if o['kind']=='arc' and o['timeMs']==shift+1000-origin]
        return text,s,dict(format='execution-plan/2',contacts=[a,b])

    def test_exclusive_uncolored_acquisition_preserves_inputs_and_all_phase_hits(self):
        notes='(0,1);(1,4);arc(500,1500,.5,.5,s,.35,.35,0,none,false);arc(500,1500,.5,.5,s,.85,.85,1,none,false);'
        text=chart(notes);source=engine('judgment',text)
        taps=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['timeMs'])
        cs=[contact(0,'L.index',0,1600,taps[0]['point'],taps[0]['id'],
            [dict(timeMs=0,point=taps[0]['point']),dict(timeMs=500,point=[.5,(100+.35*450)/850]),dict(timeMs=1600,point=[.5,(100+.35*450)/850])]),
            contact(1,'R.index',1,1600,taps[1]['point'],taps[1]['id'])]
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']}<={h['judgment'] for h in after['report']['judgmentHits']})
        for c in cs:
            prefix=next(d for d in after['contacts'] if d['id']==c['id'])
            self.assertEqual((prefix['finger'],prefix['startMs'],prefix['pressSource']),(c['finger'],c['startMs'],c['pressSource']))
            self.assertGreaterEqual(prefix['endMs'],c['startMs']+8)
        witness=next(x for x in after['exclusiveAcquisitionAudit']+after['continuityRepairAudit'] if x['status']=='replay-admissible')
        self.assertIn(len(witness['phaseVariants']),(9,81))
        self.assertTrue(all(x.get('preservesLedgerAndMargins',x.get('passed',False)) for x in witness['phaseVariants']))
        self.assertEqual(engine('check',text,plan=after)['report'],after['report'])

    def test_shared_arc_entry_tracks_interior_without_losing_ground_hold(self):
        text=chart('(0,2);arc(351,469,1,1,s,1,1,0,none,false);'
            'arc(469,586,1,0,s,1,1,0,none,false);hold(586,821,2);'
            'arc(586,821,0,0,s,1,1,0,none,false);',bpm=128)
        source=engine('judgment',text);tap=next(o['id'] for o in source['objects'] if o['kind']=='tap')
        path=[dict(timeMs=t,point=p) for t,p in [(0,[.25,0]),(8,[.25,0]),(351,[1,550/850]),
            (469,[1,550/850]),(586,[0,550/850]),(600,[.25,0]),(821,[.25,0])]]
        c=contact(0,'L.index',0,821,path[0]['point'],tap,path)
        c['sources']=[o['id'] for o in source['objects']]
        seed=dict(format='execution-plan/2',contacts=[c])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertFalse(any(e['rule']=='T003' for e in after['report']['issues']))
        self.assertTrue(any(r['method'] in ('shared-margin-tracking','t003-centre-tracking') for r in after['replayRepairs']))
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']}<={h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report']['counts']['risk'],0)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_shared_tail_redistributes_with_nine_independent_replays(self):
        text=chart('(0,2);(250,4);(503,1);arc(100,500,0,0,s,1,1,0,none,false);arc(500,800,0,.5,s,1,1,0,none,false);')
        source=engine('judgment',text);taps={o['timeMs']:o for o in source['objects'] if o['kind']=='tap'}
        a=contact(0,'L.index',0,502,taps[0]['point'],taps[0]['id'],[dict(timeMs=0,point=taps[0]['point']),dict(timeMs=8,point=taps[0]['point']),dict(timeMs=100,point=[0,550/850]),dict(timeMs=502,point=[0,550/850])]);a['sources']=[o['id'] for o in source['objects'] if o['kind']=='arc']
        cs=[a,contact(1,'R.index',250,258,taps[250]['point'],taps[250]['id']),contact(2,'L.index',503,511,taps[503]['point'],taps[503]['id'])]
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        witness=next(a for a in after['continuityRepairAudit'] if a['status']=='replay-admissible')
        self.assertIn(witness['method'],('next-down-redistribution','shared-margin-dedicated-split','t003-opposite-index-offload'))
        self.assertEqual(len(witness['phaseVariants']),9)
        self.assertTrue(all(v['passed'] for v in witness['phaseVariants']))
        self.assertEqual(next(c for c in after['contacts'] if c['id']=='c2')['pressSource'],taps[503]['id'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_exclusive_ingress_is_safe_when_mirrored(self):
        text=chart('(0,4);(1,1);arc(500,1500,.5,.5,s,.35,.35,0,none,false);arc(500,1500,.5,.5,s,.85,.85,1,none,false);')
        source=engine('judgment',text);taps=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['timeMs'])
        cs=[contact(0,'R.index',0,1600,taps[0]['point'],taps[0]['id'],
            [dict(timeMs=0,point=taps[0]['point']),dict(timeMs=500,point=[.5,(100+.35*450)/850]),dict(timeMs=1600,point=[.5,(100+.35*450)/850])]),
            contact(1,'L.index',1,1600,taps[1]['point'],taps[1]['id'])]
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        witness=next(a for a in after['exclusiveAcquisitionAudit']+after['continuityRepairAudit'] if a['status']=='replay-admissible')
        self.assertIn(len(witness['phaseVariants']),(9,81))
        self.assertTrue(all(v.get('preservesLedgerAndMargins',v.get('passed',False)) for v in witness['phaseVariants']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_dye_bridge_removes_unnecessary_up_without_inventing_protection(self):
        text=chart('arc(0,2500,0,0,s,1,1,0,none,false);')
        source=engine('judgment',text)
        cs=[contact(0,'L.index',-40,600,[0,550/850]),contact(1,'L.index',650,2500,[0,550/850])]
        for c in cs:c['sources']=[o['id'] for o in source['objects']]
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        witness=next(a for a in after['continuityRepairAudit'] if a['status']=='replay-admissible')
        self.assertIn(witness['method'],('continuous-dye-bridge','cooldown-hold-through','DutyLedgerCalendarSplice-press-migration','CarryOwnerAndMigratePacket-presence-tail','ContinuousOwnerFragmentedCalendarFusion'))
        self.assertEqual(len(witness['phaseVariants']),27 if witness['method'].startswith('DutyLedgerCalendarSplice') else 9)
        self.assertTrue(all(v['passed'] for v in witness['phaseVariants']))
        self.assertEqual(len(after['contacts']),1)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_margin_repair_does_not_waive_tail_only_sky_shortcut(self):
        text=chart('arc(0,100,0,0,s,1,1,0,none,false);arc(100,101,0,0,s,1,1,0,none,true)[arctap(100)];')
        source=engine('judgment',text);sky=next(o['id'] for o in source['objects'] if o['kind']=='sky')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',100,108,[0,550/850],sky)])
        after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='T003' for e in after['report']['issues']))
        self.assertFalse(any(r['method'].startswith('shared-margin-') for r in after['replayRepairs']))

    def test_more_than_four_independent_acquisitions_are_repaired(self):
        notes=[]
        for episode in range(6):
            t=episode*3000
            notes.extend([f'({t},1);({t+1},4);',
                f'arc({t+500},{t+1500},.5,.5,s,.35,.35,0,none,false);',
                f'arc({t+500},{t+1500},.5,.5,s,.85,.85,1,none,false);'])
        text=chart(''.join(notes));source=engine('judgment',text);cs=[]
        for episode in range(6):
            t=episode*3000
            taps=sorted((o for o in source['objects'] if o['kind']=='tap' and t<=o['timeMs']<t+2),key=lambda o:o['timeMs'])
            for side in range(2):
                start=t+side;point=taps[side]['point']
                path=[dict(timeMs=start,point=point)]
                if side==0:path.append(dict(timeMs=t+500,point=[.5,(100+.35*450)/850]))
                path.append(dict(timeMs=t+1600,point=path[-1]['point']))
                cs.append(contact(len(cs),('L.index','R.index')[side],start,t+1600,point,taps[side]['id'],path))
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertGreaterEqual(len(before['report']['timelineAudit']['ambiguities']),6)
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertGreater(len(after['replayRepairs']),4)
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']}<={h['judgment'] for h in after['report']['judgmentHits']})
        for c in cs:
            prefix=next(d for d in after['contacts'] if d['id']==c['id'])
            self.assertEqual((prefix['finger'],prefix['startMs'],prefix['pressSource']),(c['finger'],c['startMs'],c['pressSource']))
            self.assertGreaterEqual(prefix['endMs'],c['startMs']+8)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_protected_owner_refresh_frees_color_without_dropping_hold_or_down(self):
        text,source,seed=self.stale_owner_plan();before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertEqual(after['report']['counts'],dict(error=0,risk=0))
        self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments']))
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        step=next(r for r in after['replayRepairs'] if r['method']=='protected-owner-refresh');self.assertEqual(step['timingVariantsChecked'],9)
        witness=next(w for w in after['protectedRefreshAudit'] if w['status']=='replay-admissible')
        self.assertEqual(len(witness['phaseVariants']),9)
        self.assertTrue(all(v['preservesLedgerMarginsAndProtection'] for v in witness['phaseVariants']))
        self.assertEqual(witness['minimumPerturbedGapMs'],8)
        self.assertEqual(after['contacts'][0]['pressSource'],seed['contacts'][0]['pressSource'])
        self.assertEqual(after['contacts'][0]['path'][:3],seed['contacts'][0]['path'][:3])
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']}<={h['judgment'] for h in after['report']['judgmentHits']})
        self.assertTrue(any(e['kind']=='protected-up' and e['contact']=='c0' for e in after['report']['timelineAudit']['dye']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_protected_owner_refresh_requires_actual_available_protection(self):
        text,_,seed=self.stale_owner_plan(protection=False);after=engine('repair',text,plan=seed)
        self.assertFalse(any(r['method']=='protected-owner-refresh' for r in after['replayRepairs']))
        self.assertTrue(after['protectedRefreshAudit'])
        self.assertTrue(all(w['status']=='rejected' for w in after['protectedRefreshAudit']))

    def test_protected_owner_refresh_rejects_a_fragile_release_phase(self):
        text,_,seed=self.stale_owner_plan(hold_start=730);before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertEqual(before['report']['counts']['risk'],0)
        # Later entry candidates can repair this formerly fragile fixture.
        admitted=[w for w in after['protectedRefreshAudit'] if w['status']=='replay-admissible']
        self.assertTrue(admitted)
        self.assertTrue(all(len(w['phaseVariants'])==9 and all(v['preservesLedgerMarginsAndProtection'] for v in w['phaseVariants']) for w in admitted))
        self.assertEqual(after['report']['counts'],dict(error=0,risk=0))
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_protected_owner_refresh_mirror_shift_and_statement_order(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,_,seed=self.stale_owner_plan(**options);after=engine('repair',text,plan=seed)
            self.assertEqual(after['report']['counts'],dict(error=0,risk=0))
            self.assertTrue(any(r['method']=='protected-owner-refresh' for r in after['replayRepairs']))
            values.append(after['measurements']['cost']['total'])
        for value in values[1:]:self.assertAlmostEqual(value,values[0],places=8)

    def test_unrelated_tail_improvement_does_not_suppress_owner_refresh(self):
        text,_,seed=self.stale_owner_plan()
        text+='timing(3000,70,4);arc(4000,4429,.49,0,so,1,1,0,none,false);arc(4000,4429,.51,1,so,1,1,1,none,false);'
        source=engine('judgment',text);c=contact(2,'L.index',4020,4429,[.5,550/850]);c['sources']=[o['id'] for o in source['objects'] if o['kind']=='arc' and o['timeMs']==4000]
        seed['contacts'].append(c);before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['report']['counts'],dict(error=0,risk=0))
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments']))
        self.assertTrue(any(r['method']=='protected-owner-refresh' for r in after['replayRepairs']))
        self.assertTrue(any(r['method']=='post-score-tail-release' for r in after['replayRepairs']))

    def ordered_plan(self,episodes=1,mirror=False,shift=0,reverse=False,late_start=False):
        # Independent rising curves: one reaches the top twice as quickly.
        # Their boxes overlap when their centers cease being gray, so simply
        # following each center leaves the acquisition order unspecified.
        notes=[]
        for episode in range(episodes):
            t=shift+episode*3000;x0,x1=(1,0) if mirror else (0,1)
            if not late_start:notes.extend([f'({t},{4 if mirror else 1});',f'({t+1},{1 if mirror else 4});'])
            notes.extend([f'arc({t+1000},{t+1499},{x0},{x0},sisi,0,1,0,none,false);',
                          f'arc({t+1000},{t+1999},{x0},{x1},soso,0,1,1,none,false);'])
        text=chart(''.join(reversed(notes) if reverse else notes),bpm=180);source=engine('judgment',text);origin=source['timeOriginMs'];cs=[]
        for episode in range(episodes):
            t=shift+episode*3000
            for side,duration in ((0,1499),(1,1999)):
                finger=('R.index','L.index')[side] if mirror else ('L.index','R.index')[side]
                point=[(-.25,1.25)[side],0];point[0]=1-point[0] if mirror else point[0]
                tap=next((o['id'] for o in source['objects'] if o['kind']=='tap' and o['timeMs']==t+side-origin),None)
                start=t+(1100 if late_start else side)-origin;path=[]
                if not late_start:path=[dict(timeMs=start,point=point),dict(timeMs=start+8,point=point)]
                for raw in list(range(1100 if late_start else 1000,duration,5))+[duration]:
                    f=(raw-1000)/(duration-1000);ease=math.sin(f*math.pi/2) if side==0 else 1-math.cos(f*math.pi/2)
                    x=0 if side==0 else ease;p=[1-x if mirror else x,(1+4.5*ease)/8.5]
                    path.append(dict(timeMs=t+raw-origin,point=p))
                c=contact(len(cs),finger,start,t+duration-origin,path[0]['point'],tap,path)
                c['sources']=[o['id'] for o in source['objects'] if o['kind']=='arc' and o['timeMs']==t+1000-origin and o['geometry']['color']==side]+([tap] if tap else [])
                cs.append(c)
        return text,source,dict(format='execution-plan/2',contacts=cs)

    def test_ordered_reentry_retains_opening_downs_and_later_ticks(self):
        text,source,seed=self.ordered_plan();before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['report']['counts'],dict(error=0,risk=0))
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments']))
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        self.assertEqual(after['report']['physicalContactPeak'],2)
        witness=next(w for w in after['orderedReentryAudit']+after['continuityRepairAudit'] if w['status']=='replay-admissible')
        expected=9 if witness['method'].startswith('resolve-j010-exact') else 81
        self.assertEqual(len(witness['phaseVariants']),expected)
        self.assertEqual(len({tuple(v['shiftsMs']) for v in witness['phaseVariants']}),expected)
        self.assertTrue(all(v.get('preservesLedgerMarginsAndAcquisition',v.get('passed',False)) for v in witness['phaseVariants']))
        for old in seed['contacts']:
            prefix=next(c for c in after['contacts'] if c['id']==old['id'])
            self.assertEqual(prefix['pressSource'],old['pressSource'])
            self.assertEqual(prefix['path'][:2],old['path'][:2])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_ordered_reentry_continues_after_a_partial_repair(self):
        text,source,seed=self.ordered_plan(episodes=2);before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertGreaterEqual(len(before['report']['timelineAudit']['ambiguities']),2)
        self.assertEqual(after['report']['counts'],dict(error=0,risk=0))
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments']))
        self.assertEqual(sum(r['method'] in ('ordered-color-reentry','OrderAcquisitionWithYieldingPeer') or r['method'].startswith('resolve-j010-exact') for r in after['replayRepairs']),2)

    def test_ordered_reentry_mirror_shift_and_statement_order(self):
        values=[]
        for options in ({},{'mirror':True,'shift':1000},{'reverse':True}):
            text,_,seed=self.ordered_plan(**options);after=engine('repair',text,plan=seed)
            self.assertEqual(after['report']['counts'],dict(error=0,risk=0))
            self.assertFalse(after['report']['timelineAudit']['ambiguities'])
            self.assertTrue(after['orderedReentryAudit'] or any(w['status']=='replay-admissible' and (w['method'].startswith('resolve-j010-exact') or w['method']=='OrderAcquisitionWithYieldingPeer') for w in after['continuityRepairAudit']))
            values.append(after['measurements']['cost']['total'])
        for value in values[1:]:self.assertAlmostEqual(value,values[0],places=8)

    def test_ordered_reentry_requires_release_room(self):
        text,_,seed=self.ordered_plan(late_start=True);before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertEqual(before['report']['counts']['error'],0)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['orderedReentryAudit'])
        self.assertFalse(any(r['method']=='ordered-color-reentry' for r in after['replayRepairs']))

    def short_gray_plan(self,opening=False,missing=False,shift=0,mirror=False,reverse=False):
        a,b=(.51,.49) if mirror else (.49,.51);left,right=(1,0) if mirror else (0,1)
        notes=[f'arc({shift},{shift+429},{a},{left},so,1,1,0,none,false);',
               f'arc({shift},{shift+429},{b},{right},so,1,1,1,none,false);']
        if opening:notes.append(f'({shift},2);')
        if missing:notes.append(f'arc({shift+1000},{shift+2000},2,2,s,1,1,2,none,false);')
        text=chart(''.join(reversed(notes) if reverse else notes),bpm=70);source=engine('judgment',text)
        arcs=[o for o in source['objects'] if o['kind']=='arc' and o['geometry']['color'] in (0,1)]
        start=min(o['timeMs'] for o in arcs);end=max(o['endMs'] for o in arcs)
        tap=next((o['id'] for o in source['objects'] if o['kind']=='tap'),None)
        point=[.5,550/850]
        if opening:
            path=[dict(timeMs=t,point=p) for t,p in [(start,[.25,0]),(start+8,[.25,0]),(start+28,point),(end,point)]]
            c=contact(0,'L.index',start,end,[.25,0],tap,path)
        else:c=contact(0,'R.index' if mirror else 'L.index',start+20,end,point)
        c['sources']=[o['id'] for o in arcs]+([tap] if tap else [])
        return text,source,dict(format='execution-plan/2',contacts=[c])

    def test_post_score_release_removes_unused_tail_ambiguity(self):
        text,source,seed=self.short_gray_plan();before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertEqual(before['report']['status'],'valid')
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['report']['coverage'],1)
        self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments']))
        self.assertEqual(after['report']['counts']['risk'],0)
        step=next(r for r in after['replayRepairs'] if r['method']=='post-score-tail-release')
        self.assertEqual(step['timingVariantsChecked'],3)
        witness=next(w for w in after['postScoreReleaseAudit'] if w['status']=='replay-admissible')
        self.assertEqual({v['releaseShiftMs'] for v in witness['phaseVariants']},{-20,0,20})
        self.assertTrue(all(v['preservesLedgerAndMargins'] for v in witness['phaseVariants']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_post_score_release_keeps_the_opening_discrete_input(self):
        text,source,seed=self.short_gray_plan(opening=True);before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['contacts'][0]['pressSource'],seed['contacts'][0]['pressSource'])
        self.assertEqual(after['contacts'][0]['path'][:3],seed['contacts'][0]['path'][:3])
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} <= {h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments']))

    def test_later_actual_judgments_block_tail_truncation(self):
        text=chart('arc(0,1000,.49,.3,s,1,1,0,none,false);arc(0,1000,.51,.7,s,1,1,1,none,false);')
        source=engine('judgment',text);c=contact(0,'L.index',20,1000,[.5,550/850]);c['sources']=[o['id'] for o in source['objects']]
        seed=dict(format='execution-plan/2',contacts=[c]);before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        event=before['report']['timelineAudit']['ambiguities'][0]['timeMs']
        self.assertTrue(any(h['timeMs']>event for h in before['report']['judgmentHits']))
        self.assertFalse(any(r['method']=='post-score-tail-release' for r in after['replayRepairs']))
        self.assertTrue(any(w['status']=='not-proposed' for w in after['postScoreReleaseAudit']))
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} <= {h['judgment'] for h in after['report']['judgmentHits']})

    def test_tail_release_never_removes_later_missing_source_obligations(self):
        text,source,seed=self.short_gray_plan(missing=True);after=engine('repair',text,plan=seed)
        self.assertEqual(after['measurements']['sourceJudgments'],len(source['judgments']))
        later=next(o for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==2)
        required={j['id'] for j in source['judgments'] if j['source']==later['id']}
        actual={h['judgment'] for h in after['report']['judgmentHits'] if h['source']==later['id']}
        self.assertTrue(required)
        self.assertEqual(actual,required)
        self.assertTrue(any(c['id'].startswith('idle-window-') and later['id'] in c['sources'] for c in after['contacts']))
        self.assertEqual(after['report']['status'],'valid')
        self.assertEqual(after['report']['coverage'],1)
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(any(r['method']=='post-score-tail-release' for r in after['replayRepairs']))
        self.assertTrue(any(r['method']=='idle-window-recovery' for r in after['replayRepairs']))

    def test_tail_release_preserves_mirror_shift_and_statement_order(self):
        values=[]
        for options in ({},{'shift':1000,'mirror':True},{'reverse':True}):
            text,_,seed=self.short_gray_plan(**options);after=engine('repair',text,plan=seed)
            self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
            self.assertFalse(after['report']['timelineAudit']['ambiguities'])
            values.append((after['contacts'][0]['endMs'],after['measurements']['cost']['total']))
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)

    def test_empty_gap_reentry_releases_old_dye_and_preserves_opening_down(self):
        text=chart('(0,2);arc(200,1000,1,.25,s,1,1,0,none,false);arc(1200,1600,0,.25,s,1,1,1,none,false);')
        source=engine('judgment',text)
        tap=next(o['id'] for o in source['objects'] if o['kind']=='tap')
        c=contact(0,'R.index',0,1600,[.25,0],tap,[
            dict(timeMs=t,point=p) for t,p in [(0,[.25,0]),(200,[1,550/850]),
                (1000,[.25,550/850]),(1200,[0,550/850]),(1600,[.25,550/850])]])
        c['sources']=[o['id'] for o in source['objects']]
        plan=dict(format='execution-plan/2',contacts=[c]);before=engine('check',text,plan=plan)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        after=engine('repair',text,plan=plan)
        self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
        self.assertEqual(after['report']['coverage'],1)
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        self.assertEqual(after['report']['physicalContactPeak'],1)
        repair=next(r for r in after['replayRepairs'] if r['method'] in ('released-control-reentry','protected-owner-refresh','dye-episode-protected-release','wrong-acquire-avoidance'))
        self.assertEqual(repair['timingVariantsChecked'],9)
        self.assertEqual(sum(c['pressSource']==tap for c in after['contacts']),1)
        self.assertEqual(next(h['timeMs'] for h in after['report']['judgmentHits'] if h['source']==tap),0)
        for c in after['contacts']:
            expected=[dict(judgment=h['judgment'],timeMs=h['timeMs']) for h in after['report']['judgmentHits'] if h['contact']==c['id']]
            self.assertEqual(c['judgmentHits'],expected)
        self.assertEqual(engine('check',text,plan=after)['report'],after['report'])

    def test_reentry_does_not_cut_an_unfinished_contiguous_color(self):
        text=chart('arc(0,600,0,0,s,1,1,0,none,false);arc(600,1200,0,0,s,1,1,0,none,false);')
        source=engine('judgment',text)
        a=contact(0,'L.index',0,400,[0,550/850]);a['sources']=[o['id'] for o in source['objects']]
        b=contact(1,'R.index',620,1200,[0,550/850]);b['sources']=[source['objects'][-1]['id']]
        p=engine('repair',text,plan=dict(format='execution-plan/2',contacts=[a,b]))
        self.assertEqual(p['report']['status'],'valid')
        self.assertFalse(any(r['method']=='released-control-reentry' for r in p['replayRepairs']))

    def test_in_box_spreading_removes_reacquisition_order_ambiguity(self):
        notes='(0,1);(1,4);'
        notes+='arc(200,1200,0,.5,s,1,.5,0,none,false);arc(1200,2200,.5,.5,s,.5,0,0,none,false);'
        notes+='arc(200,1200,1,.5,s,1,.5,1,none,false);arc(1200,2200,.5,.5,s,.5,1,1,none,false);'
        text=chart(notes);source=engine('judgment',text)
        taps=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['timeMs'])
        paths=[[(0,[-.25,0]),(200,[0,550/850]),(1200,[.5,325/850]),(2200,[.5,100/850])],
               [(1,[1.25,0]),(200,[1,550/850]),(1200,[.5,325/850]),(2200,[.5,550/850])]]
        contacts=[]
        for i in (0,1):
            c=contact(i,('L.index','R.index')[i],i,2200,paths[i][0][1],taps[i]['id'],
                [dict(timeMs=t,point=p) for t,p in paths[i]])
            c['sources']=[o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==i]+[taps[i]['id']]
            contacts.append(c)
        plan=dict(format='execution-plan/2',contacts=contacts)
        before=engine('check',text,plan=plan);after=engine('repair',text,plan=plan)
        self.assertEqual(before['report']['status'],'valid',before['report']['issues'])
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['report']['coverage'],1)
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        self.assertTrue(any((r['method']=='reacquisition-spread' or r['method'].startswith('resolve-j010-exact')) and r['timingVariantsChecked']==9 for r in after['replayRepairs']))
        self.assertEqual([(c['startMs'],c['endMs'],c['pressSource']) for c in after['contacts']],
                         [(c['startMs'],c['endMs'],c['pressSource']) for c in contacts])

    def test_boundary_exclusive_entry_resolves_order_without_gray_release(self):
        text=chart('arc(0,1000,.5,.5,s,.35,.35,0,none,false);arc(0,1000,.5,.5,s,.85,.85,1,none,false);')
        cs=[contact(0,'L.index',0,1000,[.5,(100+.35*450)/850]),
            contact(1,'R.index',1,1000,[.5,(100+.85*450)/850])]
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);p=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(p['report']['timelineAudit']['ambiguities'])
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} <= {h['judgment'] for h in p['report']['judgmentHits']})
        self.assertFalse(any(r['method']=='reacquisition-spread' for r in p['replayRepairs']))
        proof=next(w for w in p['exclusiveAcquisitionAudit'] if w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(v['preservesLedgerAndMargins'] for v in proof['phaseVariants']))
        self.assertEqual(p['report'],engine('check',text,plan=p)['report'])

    def test_mid_episode_reacquisition_exchange_preserves_both_opening_downs(self):
        notes='(0,1);(1,4);(2400,1);'
        notes+='arc(200,1200,0,.5,s,1,.5,0,none,false);arc(1200,2200,.5,.5,s,.5,1,0,none,false);'
        notes+='arc(200,1190,1,.5,s,1,.5,1,none,false);arc(1190,2200,.5,.5,s,.5,0,1,none,false);'
        text=chart(notes);source=engine('judgment',text)
        taps=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['timeMs'])
        blue=[o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==0]
        pink=[o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==1]
        a=contact(0,'L.index',0,2200,[-.25,0],taps[0]['id'],[
            dict(timeMs=0,point=[-.25,0]),dict(timeMs=200,point=[0,550/850]),
            dict(timeMs=1200,point=[.5,325/850]),dict(timeMs=2200,point=[.5,550/850])])
        b=contact(1,'R.index',1,2200,[1.25,0],taps[1]['id'],[
            dict(timeMs=1,point=[1.25,0]),dict(timeMs=200,point=[1,550/850]),
            dict(timeMs=1190,point=[.5,325/850]),dict(timeMs=2200,point=[.5,100/850])])
        a['sources']=blue+[taps[0]['id']];b['sources']=pink+[taps[1]['id']]
        later=contact(2,'L.index',2400,2408,[-.25,0],taps[2]['id'])
        plan=dict(format='execution-plan/2',contacts=[a,b,later])
        before=engine('check',text,plan=plan);after=engine('repair',text,plan=plan)
        self.assertLess(before['report']['coverage'],1)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
        self.assertEqual(after['report']['coverage'],1)
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        self.assertTrue(any(e['method'] in ('existing-contact-suffix-exchange','dye-episode-suffix-swap','wrong-acquire-avoidance') for e in after['replayRepairs']))
        hits={h['source']:h for h in after['report']['judgmentHits']}
        self.assertEqual(hits[taps[0]['id']]['timeMs'],0)
        self.assertEqual(hits[taps[1]['id']]['timeMs'],1)
        self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments']))
        self.assertEqual(after['report']['physicalContactPeak'],2)

    def test_stitch_carries_color_through_a_needless_up(self):
        text=chart('arc(0,600,0,0,s,1,1,0,none,false);arc(600,1200,0,0,s,1,1,0,none,false);')
        s=engine('judgment',text);ids=[o['id'] for o in s['objects']]
        a=contact(0,'R.index',0,400,[0,550/850]);a['sources']=[ids[0]]
        b=contact(1,'L.index',620,1200,[0,550/850]);b['sources']=[ids[1]]
        plan=dict(format='execution-plan/2',contacts=[a,b]);before=engine('check',text,plan=plan)
        self.assertEqual(before['report']['status'],'unresolved')
        after=engine('repair',text,plan=plan)
        self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
        self.assertEqual(after['report']['coverage'],1)
        self.assertEqual(len(after['contacts']),1)
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        self.assertTrue(after['replayRepairs'])
        old={h['judgment'] for h in before['report']['judgmentHits']}
        new={h['judgment'] for h in after['report']['judgmentHits']}
        self.assertLessEqual(old,new)
        self.assertEqual(len(new),len(s['judgments']))

    def test_suffix_exchange_keeps_blue_on_the_owner_and_moves_hold(self):
        text=chart('arc(0,999,0,0,s,1,1,0,none,false);hold(1000,2000,4);arc(1000,2000,0,0,s,1,1,0,none,false);')
        s=engine('judgment',text)
        first=next(o['id'] for o in s['objects'] if o['kind']=='arc' and o['timeMs']==0)
        later=next(o['id'] for o in s['objects'] if o['kind']=='arc' and o['timeMs']==1000)
        hold=next(o['id'] for o in s['objects'] if o['kind']=='hold')
        path=[dict(timeMs=0,point=[0,550/850]),dict(timeMs=1000,point=[0,550/850]),dict(timeMs=1020,point=[1.25,0]),dict(timeMs=2000,point=[1.25,0])]
        a=contact(0,'L.index',0,2000,[0,550/850],path=path);a['sources']=[first,hold]
        b=contact(1,'R.index',1000,2000,[0,550/850]);b['sources']=[later]
        plan=dict(format='execution-plan/2',contacts=[a,b]);before=engine('check',text,plan=plan)
        self.assertLess(before['report']['coverage'],1)
        after=engine('repair',text,plan=plan)
        self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
        self.assertEqual(after['report']['coverage'],1)
        self.assertEqual(after['report']['physicalContactPeak'],2)
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        self.assertTrue(any(h['method']=='joint-suffix-exchange' for h in after['replayRepairs']))
        contacts={c['id']:c for c in after['contacts']}
        for hit in after['report']['judgmentHits']:
            self.assertEqual(contacts[hit['contact']]['finger'],'R.index' if hit['source']==hold else 'L.index')

    def test_suffix_exchange_also_moves_subsequent_downs_to_the_free_index(self):
        text=chart('arc(0,999,0,0,s,1,1,0,none,false);hold(1000,1600,4);arc(1000,2000,0,0,s,1,1,0,none,false);(1600,2);')
        s=engine('judgment',text)
        first=next(o['id'] for o in s['objects'] if o['kind']=='arc' and o['timeMs']==0)
        later=next(o['id'] for o in s['objects'] if o['kind']=='arc' and o['timeMs']==1000)
        hold=next(o['id'] for o in s['objects'] if o['kind']=='hold')
        tap=next(o['id'] for o in s['objects'] if o['kind']=='tap')
        path=[dict(timeMs=0,point=[0,550/850]),dict(timeMs=1000,point=[0,550/850]),dict(timeMs=1020,point=[1.25,0]),dict(timeMs=1500,point=[1.25,0])]
        a=contact(0,'L.index',0,1500,[0,550/850],path=path);a['sources']=[first,hold]
        b=contact(1,'R.index',1000,2000,[0,550/850]);b['sources']=[later]
        down=contact(2,'L.index',1600,1608,[.25,0],tap)
        plan=dict(format='execution-plan/2',contacts=[a,b,down])
        before=engine('check',text,plan=plan);after=engine('repair',text,plan=plan)
        self.assertLess(before['report']['coverage'],1)
        self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
        self.assertEqual(after['report']['coverage'],1)
        contacts={c['id']:c for c in after['contacts']}
        hit=next(h for h in after['report']['judgmentHits'] if h['source']==tap)
        self.assertEqual(contacts[hit['contact']]['finger'],'R.index')


class RoundThreeRepairTest(unittest.TestCase):
    def test_certified_extra_is_frozen_during_occupied_detour(self):
        from tests.execution.test_legalize import LocalLegalizationTest
        text,source,seed=LocalLegalizationTest().fixture(certified_extra=True)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        extras=lambda p:[c for c in p['contacts'] if c['finger'] not in ('L.index','R.index')]
        self.assertTrue(before['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual(extras(seed),extras(after))
        self.assertEqual(before['fingerPolicy']['extraEpisodes'],after['fingerPolicy']['extraEpisodes'])
        self.assertGreater(len(after['report']['judgmentHits']),len(before['report']['judgmentHits']))
        proof=next(a for a in after['continuityRepairAudit'] if a['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_idle_recovery_budget_resets_across_progressing_rounds(self):
        text=chart('(0,1);(1,4);'+''.join(f'hold({400+i*1400},{1000+i*1400},2);' for i in range(6)))
        source=engine('judgment',text)
        taps=[o for o in source['objects'] if o['kind']=='tap']
        seed=dict(format='execution-plan/2',contacts=[contact(i,'L.index' if i==0 else 'R.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate(taps)])
        after=engine('repair',text,plan=seed)
        steps=[r for r in after['replayRepairs'] if r['method']=='idle-window-recovery']
        self.assertGreater(len(steps),3)
        self.assertEqual(after['report']['status'],'valid')
        for proof in after['idleWindowRecoveryAudit']:
            if proof['status']=='replay-admissible':
                self.assertEqual(len(proof['phaseVariants']),9)
                self.assertTrue(all(v['preservesLedgerAndMargins'] for v in proof['phaseVariants']))

    def test_missing_discrete_downs_recover_in_multiple_rounds(self):
        from tests.execution.test_discrete_recovery import DiscreteRecoveryTest
        text,source,seed=DiscreteRecoveryTest().fixture()
        text+='arc(11200,11201,.25,.25,s,0,0,0,none,designant)[arctap(11200)];'
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertEqual(after['report']['status'],'valid')
        self.assertEqual(sum(r['method']=='missing-discrete-down' for r in after['replayRepairs']),1)
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']}<={h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_crossed_boundary_splits_only_the_opposite_index_interior(self):
        text=chart('(0,2);(250,4);(503,1);arc(100,500,0,0,s,1,1,0,none,false);arc(500,800,0,.5,s,1,1,0,none,false);')
        source=engine('judgment',text);taps={o['timeMs']:o for o in source['objects'] if o['kind']=='tap'}
        a=contact(0,'L.index',0,502,taps[0]['point'],taps[0]['id'],[dict(timeMs=0,point=taps[0]['point']),dict(timeMs=8,point=taps[0]['point']),dict(timeMs=100,point=[0,550/850]),dict(timeMs=502,point=[0,550/850])])
        a['sources']=[o['id'] for o in source['objects'] if o['kind']=='arc']
        b=contact(1,'R.index',250,900,taps[250]['point'],taps[250]['id'])
        seed=dict(format='execution-plan/2',contacts=[a,b,contact(2,'L.index',503,511,taps[503]['point'],taps[503]['id'])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        proof=next(w for w in after['continuityRepairAudit'] if w['status']=='replay-admissible' and w['method']=='crossed-boundary-split-swap')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))
        self.assertFalse(after['report']['issues'])
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']}<={h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_early_continuous_down_does_not_consume_a_later_sky(self):
        text=chart('arc(0,1000,.5,.5,s,.5,.5,0,none,false);arc(100,101,.5,.5,s,1,1,1,none,true)[arctap(100)];')
        source=engine('judgment',text);sky=next(o for o in source['objects'] if o['kind']=='sky')
        a=contact(0,'R.index',0,1000,[.5,.444]);a['sources']=[o['id'] for o in source['objects'] if o['kind']=='arc']
        b=contact(1,'L.index',100,108,sky['point']);b['sources']=[sky['id']]
        seed=dict(format='execution-plan/2',contacts=[a,b]);before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='J006' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        proof=next(w for w in after['continuityRepairAudit'] if w['status']=='replay-admissible' and w['method']=='avoid-premature-discrete-consumption')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

class LocalWindowReplanTest(unittest.TestCase):
    def recovered_risk_fixture(self, existing_hit=False):
        text=chart('(0,1);arc(500,501,0,0,s,1,1,0,none,false);'
                   'arc(500,501,.42,.42,s,1,1,0,none,false);'
                   'arc(500,1000,1,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',100,1200,[0,550/850] if existing_hit else [0,-.4]),
            contact(1,'R.index',100,1200,[1,550/850]),
            contact(2,'L.index',0,8,[-.25,0],'object-0')])
        return text,seed

    def test_tier_two_recovers_missing_hits_with_unavoidable_spatial_warning(self):
        text,seed=self.recovered_risk_fixture()
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assertTrue(after['report']['warnings'])
        old={h['judgment'] for h in before['report']['judgmentHits']}
        self.assertTrue(all(w['judgment'] not in old for w in after['report']['warnings']))
        proof=next(w for w in after['localWindowReplanAudit'] if w['accepted'])
        self.assertEqual(proof['riskTier'],2)
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_tier_two_cannot_add_warning_to_previously_clean_hit(self):
        text,seed=self.recovered_risk_fixture(existing_hit=True)
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertFalse(before['report']['warnings'])
        self.assertFalse(after['report']['warnings'])
        self.assertEqual(after['report']['judgmentHits'],before['report']['judgmentHits'])
        self.assertEqual(len(after['report']['issues']),1)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_tier_one_prefers_padded_zero_warning_recovery(self):
        from tests.execution.test_recovery import IdleWindowRecoveryTest
        text,_,seed=IdleWindowRecoveryTest().fixture(thin=True)
        after=engine('repair',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assertFalse(after['report']['warnings'])
        self.assertTrue(any(w.get('riskTier')==1 for w in after['localWindowReplanAudit'] if w['accepted']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_dual_contact_simultaneous_spread_replays_all_four_clocks(self):
        text=chart('(0,1);arc(500,1500,.5,.5,s,.35,.35,0,none,false);'
                   'arc(500,1500,.5,.5,s,.85,.85,1,none,false);')
        point=[.5,(100+.35*450)/850]
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',100,1700,point),contact(1,'R.index',100,1700,point),
            contact(2,'L.index',0,8,[-.25,0],'object-0')])
        import os,json,tempfile
        from pathlib import Path
        from unittest.mock import patch
        from arcaea.app.pipeline import configuration,rule_definitions
        # Isolate the dual-contact operator; all physics and replay guards stay fixed.
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);decks=rule_definitions()
            decks['execution.json']['search']['replayRepair']['singleContactExactJ010']=False
            for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
            profile=folder/'profile.json';profile.write_text(json.dumps(dict(configuration(),rules=str(folder))))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(profile)):
                before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertEqual(len(before['report']['timelineAudit']['ambiguities']),2)
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['issues'])
        self.assert_preserved(before,after)
        proof=next(w for w in after['continuityRepairAudit'] if w['method'] in ('resolve-j010-exact-dual-spread','resolve-j010-exact-moving-exclusive','OrderAcquisitionWithYieldingPeer') and w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),81)
        self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def assert_preserved(self, before, after):
        a,b=before['report'],after['report']
        self.assertLessEqual({h['judgment'] for h in a['judgmentHits']},
                             {h['judgment'] for h in b['judgmentHits']})
        self.assertLessEqual({h['source'] for h in a['timelineAudit']['physicalInputConsumptions']},
                             {h['source'] for h in b['timelineAudit']['physicalInputConsumptions']})
        self.assertLessEqual(b['physicalContactPeak'],a['physicalContactPeak'])
        self.assertLessEqual({(e['rule'],tuple(e['sources'])) for e in b['issues']},
                             {(e['rule'],tuple(e['sources'])) for e in a['issues']})
        risks=lambda r:{w['judgment'] for w in r['warnings'] if w['rule']=='T002'}
        self.assertLessEqual(risks(b),risks(a))
        extras=lambda p:[c for c in p['contacts'] if c['finger'] not in ('L.index','R.index')]
        self.assertEqual(extras(before),extras(after))

    def test_local_window_wrong_owner_preserves_outer_input(self):
        text,_,seed=TrackRepairTest().stale_owner_plan()
        before=engine('check',text,plan=seed)
        after=engine('window-replan',text,plan=seed)
        self.assert_preserved(before,after)
        self.assertFalse(after['report']['issues'])
        self.assertTrue(any(w['accepted'] for w in after['localWindowReplanAudit']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_local_window_hold_tick_interleaving(self):
        text=chart('hold(0,1000,1);arc(160,200,0,0,s,1,1,0,none,false);'
                   'arc(160,200,1,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[-.25,0]),
                  contact(1,'R.index',0,1000,[1.25,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assert_preserved(before,after)
        self.assertFalse(after['report']['issues'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_local_window_cross_color_stationary_ambiguity(self):
        text=chart('arc(500,1500,.5,.5,s,.35,.35,0,none,false);'
                   'arc(500,1500,.5,.5,s,.85,.85,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,1700,[.5,(100+.35*450)/850]),
            contact(1,'R.index',0,1700,[.5,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assert_preserved(before,after)
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_fresh_solver_retains_unfinished_arc_owner(self):
        text=chart('arc(0,1000,0,0,s,1,1,0,none,false);'
                   'arc(1100,1800,1,1,s,1,1,0,none,false);(850,1);')
        after=engine('solve',text,settings=dict(beamWidth=12))
        self.assertFalse([e for e in after['report']['issues'] if e['rule']=='E006'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_frozen_extra_ledgers_ignore_contact_array_order_only(self):
        from tests.execution.test_legalize import LocalLegalizationTest
        text,_,seed=LocalLegalizationTest().fixture(certified_extra=True)
        text+='(10000,1);(10000,2);(10000,4);'
        source=engine('judgment',text)
        for o in source['objects']:
            if o['kind']=='tap' and o['timeMs']==10000:
                finger='L.thumb' if o['point'][0]<0 else 'L.index' if o['point'][0]<.5 else 'R.index'
                seed['contacts'].append(contact(len(seed['contacts']),finger,10000,10008,o['point'],o['id']))
        seed['contacts'].reverse()
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertTrue(before['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
        extras=lambda p:{c['id']:c for c in p['contacts'] if c['finger'] not in ('L.index','R.index')}
        self.assertEqual(extras(before),extras(after))
        ids=set(extras(before))
        rows=lambda p,field:sorted((h for h in p['report'][field] if h['contact'] in ids),key=lambda h:h['judgment'])
        self.assertEqual(rows(before,'judgmentHits'),rows(after,'judgmentHits'))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_local_window_freezes_certified_extra_contacts(self):
        from tests.execution.test_legalize import LocalLegalizationTest
        text,_,seed=LocalLegalizationTest().fixture(certified_extra=True)
        before=engine('check',text,plan=seed)
        self.assertTrue(before['fingerPolicy']['fingerScopeSupported'])
        extras=[c for c in before['contacts'] if c['finger'] not in ('L.index','R.index')]
        self.assertTrue(extras)
        after=engine('window-replan',text,plan=seed)
        self.assert_preserved(before,after)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_lns_connected_same_color_chain_is_one_contact(self):
        text=chart(''.join(f'arc({i*200},{(i+1)*200},{i/10},{(i+1)/10},s,1,1,0,none,false);' for i in range(10)))
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',-100,2200,[-.5,0]),contact(1,'R.index',-100,2200,[1.5,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assert_preserved(before,after)
        self.assertFalse(after['report']['issues'])
        self.assertTrue(any(len(c['sources'])==10 for c in after['contacts']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_lns_cross_boundary_controller_keeps_seam_down(self):
        text=chart('arc(0,9000,0,0,s,1,1,0,none,false);arc(3000,3400,1,1,s,1,1,1,none,false);')
        a=contact(0,'L.index',-100,9200,[0,550/850])
        seed=dict(format='execution-plan/2',contacts=[a,contact(1,'R.index',-100,9200,[1.5,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assert_preserved(before,after)
        self.assertFalse(after['report']['issues'])
        self.assertTrue(any(c['finger']=='L.index' and c['startMs']==-100 and c['endMs']==9200 for c in after['contacts']))
        self.assertFalse(any(e['kind']=='cooldown-start' and 2500<e['timeMs']<4000 for e in after['report']['timelineAudit']['dye']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_lns_single_color_stagger_resolves_simultaneous_entry(self):
        text=chart('arc(500,1400,.5,0,s,.5,1,0,none,false);arc(500,1400,.5,1,s,.5,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',460,1500,[.5,325/850]),contact(1,'R.index',460,1500,[.5,325/850])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assert_preserved(before,after)
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_repair_deadline_keeps_last_verified_plan(self):
        import os,tempfile
        from pathlib import Path
        from unittest.mock import patch
        from arcaea.app.pipeline import configuration,rule_definitions
        from arcaea.common import json_codec as json
        text=chart('arc(0,1000,0,0,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',-100,1200,[-.5,0])])
        before=engine('check',text,plan=seed)
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);decks=rule_definitions()
            decks['execution.json']['search']['replayRepair']['maximumSeconds']=0
            for name,deck in decks.items():(root/name).write_text(json.dumps(deck))
            config=configuration();config['rules']=str(root);profile=root/'profile.json';profile.write_text(json.dumps(config))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(profile)):
                after=engine('repair',text,plan=before)
        self.assertTrue(after['repairBudgetExhausted'])
        self.assertEqual(after['contacts'],before['contacts'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

class RoundEightRepairTest(unittest.TestCase):
    def assert_ledger(self, before, after, text):
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},
                             {h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_wrong_color_protected_controller_target_idle(self):
        text=chart('arc(100,500,0,0,s,1,1,1,none,false);arc(1000,1600,1,1,s,1,1,0,none,false);')
        path=[dict(timeMs=t,point=p) for t,p in [(0,[0,550/850]),(500,[0,550/850]),(700,[1,0]),(1000,[1,550/850]),(1700,[1,550/850])]]
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1700,path[0]['point'],path=path)])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        self.assert_ledger(before,after,text)
        proof=next(w for w in after['protectedRefreshAudit'] if w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)

    def test_pair_boundary_keeps_real_up_for_color_change(self):
        text=chart('arc(0,100,0,.2,s,1,1,0,none,false);arc(180,600,1,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',99,113,[.2,550/850]),contact(1,'L.index',114,700,[1,550/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertFalse(any(e['rule']=='T003' for e in after['report']['issues']))
        self.assert_ledger(before,after,text)
        self.assertTrue(any(e['kind']=='protected-up' and e['color']==0 for e in after['report']['timelineAudit']['dye']))

    def test_two_indices_continuous_ground_sky_oscillation(self):
        text=chart('hold(0,1000,1);hold(0,1000,4);arc(0,1000,0,0,s,1,1,0,none,false);arc(0,1000,1,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[-.25,0]),contact(1,'R.index',0,1000,[1.25,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assert_ledger(before,after,text)
        self.assertFalse(after['report']['issues'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual({c['finger'] for c in after['contacts']},{'L.index','R.index'})
        self.assertEqual(len(after['contacts']),2)

    def test_same_point_bifurcation_delays_until_separation(self):
        text=chart('arc(500,1000,.5,0,s,1,1,0,none,false);arc(500,1000,.5,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1100,[.5,550/850]),contact(1,'R.index',0,1100,[1.5,0])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assert_ledger(before,after,text)


class RoundNineRepairTest(unittest.TestCase):
    def test_shifted_entry_stays_inside_wrong_color_target(self):
        text=chart('arc(100,500,0,0,s,1,1,1,none,false);arc(1000,1600,1,1,s,1,1,0,none,false);')
        path=[dict(timeMs=t,point=p) for t,p in [(0,[0,550/850]),(500,[0,550/850]),(700,[1,0]),(1000,[1,550/850]),(1700,[1,550/850])]]
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1700,path[0]['point'],path=path)])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        proof=next(w for w in after['protectedRefreshAudit'] if w['status']=='replay-admissible')
        self.assertEqual(proof['returnMs']-proof['releaseMs'],68)
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(v['preservesLedgerMarginsAndProtection'] for v in proof['phaseVariants']))
        self.assertFalse(after['report']['issues'])
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_overlapping_tick_windows_share_continuous_visits(self):
        text=chart('hold(0,1400,1);hold(0,1400,4);arc(0,1400,0,0,s,1,1,0,none,false);arc(0,1400,1,1,s,1,1,1,none,false);',bpm=180)
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1400,[-.25,0]),contact(1,'R.index',0,1400,[1.25,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(len(after['contacts']),2)
        self.assertTrue(all(0<=c['startMs']<c['endMs']<=1400 for c in after['contacts']))
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_zero_error_finalist_skips_repair(self):
        plan=engine('solve',chart('(0,1);(0,4);arc(500,1500,0,0,s,1,1,0,none,false);'),settings=dict(beamWidth=12))
        self.assertEqual(plan['search']['objective']['constraintErrors'],0)
        self.assertFalse(plan.get('replayRepairs',[]))
        self.assertNotIn('winnerExpensiveRepair',plan['search'])
        self.assertEqual(plan['search']['repairFinalistsAttempted'],0)
        self.assertTrue(plan['fingerPolicy']['accepted'])

    def test_expired_candidate_budget_still_returns_checked_diagnostic(self):
        text=chart('arc(500,1500,.5,0,s,1,1,0,none,false);arc(500,1500,.5,1,s,1,1,1,none,false);')
        plan=engine('solve',text,settings=dict(beamWidth=4,_repairDeadlineSeconds=0))
        self.assertEqual(plan['report'],engine('check',text,plan=plan)['report'])
        self.assertIn('fingerPolicy',plan)


class RoundTenCausalRepairTest(unittest.TestCase):
    def assert_replay(self,text,seed):
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        a,b=before['report'],after['report']
        self.assertLessEqual({h['judgment'] for h in a['judgmentHits']},{h['judgment'] for h in b['judgmentHits']})
        self.assertLessEqual({h['source'] for h in a['timelineAudit']['physicalInputConsumptions']},{h['source'] for h in b['timelineAudit']['physicalInputConsumptions']})
        self.assertLessEqual(b['physicalContactPeak'],a['physicalContactPeak'])
        self.assertEqual(b,engine('check',text,plan=after)['report'])
        for w in after.get('continuityRepairAudit',[]):
            if w['status']=='replay-admissible' and w['method'] in ('cooldown-hold-through','t003-stationary-to-tracking','t003-opposite-index-offload','carry-split-exclusive-acquisition'):
                self.assertIn(len(w['phaseVariants']),(9,81))
                self.assertTrue(all(v['passed'] for v in w['phaseVariants']))
        return before,after

    def test_cooldown_hold_through_keeps_required_down(self):
        text=chart('arc(0,2500,0,0,s,1,1,0,none,false);')
        _,after=self.assert_replay(text,dict(format='execution-plan/2',contacts=[contact(0,'L.index',-40,600,[0,550/850]),contact(1,'L.index',650,2500,[0,550/850])]))
        self.assertFalse(after['report']['issues'])
        self.assertTrue(any(w['method'] in ('cooldown-hold-through','DutyLedgerCalendarSplice-hand-swap','DutyLedgerCalendarSplice-press-migration','CarryOwnerAndMigratePacket-presence-tail','ContinuousOwnerFragmentedCalendarFusion') and w['status']=='replay-admissible' for w in after['continuityRepairAudit']))

    def test_stationary_to_tracking_preserves_tail_hit(self):
        text=chart('arc(0,100,0,.2,s,1,1,0,none,false);')
        before,after=self.assert_replay(text,dict(format='execution-plan/2',contacts=[contact(0,'L.index',99,200,[.2,550/850])]))
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])

        self.assertTrue(any(w['method']=='t003-stationary-to-tracking' and w['status']=='replay-admissible' for w in after['continuityRepairAudit']))

    def test_opposite_index_offload_keeps_ground_hold(self):
        text=chart('(0,2);(250,4);(503,1);arc(100,500,0,0,s,1,1,0,none,false);arc(500,800,0,.5,s,1,1,0,none,false);')
        source=engine('judgment',text);taps={o['timeMs']:o for o in source['objects'] if o['kind']=='tap'}
        path=[dict(timeMs=t,point=p) for t,p in [(0,taps[0]['point']),(8,taps[0]['point']),(100,[0,550/850]),(502,[0,550/850])]]
        cs=[contact(0,'L.index',0,502,taps[0]['point'],taps[0]['id'],path),contact(1,'R.index',250,258,taps[250]['point'],taps[250]['id']),contact(2,'L.index',503,511,taps[503]['point'],taps[503]['id'])]
        before,after=self.assert_replay(text,dict(format='execution-plan/2',contacts=cs))
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        self.assertTrue(any(w['method']=='t003-opposite-index-offload' and w['status']=='replay-admissible' for w in after['continuityRepairAudit']))

    def test_carry_split_cannot_discard_discrete_down(self):
        text=chart('(0,2);arc(0,500,.49,0,so,1,1,0,none,false);arc(0,500,.51,1,so,1,1,1,none,false);',bpm=70)
        source=engine('judgment',text);tap=next(o for o in source['objects'] if o['kind']=='tap')
        path=[dict(timeMs=t,point=p) for t,p in [(0,tap['point']),(8,tap['point']),(9,[.5,550/850]),(600,[.5,550/850])]]
        before,after=self.assert_replay(text,dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,600,tap['point'],tap['id'],path)]))
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertTrue(before['report']['timelineAudit']['physicalInputConsumptions'])
        self.assertTrue(any(c['pressSource']==tap['id'] and c['startMs']==0 for c in after['contacts']))
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])


class RoundElevenChainTest(unittest.TestCase):
    def check_chain(self, starts):
        notes=''.join(f'hold({a},{a+800},1);hold({a},{a+800},4);hold({a+800},{a+1600},1);hold({a+800},{a+1600},4);'
            f'arc({a},{a+800},0,0,s,1,1,0,none,false);arc({a},{a+800},1,1,s,1,1,1,none,false);'
            f'arc({a+800},{a+1600},0,0,s,1,1,0,none,false);arc({a+800},{a+1600},1,1,s,1,1,1,none,false);' for a in starts)
        text=chart(notes)
        cs=[]
        for a in starts:
            for f,p in [('L.index',[-.25,0]),('R.index',[1.25,0])]:cs.append(contact(len(cs),f,a,a+1600,p))
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        self.assertEqual(after['report']['timelineAudit']['ambiguities'],[])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
        arcs={o['id'] for o in engine('judgment',text)['objects'] if o['kind']=='arc'}
        self.assertLessEqual(arcs,{h['source'] for h in after['report']['judgmentHits']})

    def test_complete_segment_chain(self):self.check_chain([0])
    def test_two_separated_clusters_accumulate(self):self.check_chain([0,7000])

    def test_free_index_follows_successor_chain(self):
        from tests.execution.test_recovery import IdleGapFollowingTest
        helper=IdleGapFollowingTest()
        text,_,seed=helper.fixture()
        text=text.replace('hold(400,1800,2);','arc(400,1100,.25,.5,s,1,1,0,none,false);arc(1100,1800,.5,.75,s,1,1,0,none,false);')
        with helper.settings(True):after=engine('repair',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        episodes=[c for c in after['contacts'] if c.get('method')=='idle-gap-source-following']
        self.assertTrue(any(len(c['sources'])==2 for c in episodes))
        proof=next(w for w in after['idleGapFollowingAudit'] if w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)


class RoundTwelveOscillationTest(unittest.TestCase):
    def test_hold_only_lead_in_and_one_ms_arc_seam(self):
        text=chart('hold(0,3158,2);hold(0,3158,3);'
                   'arc(631,2525,0,-.25,s,1,.5,0,none,false);'
                   'arc(1263,2526,1,1.25,s,1,.5,1,none,false);'
                   'arc(2526,3790,-.25,-.25,s,.5,.5,0,none,false);'
                   'arc(2526,3790,1.25,1.25,s,.5,.5,1,none,false);',bpm=190)
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,3790,[.25,0]),contact(1,'R.index',0,3790,[.75,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        self.assertEqual(after['report']['timelineAudit']['ambiguities'],[])
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        self.assertEqual({c['finger'] for c in after['contacts']},{'L.index','R.index'})
        self.assertTrue(all(c['startMs']==0 for c in after['contacts']))

    def test_hold_only_lead_in_exceeds_sixty_ms(self):
        text=chart('hold(0,1600,1);hold(0,1600,4);'
                   'arc(631,1600,0,0,s,1,1,0,none,false);'
                   'arc(631,1600,1,1,s,1,1,1,none,false);',bpm=190)
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1600,[-.25,0]),contact(1,'R.index',0,1600,[1.25,0])])
        after=engine('window-replan',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_local_stitch_preserves_distant_contacts(self):
        text=chart('hold(0,1600,1);hold(0,1600,4);'
                   'arc(631,1600,0,0,s,1,1,0,none,false);'
                   'arc(631,1600,1,1,s,1,1,1,none,false);'
                   '(7000,1);arc(7050,7500,0,0,s,1,1,0,none,false);',bpm=190)
        source=engine('judgment',text);tap=next(o for o in source['objects'] if o['kind']=='tap')
        remote=[contact(2,'L.index',7000,7008,tap['point'],tap['id']),contact(3,'L.index',7020,7540,[0,550/850])]
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1600,[-.25,0]),contact(1,'R.index',0,1600,[1.25,0])]+remote)
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        for old in remote:
            actual=next(c for c in after['contacts'] if c['id']==old['id'])
            for key in ('startMs','endMs','path','pressSource'):self.assertEqual(actual[key],old[key])
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_packet_completion_resumes_a_source_supported_auxiliary_seed(self):
        text=chart('(1000,1);(1000,2);(1000,4);(2000,1);(2000,2);(2000,4);')
        objects=engine('judgment',text)['objects'];cs=[]
        for o in objects:
            x=o['point'][0]
            if o['timeMs']==2000 and x==.25:continue
            finger='L.index' if x<0 else 'R.index' if x>1 else 'L.thumb'
            cs.append(contact(len(cs),finger,o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);self.assertTrue(before['fingerPolicy']['fingerScopeSupported'])
        after=engine('complete',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertLessEqual(after['report']['physicalContactPeak'],5)
        self.assertEqual({c['finger'] for c in after['contacts']},{'L.index','R.index','L.thumb'})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_idle_following_short_arc_chain_keeps_nine_phase_proof(self):
        from tests.execution.test_recovery import IdleGapFollowingTest
        helper=IdleGapFollowingTest();text,_,seed=helper.fixture()
        arcs=''.join(f'arc({400+84*i},{483+84*i},{.25+.02*(i%2)},{.25+.02*((i+1)%2)},s,1,1,0,none,false);' for i in range(10))
        text=text.replace('hold(400,1800,2);',arcs)
        with helper.settings(True):after=engine('repair',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        proofs=[w for w in after['idleGapFollowingAudit'] if w['status']=='replay-admissible']
        self.assertTrue(proofs)
        self.assertTrue(all(len(w['phaseVariants'])==9 for w in proofs))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

class RoundThirteenPocketTest(unittest.TestCase):
    def test_discrete_carry_boundary_keeps_actual_down_during_exclusive_repair(self):
        text=chart('arc(0,1000,.5,.5,s,.35,.35,0,none,false);'
                   'arc(0,1000,.5,.5,s,.85,.85,1,none,false);'
                   'arc(0,1,.5,.5,s,.35,.35,0,none,true)[arctap(0)];')
        source=engine('judgment',text);sky=next(o for o in source['objects'] if o['kind']=='sky')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,sky['point'],sky['id'])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertLessEqual({x['source'] for x in before['report']['timelineAudit']['physicalInputConsumptions']},
                             {x['source'] for x in after['report']['timelineAudit']['physicalInputConsumptions']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_short_cooldown_cause_extends_without_pre_start_path_knots(self):
        text=chart('arc(0,1000,0,0,s,1,1,0,none,false);'
                   'arc(0,1,0,0,s,1,1,0,none,true)[arctap(0)];')
        source=engine('judgment',text);sky=next(o for o in source['objects'] if o['kind']=='sky')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,8,sky['point'],sky['id']),
             contact(1,'R.index',100,1000,[0,550/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertEqual(after['report']['issues'],[])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_following_insets_retain_all_nine_independent_endpoint_replays(self):
        from tests.execution.test_recovery import IdleGapFollowingTest
        helper=IdleGapFollowingTest();text,_,seed=helper.fixture()
        with helper.settings(True):after=engine('repair',text,plan=seed)
        proofs=[w for w in after['idleGapFollowingAudit'] if w['status']=='replay-admissible']
        self.assertTrue(proofs)
        for proof in proofs:
            self.assertEqual(len(proof['phaseVariants']),9)
            self.assertTrue(all(v['preservesLedgerAndMargins'] for v in proof['phaseVariants']))
            self.assertIn(proof['endpointInsetMs'],([0,0],[20,0],[0,20],[20,20]))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_partial_control_spatial_repair_preserves_full_ledger(self):
        text=chart('arc(0,100,0,.2,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',99,200,[.2,550/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},
                             {h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])


class RoundFourteenRepairTest(unittest.TestCase):
    def test_same_color_box_intersection_covers_copies_with_one_index(self):
        text=chart('arc(100,1100,0,0,s,1,1,0,none,false);'
                   'arc(100,1100,.3,.3,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1200,[-1,0])])
        before=engine('check',text,plan=seed)
        after=engine('window-replan',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['report']['physicalContactPeak'],1)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        self.assertEqual({h['source'] for h in after['report']['judgmentHits']}, {'object-0','object-1'})

    def test_soft_deadline_preserves_lns_audit(self):
        import os,json,tempfile
        from pathlib import Path
        from unittest.mock import patch
        from arcaea.app.pipeline import configuration,rule_definitions
        text=chart(''.join(f'arc({i*2000},{i*2000+1500},0,1,s,1,1,0,none,false);' for i in range(60)))
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,120000,[-1,0])])
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);decks=rule_definitions()
            decks['execution.json']['search']['replayRepair']['maximumSeconds']=1.4
            for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
            profile=folder/'profile.json';profile.write_text(json.dumps(dict(configuration(),rules=str(folder))))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(profile)):
                after=engine('repair',text,plan=seed)
                self.assertTrue(after.get('singleContactSoftDeadlineReached'))
                self.assertTrue(any('window' in w for w in after['localWindowReplanAudit']))
                self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_global_protection_survives_gray_and_later_contact_start(self):
        text=chart('arc(0,100,0,0,s,1,1,0,none,false);'
                   'arc(0,100,1,1,s,1,1,1,none,false);'
                   'arc(100,300,.3,.5,s,1,1,0,none,false);'
                   'arc(100,300,.7,.5,s,1,1,1,none,false);'
                   'arc(500,1800,0,0,s,1,1,0,none,false);'
                   'arc(500,1800,1,1,s,1,1,1,none,false);'
                   'arc(900,900,.5,.5,s,1,1,0,none,true)[arctap(900)];')
        # Empty declarations: all protection and ownership evidence is replayed.
        cs=[]
        for hand,x in enumerate((0,1)):
            path=[dict(timeMs=t,point=p) for t,p in [(0,[x,550/850]),(100,[.3 if hand==0 else .7,550/850]),(300,[.5,550/850]),(350,[.5,550/850])]]
            cs.append(contact(hand,'R.index' if hand else 'L.index',0,350,[x,550/850],path=path))
            cs.append(contact(hand+2,'R.index' if hand else 'L.index',450,1900,[x,550/850]))
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        # A token earned before the new contact must be considered, even if
        # another physical constraint ultimately rejects its excursion.
        late_ids={'c2','c3'}
        self.assertTrue(any(e['kind']=='group-protection' and e['timeMs']<450 for e in before['report']['timelineAudit']['dye']))
        proof=next(w for w in after['protectedExcursionAudit'] if w['contact'] in late_ids and w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertEqual(after['report']['status'],'valid')
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])

class RoundSixteenRepairTest(unittest.TestCase):
    def test_seam_extension_keeps_long_color_controller_down(self):
        text=chart('arc(0,9000,0,0,s,1,1,0,none,false);arc(3000,3400,1,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',-100,9200,[0,550/850]),
            contact(1,'R.index',-100,9200,[1.5,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},
                             {h['judgment'] for h in after['report']['judgmentHits']})
        self.assertFalse(any(e['kind']=='cooldown-start' and 2500<e['timeMs']<4000
                             for e in after['report']['timelineAudit']['dye']))
        for c in after['contacts']:
            ts=[k['timeMs'] for k in c['path']]
            self.assertTrue(all(b>a+1e-6 for a,b in zip(ts,ts[1:])))
            self.assertEqual((ts[0],ts[-1]),(c['startMs'],c['endMs']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_repair_completes_control_certified_discrete_packet(self):
        text=chart('arc(0,2000,0,0,s,1,1,0,none,false);'
                   'arc(0,2000,1,1,s,1,1,1,none,false);(1000,2);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,2100,[0,550/850]),
                                                    contact(1,'R.index',1,2100,[1,550/850])])
        after=engine('repair',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        self.assertTrue(after['fingerPolicy']['accepted'])
        self.assertIn('L.thumb',{c['finger'] for c in after['contacts']})
        self.assertTrue(any(h['method'] in ('necessary-packet-completion','necessary-packet-joint-transaction') for h in after['replayRepairs']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])


class Round17RegressionTest(unittest.TestCase):
    def test_high_sky_window_replan_preserves_unclamped_target(self):
        text=chart('arc(0,1200,0,0,s,1.61,1.61,0,none,false);'
                   'arc(0,1200,1,1,s,1.61,1.61,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,1300,[-1,0]),
            contact(1,'R.index',0,1300,[2,0])])
        before=engine('check',text,plan=seed)
        after=engine('window-replan',text,plan=seed)
        self.assertTrue(before['report']['issues'])
        self.assertFalse(after['report']['issues'])
        self.assertTrue(any(k['point'][1]>5.5/8.5 for c in after['contacts'] for k in c['path']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_terminal_down_successor_keeps_physical_press(self):
        text=chart('arc(0,100,0,.2,s,1,1,0,none,false);(114,4);')
        source=engine('judgment',text);tap=next(o for o in source['objects'] if o['kind']=='tap')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',99,113,[.2,550/850]),
            contact(1,'L.index',114,122,tap['point'],tap['id'])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        self.assertTrue(any(c['pressSource']==tap['id'] for c in after['contacts']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_post_gray_e006_preserves_both_opening_presses(self):
        text=chart('(0,1);(1,4);'
            'arc(200,1200,0,.5,s,1,.5,0,none,false);arc(1200,2200,.5,.5,s,.5,1,0,none,false);'
            'arc(200,1190,1,.5,s,1,.5,1,none,false);arc(1190,2200,.5,.5,s,.5,0,1,none,false);')
        source=engine('judgment',text);taps=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['timeMs'])
        paths=[[(0,taps[0]['point']),(8,taps[0]['point']),(200,[0,550/850]),(1200,[.5,325/850]),(2200,[.5,550/850])],
               [(1,taps[1]['point']),(9,taps[1]['point']),(200,[1,550/850]),(1190,[.5,325/850]),(2200,[.5,100/850])]]
        cs=[contact(i,('L.index','R.index')[i],i,2200,taps[i]['point'],taps[i]['id'],[dict(timeMs=t,point=p) for t,p in paths[i]]) for i in range(2)]
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertTrue(any(e['kind']=='proximity-release' for e in before['report']['timelineAudit']['dye']))
        self.assertFalse(after['report']['issues'])
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual({c['pressSource'] for c in after['contacts'] if c['pressSource']},{t['id'] for t in taps})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

class RoundEighteenExactGeometryTest(unittest.TestCase):
    def assert_complete_replay(self, text, seed):
        before=engine('check',text,plan=seed)
        after=engine('repair',text,plan=seed)
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},
                             {h['judgment'] for h in after['report']['judgmentHits']})
        self.assertLessEqual({h['source'] for h in before['report']['timelineAudit']['physicalInputConsumptions']},
                             {h['source'] for h in after['report']['timelineAudit']['physicalInputConsumptions']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        return before,after

    def test_stationary_opening_exclusive_offset_with_extended_sky(self):
        for height in (0,1):
            text=chart(f'(0,1);arc(500,1500,.5,.5,s,{.35+height},{.35+height},0,none,false);'
                       f'arc(500,1500,.5,.5,s,{.85+height},{.85+height},1,none,false);')
            tap=next(o for o in engine('judgment',text)['objects'] if o['kind']=='tap')
            seed=dict(format='execution-plan/2',contacts=[
                contact(0,'L.index',480,1600,[.5,(100+(.35+height)*450)/850]),
                contact(1,'R.index',0,8,tap['point'],tap['id'])])
            before,after=self.assert_complete_replay(text,seed)
            self.assertTrue(before['report']['timelineAudit']['ambiguities'])
            self.assertFalse(after['report']['timelineAudit']['ambiguities'])
            proofs=[w for w in after['continuityRepairAudit'] if w['method'] in ('resolve-j010-exact','LongContactHighArcExclusiveOffset','EarlySharedOnsetFixedWithdrawal','dye-episode-protected-release') and w['status']=='replay-admissible']
            self.assertTrue(proofs)
            for proof in proofs:
                self.assertEqual(len(proof['phaseVariants']),9)
                self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))

    def test_interior_wait_preserves_opening_down(self):
        text=chart('(0,1);arc(500,1500,.5,.5,s,.35,.35,0,none,false);'
                   'arc(500,1500,.5,.5,s,.85,.85,1,none,false);')
        tap=next(o for o in engine('judgment',text)['objects'] if o['kind']=='tap')
        p=[.5,(100+.35*450)/850]
        path=[dict(timeMs=t,point=q) for t,q in [(0,tap['point']),(8,tap['point']),(400,p),(1600,p)]]
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1600,tap['point'],tap['id'],path)])
        before,after=self.assert_complete_replay(text,seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['contacts'][0]['path'][:2],path[:2])

    def test_cross_finger_cooldown_stitch_preserves_identity_and_hits(self):
        text=chart('arc(0,2500,0,0,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',-40,600,[0,550/850]),
             contact(1,'R.index',650,2500,[0,550/850])])
        before,after=self.assert_complete_replay(text,seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        self.assertTrue(all(c['finger'] in ('L.index','R.index') for c in after['contacts']))
        proof=next(w for w in after['continuityRepairAudit'] if w['method'] in ('cooldown-hold-through','DutyLedgerCalendarSplice-hand-swap','DutyLedgerCalendarSplice-press-migration','CarryOwnerAndMigratePacket-presence-tail','ContinuousOwnerFragmentedCalendarFusion') and w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),27 if proof['method'].startswith('DutyLedgerCalendarSplice') else 9)
        self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))

    def test_wrong_acquire_delay_gives_rightful_contact_the_color(self):
        text=chart('(0,1);arc(300,1300,0,0,s,1,1,0,none,false);')
        y=550/850
        wrong=contact(0,'R.index',300,1300,[0,y],path=[
            dict(timeMs=t,point=p) for t,p in [(300,[0,y]),(700,[0,y]),(701,[1,y]),(1300,[1,y])]])
        seed=dict(format='execution-plan/2',contacts=[wrong,contact(1,'L.index',350,1300,[0,y])])
        before,after=self.assert_complete_replay(text,seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        proof=next(w for w in after['continuityRepairAudit'] if w['method'].startswith('wrong-acquire-') and w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))

    def test_window_arc_recovery_allows_increased_geometry_with_frozen_thumb(self):
        text=chart('(1000,1);(1000,2);(1000,4);arc(990,1900,0,0,s,1,1,0,none,false);')
        objects=engine('judgment',text)['objects']
        taps=sorted((o for o in objects if o['kind']=='tap'),key=lambda o:o['point'][0])
        seed=dict(format='execution-plan/2',contacts=[
            contact(i,f,o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,(f,o) in
            enumerate(zip(('L.index','L.thumb','R.index'),taps))])
        before=engine('check',text,plan=seed)
        self.assertTrue(before['fingerPolicy']['fingerScopeSupported'])
        after=engine('window-replan',text,plan=seed)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
        self.assertEqual(next(c for c in after['contacts'] if c['finger']=='L.thumb'),before['contacts'][1])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_window_calendar_keeps_all_same_finger_intervals_disjoint(self):
        text=chart('hold(0,2500,1);arc(600,2400,1,1,s,1,1,0,none,false);'
                   '(1000,1);(1700,4);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,2500,[-.25,0])])
        before=engine('check',text,plan=seed)
        after=engine('window-replan',text,plan=seed)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
        self.assertFalse(any(e['rule']=='E005' for e in after['report']['issues']))
        for i,a in enumerate(after['contacts']):
            for b in after['contacts'][i+1:]:
                if a['finger']==b['finger']:
                    self.assertFalse(max(a['startMs'],b['startMs'])<min(a['endMs'],b['endMs']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_packet_completion_shifts_idle_base_boundary_with_two_thumb_quota(self):
        text=chart('hold(0,950,1);(1000,1);(1000,2);(1000,3);(1000,4);')
        objects=engine('judgment',text)['objects']
        tap=next(o for o in objects if o['kind']=='tap' and o['point'][0]>1)
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1040,[-.25,0]),
            contact(1,'R.index',tap['timeMs'],tap['timeMs']+8,tap['point'],tap['id'])])
        before=engine('check',text,plan=seed);after=engine('complete',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual({c['finger'] for c in after['contacts'] if 'index' not in c['finger']},{'L.thumb','R.thumb'})
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
        self.assertTrue(all(v['passed'] for e in after['packetCompletion']['audit'] for v in e.get('phaseVariants',[])))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])


class Round21RepairTest(unittest.TestCase):
    def assert_preserved(self,text,before,after):
        old={h['judgment'] for h in before['report']['judgmentHits']}
        self.assertLessEqual(old,{h['judgment'] for h in after['report']['judgmentHits']})
        prior={w['judgment'] for w in before['report']['warnings'] if w['rule']=='T002'}
        self.assertLessEqual({w['judgment'] for w in after['report']['warnings'] if w['rule']=='T002'}&old,prior)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_short_arc_chain_with_intersecting_windows_preserves_old_margins(self):
        text=chart('hold(0,1800,1);'+''.join(
            f'arc({500+i*48},{548+i*48},1,1,s,1.61,1.61,0,none,false);' for i in range(8)))
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1800,[-.25,0]),contact(1,'R.index',0,1800,[1.5,-.4])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
        self.assert_preserved(text,before,after)
        self.assertTrue(any(k['point'][1]>11/17 for c in after['contacts'] for k in c['path']))

    def test_margin_aligned_oscillation_retains_clean_old_hold_hits(self):
        text=chart('hold(0,1200,1);hold(0,1200,4);arc(0,1200,0,0,s,1,1,0,none,false);arc(0,1200,1,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1200,[-.25,0]),contact(1,'R.index',0,1200,[1.25,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assert_preserved(text,before,after)

    def test_e006_recovery_never_adds_old_hit_t002(self):
        text=chart('(0,1);arc(100,2000,0,0,s,1,1,0,none,false);arc(500,1500,.42,.42,s,1,1,0,none,false);arc(500,2000,1,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',100,180,[0,550/850]),contact(1,'L.index',300,900,[0,550/850]),contact(2,'R.index',300,2100,[1,550/850])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assert_preserved(text,before,after)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))

        self.assertTrue(any(w.get("riskTier")==2 and w.get("newRecoveredRisks",0)>0 for w in after["localWindowReplanAudit"] if w.get("accepted")))

    def test_whole_packet_can_reuse_an_occupied_thumb_and_idle_index(self):
        text=chart('(0,1);hold(50,900,1);(1000,1);(1000,2);(1000,3);(1000,4);')
        objs=engine('judgment',text)['objects'];taps=sorted((o for o in objs if o['kind']=='tap' and o['timeMs']==1000),key=lambda o:o['point'][0])
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1500,[-.25,0],next(o['id'] for o in objs if o['kind']=='tap' and o['timeMs']==0)),contact(1,'R.index',1000,1008,taps[-1]['point'],taps[-1]['id']),contact(2,'L.thumb',1000,1008,taps[1]['point'],taps[1]['id'])])
        before=engine('check',text,plan=seed);after=engine('complete',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assertLessEqual(after['report']['physicalContactPeak'],4)
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertFalse(any('middle' in c['finger'] or 'ring' in c['finger'] for c in after['contacts']))
        self.assert_preserved(text,before,after)

    def test_whole_packet_moves_high_skies_to_thumbs_and_carries_low_arcs(self):
        text=chart('(0,2);(1000,1);(1000,4);arc(1000,1000,-.25,-.25,s,1.5,1.5,0,none,true)[arctap(1000)];arc(1000,1000,1.25,1.25,s,1.5,1.5,0,none,true)[arctap(1000)];arc(1001,2000,-.25,-.25,s,0,0,0,none,false);arc(1001,2000,1.25,1.25,s,0,0,1,none,false);')
        objs=engine('judgment',text)['objects'];skies=[o for o in objs if o['kind']=='sky'];cs=[]
        for i,o in enumerate(skies):
            p=o['point'];q=[p[0],100/850]
            cs.append(contact(i,('L.index','R.index')[i],1000,2100,p,o['id'],path=[dict(timeMs=t,point=v) for t,v in [(1000,p),(1008,p),(1028,q),(2100,q)]]))
        tap0=next(o for o in objs if o['kind']=='tap' and o['timeMs']==0)
        cs.append(contact(9,'L.index',0,8,tap0['point'],tap0['id']))
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('complete',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assertEqual({c['finger'] for c in after['contacts'] if c['pressSource'] in {o['id'] for o in skies}},{'L.thumb','R.thumb'})
        self.assertLessEqual(after['report']['physicalContactPeak'],4)
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(all(v['passed'] for e in after['packetCompletion']['audit'] for v in e.get('phaseVariants',[])))
        self.assert_preserved(text,before,after)

    def test_repeated_dual_hand_exclusive_acquisition(self):
        text=chart('(0,1);'+''.join(f'arc({t},{t+1000},.5,.5,s,.35,.35,0,none,false);arc({t},{t+1000},.5,.5,s,.85,.85,1,none,false);' for t in (500,2500)))
        p=[.5,(100+.35*450)/850]
        cs=[contact(0,'L.index',0,8,[-.25,0],'object-0')]
        for n,t in enumerate((500,2500)):
            cs.extend(contact(1+n*2+h,('L.index','R.index')[h],t-400,t+1200,p) for h in (0,1))
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assert_preserved(text,before,after)

    def test_two_post_gray_episodes_keep_both_physical_downs(self):
        notes=''
        for offset in (0,3000):
            notes+=f'({offset},1);({offset+1},4);arc({offset+200},{offset+1200},0,.5,s,1,.5,0,none,false);arc({offset+1200},{offset+2200},.5,.5,s,.5,1,0,none,false);arc({offset+200},{offset+1190},1,.5,s,1,.5,1,none,false);arc({offset+1190},{offset+2200},.5,.5,s,.5,0,1,none,false);'
        text=chart(notes);objs=engine('judgment',text)['objects'];cs=[]
        for offset in (0,3000):
            for hand in (0,1):
                tap=next(o for o in objs if o['kind']=='tap' and o['timeMs']==offset+hand)
                p=tap['point'];turn=1190 if hand else 1200
                path=[(offset+hand,p),(offset+hand+8,p),(offset+200,[hand,550/850]),(offset+turn,[.5,325/850]),(offset+2200,[.5,(100 if hand else 550)/850])]
                cs.append(contact(len(cs),('L.index','R.index')[hand],offset+hand,offset+2200,p,tap['id'],[dict(timeMs=t,point=q) for t,q in path]))
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertGreaterEqual(sum(d['kind']=='proximity-release' for d in before['report']['timelineAudit']['dye']),2)
        self.assertFalse(after['report']['issues'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assert_preserved(text,before,after)


class Round22CoreOperatorsTest(unittest.TestCase):
    def assert_ledgers(self, text, before, after):
        a,b=before['report'],after['report']
        self.assertLessEqual({h['judgment'] for h in a['judgmentHits']},
                             {h['judgment'] for h in b['judgmentHits']})
        self.assertLessEqual({h['source'] for h in a['timelineAudit']['physicalInputConsumptions']},
                             {h['source'] for h in b['timelineAudit']['physicalInputConsumptions']})
        self.assertLessEqual(b['physicalContactPeak'],a['physicalContactPeak'])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual(b,engine('check',text,plan=after)['report'])

    def test_single_contact_short_fork_spawns_idle_index(self):
        text=chart('(0,1);(0,4);arc(500,537,.4,.1,s,0,0,0,none,false);'
                   'arc(500,537,.6,.9,s,0,0,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,8,[-.25,0],'object-0'),
            contact(1,'R.index',0,8,[1.25,0],'object-1'),
            contact(2,'R.index',499,560,[.5,100/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertTrue(any(c['finger']=='L.index' and c['startMs']>400 for c in after['contacts']))
        self.assert_ledgers(text,before,after)

    def test_real_press_cooldown_bridge_fuses_null_press_successor(self):
        text=chart('(0,1);arc(100,2500,0,0,s,1,1,0,none,false);')
        p=[-.25,0];q=[0,550/850]
        path=[dict(timeMs=t,point=v) for t,v in [(0,p),(8,p),(100,q),(600,q)]]
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,600,p,'object-0',path),
            contact(1,'L.index',650,2500,q)])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        press=next(c for c in after['contacts'] if c['pressSource']=='object-0')
        self.assertEqual(press['startMs'],0)
        self.assertEqual(press['path'][:2],path[:2])
        self.assertEqual(len(after['contacts']),1)
        self.assert_ledgers(text,before,after)

    def test_moving_fork_preserves_real_down_and_successor(self):
        text=chart('(0,1);(0,4);arc(500,800,.4,0,s,1,1,0,none,false);'
                   'arc(500,800,.6,1,s,1,1,1,none,false);'
                   'arc(800,1100,0,0,s,1,1,0,none,false);'
                   'arc(800,1100,1,1,s,1,1,1,none,false);')
        q=[.5,550/850]
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,8,[-.25,0],'object-0'),
            contact(1,'R.index',0,8,[1.25,0],'object-1'),
            contact(2,'L.index',450,1150,q),contact(3,'R.index',450,1150,q)])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assert_ledgers(text,before,after)

    def test_acquisition_closure_repeated_sections_preserve_real_presses(self):
        # Full post-gray swaps and separate later acquisitions share the same guards.
        Round21RepairTest().test_two_post_gray_episodes_keep_both_physical_downs()

    def test_dual_real_press_touch_offset(self):
        TrackRepairTest().test_touch_priority_short_contact_resolves_with_nine_replays()

    def test_cleared_old_cooldown_is_not_bridged_as_current_cause(self):
        text=chart('arc(0,100,0,0,s,1,1,0,none,false);'
                   'arc(200,1500,1,1,s,1,1,0,none,false);')
        q=[1,550/850]
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,50,[0,550/850]),
            contact(1,'R.index',200,400,q),contact(2,'R.index',500,1500,q)])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(d['kind']=='group-cooldown-clear' and d['timeMs']==100
                            for d in before['report']['timelineAudit']['dye']))
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assertFalse(after['report']['issues'])
        self.assertEqual(next(c for c in after['contacts'] if c['id']=='c0')['endMs'],50)
        self.assert_ledgers(text,before,after)

    def test_both_color_cooldown_bridges_keep_two_indices(self):
        text=chart('arc(0,2500,0,0,s,1,1,0,none,false);'
                   'arc(0,2500,1,1,s,1,1,1,none,false);')
        cs=[]
        for side,finger in enumerate(('L.index','R.index')):
            for start,end in ((-40+side,600+side*40),(700,2500)):
                cs.append(contact(len(cs),finger,start,end,[side,550/850]))
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertEqual({d['color'] for d in before['report']['timelineAudit']['dye']
                          if d['kind']=='cooldown-start'},{0,1})
        self.assertFalse(after['report']['issues'])
        self.assertEqual({c['finger'] for c in after['contacts']},{'L.index','R.index'})
        self.assert_ledgers(text,before,after)

    def test_idle_second_index_can_trim_a_hit_free_adjacent_tail(self):
        text=chart('(0,1);(0,4);arc(500,537,.4,.1,s,0,0,0,none,false);'
                   'arc(500,537,.6,.9,s,0,0,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,490,[-.25,0],'object-0'),
            contact(1,'R.index',0,8,[1.25,0],'object-1'),
            contact(2,'R.index',499,560,[.5,100/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertLess(next(c for c in after['contacts'] if c['id']=='c0')['endMs'],490)
        self.assertTrue(any(c['finger']=='L.index' and c['startMs']>400 for c in after['contacts']))
        self.assert_ledgers(text,before,after)


class Round23SurgicalRepairTest(unittest.TestCase):
    def assert_ledgers(self,text,before,after):
        a,b=before['report'],after['report']
        old={h['judgment'] for h in a['judgmentHits']}
        self.assertLessEqual(old,{h['judgment'] for h in b['judgmentHits']})
        self.assertLessEqual({h['source'] for h in a['timelineAudit']['physicalInputConsumptions']},
                             {h['source'] for h in b['timelineAudit']['physicalInputConsumptions']})
        risks=lambda r:{w['judgment'] for w in r['warnings'] if w['rule']=='T002'}
        self.assertLessEqual(risks(b)&old,risks(a))
        self.assertLessEqual(b['physicalContactPeak'],a['physicalContactPeak'])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual(b,engine('check',text,plan=after)['report'])

    def test_periodic_grid_fills_offset_short_hold_windows(self):
        # 71..171 lies between the nominal ground visits ending at 44 and
        # starting at 200. Every 100ms Hold window must retain a phase witness.
        text=chart(''.join(f'hold({t},{t+100},2);hold({t},{t+100},3);'
                           for t in range(71,1500,200))+
                   'arc(0,1600,0,0,s,1,1,0,none,false);'
                   'arc(0,1600,1,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,1600,[.25,0]),contact(1,'R.index',0,1600,[.75,0])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assert_ledgers(text,before,after)
        self.assertTrue(any(c.get('method')=='continuous-hold-arc-oscillation' for c in after['contacts']))

    def test_simultaneous_skies_defer_both_ground_holds_with_two_indices(self):
        text=chart('hold(0,100,2);hold(0,100,3);'
                   'arc(0,0,-.25,-.25,s,1,1,0,none,true)[arctap(0)];'
                   'arc(0,0,1.25,1.25,s,1,1,0,none,true)[arctap(0)];')
        source=engine('judgment',text);skies=[o for o in source['objects'] if o['kind']=='sky']
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',-20,19,[.25,0]),contact(1,'L.index',20,21,[.75,0]),
            contact(2,'R.index',0,8,skies[0]['point'],skies[0]['id'])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assert_ledgers(text,before,after)
        presses=[c for c in after['contacts'] if c['pressSource'] in {o['id'] for o in skies}]
        self.assertEqual(len(presses),2)
        self.assertEqual({c['startMs'] for c in presses},{0})
        self.assertEqual({c['finger'] for c in after['contacts']},{'L.index','R.index'})
        proof=next(w for w in after['continuityRepairAudit']
                   if w['method']=='hold-deferred-discrete-packet' and w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)
        self.assertTrue(all(v['passed'] for v in proof['phaseVariants']))

    def test_overlapping_moving_short_arcs_keep_ordered_complete_paths(self):
        text=chart('hold(0,1600,1);'+''.join(
            f'arc({500+i*30},{543+i*30},.5,.65,s,1,1,0,none,false);' for i in range(10)))
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,1600,[-.25,0]),contact(1,'R.index',0,1600,[1.5,-.4])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assert_ledgers(text,before,after)
        for c in after['contacts']:
            ts=[k['timeMs'] for k in c['path']]
            self.assertTrue(all(a<b for a,b in zip(ts,ts[1:])))
        arcs={o['id'] for o in engine('judgment',text)['objects'] if o['kind']=='arc'}
        self.assertLessEqual(arcs,{h['source'] for h in after['report']['judgmentHits']})

    def test_shifted_suffix_uses_original_moving_contact(self):
        text=chart('hold(0,2000,1);arc(400,700,1,.8,s,1,1,0,none,false);'
                   'arc(700,2000,.8,.2,s,1,1,0,none,false);')
        path=[dict(timeMs=t,point=p) for t,p in [(0,[1.5,-.4]),(704,[1.5,-.4]),
              (705,[.7976923076923077,550/850]),(2000,[.2,550/850]),(2400,[1.3,550/850])]]
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,2400,[-.25,0]),
             contact(1,'R.index',0,2400,path[0]['point'],path=path)])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
        self.assert_ledgers(text,before,after)
        accepted=[w for w in after['localWindowReplanAudit'] if w.get('accepted')]
        self.assertTrue(accepted)
        self.assertTrue(any(w.get('originalSuffixReclips',0)>0 or w.get('internalSeamsSkipped',0)>0 for w in accepted))
        self.assertTrue(all(v['passed'] for w in accepted for v in w['phaseVariants']))
        self.assertTrue(any(k['timeMs']==2400 and k['point']==[1.3,550/850]
                            for c in after['contacts'] for k in c['path']))

    def test_whole_packet_keeps_arc_overlapping_sky_on_base_index(self):
        # The Arc starts before its first tick, so tick-only collision lookup
        # misses the Sky's acquire -> eight-ms extra up -> cooldown sequence.
        text=chart('(0,2);(200,1);(200,2);(200,3);(200,4);(1000,1);(1000,4);'
                   'arc(1000,1000,-.25,-.25,s,1,1,0,none,true)[arctap(1000)];'
                   'arc(1000,1000,1.25,1.25,s,1,1,0,none,true)[arctap(1000)];'
                   'arc(999,2100,1.25,1.25,s,1,1,1,none,false);')
        objs=engine('judgment',text)['objects'];tap0=next(o for o in objs if o['kind']=='tap' and o['timeMs']==0)
        skies=sorted((o for o in objs if o['kind']=='sky'),key=lambda o:o['point'][0])
        taps=sorted((o for o in objs if o['kind']=='tap' and o['timeMs']==1000),key=lambda o:o['point'][0])
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,8,tap0['point'],tap0['id']),
            contact(1,'L.index',1000,2200,taps[0]['point'],taps[0]['id'],
                    path=[dict(timeMs=t,point=p) for t,p in [(1000,taps[0]['point']),(1008,taps[0]['point']),
                          (1028,skies[1]['point']),(2200,skies[1]['point'])]]),
            contact(2,'R.index',1000,1008,taps[1]['point'],taps[1]['id'])])
        earlier=sorted((o for o in objs if o['kind']=='tap' and o['timeMs']==200),key=lambda o:o['point'][0])
        seed['contacts'].extend(contact(10+i,f,200,208,o['point'],o['id'])
                                for i,(f,o) in enumerate(zip(('L.index','R.index','L.thumb','R.thumb'),earlier)))
        before=engine('check',text,plan=seed);after=engine('complete',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assert_ledgers(text,before,after)
        carrier=next(c for c in after['contacts'] if c['pressSource']==skies[1]['id'])
        self.assertIn(carrier['finger'],('L.index','R.index'))
        self.assertGreater(carrier['endMs']-carrier['startMs'],8)
        self.assertEqual({c['finger'] for c in after['contacts'] if 'index' not in c['finger']},
                         {'L.thumb','R.thumb'})

    def test_oversized_cluster_splits_into_bounded_obligation_windows(self):
        text=chart('hold(0,4400,1);'+''.join(
            f'arc({i*40},{i*40+30},1,1,s,1,1,0,none,false);' for i in range(100)))
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,4400,[-.25,0]),
             contact(1,'R.index',0,4400,[1.5,-.4])])
        before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
        self.assert_ledgers(text,before,after)
        windows=[w for w in after['localWindowReplanAudit'] if w.get('targets')]
        self.assertTrue(windows)
        self.assertTrue(all(w['targets']<=48 and w['window'][1]-w['window'][0]<=2400 for w in windows))
        self.assertTrue(any(w.get('skipReason')=='targets-exceeded' for w in after['localWindowReplanAudit']))


class Round24PhaseDomainTest(unittest.TestCase):
    def test_short_discrete_probe_keeps_nominal_t002_margin(self):
        text=chart('(0,1);arc(100,100,-.2,-.2,s,1,1,0,none,true)[arctap(100)];'
                   'arc(100,100,.2,.2,s,1,1,0,none,true)[arctap(100)];'
                   'arc(101,1101,0,0,s,1,1,0,none,false);')
        skies=[o for o in engine('judgment',text)['objects'] if o['kind']=='sky']
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',100,1200,skies[0]['point'],skies[0]['id']),
            contact(1,'R.index',100,108,skies[1]['point'],skies[1]['id']),
            contact(2,'R.index',0,8,[-.25,0],'object-0')])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertFalse([w for w in after['report']['warnings'] if w['rule']=='T002'])
        Round23SurgicalRepairTest().assert_ledgers(text,before,after)
        self.assertTrue(all(c['endMs']-c['startMs']>=8 for c in after['contacts'] if c['pressSource']))

    def test_wide_detour_clock_combinations_keep_path_order(self):
        text=chart('(0,1);arc(500,1500,.5,.5,s,.35,.35,0,none,false);'
                   'arc(500,1500,.5,.5,s,.85,.85,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',480,1600,[.5,257.5/850]),contact(1,'R.index',0,8,[-.25,0],'object-0')])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        Round23SurgicalRepairTest().assert_ledgers(text,before,after)
        for c in after['contacts']:
            ts=[k['timeMs'] for k in c['path']]
            self.assertTrue(all(a<b for a,b in zip(ts,ts[1:])))
        proofs=[p for p in after['continuityRepairAudit'] if p.get('status')=='replay-admissible']
        self.assertTrue(proofs)
        self.assertTrue(all(v['passed'] for p in proofs for v in p['phaseVariants']))

    def test_boundary_short_hold_visits_reach_full_replay(self):
        for offset in (71,91):
            text=chart(''.join(f'hold({t},{t+100},2);hold({t},{t+100},3);'
                       for t in range(offset,1100,200))+
                       'arc(0,1200,0,0,s,1,1,0,none,false);'
                       'arc(0,1200,1,1,s,1,1,1,none,false);')
            seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1200,[.25,0]),
                                                        contact(1,'R.index',0,1200,[.75,0])])
            before=engine('check',text,plan=seed);after=engine('window-replan',text,plan=seed)
            self.assertFalse(after['report']['issues'])
            Round23SurgicalRepairTest().assert_ledgers(text,before,after)

    def test_calendar_suffix_swap_preserves_blocking_hold(self):
        text=chart('arc(0,2500,0,0,s,1,1,0,none,false);hold(1000,1600,4);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,800,[0,550/850]),
            contact(1,'R.index',0,900,[1.5,-.4]),
            contact(2,'L.index',1000,1600,[1.25,0]),
            contact(3,'R.index',1000,2500,[0,550/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        Round23SurgicalRepairTest().assert_ledgers(text,before,after)
        self.assertEqual(after['report']['physicalContactPeak'],2)

    def test_calendar_press_migration_keeps_true_down(self):
        text=chart('arc(0,2500,0,0,s,1,1,0,none,false);(1000,4);')
        tap=next(o for o in engine('judgment',text)['objects'] if o['kind']=='tap')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,800,[0,550/850]),
            contact(1,'R.index',0,950,[1.5,-.4]),
            contact(2,'L.index',1000,1008,tap['point'],tap['id']),
            contact(3,'L.index',1400,2500,[0,550/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        Round23SurgicalRepairTest().assert_ledgers(text,before,after)
        self.assertTrue(any(c['pressSource']==tap['id'] and c['endMs']-c['startMs']>=8 for c in after['contacts']))

    def test_owner_history_after_clear_keeps_old_physical_ledger(self):
        # Exercise the same cleared-cooldown chain after a time translation;
        # no chart/contact name participates in candidate selection.
        text=chart('(0,1);arc(3000,3100,0,0,s,1,1,0,none,false);'
                   'arc(3200,4500,1,1,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',3000,3050,[0,550/850]),
            contact(1,'R.index',3200,3400,[1,550/850]),contact(2,'R.index',3500,4500,[1,550/850]),contact(3,'R.index',0,8,[-.25,0],'object-0')])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(d['kind']=='group-cooldown-clear' for d in before['report']['timelineAudit']['dye']))
        self.assertFalse(after['report']['issues'])
        Round23SurgicalRepairTest().assert_ledgers(text,before,after)


class Round25CompoundRepairTest(unittest.TestCase):
    def test_spatial_short_press_keeps_true_down_and_full_replay(self):
        text=chart('(0,1);arc(100,100,-.2,-.2,s,1,1,0,none,true)[arctap(100)];'
                   'arc(100,100,.2,.2,s,1,1,0,none,true)[arctap(100)];'
                   'arc(101,1101,0,0,s,1,1,0,none,false);')
        skies=[o for o in engine('judgment',text)['objects'] if o['kind']=='sky']
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',100,1200,skies[0]['point'],skies[0]['id']),
            contact(1,'R.index',100,108,skies[1]['point'],skies[1]['id']),contact(2,'R.index',0,8,[-.25,0],'object-0')])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        Round23SurgicalRepairTest().assert_ledgers(text,before,after)
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        self.assertEqual(after['contacts'][1]['startMs'],100)
        self.assertTrue(any(w['method'] in ('resolve-j010-exact-spatial-press','PeelAfterPhysicalDown') and w['status']=='replay-admissible' for w in after['continuityRepairAudit']))

    def test_late_final_tick_proposal_does_not_bypass_endpoint_margin(self):
        text=chart('arc(0,800,0,0,s,1,1,0,none,false);(700,4);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,900,[0,550/850])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        Round23SurgicalRepairTest().assert_ledgers(text,before,after)
        self.assertTrue(all(c['endMs']-c['startMs']>=8 for c in after['contacts'] if c['pressSource']))

    def test_occupied_excursion_checks_distant_downstream_ledger(self):
        # The isolated later press is deliberately in a colored acquisition box.
        # Recovering the earlier down must never trade a distant old hit away.
        text=chart('arc(0,100,0,0,s,1,1,0,none,false);'
                   'arc(500,6000,0,0,s,1,1,0,none,false);(1500,4);(4500,2);')
        taps={o['timeMs']:o for o in engine('judgment',text)['objects'] if o['kind']=='tap'}
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,6100,[0,550/850]),
            contact(1,'R.index',4500,4508,taps[4500]['point'],taps[4500]['id'])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        Round23SurgicalRepairTest().assert_ledgers(text,before,after)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        self.assertLessEqual(after['report']['physicalContactPeak'],2)

class Round26EpisodeTest(unittest.TestCase):
    def assert_preserved(self,text,seed,result):
        before=engine('check',text,plan=seed)['report'];after=result['report']
        self.assertEqual(after,engine('check',text,plan=result)['report'])
        self.assertLessEqual({h['judgment'] for h in before['judgmentHits']},
                             {h['judgment'] for h in after['judgmentHits']})
        self.assertLessEqual({h['source'] for h in before['timelineAudit']['physicalInputConsumptions']},
                             {h['source'] for h in after['timelineAudit']['physicalInputConsumptions']})
        self.assertFalse([e for e in after['issues'] if e['rule'] in ('E003','E005')])

    def test_real_down_oscillation_retains_eight_ms_prefix(self):
        text=chart('hold(0,1400,1);hold(0,1400,4);'
                   'arc(0,0,1,1,s,1,1,0,none,true)[arctap(0)];'
                   'arc(80,1400,0,0,s,1,1,0,none,false);'
                   'arc(80,1400,1,1,s,1,1,1,none,false);')
        sky=next(o for o in engine('judgment',text)['objects'] if o['kind']=='sky')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1400,[-.25,0]),
            contact(1,'R.index',0,1400,sky['point'],sky['id'],[
                dict(timeMs=0,point=sky['point']),dict(timeMs=8,point=sky['point']),
                dict(timeMs=40,point=[1.25,0]),dict(timeMs=1400,point=[1.25,0])])])
        after=engine('window-replan',text,plan=seed);self.assert_preserved(text,seed,after)
        real=next(c for c in after['contacts'] if c['pressSource']==sky['id'])
        self.assertEqual(real['startMs'],0)
        self.assertTrue(all(k['point']==sky['point'] for k in real['path'] if 0<=k['timeMs']<=8))
        self.assertGreaterEqual(real['endMs'],8)

    def test_continuous_tail_merge_removes_shared_tail_t003(self):
        text=chart('(0,4);arc(100,460,.5,0,s,0,0,0,none,false);'
                   'arc(100,460,.5,1,s,0,0,1,none,false);')
        y=100/850
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,199,[.5,y]),
            contact(1,'L.index',200,600,[.5,y])])
        before=engine('check',text,plan=seed)
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        after=engine('repair',text,plan=seed);self.assert_preserved(text,seed,after)
        self.assertFalse(any(e['rule']=='T003' for e in after['report']['issues']))

    def test_moving_arc_visits_keep_occupied_hold_inputs(self):
        text=chart('hold(0,1800,1);arc(500,1500,0,.2,s,1,1,0,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1800,[-.25,0])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assert_preserved(text,seed,after)
        self.assertGreater(len(after['report']['judgmentHits']),len(before['report']['judgmentHits']))

    def test_hold_interior_excludes_stationary_arc_acquisition(self):
        text=chart('hold(0,1000,3);arc(0,1000,.75,.75,s,0,0,1,none,false);')
        centre=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[.75,0])])
        interior=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[.976,0])])
        a=engine('check',text,plan=centre);b=engine('check',text,plan=interior)
        hold=next(o['id'] for o in engine('judgment',text)['objects'] if o['kind']=='hold')
        self.assertEqual({h['judgment'] for h in a['report']['judgmentHits'] if h['source']==hold},
                         {h['judgment'] for h in b['report']['judgmentHits'] if h['source']==hold})
        self.assertTrue(any(e['kind']=='acquire' for e in a['report']['timelineAudit']['dye']))
        self.assertFalse(any(e['kind']=='acquire' for e in b['report']['timelineAudit']['dye']))

    def test_protection_refresh_preserves_downstream_full_replay(self):
        text,_,seed=TrackRepairTest().stale_owner_plan()
        after=engine('repair',text,plan=seed);self.assert_preserved(text,seed,after)
        proofs=[w for w in after['protectedRefreshAudit'] if w['status']=='replay-admissible']
        self.assertTrue(proofs)
        self.assertTrue(all(v['preservesLedgerMarginsAndProtection'] for w in proofs for v in w['phaseVariants']))

class Round27JointOperatorsTest(unittest.TestCase):
    def assert_replay(self,text,seed,after):
        Round26EpisodeTest().assert_preserved(text,seed,after)
        before=engine('check',text,plan=seed)['report']
        old={h['judgment'] for h in before['judgmentHits']}
        risks=lambda r:{w.get('judgment') for w in r['warnings'] if w['rule']=='T002'}
        self.assertLessEqual(risks(after['report']) & old,risks(before))
        self.assertLessEqual(after['report']['physicalContactPeak'],before['physicalContactPeak'])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])

    def test_owned_trajectory_permutation_ignores_claimed_sources(self):
        text=chart('arc(0,1400,0,0,s,1,1,0,none,false);'
                   'arc(0,1400,1,1,s,1,1,1,none,false);')
        cs=[]
        for side in (0,1):
            cs.append(contact(side,('L.index','R.index')[side],0,1500,[side,550/850],None,
                [dict(timeMs=t,point=q) for t,q in [(0,[side,550/850]),(80,[side,550/850]),
                 (100,[1-side,550/850]),(1500,[1-side,550/850])]]))
            cs[-1]['sources']=[]
        seed=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertTrue(any(e['rule']=='E006' for e in before['report']['issues']))
        self.assert_replay(text,seed,after)
        self.assertGreater(len(after['report']['judgmentHits']),len(before['report']['judgmentHits']))
        for c in after['contacts']:
            original=next(x for x in cs if x['id']==c['id'])
            self.assertEqual((c['finger'],c['pressSource']),(original['finger'],original['pressSource']))

    def test_reacquire_pair_retains_both_real_down_prefixes(self):
        text,_,seed=TrackRepairTest().short_gray_plan(opening=True)
        for c in seed['contacts']:c['sources']=[]
        after=engine('repair',text,plan=seed);self.assert_replay(text,seed,after)
        self.assertFalse(after['report']['issues'])
        for c in seed['contacts']:
            if c['pressSource'] is not None:
                d=next(x for x in after['contacts'] if x['id']==c['id'])
                self.assertEqual(d['startMs'],c['startMs'])
                self.assertEqual(d['pressSource'],c['pressSource'])
                self.assertEqual(d['path'][:2],c['path'][:2])

    def test_owner_carry_migrates_true_down_without_changing_packet(self):
        text=chart('arc(0,2500,0,0,s,1,1,0,none,false);(1000,4);')
        tap=next(o for o in engine('judgment',text)['objects'] if o['kind']=='tap')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,800,[0,550/850]),
            contact(1,'R.index',0,950,[1.5,-.4]),contact(2,'L.index',1000,1008,tap['point'],tap['id']),
            contact(3,'L.index',1400,2500,[0,550/850])])
        after=engine('repair',text,plan=seed);self.assert_replay(text,seed,after)
        self.assertFalse(after['report']['issues'])
        packet=next(c for c in after['contacts'] if c['pressSource']==tap['id'])
        self.assertEqual(packet['startMs'],1000)
        self.assertEqual(packet['path'][0]['point'],tap['point'])

    def test_protection_refresh_retains_original_down_and_null_continuation(self):
        text,_,seed=TrackRepairTest().stale_owner_plan()
        after=engine('repair',text,plan=seed);self.assert_replay(text,seed,after)
        self.assertFalse(after['report']['issues'])
        original={c['id'] for c in seed['contacts']}
        for c in after['contacts']:
            if c['id'] not in original:self.assertIsNone(c['pressSource'])
        proofs=[w for w in after.get('protectedRefreshAudit',[]) if w['status']=='replay-admissible']
        self.assertTrue(proofs)
        self.assertTrue(all(v['preservesLedgerMarginsAndProtection'] for w in proofs for v in w['phaseVariants']))


class Round28PhaseOperatorsTest(unittest.TestCase):
    def assert_replay_ledgers(self,text,seed,after):
        before=engine('check',text,plan=seed)['report']
        replay=engine('check',text,plan=after)['report']
        self.assertEqual(after['report'],replay)
        self.assertLessEqual({h['judgment'] for h in before['judgmentHits']},
                             {h['judgment'] for h in replay['judgmentHits']})
        self.assertLessEqual({h['source'] for h in before['timelineAudit']['physicalInputConsumptions']},
                             {h['source'] for h in replay['timelineAudit']['physicalInputConsumptions']})
        risk=lambda r:{w.get('judgment') for w in r['warnings'] if w['rule']=='T002'}
        self.assertLessEqual(risk(replay),risk(before))
        self.assertLessEqual(replay['physicalContactPeak'],before['physicalContactPeak'])

    def test_peel_after_physical_down_keeps_down_point(self):
        text=chart('(0,1);arc(100,100,-.2,-.2,s,1,1,0,none,true)[arctap(100)];'
                   'arc(100,100,.2,.2,s,1,1,0,none,true)[arctap(100)];'
                   'arc(101,1101,0,0,s,1,1,0,none,false);')
        skies=[o for o in engine('judgment',text)['objects'] if o['kind']=='sky']
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',100,1200,skies[0]['point'],skies[0]['id']),
            contact(1,'R.index',100,108,skies[1]['point'],skies[1]['id']),
            contact(2,'R.index',0,8,[-.25,0],'object-0')])
        after=engine('repair',text,plan=seed)
        self.assert_replay_ledgers(text,seed,after)
        proof=next(w for w in after['continuityRepairAudit'] if w['method']=='PeelAfterPhysicalDown' and w['status']=='replay-admissible')
        self.assertEqual(len(proof['phaseVariants']),9)
        c=next(c for c in after['contacts'] if c['id']==seed['contacts'][1]['id'])
        self.assertEqual(c['path'][0],seed['contacts'][1]['path'][0])
        self.assertEqual(c['path'][1]['timeMs'],100.25)
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])

    def test_order_acquisition_with_yielding_peer_preserves_inputs(self):
        text,_,seed=TrackRepairTest().ordered_plan()
        after=engine('repair',text,plan=seed)
        self.assert_replay_ledgers(text,seed,after)
        self.assertFalse(after['report']['timelineAudit']['ambiguities'])
        for w in after['continuityRepairAudit']:
            if w['method']=='OrderAcquisitionWithYieldingPeer' and w['status']=='replay-admissible':
                self.assertEqual(len(w['phaseVariants']),81)
                self.assertTrue(all(v['passed'] for v in w['phaseVariants']))

    def test_shared_prefix_then_ordered_visits_preserves_sky(self):
        text=chart('(0,1);arc(1000,1000,.5,.5,s,.5,.5,0,none,true)[arctap(1000)];'
                   'arc(1000,1100,.5,0,s,.5,.5,0,none,false);'
                   'arc(1000,1100,.5,1,s,.5,.5,1,none,false);')
        sky=next(o for o in engine('judgment',text)['objects'] if o['kind']=='sky')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',1000,1110,sky['point'],sky['id']),
            contact(1,'R.index',0,8,[-.25,0],'object-0')])
        after=engine('repair',text,plan=seed)
        self.assert_replay_ledgers(text,seed,after)
        # A shared prefix may be inadmissible; rejection must retain the true down.
        self.assertTrue(any(c['pressSource']==sky['id'] for c in after['contacts']))

    def test_duty_ledger_calendar_splice_keeps_intervening_hold(self):
        text=chart('arc(0,2500,0,0,s,1,1,0,none,false);hold(1000,1600,4);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,800,[0,550/850]),
            contact(1,'R.index',0,900,[1.5,-.4]),contact(2,'L.index',1000,1600,[1.25,0]),
            contact(3,'R.index',1000,2500,[0,550/850])])
        after=engine('repair',text,plan=seed)
        self.assert_replay_ledgers(text,seed,after)
        self.assertFalse(after['report']['issues'])

class Round30PacketAndMarginTest(unittest.TestCase):
    def test_reversed_pair_order_keeps_both_real_down_prefixes(self):
        text,_,seed=TrackRepairTest().short_gray_plan(opening=True)
        seed['contacts'].reverse()
        after=engine('repair',text,plan=seed)
        Round27JointOperatorsTest().assert_replay(text,seed,after)
        self.assertFalse(after['report']['issues'])
        for c in seed['contacts']:
            if c['pressSource'] is not None:
                d=next(v for v in after['contacts'] if v['id']==c['id'])
                self.assertEqual((d['finger'],d['startMs'],d['pressSource'],d['path'][:2]),
                                 (c['finger'],c['startMs'],c['pressSource'],c['path'][:2]))

    def test_shared_onset_prefix_keeps_withdrawal_clock_at_start_shifts(self):
        import copy
        text=chart('(0,4);arc(100,282,.5,0,si,1,1,0,none,false);'
                   'arc(100,282,.5,1,si,1,1,1,none,false);',bpm=165)
        seed=dict(format='execution-plan/2',contacts=[contact(0,'R.index',0,8,[1.25,0],'object-0'),
            contact(1,'L.index',120.090909090909,282,[.5,550/850])])
        before=engine('check',text,plan=seed)
        self.assertTrue(before['report']['timelineAudit']['ambiguities'])
        after=engine('repair',text,plan=seed)
        changed=next(c for c in after['contacts'] if c['id']=='c1')
        self.assertAlmostEqual(changed['startMs'],80.090909090909)
        for shift in (-20,0,20):
            v=copy.deepcopy(after);c=next(c for c in v['contacts'] if c['id']=='c1')
            c['startMs']+=shift;c['path'][0]['timeMs']+=shift
            Round27JointOperatorsTest().assert_replay(text,seed,engine('check',text,plan=v))
            self.assertFalse(engine('check',text,plan=v)['report']['timelineAudit']['ambiguities'])

    def test_balanced_occupied_release_uses_twenty_six_ms_gap(self):
        import copy
        text=chart('arc(0,400,0,0,s,1,1,0,none,false);arc(0,1200,0,0,s,1,1,0,none,false);'
                   'arc(0,1200,1,1,s,1,1,1,none,false);(567,1);')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1200,[0,550/850]),
            contact(1,'R.index',0,1200,[1,550/850])])
        after=engine('repair',text,plan=seed)
        prefix=next(c for c in after['contacts'] if c['id']=='c0')
        self.assertEqual(prefix['endMs'],567-26)
        self.assertFalse(after['report']['issues'])
        for down in (-5,0,5):
            for up in (-20,0,20):
                v=copy.deepcopy(after);p=next(c for c in v['contacts'] if c['id']=='c0')
                p['endMs']+=up;p['path'][-1]['timeMs']+=up
                c=next(c for c in v['contacts'] if c['id']=='c0/occupied-excursion')
                c['startMs']+=down
                for k in c['path'][:2]:k['timeMs']+=down
                checked=engine('check',text,plan=v)
                self.assertFalse(checked['report']['issues'])
                Round27JointOperatorsTest().assert_replay(text,seed,checked)

    def test_joint_packet_rebinds_occupied_thumb_without_moving_boundary(self):
        text=chart('(0,2);(1000,1);(1000,4);arc(1000,1000,-.25,-.25,s,1.5,1.5,0,none,true)[arctap(1000)];'
                   'arc(1000,1000,1.25,1.25,s,1.5,1.5,0,none,true)[arctap(1000)];'
                   'arc(1001,2000,-.25,-.25,s,0,0,0,none,false);arc(1001,2000,1.25,1.25,s,0,0,1,none,false);')
        objects=engine('judgment',text)['objects'];skies=[o for o in objects if o['kind']=='sky']
        cs=[]
        for i,o in enumerate(skies):
            p=o['point'];q=[p[0],100/850]
            cs.append(contact(i,('L.index','R.index')[i],1000,2100,p,o['id'],
                [dict(timeMs=t,point=v) for t,v in [(1000,p),(1008,p),(1028,q),(2100,q)]]))
        opening=next(o for o in objects if o['kind']=='tap' and o['timeMs']==0)
        tap=next(o for o in objects if o['kind']=='tap' and o['timeMs']==1000)
        cs.extend([contact(9,'L.index',0,8,opening['point'],opening['id']),
                   contact(10,'L.thumb',1000,1008,tap['point'],tap['id'])])
        seed=dict(format='execution-plan/2',contacts=cs);after=engine('complete',text,plan=seed)
        self.assertFalse(after['report']['issues'])
        rebound=next(c for c in after['contacts'] if c['id']=='c10')
        self.assertEqual(tuple(rebound[k] for k in ('id','finger','startMs','endMs')),('c10','L.thumb',1000,1008))
        self.assertIn(rebound['pressSource'],{o['id'] for o in skies})
        self.assertNotEqual(rebound['pressSource'],tap['id'])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        self.assertTrue(all(v['passed'] for e in after['packetCompletion']['audit'] for v in e.get('phaseVariants',[])))

class Round32PreDyeTest(unittest.TestCase):
    def test_unowned_double_down_split_keeps_later_arc_ledger(self):
        text=chart('(0,2);(1000,1);(1000,4);arc(1100,2200,0,0,s,1,1,0,none,false);arc(1100,2200,1,1,s,1,1,1,none,false);')
        seed=dict(format='execution-plan/2',contacts=[contact(9,'R.index',0,8,[.25,0])]+[contact(i,f,100,2250,[x,0]) for i,(f,x) in enumerate((('L.index',-.25),('R.index',1.25)))])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
        downs={p['source'] for p in after['report']['timelineAudit']['physicalInputConsumptions']}
        taps={o['id'] for o in engine('judgment',text)['objects'] if o['kind']=='tap'}
        self.assertLessEqual(taps,downs)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        proofs=[a for a in after['continuityRepairAudit'] if a.get('method')=='SplitBeforeUnownedDownPacket' and a.get('status')=='replay-admissible']
        self.assertTrue(proofs)
        self.assertTrue(all(len(p['phaseVariants'])==9 and all(v['passed'] for v in p['phaseVariants']) for p in proofs))

    def test_paired_platform_keeps_real_down_predecessor_identities(self):
        notes='(0,1);(0,4);hold(100,700,1);hold(100,700,4);'
        for color in (0,1):
            for i in range(6):
                x=(.1 if i%2==0 else .4)+.5*color
                notes+=f'arc({100+i*50},{138+i*50},{x},{x},s,1,1,{color},none,false);'
        text=chart(notes);objects=engine('judgment',text)['objects'];taps=[o for o in objects if o['kind']=='tap']
        seed=dict(format='execution-plan/2',contacts=[contact(i,f,0,90,o['point'],o['id']) for i,(f,o) in enumerate(zip(('L.index','R.index'),taps))]+[contact(2,'L.index',500,700,[-.25,0]),contact(3,'R.index',500,700,[1.25,0])])
        before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
        self.assertLess(len(after['report']['issues']),len(before['report']['issues']))
        for o in taps:self.assertTrue(any(c['pressSource']==o['id'] and c['startMs']==0 for c in after['contacts']))
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

    def test_shared_prefix_visits_preserve_head_under_mirrored_geometry(self):
        for mirror in (False,True):
            x0,x1=(1,0) if mirror else (0,1)
            text=chart(f'(0,4);arc(100,282,.5,{x0},si,1,1,0,none,false);arc(100,282,.5,{x1},si,1,1,1,none,false);',bpm=165)
            seed=dict(format='execution-plan/2',contacts=[contact(0,'R.index',0,8,[1.25,0],'object-0'),contact(1,'L.index',120.090909090909,282,[.5,550/850])])
            before=engine('check',text,plan=seed);after=engine('repair',text,plan=seed)
            self.assertTrue(before['report']['timelineAudit']['ambiguities'])
            self.assertFalse(after['report']['timelineAudit']['ambiguities'])
            self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
            self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},{h['judgment'] for h in after['report']['judgmentHits']})
            risks=lambda p:{w.get('judgment') for w in p['report']['warnings'] if w['rule']=='T002'}
            self.assertLessEqual(risks(after),risks(before))
