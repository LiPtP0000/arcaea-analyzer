"""Manual witnesses distinguish global dye from per-contact color labels."""
import unittest
from tests.judgment.test_source import chart,engine
from tests.execution.test_schedule import contact,replay


class CommonTimelineTest(unittest.TestCase):
    def test_off_target_consumption_has_its_own_physical_ledger(self):
        from arcaea.execution.selection import physical_input_quality
        from arcaea.execution.explain import explain
        from arcaea.app.pipeline import rule_definitions
        text=chart('(0,1);');source=engine('judgment',text)
        plan=engine('check',text,plan=dict(format='execution-plan/2',contacts=[contact(0,'L.index',26,34,[-.25,0],'object-0')]))
        report=plan['report'];entries=report['timelineAudit']['physicalInputConsumptions']
        self.assertEqual(entries,[dict(source='object-0',judgment=source['judgments'][0]['id'],contact='c0',timeMs=26,targetJudgmentHit=False,zeroScoreInput=False)])
        self.assertEqual(report['judgmentHits'],[])
        self.assertTrue(any(i['rule']=='J006' for i in report['issues']))
        quality=physical_input_quality(source,report)
        self.assertTrue(quality['complete']);self.assertEqual(quality['targetJudgmentsConsumed'],0)
        self.assertEqual(quality['missingTargetJudgments'],[source['judgments'][0]['id']])
        traced=explain(source,plan,report,rule_definitions()['techniques.json'])
        self.assertEqual(traced['physicalInputLedger']['consumedDiscreteInputs'],1)
        self.assertFalse(traced['events'][0]['targetJudgmentHit'])
        self.assertEqual(traced['events'][0]['finger'],'L.index')
        self.assertEqual(traced['scoringLedger']['replayedScoreWeight'],0)
        self.assertEqual(traced['sourceSegments'][0]['explanationStatus'],'unresolved-judgment')

    def test_physical_ledger_uses_actual_consumption_including_zero_score(self):
        text=chart('arc(0,1000,.5,.5,s,1,1,0,none,designant)[arctap(500)];')
        source=engine('judgment',text);o=next(o for o in source['objects'] if o['kind']=='sky');t=o['timeMs']
        plan=engine('check',text,plan=dict(format='execution-plan/2',contacts=[contact(0,'R.index',t,t+8,o['point'],'invented-declaration')]))
        entries=plan['report']['timelineAudit']['physicalInputConsumptions']
        self.assertEqual(len(entries),1);self.assertEqual(entries[0]['source'],o['id'])
        self.assertTrue(entries[0]['zeroScoreInput']);self.assertTrue(entries[0]['targetJudgmentHit'])
        self.assertTrue(any(i['rule']=='J007' for i in plan['report']['issues']))
        self.assertEqual(plan['measurements']['scoreCount'],0)

    def test_hold_priority_does_not_fabricate_a_consumed_sky(self):
        text=chart('hold(0,1000,1);arc(0,1,-.25,-.25,s,0,0,0,none,true)[arctap(0)];')
        source=engine('judgment',text);sky=next(o for o in source['objects'] if o['kind']=='sky')
        first=contact(0,'L.index',0,1000,[-.25,0],sky['id'])
        before=engine('check',text,plan=dict(format='execution-plan/2',contacts=[first]))
        self.assertEqual(before['report']['timelineAudit']['physicalInputConsumptions'],[])
        second=contact(1,'R.index',1,9,[-.25,0],sky['id'])
        after=engine('check',text,plan=dict(format='execution-plan/2',contacts=[first,second]))
        entries=after['report']['timelineAudit']['physicalInputConsumptions']
        self.assertEqual(len(entries),1);self.assertEqual(entries[0]['contact'],'c1')
        self.assertEqual(entries[0]['source'],sky['id'])

    def test_repeated_color_pair_acquisitions_are_not_hidden(self):
        notes=''.join(f'arc({start},{start+429},{a},{b},so,1,1,{color},none,false);'
            for start in (0,2000) for a,b,color in ((.49,0,0),(.51,1,1)))
        text=chart(notes,bpm=70);source=engine('judgment',text);cs=[]
        for i,start in enumerate((0,2000)):
            c=contact(i,'L.index',start+20,start+429,[.5,550/850]);c['sources']=[o['id'] for o in source['objects'] if o['timeMs']==start];cs.append(c)
        report=replay(text,cs);events=[e for e in report['timelineAudit']['ambiguities'] if e['kind']=='simultaneous-color-priority']
        self.assertEqual(len(events),2)
        self.assertLess(events[0]['timeMs'],1000);self.assertGreater(events[1]['timeMs'],2000)
        self.assertTrue(set(events[0]['sources']).isdisjoint(events[1]['sources']))
        self.assertEqual(report['coverage'],1)

    def test_same_contact_pair_has_a_new_hazard_after_another_gray_release(self):
        notes=''
        for start,a,b,c,d in ((0,.49,0,.51,1),(400,0,.49,1,.51),(800,.49,0,.51,1)):
            notes+=f'arc({start},{start+400},{a},{b},s,1,1,0,none,false);arc({start},{start+400},{c},{d},s,1,1,1,none,false);'
        report=replay(chart(notes,bpm=70),[contact(0,'L.index',0,1200,[.5,550/850]),contact(1,'R.index',0,1200,[.5,550/850])])
        events=[e for e in report['timelineAudit']['ambiguities'] if e['kind']=='simultaneous-touch-priority']
        self.assertGreaterEqual(len(events),2)
        self.assertEqual(len({e['timeMs'] for e in events}),len(events))
        self.assertTrue(all('source' in e and 'color' in e for e in events))
        self.assertTrue(all(e['contacts']==events[0]['contacts'] for e in events))

    def test_duplicate_units_do_not_duplicate_a_pair_within_one_acquisition(self):
        notes='arc(0,429,.49,0,so,1,1,0,none,false);arc(0,429,.51,1,so,1,1,1,none,false);arc(0,429,.52,1,so,1,1,1,none,false);'
        report=replay(chart(notes,bpm=70),[contact(0,'L.index',20,429,[.5,550/850])])
        events=[e for e in report['timelineAudit']['ambiguities'] if e['kind']=='simultaneous-color-priority']
        self.assertEqual(len(events),1)

    def test_arc_free_inputs_have_no_applicable_dye_parameter_uncertainty(self):
        text=chart('hold(0,1000,1);(0,4);arc(1500,1501,.5,.5,s,1,1,0,none,true)[arctap(1500)];')
        p=engine('solve',text);self.assertEqual(p['report']['status'],'valid')
        audit=p['report']['timelineAudit']
        self.assertEqual(audit['remainingMechanismUncertainty'],[])
        self.assertEqual(audit['mechanismApplicability'],dict(arcSourceObjects=0,dyeMechanismApplicable=False))
        empty=engine('check',chart('arc(0,1000,0,0,s,1,1,0,none,false);'),plan=dict(format='execution-plan/2',contacts=[]))
        self.assertLess(empty['report']['coverage'],1)
        self.assertEqual(empty['report']['timelineAudit']['mechanismApplicability']['arcSourceObjects'],1)
        self.assertIn('post-proximity-grace-duration',empty['report']['timelineAudit']['remainingMechanismUncertainty'])

    def test_constant_geometry_preserves_fractional_cooldown_sample_phase(self):
        text=chart('arc(0,2000,0,0,s,1,1,0,none,false);')
        cs=[contact(0,'L.index',0,400.3,[0,550/850]),contact(1,'R.index',620.4,2000,[0,550/850])]
        report=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))['report']
        acquired=[e['timeMs'] for e in report['timelineAudit']['dye'] if e['kind']=='acquire' and e.get('contact')=='c1']
        self.assertEqual(acquired,[1401])

    def test_prefix_ranking_does_not_count_future_judgments_as_missing(self):
        notes=''.join(f'({i*70},{i%4+1});' for i in range(70))
        text=chart(notes+'hold(10000,11000,1);')
        p=engine('solve',text,settings=dict(prefixCheckpoints=8))
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        prefix=p['search']['prefixReplay']
        self.assertGreater(prefix['checkpoints'],0)
        self.assertGreater(prefix['calls'],0)
        self.assertEqual(prefix['lastErrors'],0)
        self.assertFalse(prefix['proofOfIrreversibility'])

    def test_a_color_cannot_have_two_simultaneous_owners(self):
        text=chart('arc(0,1000,0,0,s,1,1,0,none,false);arc(0,1000,1,1,s,1,1,0,none,false);')
        r=replay(text,[contact(0,'L.index',0,1000,[0,550/850]),contact(1,'R.index',1,1000,[1,550/850])])
        self.assertLess(r['coverage'],1)
        self.assertTrue(any(i['rule']=='E006' for i in r['issues']))

    def test_oldest_touch_wins_even_if_the_other_contact_claims_the_source(self):
        text=chart('arc(0,1000,.5,.5,s,1,1,0,none,false);')
        older=contact(0,'L.index',-10,1000,[.5,550/850])
        newer=contact(1,'R.index',-5,1000,[.5,550/850]);newer['sources']=['object-0']
        r=replay(text,[older,newer])
        self.assertEqual(r['status'],'valid')
        self.assertEqual({h['contact'] for h in r['judgmentHits']},{'c0'})
        acquisitions=[e for e in r['timelineAudit']['dye'] if e['kind']=='acquire']
        self.assertEqual([e['contact'] for e in acquisitions],['c0'])

    def test_lifting_inside_a_colored_arc_starts_global_cooldown(self):
        text=chart('arc(0,2000,.5,.5,s,1,1,0,none,false);')
        r=replay(text,[contact(0,'L.index',0,500,[.5,550/850]),contact(1,'R.index',501,2000,[.5,550/850])])
        self.assertLess(r['coverage'],1)
        self.assertTrue(any(e['kind']=='cooldown-start' and e['timeMs']==500 for e in r['timelineAudit']['dye']))
        second=[e for e in r['timelineAudit']['dye'] if e['kind']=='acquire' and e['contact']=='c1']
        self.assertTrue(second)
        self.assertGreaterEqual(second[0]['timeMs'],1500)

    def test_group_end_protects_the_next_up_from_spilling_to_the_next_arc(self):
        text=chart('arc(0,400,0,0,s,1,1,0,none,false);arc(600,1000,1,1,s,1,1,0,none,false);')
        r=replay(text,[contact(0,'L.index',0,401,[0,550/850]),contact(1,'R.index',600,1000,[1,550/850])])
        self.assertEqual(r['status'],'valid',r['issues'])
        self.assertTrue(any(e['kind']=='protected-up' and e['timeMs']==401 for e in r['timelineAudit']['dye']))

    def test_auxiliary_proximity_releases_all_corresponding_color_arcs(self):
        notes='arc(0,1000,0,0,s,1,1,0,none,false);arc(0,1000,1,1,s,1,1,0,none,false);'
        notes+='timinggroup(noinput){arc(0,1000,0,0,s,1,1,1,none,false);};'
        r=replay(chart(notes),[contact(0,'L.index',0,1000,[0,550/850]),contact(1,'R.index',1,1000,[1,550/850])])
        self.assertEqual(r['status'],'valid',r['issues'])
        self.assertEqual(len(r['judgmentHits']),8)

    def test_dragged_contact_starts_hold_before_a_later_sky_down(self):
        text=chart('hold(0,1000,1);arc(500,501,-.25,-.25,s,0,0,0,none,true)[arctap(500)];')
        path=[dict(timeMs=0,point=[1.25,0]),dict(timeMs=150,point=[-.25,0]),dict(timeMs=1000,point=[-.25,0])]
        r=replay(text,[contact(0,'L.index',0,1000,[1.25,0],path=path),contact(1,'R.index',500,508,[-.25,0],'object-1')])
        self.assertEqual(r['status'],'valid',r['issues'])
        self.assertEqual([h['contact'] for h in r['judgmentHits'] if h['source']=='object-1'],['c1'])

    def test_unproven_simultaneous_acquisition_is_visible(self):
        text=chart('arc(0,1000,.5,.5,s,1,1,0,none,false);')
        r=replay(text,[contact(0,'L.index',0,1000,[.5,550/850]),contact(1,'R.index',0,1000,[.5,550/850])])
        self.assertTrue(r['timelineAudit']['ambiguities'])

    def test_legal_early_release_is_not_rejected_as_a_game_rule(self):
        text=chart('arc(0,1000,.5,.5,s,1,1,0,none,false);')
        r=replay(text,[contact(0,'L.index',0,721,[.5,550/850])])
        self.assertEqual(r['status'],'valid',r['issues'])
        self.assertEqual(r['coverage'],1)

    def test_gap_bridge_avoids_an_unintended_early_sky_down(self):
        text=chart('arc(0,42,0,0,s,1,1,0,none,false);arc(100,142,0,0,s,1,1,0,none,false);arc(200,201,0,0,s,1,1,0,none,true)[arctap(200)];')
        p=engine('solve',text)
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        self.assertEqual(p['report']['coverage'],1)
        shared=[c for c in p['contacts'] if {'object-0','object-1'}<=set(c['sources'])]
        self.assertTrue(shared)
        self.assertLess(shared[0]['startMs'],80)  # before the sky's early-consumption window
        self.assertGreater(shared[0]['endMs'],100)

    def test_hold_sharing_reserves_the_next_connected_blue_unit(self):
        text=chart('arc(0,999,0,0,s,1,1,0,none,false);arc(0,800,1,1,s,1,1,1,none,false);hold(1000,2000,4);arc(1000,2000,0,0,s,1,1,0,none,false);')
        source=engine('judgment',text);p=engine('solve',text)
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        blue={o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==0}
        holds={o['id'] for o in source['objects'] if o['kind']=='hold'}
        blue_fingers={c['finger'] for c in p['contacts'] if blue&set(c['sources'])}
        hold_fingers={c['finger'] for c in p['contacts'] if holds&set(c['sources'])}
        self.assertEqual(len(blue_fingers),1)
        self.assertFalse(blue_fingers&hold_fingers)
        self.assertTrue(blue_fingers|hold_fingers<= {'L.index','R.index'})

    def test_discrete_carry_cannot_steal_a_connected_color_owner(self):
        notes='arc(0,400,0,.75,si,1,1,0,none,false);'
        notes+='arc(401,800,.75,0,soso,1,0,0,none,false);'
        notes+='arc(800,1600,0,1,si,0,0,0,none,false);'
        notes+='arc(1600,2000,1,.25,sisi,0,.5,0,none,false);'
        notes+='arc(2001,2400,.25,1,soso,.5,0,0,none,false);'
        for time,x,y in [(600,.75,0),(800,1,1),(1000,.25,1),(1400,.5,1),(1800,1.25,0),(2200,-.25,0)]:
            notes+=f'arc({time},{time+1},{x},{x},s,{y},{y},0,none,true)[arctap({time})];'
        text=chart(notes);source=engine('judgment',text);plan=engine('solve',text)
        self.assertEqual(plan['report']['status'],'valid',plan['report']['issues'])
        self.assertEqual(plan['fingerPolicy']['status'],'two-index-witness')
        arcs={o['id'] for o in source['objects'] if o['kind']=='arc'}
        controllers={h['contact'] for h in plan['report']['judgmentHits'] if h['source'] in arcs}
        self.assertEqual(len(controllers),1)
        self.assertEqual(plan['report']['coverage'],1)

    def test_carried_press_uses_the_gap_for_transfer_away_from_an_ending_color(self):
        notes='arc(0,1600,0,.5,s,1,1,0,none,false);'
        notes+='arc(0,1,.5,.5,s,1,1,0,none,true)[arctap(0)];'
        notes+='arc(1700,2200,1,1,s,1,1,1,none,false);'
        text=chart(notes);source=engine('judgment',text);plan=engine('solve',text)
        sky=next(o['id'] for o in source['objects'] if o['kind']=='sky')
        pink=next(o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==1)
        self.assertEqual(plan['report']['status'],'valid',plan['report']['issues'])
        self.assertEqual(plan['fingerPolicy']['status'],'two-index-witness')
        carried=next(c for c in plan['contacts'] if c['pressSource']==sky and pink in c['sources'])
        mid=min(carried['path'],key=lambda k:abs(k['timeMs']-850))
        self.assertGreater(mid['point'][0],.65)
        self.assertLess(mid['point'][0],.85)
        self.assertEqual(carried['path'][0]['point'],[.5,550/850])
        self.assertEqual(plan['report']['coverage'],1)


    def test_arc_preentry_avoids_a_sky_window_and_tail_only_rescue(self):
        text=chart('arc(0,100,0,0,s,1,1,0,none,false);arc(100,101,0,0,s,1,1,0,none,true)[arctap(100)];')
        source=engine('judgment',text);p=engine('solve',text)
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        self.assertEqual(p['report']['coverage'],1)
        self.assertEqual(p['search']['unresolvedObjects'],0)
        arc=next(o['id'] for o in source['objects'] if o['kind']=='arc')
        controllers=[c for c in p['contacts'] if arc in c['sources']]
        self.assertTrue(controllers)
        self.assertLess(min(c['startMs'] for c in controllers),-20)
        self.assertFalse(any(w.get('source')==arc for w in p['report']['warnings']))

    def test_tail_only_incidental_sharing_is_not_an_admitted_technique(self):
        text=chart('arc(0,100,0,0,s,1,1,0,none,false);arc(100,101,0,0,s,1,1,0,none,true)[arctap(100)];')
        source=engine('judgment',text);sky=next(o['id'] for o in source['objects'] if o['kind']=='sky')
        r=replay(text,[contact(0,'L.index',100,108,[0,550/850],sky)])
        self.assertEqual(r['coverage'],1) # game score alone does not admit the shortcut
        self.assertTrue(any(i['rule']=='T003' for i in r['issues']))

    def test_intrinsically_short_following_with_a_sky_keeps_its_risk(self):
        text=chart('arc(0,10,.4,.6,s,1,1,0,none,false);arc(0,1,.4,.4,s,1,1,0,none,true)[arctap(0)];')
        source=engine('judgment',text);sky=next(o['id'] for o in source['objects'] if o['kind']=='sky')
        path=[dict(timeMs=0,point=[.4,550/850]),dict(timeMs=10,point=[.6,550/850])]
        r=replay(text,[contact(0,'L.index',0,10,[.4,550/850],sky,path)])
        self.assertEqual(r['status'],'valid',r['issues'])
        self.assertGreater(r['counts']['risk'],0)

    def test_sequential_arc_units_are_not_simultaneous_shared_control(self):
        text=chart('arc(0,400,0,0,s,1,1,0,none,false);arc(400,1000,0,.5,s,1,1,0,none,false);')
        path=[dict(timeMs=0,point=[0,550/850]),dict(timeMs=400,point=[0,550/850]),
              dict(timeMs=719,point=[.5*(719-400)/600,550/850])]
        r=replay(text,[contact(0,'L.index',0,719,[0,550/850],path=path)])
        self.assertEqual(r['coverage'],1)
        self.assertGreater(r['counts']['risk'],0)
        self.assertEqual(r['status'],'valid',r['issues'])

    def test_concurrent_arc_hold_tail_rescue_remains_unregistered(self):
        text=chart('arc(0,100,-.25,-.25,s,0,0,0,none,false);hold(0,100,1);')
        r=replay(text,[contact(0,'L.index',90,98,[-.25,100/850])])
        self.assertEqual(r['coverage'],1)
        self.assertTrue(any(i['rule']=='T003' for i in r['issues']))
