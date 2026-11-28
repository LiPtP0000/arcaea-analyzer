"""Actual down consumption, joint control and physical-finger DRC witnesses."""
import copy
import unittest
from tests.judgment.test_source import engine,chart


def contact(i,finger,start,end,point,source=None,path=None):
    return dict(id=f'c{i}',finger=finger,startMs=start,endMs=end,method='explicit',sources=[],judgmentHits=[],pressSource=source,
                path=path or [dict(timeMs=start,point=point),dict(timeMs=end,point=point)])


def replay(text,contacts):return engine('check',text,plan=dict(format='execution-plan/2',contacts=contacts))['report']


class ScheduleRulesTest(unittest.TestCase):
    def test_check_recomputes_supplied_cost_and_source_ledger(self):
        text=chart('(0,1);');source=engine('judgment',text);tap=source['objects'][0]['id']
        c=contact(0,'L.index',0,8,[-.25,0],tap);c['sources']=[tap]
        seed=dict(format='execution-plan/2',contacts=[c],measurements=dict(cost=dict(total=-1000,activation=999),sourceJudgments=999,scoreCount=-1000))
        checked=engine('check',text,plan=seed);measured=checked['measurements']
        self.assertEqual(checked['report']['status'],'valid')
        self.assertEqual(measured['sourceJudgments'],1)
        self.assertEqual(measured['scoreCount'],1)
        self.assertEqual(measured['cost']['activation'],1)
        self.assertGreaterEqual(measured['cost']['total'],1)
        self.assertEqual(measured,engine('repair',text,plan=seed)['measurements'])

    def solve(self,notes,**kwargs):return engine('solve',chart(notes,**kwargs))
    def assertValid(self,p):
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'][:4]);self.assertEqual(p['report']['coverage'],1)

    def test_ground_sky_transfer_uses_margin_safe_actual_input_positions(self):
        # Repeated pairs of sky and ground notes expose centre-to-centre
        # overcost. Post-placement must retain the independently valid route.
        notes=''.join(f'({1000+i*84},2);' if i%4>=2 else
            f'arc({1000+i*84},{1001+i*84},.25,.25,s,1,1,0,none,true)[arctap({1000+i*84})];' for i in range(24))
        text=chart(notes);p=engine('solve',text);self.assertValid(p)
        self.assertEqual(p['fingerPolicy']['status'],'two-index-witness')
        self.assertTrue(any(c['path'][0]['point'][1]>0 and c['path'][0]['point'][1]<(1+4.5*.4)/8.5 for c in p['contacts']))
        # The chosen interior targets must survive the registered six changes,
        # including actual down consumption, rather than only a box calculation.
        for dx,dy,dt in ((1.9/8.5*.1,0,0),(-1.9/8.5*.1,0,0),(0,2.5/8.5*.1,0),(0,-2.5/8.5*.1,0),(0,0,20),(0,0,-20)):
            changed=copy.deepcopy(p)
            for c in changed['contacts']:
                c['startMs']+=dt;c['endMs']+=dt
                for knot in c['path']:
                    knot['timeMs']+=dt;knot['point'][0]+=dx;knot['point'][1]+=dy
            self.assertValid(engine('check',text,plan=changed))
        replayed=engine('check',text,plan=p)
        self.assertEqual(replayed['report'],p['report'])

    def test_post_placement_preserves_continuous_and_auxiliary_neighborhoods(self):
        notes='arc(0,6000,-2,-2,s,1,1,1,none,false);'
        notes+=''.join(f'({1000+i*150},2);' if i%2==0 else
            f'arc({1000+i*150},{1001+i*150},.25,.25,s,1,1,0,none,true)[arctap({1000+i*150})];' for i in range(24))
        p=engine('solve',chart(notes));self.assertValid(p)
        self.assertEqual(p['positionOptimization']['status'],'skipped')
        self.assertEqual(p['positionOptimization']['reason'],'no-isolated-discrete-targets')
        self.assertFalse(any(c['method']=='interior-discrete-target' for c in p['contacts']))

    def test_fast_roll_uses_two_indices(self):
        p=self.solve(''.join(f'({i*70},{i%4+1});' for i in range(32)))
        self.assertValid(p)
        self.assertEqual({c['finger'] for c in p['contacts']},{'L.index','R.index'})
        self.assertLessEqual(p['report']['physicalContactPeak'],2)
        self.assertFalse(any(p['dataPolicy'].values()));self.assertEqual(p['learnedParameters'],0)
        self.assertFalse(p['search']['objective']['globalOptimalityClaim'])
        roles=p['roleOptimization']
        self.assertAlmostEqual(p['search']['physicalWorkBeforeReduction'],roles['workBefore'],places=8)
        self.assertAlmostEqual(roles['workAfter'],p['measurements']['cost']['total'],places=8)
        self.assertLessEqual(roles['workAfter'],p['search']['objective']['minimumCandidateBurden']*roles['burdenBudget']+1e-8)
        if roles['workAfter']>roles['workBefore']+1e-8:
            self.assertLess(roles['tailAfter'],roles['tailBefore'])

    def test_diagnostic_timing_does_not_change_the_hand_plan(self):
        text=chart(''.join(f'({i*100},{i%4+1});' for i in range(12)))
        self.assertEqual(engine('solve',text),engine('solve',text,settings=dict(diagnosticTimings=True)))

    def test_entry_reach_cost_does_not_turn_free_trills_into_same_hand_work(self):
        from arcaea.app.pipeline import rule_definitions
        spec=rule_definitions()['execution.json']['cost']
        for lane in (1,4):
            for interval in (80,150,200):
                p=self.solve(''.join(f'({i*interval},{lane});' for i in range(24)))
                self.assertValid(p)
                fingers=[c['finger'] for c in sorted(p['contacts'],key=lambda c:c['startMs'])]
                self.assertTrue(all(a!=b for a,b in zip(fingers,fingers[1:])),(lane,interval,fingers))
                expected=sum(spec['entryReachWeight']*max(0,(1 if c['finger'][0]=='L' else -1)*(c['path'][0]['point'][0]-spec['handMidlineX']))**2 for c in p['contacts'])
                costs=p['measurements']['cost']
                self.assertAlmostEqual(costs['entryReach'],expected,places=8)
                self.assertAlmostEqual(costs['total'],sum(v for k,v in costs.items() if k!='total'),places=8)
                self.assertAlmostEqual(p['search']['physicalWorkBeforeReduction'],costs['total'],places=8)

    def test_five_and_six_obligations(self):
        five='(0,1);(0,2);(0,3);(0,4);arc(0,1,.5,.5,s,1,1,0,none,true)[arctap(0)];'
        p=self.solve(five);self.assertValid(p);self.assertEqual(p['report']['physicalContactPeak'],5)
        six=five+'arc(0,1,1,1,s,1,1,0,none,true)[arctap(0)];'
        p=self.solve(six)
        self.assertEqual(p['report']['status'],'unresolved');self.assertEqual(p['report']['coverage'],1)
        self.assertEqual(len(p['report']['timelineAudit']['physicalInputConsumptions']),6)
        self.assertEqual(p['report']['physicalContactPeak'],6)
        self.assertFalse(p['fingerPolicy']['accepted']);self.assertFalse(p['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(any(i['rule']=='E004' for i in p['report']['issues']))
        # Six source obligations can become five contacts through continuous
        # sharing, but six discrete downs cannot silently disappear.
        shared='(0,1);(0,2);(0,3);(0,4);hold(0,1000,1);arc(0,1,.5,.5,s,1,1,0,none,true)[arctap(0)];'
        p=self.solve(shared);self.assertValid(p);self.assertEqual(p['measurements']['sourceJudgments'],9)

    def test_finalized_capacity_and_press_to_arc_carry_preserve_every_input(self):
        notes='arc(0,100,0,0,s,1,1,0,none,false);'
        notes+=''.join(f'(500,{lane});' for lane in (1,2,3,4))
        notes+='arc(500,501,0,0,s,1,1,0,none,true)[arctap(500)];'
        notes+='(600,1);(600,4);arc(600,601,0,0,s,1,1,0,none,true)[arctap(600)];'
        notes+='arc(700,800,0,0,s,1,1,0,none,false);arc(800,801,0,0,s,1,1,0,none,true)[arctap(800)];'
        text=chart(notes);source=engine('judgment',text);p=engine('solve',text)
        self.assertValid(p)
        self.assertEqual(p['measurements']['sourceJudgments'],11)
        self.assertEqual(p['measurements']['scoreCount'],11)
        self.assertEqual(p['report']['physicalContactPeak'],5)
        self.assertEqual(p['fingerPolicy']['status'],'necessary-chord-certified')
        downs={o['id'] for o in source['objects'] if o['kind'] in ('sky','tap') and o['timeMs'] in (500,600)}
        arc=next(o['id'] for o in source['objects'] if o['kind']=='arc' and o['timeMs']==700)
        self.assertTrue(any(c['pressSource'] in downs and arc in c['sources'] for c in p['contacts']))

    def test_one_down_consumes_sky_before_ground(self):
        text=chart('(0,1);arc(0,1,-.25,-.25,s,0,0,0,none,true)[arctap(0)];')
        # Canonical source order: ground object-0 then sky object-1.
        r=replay(text,[contact(0,'L.index',0,8,[-.25,0],'object-0')])
        self.assertEqual(r['coverage'],.5)
        self.assertTrue(any(i['rule']=='J007' for i in r['issues']))
        p=engine('solve',text);self.assertValid(p);self.assertEqual(len(p['contacts']),2)

    def test_big_pure_and_half_open_release(self):
        text=chart('(0,1);')
        r=replay(text,[contact(0,'L.index',25,33,[-.25,0],'object-0')]);self.assertEqual(r['status'],'valid')
        r=replay(text,[contact(0,'L.index',26,34,[-.25,0],'object-0')]);self.assertTrue(any(i['rule']=='J006' for i in r['issues']))
        text=chart('hold(0,1000,1);')
        r=replay(text,[contact(0,'L.index',0,700,[-.25,0])]);self.assertLess(r['coverage'],1)

    def test_claimed_hits_do_not_satisfy_sources(self):
        text=chart('(0,1);')
        c=contact(0,'L.index',0,8,[1.25,0]);c['judgmentHits']=[dict(judgment='judgment-0',timeMs=0)]
        self.assertEqual(replay(text,[c])['coverage'],0)

    def test_contact_identity_cannot_alias_two_physical_inputs(self):
        text=chart('(0,1);(100,4);')
        a=contact(0,'L.index',0,8,[-.25,0],'object-0');b=contact(0,'R.index',100,108,[1.25,0],'object-1')
        report=replay(text,[a,b])
        self.assertTrue(any(e['rule']=='E002' and e['reason']=='Duplicate contact identity' for e in report['issues']))
        self.assertEqual(len(report['judgmentHits']),1)

    def test_finger_overlap_and_displaced_zero_time(self):
        text=chart('(0,1);(100,4);')
        r=replay(text,[contact(0,'L.index',0,100,[-.25,0],'object-0'),contact(1,'L.index',100,108,[1.25,0],'object-1')])
        self.assertTrue(any(i['rule']=='E003' for i in r['issues']))
        r=replay(text,[contact(0,'L.index',0,101,[-.25,0],'object-0'),contact(1,'L.index',100,108,[1.25,0],'object-1')])
        self.assertTrue(any(i['rule']=='E005' for i in r['issues']))

    def test_joint_window_replay_and_saved_plan(self):
        text=chart('hold(0,1000,1);(150,4);(300,2);(450,3);')
        p=engine('solve',text);self.assertValid(p)
        r=engine('check',text,plan=p)['report'];self.assertEqual(r,p['report'])
        q=copy.deepcopy(p);q['contacts'][0]['finger']='imaginary'
        self.assertTrue(any(i['rule']=='E002' for i in engine('check',text,plan=q)['report']['issues']))

    def test_stable_shortcut_retains_ticks(self):
        p=self.solve('arc(0,1000,.4,.6,s,1,1,0,none,false);')
        self.assertValid(p);self.assertTrue(any(c['method']=='stationary' for c in p['contacts']))
        self.assertEqual(p['measurements']['sourceJudgments'],4)

    def test_color_exchange_requires_geometry_and_retains_auxiliary(self):
        notes='arc(0,400,.4,.4,s,1,1,0,none,false);arc(600,1000,.6,.6,s,1,1,1,none,false);'
        path=[dict(timeMs=0,point=[.4,1]),dict(timeMs=400,point=[.4,1]),dict(timeMs=600,point=[.6,1]),dict(timeMs=1000,point=[.6,1])]
        c=contact(0,'L.index',0,1000,[.4,1],path=path)
        r=replay(chart(notes),[c]);self.assertTrue(any(i['rule']=='E006' for i in r['issues']))
        auxiliary='timinggroup(noinput){arc(0,400,.4,.4,s,1,1,1,none,false);};'
        self.assertEqual(replay(chart(notes+auxiliary),[c])['status'],'valid')

    def test_connected_controls_stay_one_physical_episode(self):
        notes=''.join(f'arc({i*500},{(i+1)*500},{i/8},{(i+1)/8},s,1,1,0,none,false);' for i in range(8))
        p=self.solve(notes,bpm=120);self.assertValid(p)
        self.assertEqual(len(p['contacts']),1)
        self.assertEqual(p['measurements']['cost']['activation'],1)

    def test_intrinsic_precision_is_a_risk_but_edge_shortcut_is_rejected(self):
        text=chart('arc(0,10,.4,.6,s,1,1,0,none,false);')
        path=[dict(timeMs=0,point=[.4,1]),dict(timeMs=10,point=[.6,1])]
        r=replay(text,[contact(0,'L.index',0,10,[.4,1],path=path)])
        self.assertEqual(r['status'],'valid');self.assertGreater(r['counts']['risk'],0)
        r=replay(text,[contact(0,'L.index',0,10,[.5,1])])
        self.assertTrue(any(i['rule']=='T003' for i in r['issues']))

    def test_moving_prefix_can_enter_a_shared_colored_suffix(self):
        p=self.solve('arc(0,1600,0,1,s,1,1,0,none,false);arc(1600,2400,1,1,s,1,1,0,none,false);arc(1600,2400,1,1,s,1,1,1,none,false);')
        self.assertValid(p)
        self.assertTrue(any(len(c['sources'])>1 for c in p['contacts']))
        # The objective may prefer a legal release between source segments.
        # Verify the stronger one-episode moving-prefix witness independently.
        text=chart('arc(0,1600,0,1,s,1,1,0,none,false);arc(1600,2400,1,1,s,1,1,0,none,false);arc(1600,2400,1,1,s,1,1,1,none,false);')
        path=[dict(timeMs=0,point=[0,5.5/8.5]),dict(timeMs=1600,point=[1,5.5/8.5]),dict(timeMs=2400,point=[1,5.5/8.5])]
        c=contact(0,'L.index',0,2400,[0,5.5/8.5],path=path)
        c['sources']=['object-0','object-1','object-2']
        self.assertEqual(replay(text,[c])['status'],'valid')
