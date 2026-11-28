"""Source-only necessity bounds, independent from search pressure and labels."""
import unittest
from tests.judgment.test_source import engine,chart
from tests.execution.test_schedule import contact


class FingerPolicyTest(unittest.TestCase):
    def test_subdivision_certifies_parallel_diagonals_but_not_release_pairs(self):
        for end0,end1,expected in [(0.5,1.5,True),(1,0,False),(0.1,1.1,False)]:
            # First pair moves in parallel with 0.5 x separation; their whole
            # interval boxes overlap. The other pairs cross or stay too close.
            start=end0
            notes=f'arc(0,2000,0,1,s,0,1,0,none,false);arc(0,2000,{start},{end1},s,0,1,1,none,false);'
            p=engine('check',chart(notes),plan=dict(format='execution-plan/2',contacts=[]))
            locks=p['fingerPolicy']['controlLocks']
            self.assertEqual(bool(locks),expected)
            if expected:
                self.assertEqual(len(locks),2)
                self.assertTrue(all(l['noProximityRelease']['minimumDistanceLowerBoundUnits']>=200 for l in locks))
                self.assertTrue(any(len(l['noProximityRelease']['pairs'])>1 for l in locks))

    def test_necessary_extra_off_target_consumption_does_not_become_a_score_pass(self):
        text=chart('(0,1);(0,2);(0,4);');source=engine('judgment',text)
        objects=sorted(source['objects'],key=lambda o:o['point'][0])
        cs=[contact(i,('L.index','L.middle','R.index')[i],26 if i==1 else 0,34 if i==1 else 8,o['point'],o['id']) for i,o in enumerate(objects)]
        plan=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        ledger=plan['report']['timelineAudit']['physicalInputConsumptions']
        self.assertEqual({p['source'] for p in ledger},{o['id'] for o in objects})
        self.assertFalse(next(p for p in ledger if p['contact']=='c1')['targetJudgmentHit'])
        episode=plan['fingerPolicy']['extraEpisodes'][0]
        self.assertEqual(episode['admissionSources'],[objects[1]['id']])
        self.assertTrue(episode['certificates'])
        self.assertFalse(plan['fingerPolicy']['accepted'])
        self.assertEqual(plan['fingerPolicy']['status'],'two-index-search-unresolved')
        self.assertTrue(any(i['rule']=='J006' for i in plan['report']['issues']))

    def test_packet_completion_preserves_two_indices_and_adds_only_proved_inputs(self):
        cases=[('(1000,1);(1000,2);(1000,4);',3),
               ('(1000,1);(1000,2);(1000,3);(1000,4);',4),
               ('(1000,1);(1000,2);(1000,3);(1000,4);arc(1000,1001,.5,.5,s,1,1,0,none,true)[arctap(1000)];',5)]
        for notes,total in cases:
            with self.subTest(total=total):
                text=chart(notes);source=engine('judgment',text)
                ground=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['point'][0])
                selected=[ground[0],ground[-1]]
                cs=[contact(i,('L.index','R.index')[i],o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate(selected)]
                seed=dict(format='execution-plan/2',contacts=cs)
                before=engine('check',text,plan=seed);after=engine('complete',text,plan=seed)
                self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
                self.assertEqual(after['report']['coverage'],1)
                self.assertEqual(len(after['report']['judgmentHits']),total)
                self.assertEqual(after['report']['physicalContactPeak'],total)
                self.assertEqual(after['fingerPolicy']['status'],'necessary-chord-certified')
                self.assertEqual(after['packetCompletion']['packetsCompleted'],1)
                old={h['judgment'] for h in before['report']['judgmentHits']}
                self.assertTrue(old <= {h['judgment'] for h in after['report']['judgmentHits']})
                
                for original,kept in zip(before['contacts'],after['contacts'][:2]):
                    for key in ('id','finger','startMs','endMs','path','pressSource'):self.assertEqual(kept[key],original[key])
                self.assertEqual(len(after['contacts']),total)
                if total<5:self.assertFalse(any('ring' in c['finger'] for c in after['contacts']))
                replayed=engine('check',text,plan=after)
                self.assertEqual(after['report'],replayed['report'])

    def test_packet_completion_keeps_six_obligations_and_ordinary_pairs_unresolved(self):
        for notes,total in [('(1000,1);(1000,4);',2),
            ('(1000,1);(1000,2);(1000,3);(1000,4);arc(1000,1001,0,0,s,1,1,0,none,true)[arctap(1000)];arc(1000,1001,1,1,s,1,1,0,none,true)[arctap(1000)];',6)]:
            text=chart(notes);source=engine('judgment',text)
            taps=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['point'][0])
            selected=taps[:1] if total==2 else [taps[0],taps[-1]]
            cs=[contact(i,('L.index','R.index')[i],o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate(selected)]
            after=engine('complete',text,plan=dict(format='execution-plan/2',contacts=cs))
            self.assertEqual(len(source['judgments']),total)
            self.assertEqual(after['report']['status'],'unresolved')
            self.assertEqual(len(after['contacts']),len(cs))
            self.assertEqual(after['packetCompletion']['packetsCompleted'],0)
            self.assertTrue(all(c['finger'] in ('L.index','R.index') for c in after['contacts']))

    def test_packet_completion_budget_retains_every_unfinished_input(self):
        notes=''.join(f'({1000+i*500},{lane});' for i in range(129) for lane in (1,2,4))
        text=chart(notes);source=engine('judgment',text)
        cs=[]
        for o in source['objects']:
            if o['point'][0] not in (-.25,1.25):continue
            cs.append(contact(len(cs),'L.index' if o['point'][0]<0 else 'R.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        after=engine('complete',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(len(source['judgments']),387)
        self.assertEqual(after['packetCompletion']['packetsCompleted'],128)
        self.assertTrue(after['packetCompletion']['budgetExhausted'])
        self.assertEqual(len(after['report']['judgmentHits']),386)
        self.assertEqual(after['report']['status'],'unresolved')
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(any(a.get('reason')=='Packet proposal budget exhausted' for a in after['packetCompletion']['audit']))

    def test_packet_completion_mirror_time_shift_and_content_order(self):
        costs=[]
        for time,lanes,x in [(1000,[1,2,3,4],.2),(3000,[4,3,2,1],.8),(1000,[3,1,4,2],.2)]:
            text=chart(''.join(f'({time},{lane});' for lane in lanes)+f'arc({time},{time+1},{x},{x},s,1,1,0,none,true)[arctap({time})];')
            source=engine('judgment',text);taps=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['point'][0])
            cs=[contact(i,('L.index','R.index')[i],o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate([taps[0],taps[-1]])]
            after=engine('complete',text,plan=dict(format='execution-plan/2',contacts=cs))
            self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
            self.assertEqual(after['report']['coverage'],1)
            self.assertEqual(after['report']['physicalContactPeak'],5)
            self.assertEqual(after['fingerPolicy']['status'],'necessary-chord-certified')
            costs.append(after['measurements']['cost']['total'])
        for value in costs[1:]:self.assertAlmostEqual(value,costs[0],places=9)

    def test_stored_end_protection_recovers_a_missing_down_with_two_indices(self):
        text=chart('arc(0,2000,0,0,s,1,1,0,none,false);arc(0,300,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);(1000,2);')
        source=engine('judgment',text);blue=[o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==0];pink=[o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==1]
        a=contact(0,'L.index',0,2000,[0,550/850]);a['sources']=blue
        b=contact(1,'R.index',0,2000,[1,550/850]);b['sources']=pink
        seed=dict(format='execution-plan/2',contacts=[a,b]);before=engine('check',text,plan=seed)
        self.assertEqual(before['report']['coverage'],(len(source['judgments'])-1)/len(source['judgments']))
        repaired=engine('repair',text,plan=seed)
        self.assertEqual(repaired['report']['status'],'valid',repaired['report']['issues'])
        self.assertEqual(repaired['report']['coverage'],1)
        self.assertEqual(repaired['report']['counts']['risk'],0)
        self.assertEqual(repaired['fingerPolicy']['status'],'two-index-witness')
        self.assertEqual(repaired['report']['physicalContactPeak'],2)
        step=next(r for r in repaired['replayRepairs'] if r['method']=='protected-press-excursion')
        self.assertEqual(step['timingVariantsChecked'],9)
        audit=next(a for a in repaired['protectedExcursionAudit'] if a['status']=='replay-admissible')
        self.assertEqual({(v['upShiftMs'],v['downShiftMs']) for v in audit['phaseVariants']},{(u,d) for u in (-20,0,20) for d in (-20,0,20)})
        self.assertTrue(all(v['actualErrors']==0 for v in audit['phaseVariants']))
        self.assertEqual(sum(bool(v['newDownAlreadyPhaseTested']) for v in audit['phaseVariants']),6)
        self.assertTrue(any(e['kind']=='protected-up' for e in repaired['report']['timelineAudit']['dye']))
        self.assertEqual(repaired['report'],engine('check',text,plan=repaired)['report'])
        automatic=engine('solve',text)
        self.assertEqual(automatic['report']['status'],'valid',automatic['report']['issues'])
        self.assertEqual(automatic['fingerPolicy']['status'],'two-index-witness')

    def test_unavailable_or_future_end_protection_does_not_authorize_reentry(self):
        for extra in ('','arc(0,1500,0,0,s,1,1,0,none,false);'):
            text=chart('arc(0,2000,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);(1000,2);'+extra)
            source=engine('judgment',text);cs=[]
            for color in (0,1):
                c=contact(color,('L.index','R.index')[color],0,2000,[color,550/850]);c['sources']=[o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==color];cs.append(c)
            seed=dict(format='execution-plan/2',contacts=cs);before=engine('check',text,plan=seed)
            # Isolate reentry physics from independently certified extra inputs.
            import os,json,tempfile
            from pathlib import Path
            from unittest.mock import patch
            from arcaea.app.pipeline import configuration,rule_definitions
            with tempfile.TemporaryDirectory() as temporary:
                folder=Path(temporary);decks=rule_definitions()
                decks['execution.json']['search']['packetCompletion']['enabled']=False
                for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
                profile=folder/'profile.json';profile.write_text(json.dumps(dict(configuration(),rules=str(folder))))
                with patch.dict(os.environ,ANALYZER_CONFIG=str(profile)):
                    after=engine('repair',text,plan=seed)
            if not extra:
                self.assertEqual(after['report'],before['report'])
                self.assertEqual(after['report']['status'],'unresolved')
            else:
                # The new excursion can wait for the actual clear at 1500.
                # Future protection still cannot authorize earlier acquisition.
                self.assertFalse(after['report']['issues'])
                self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} <=
                                {h['judgment'] for h in after['report']['judgmentHits']})
                acquisitions=[d for d in after['report']['timelineAudit']['dye']
                              if d['kind']=='acquire' and d['color']==0 and d['timeMs']>0]
                self.assertTrue(acquisitions)
                self.assertTrue(all(d['timeMs']>=1500 for d in acquisitions))
                self.assertEqual(after['report'],engine('check',text,plan=after)['report'])
            if not extra:self.assertEqual(after['contacts'],before['contacts'])
            self.assertFalse(any(r['method']=='protected-press-excursion' for r in after['replayRepairs']))

    def test_protected_excursion_preserves_the_original_fresh_down(self):
        text=chart('(0,1);arc(0,2000,0,0,s,1,1,0,none,false);arc(0,300,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);(1000,2);')
        s=engine('judgment',text);first=next(o['id'] for o in s['objects'] if o['kind']=='tap' and o['timeMs']==0)
        blue=[o['id'] for o in s['objects'] if o['kind']=='arc' and o['geometry']['color']==0]
        pink=[o['id'] for o in s['objects'] if o['kind']=='arc' and o['geometry']['color']==1]
        a=contact(0,'L.index',0,2000,[-.25,0],first,[dict(timeMs=t,point=p) for t,p in [(0,[-.25,0]),(8,[-.25,0]),(28,[0,550/850]),(2000,[0,550/850])]]);a['sources']=blue+[first]
        b=contact(1,'R.index',0,2000,[1,550/850]);b['sources']=pink
        before=engine('check',text,plan=dict(format='execution-plan/2',contacts=[a,b]))
        after=engine('repair',text,plan=before)
        self.assertEqual(after['report']['status'],'valid',after['report']['issues'])
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        old_hit=next(h for h in after['report']['judgmentHits'] if h['source']==first)
        self.assertEqual(old_hit['contact'],'c0')
        self.assertEqual(after['contacts'][0]['pressSource'],first)
        self.assertEqual(after['contacts'][0]['path'][:3],a['path'][:3])
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} <= {h['judgment'] for h in after['report']['judgmentHits']})

    def test_protected_excursion_mirror_shift_and_source_order(self):
        costs=[]
        for shift,mirror,reverse in [(0,False,False),(2000,True,False),(0,False,True)]:
            x=1 if mirror else 0;y=0 if mirror else 1;lane=3 if mirror else 2
            notes=[f'arc({shift},{shift+2000},{x},{x},s,1,1,0,none,false);',f'arc({shift},{shift+300},{x},{x},s,1,1,0,none,false);',f'arc({shift},{shift+2000},{y},{y},s,1,1,1,none,false);',f'({shift+1000},{lane});']
            text=chart(''.join(reversed(notes) if reverse else notes));s=engine('judgment',text);cs=[]
            for color in (0,1):
                arcs=[o for o in s['objects'] if o['kind']=='arc' and o['geometry']['color']==color]
                point=arcs[0]['point'];hand='L.index' if point[0]<.5 else 'R.index'
                c=contact(color,hand,min(o['timeMs'] for o in arcs),max(o['endMs'] for o in arcs),point);c['sources']=[o['id'] for o in arcs];cs.append(c)
            p=engine('repair',text,plan=dict(format='execution-plan/2',contacts=cs))
            self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
            self.assertEqual(p['report']['counts']['risk'],0)
            self.assertEqual(p['fingerPolicy']['status'],'two-index-witness')
            costs.append(p['measurements']['cost']['total'])
        for value in costs[1:]:self.assertAlmostEqual(value,costs[0],places=7)

    def test_actual_two_index_reentry_does_not_require_a_contiguity_certificate(self):
        import copy
        text=chart('arc(0,2000,0,0,s,1,1,0,none,false);arc(0,300,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);(1000,2);')
        source=engine('judgment',text)
        blue=[o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==0]
        pink=next(o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==1)
        long=next(o['id'] for o in source['objects'] if o['kind']=='arc' and o['geometry']['color']==0 and o['endMs']==2000)
        tap=next(o['id'] for o in source['objects'] if o['kind']=='tap')
        a=contact(0,'L.index',0,900,[0,550/850]);a['sources']=blue
        b=contact(1,'R.index',0,2000,[1,550/850]);b['sources']=[pink]
        c=contact(2,'L.index',1000,2000,[.25,0],tap,[dict(timeMs=t,point=p) for t,p in [(1000,[.25,0]),(1008,[.25,0]),(1028,[0,550/850]),(2000,[0,550/850])]])
        c['sources']=[long,tap]
        for up in (-20,0,20):
            for down in (-20,0,20):
                cs=copy.deepcopy([a,b,c]);cs[0]['endMs']+=up;cs[0]['path'][-1]['timeMs']+=up
                cs[2]['startMs']+=down;cs[2]['endMs']+=down
                for knot in cs[2]['path']:knot['timeMs']+=down
                p=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
                self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
                self.assertEqual(p['report']['coverage'],1)
                self.assertEqual(p['fingerPolicy']['status'],'two-index-witness')
                self.assertTrue(any(e['kind']=='protected-up' for e in p['report']['timelineAudit']['dye']))
                self.assertFalse(any(proof['downSources'] for proof in p['fingerPolicy']['certificates'] if proof['basis']=='necessary'))
                self.assertTrue(p['fingerPolicy']['rejectedControlLocks'])

    def test_necessary_short_press_can_incidentally_hit_a_continuous_source(self):
        text=chart('arc(0,1200,.25,.25,s,0,0,0,none,false);arc(0,300,.25,.25,s,0,0,0,none,false);(1000,1);(1000,2);(1000,4);')
        source=engine('judgment',text);arcs=[o['id'] for o in source['objects'] if o['kind']=='arc'];notes=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['point'][0])
        old=contact(0,'L.index',0,900,[.25,100/850]);old['sources']=arcs
        cs=[old]+[contact(i+1,('L.index','L.middle','R.index')[i],1000,1008,o['point'],o['id']) for i,o in enumerate(notes)]
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        self.assertEqual(p['report']['coverage'],1)
        self.assertEqual(len(p['report']['judgmentHits']),len(source['judgments']))
        self.assertEqual(p['fingerPolicy']['status'],'necessary-chord-certified')
        extra=p['fingerPolicy']['extraEpisodes'][0]
        self.assertTrue(extra['incidentalContinuousSources'])
        self.assertEqual(extra['admissionSources'],[notes[1]['id']])
        # Extending that extra finger into a controller is a different action;
        # its continuous work cannot borrow the short down's necessity proof.
        cs[2]['endMs']=1500;cs[2]['path'][-1]['timeMs']=1500
        longer=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(longer['report']['status'],'valid')
        self.assertFalse(longer['fingerPolicy']['accepted'])

    def test_unrelated_unfinished_arc_proof_does_not_disqualify_a_direct_packet(self):
        text=chart('arc(0,4000,0,0,s,1,1,0,none,false);arc(0,4000,1,1,s,1,1,1,none,false);(1000,2);(6000,1);(6000,2);(6000,4);')
        source=engine('judgment',text);notes=sorted((o for o in source['objects'] if o['kind']=='tap' and o['timeMs']==6000),key=lambda o:o['point'][0])
        cs=[contact(i,('L.index','R.index','L.middle')[i],6000,6008,o['point'],o['id']) for i,o in enumerate(notes)]
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertLess(p['report']['coverage'],1)
        self.assertTrue(p['fingerPolicy']['familyIssues'])
        self.assertTrue(p['fingerPolicy']['fingerScopeSupported'])
        self.assertFalse(p['fingerPolicy']['accepted'])
        used=set(p['fingerPolicy']['appliedCertificates'])
        self.assertTrue(all(not proof['controls'] for proof in p['fingerPolicy']['certificates'] if proof['id'] in used))

    def test_three_optional_extra_identities_cannot_replace_two_indices_in_four_downs(self):
        text=chart('(0,1);(0,2);(0,3);(0,4);');source=engine('judgment',text)
        names=('L.index','R.middle','L.middle','L.ring');times=(0,-5,0,5)
        cs=[contact(i,names[i],times[i],times[i]+8,o['point'],o['id']) for i,o in enumerate(source['objects'])]
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(p['report']['status'],'valid')
        self.assertFalse(p['fingerPolicy']['fingerScopeSupported'])
        self.assertFalse(p['fingerPolicy']['accepted'])

    def test_four_to_three_continuous_sources_keep_the_earlier_necessity_witness(self):
        text=chart(''.join(f'arc(0,{1000 if color==0 else 2000},{x},{x},s,1,1,{color},none,false);' for color,x in enumerate((-.5,0,.5,1))))
        source=engine('judgment',text)
        cs=[]
        for i,o in enumerate(source['objects']):
            c=contact(i,('L.index','R.index','L.middle','R.middle')[i],0,o['endMs'],o['point']);c['sources']=[o['id']];cs.append(c)
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        self.assertEqual(p['report']['coverage'],1)
        self.assertEqual(p['report']['physicalContactPeak'],4)
        self.assertEqual(p['fingerPolicy']['status'],'necessary-chord-certified')
        self.assertTrue(p['fingerPolicy']['fingerScopeSupported'])

    def test_unsupported_six_retains_complete_unadmitted_primary_and_partial_alternatives(self):
        notes='(0,1);(0,2);(0,3);(0,4);arc(0,1,0,0,s,1,1,0,none,true)[arctap(0)];arc(0,1,1,1,s,1,1,0,none,true)[arctap(0)];'
        text=chart(notes);source=engine('judgment',text);p=engine('solve',text)
        self.assertEqual(p['fingerPolicy']['status'],'two-index-search-unresolved')
        self.assertFalse(p['fingerPolicy']['accepted'])
        self.assertFalse(p['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual(p['report']['coverage'],1)
        self.assertEqual(len(p['report']['timelineAudit']['physicalInputConsumptions']),6)
        self.assertEqual(p['report']['physicalContactPeak'],6)
        self.assertTrue(any(i['rule']=='E004' for i in p['report']['issues']))
        self.assertTrue(p['sourceDemandRetention']['allPhysicalInputsRetained'])
        partial=p['twoIndexCandidate']
        self.assertTrue(partial['fingerPolicy']['fingerScopeSupported'])
        self.assertLess(partial['report']['coverage'],1)
        self.assertTrue({c['finger'] for c in partial['contacts']}<= {'L.index','R.index'})
        alternative=p['diagnosticAlternative']
        self.assertFalse(alternative['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(any(c['finger'] not in ('L.index','R.index') for c in alternative['contacts']))
        self.assertEqual(p['measurements']['sourceJudgments'],len(source['judgments']))
        self.assertFalse(p['unresolvedSelection']['bAccepted'])

    def test_two_holds_with_fresh_mid_keys_do_not_imply_a_third_finger(self):
        notes='hold(0,4000,1);hold(0,4000,4);'
        notes+=''.join(f'({t},{2 if t%400 else 3});' for t in range(200,3800,200))
        text=chart(notes,bpm=120);source=engine('judgment',text);p=engine('solve',text)
        replayed=engine('check',text,plan=p)
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        self.assertEqual(p['report'],replayed['report'])
        self.assertEqual(p['report']['coverage'],1)
        self.assertEqual(p['report']['counts']['risk'],0)
        self.assertEqual(p['fingerPolicy']['status'],'two-index-witness')
        self.assertEqual([c for c in p['fingerPolicy']['certificates'] if c['basis']=='necessary'],[])
        self.assertTrue({c['finger'] for c in p['contacts']}<= {'L.index','R.index'})
        self.assertTrue(any(c['method']=='press-excursion' for c in p['contacts']))
        self.assertEqual(len(p['report']['judgmentHits']),len(source['judgments']))

    def test_fast_moving_inputs_do_not_authorize_optional_extra_fingers(self):
        p=engine('solve',chart(''.join(f'({i*30},{1 if i%2==0 else 4});' for i in range(32))))
        self.assertEqual(p['fingerPolicy']['status'],'two-index-witness')
        self.assertEqual([c for c in p['fingerPolicy']['certificates'] if c['basis']=='necessary'],[])
        self.assertEqual({c['finger'] for c in p['contacts']},{'L.index','R.index'})
        self.assertFalse(p['twoIndexSearch']['failureIsNecessityProof'])

    def test_three_distinct_downs_have_a_direct_packet_certificate(self):
        p=engine('solve',chart('(0,1);(0,2);(0,4);'))
        self.assertEqual(p['fingerPolicy']['status'],'necessary-chord-certified')
        proof=p['fingerPolicy']['certificates'][0]
        self.assertEqual(proof['minimumDistinctFingers'],3)
        self.assertEqual(proof['scope'],'registered-no-roll-family')
        self.assertIn(p['selection'],('certified-extra-source-search','source-certified-packet-completion'))

    def test_three_constant_colors_have_contiguous_control_evidence(self):
        notes=''.join(f'arc(0,2000,{x},{x},s,1,1,{color},none,false);' for x,color in ((-.5,0),(.5,1),(1.5,2)))
        p=engine('solve',chart(notes))
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        self.assertEqual(p['fingerPolicy']['status'],'necessary-chord-certified',p['fingerPolicy'])
        proof=p['fingerPolicy']['certificates'][0]
        self.assertEqual(proof['minimumDistinctFingers'],3)
        self.assertEqual(len(proof['controls']),3)
        self.assertTrue(all(c['noProximityRelease']['minimumDistanceLowerBoundUnits']>=200 for c in proof['controls']))

    def test_two_colored_locks_and_fresh_down_require_a_registered_third(self):
        notes='arc(0,2000,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);(1000,2);'
        p=engine('solve',chart(notes))
        self.assertEqual(p['fingerPolicy']['status'],'necessary-chord-certified',p['fingerPolicy'])
        proof=next(c for c in p['fingerPolicy']['certificates'] if c['downSources'])
        self.assertEqual((len(proof['controls']),len(proof['downSources']),proof['minimumDistinctFingers']),(2,1,3))

    def test_nominal_down_inside_lock_is_insufficient_when_pure_window_crosses_boundary(self):
        notes='arc(0,2000,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);(510,2);'
        p=engine('solve',chart(notes))
        self.assertFalse(any(proof['downSources'] for proof in p['fingerPolicy']['certificates'] if proof['basis']=='necessary'))
        self.assertTrue(p['fingerPolicy']['controlLocks'])

    def test_local_color_locks_after_early_gray_only_authorize_the_fresh_down(self):
        notes='arc(0,1000,0,0,s,1,1,0,none,false);arc(1000,3000,0,0,s,1,1,0,none,false);'
        notes+='arc(0,3000,1,1,s,1,1,1,none,false);(2000,2);'
        early='timinggroup(noinput){arc(0,500,0,0,s,1,1,1,none,false);};'
        text=chart(notes+early);p=engine('solve',text)
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        self.assertEqual(p['fingerPolicy']['status'],'necessary-chord-certified',p['fingerPolicy'])
        proof=next(c for c in p['fingerPolicy']['certificates'] if c['downSources'])
        self.assertEqual(proof['allowedDownIntervalMs'],[1975,2025])
        self.assertEqual(proof['minimumDistinctFingers'],3)
        self.assertTrue(all(not c['extraEligible'] for c in proof['controls']))
        self.assertTrue(all(not c['generationBinding'] for c in p['fingerPolicy']['controlLocks']))
        source=engine('judgment',text);objects={o['id']:o for o in source['objects']}
        for c in p['contacts']:
            if c['finger'] not in ('L.index','R.index'):
                self.assertEqual(len(c['sources']),1)
                self.assertEqual(objects[c['sources'][0]]['kind'],'tap')
        late='timinggroup(noinput){arc(1400,2300,0,0,s,1,1,1,none,false);};'
        invalidated=engine('solve',chart(notes+early+late))
        self.assertFalse(any(c['downSources'] for c in invalidated['fingerPolicy']['certificates'] if c['basis']=='necessary'))

    def test_noinput_release_invalidates_a_color_lock_certificate(self):
        notes='arc(0,2000,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);(1000,2);'
        notes+='timinggroup(noinput){arc(0,2000,0,0,s,1,1,1,none,false);};'
        p=engine('solve',chart(notes))
        self.assertEqual([c for c in p['fingerPolicy']['certificates'] if c['basis']=='necessary'],[])
        self.assertNotEqual(p['fingerPolicy']['status'],'necessary-chord-certified')
        self.assertFalse(p['twoIndexSearch']['failureIsNecessityProof'])

    def test_manual_optional_extra_is_game_legal_but_unadmitted(self):
        text=chart('(0,1);(100,4);')
        plan=dict(format='execution-plan/2',contacts=[contact(0,'L.middle',0,8,[-.25,0],'object-0'),contact(1,'R.index',100,108,[1.25,0],'object-1')])
        p=engine('check',text,plan=plan)
        self.assertEqual(p['report']['status'],'valid')
        self.assertEqual(p['fingerPolicy']['status'],'two-index-search-unresolved')
        self.assertFalse(p['fingerPolicy']['accepted'])

    def test_demands_recomputes_finger_scope_instead_of_trusting_claimed_policy(self):
        text=chart('(0,1);(100,4);')
        plan=dict(format='execution-plan/2',contacts=[contact(0,'L.middle',0,8,[-.25,0],'object-0'),contact(1,'R.index',100,108,[1.25,0],'object-1')],
            fingerPolicy=dict(status='necessary-chord-certified',accepted=True))
        self.assertEqual(engine('check',text,plan=plan)['report']['status'],'valid')
        with self.assertRaisesRegex(ValueError,'finger witness'):
            engine('demands',text,plan=plan)

    def test_demands_rejects_nominally_valid_but_ambiguous_dye_order(self):
        text=chart('arc(0,1000,.5,.5,s,.35,.35,0,none,false);arc(0,1000,.5,.5,s,.85,.85,1,none,false);')
        plan=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[.5,(100+.35*450)/850]),
            contact(1,'R.index',1,1000,[.5,(100+.85*450)/850])])
        checked=engine('check',text,plan=plan)
        self.assertEqual(checked['report']['status'],'valid')
        self.assertTrue(checked['report']['timelineAudit']['ambiguities'])
        with self.assertRaisesRegex(ValueError,'dye-acquisition order'):
            engine('demands',text,plan=plan)

    def test_shift_and_mirror_preserve_necessity_not_source_ids(self):
        for shift,mirror in ((0,False),(2500,False),(0,True)):
            notes=''.join(f'arc({shift},{shift+2000},{1-x if mirror else x},{1-x if mirror else x},s,1,1,{1-color if mirror and color<2 else color},none,false);' for x,color in ((-.5,0),(.5,1),(1.5,2)))
            p=engine('solve',chart(notes))
            self.assertEqual(p['fingerPolicy']['status'],'necessary-chord-certified')
            self.assertEqual(p['report']['coverage'],1)
            self.assertTrue(all(c['minimumDistinctFingers']==3 for c in p['fingerPolicy']['certificates']))


class RoundElevenPacketTest(unittest.TestCase):
    def test_free_base_plus_thumb_when_missing_exceeds_extra_quota(self):
        text=chart('(1000,1);(1000,2);(1000,4);')
        objects=engine('judgment',text)['objects']
        first=next(o for o in objects if o['kind']=='tap')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',1000,1008,first['point'],first['id'])])
        after=engine('complete',text,plan=seed)
        self.assertEqual(after['report']['status'],'valid')
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual({c['finger'] for c in after['contacts']},{'L.index','R.index','L.thumb'})
        self.assertEqual(after['packetCompletion']['packetsCompleted'],1)
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

class RoundThirteenPacketTest(unittest.TestCase):
    def test_hold_excursions_keep_certified_thumbs_in_assignment_pool(self):
        text=chart('hold(0,2500,1);hold(0,2500,4);'
                   '(1000,1);(1000,2);(1000,3);(1000,4);')
        seed=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,2500,[-.25,0]),
            contact(1,'R.index',0,2500,[1.25,0])])
        before=engine('check',text,plan=seed);after=engine('complete',text,plan=seed)
        self.assertEqual(after['report']['issues'],[])
        self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual({c['finger'] for c in after['contacts']},
                         {'L.index','R.index','L.thumb','R.thumb'})
        self.assertLessEqual(after['report']['physicalContactPeak'],5)
        self.assertLessEqual({h['judgment'] for h in before['report']['judgmentHits']},
                             {h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['report'],engine('check',text,plan=after)['report'])

class ProtectionBudgetSpanTest(unittest.TestCase):
    def fixture(self, times=(1500,3000,4500), distance=1):
        notes=('arc(0,100,0,0,s,1,1,0,none,false);'
               f'arc(0,100,{distance},{distance},s,1,1,1,none,false);'
               'arc(500,6000,0,0,s,1,1,0,none,false);'
               f'arc(500,6000,{distance},{distance},s,1,1,1,none,false);')
        return chart(notes+''.join(f'arc({t},{t+1},.5,.5,s,1,1,0,none,true)[arctap({t})];' for t in times))

    def proofs(self,text):
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[]))
        return [c for c in p['fingerPolicy']['certificates'] if c['kind']=='protection-budget-excursion-bound']

    def test_two_tokens_cover_two_separated_excursions(self):
        self.assertEqual(self.proofs(self.fixture((1500,3000))),[])

    def test_three_separated_excursions_exceed_two_tokens(self):
        proofs=self.proofs(self.fixture())
        self.assertTrue(proofs)
        self.assertEqual(proofs[0]['tokenUpperBound'],2)
        self.assertEqual(proofs[0]['separatedPacketCount'],3)
        self.assertEqual(proofs[0]['extraBeyondTwo'],1)

    def test_unseparated_downs_share_one_excursion(self):
        self.assertEqual(self.proofs(self.fixture((1500,1520))),[])

    def test_proximity_escape_prevents_budget_certificate(self):
        self.assertEqual(self.proofs(self.fixture(distance=.1)),[])

    def test_sequential_thumb_episodes_share_span_quota(self):
        text=self.fixture();source=engine('judgment',text)
        cs=[contact(0,'L.index',0,6100,[0,550/850]),contact(1,'R.index',1,6100,[1,550/850])]
        for i,o in enumerate(o for o in source['objects'] if o['kind']=='sky'):
            cs.append(contact(i+2,'L.thumb',o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(p['report']['issues'],[])
        self.assertTrue(p['fingerPolicy']['accepted'])
        self.assertEqual(p['report']['physicalContactPeak'],3)

    def test_later_touching_geometry_does_not_erase_earlier_budget_proof(self):
        text=self.fixture()+'arc(6001,7000,.5,.5,s,1,1,0,none,false);arc(6001,7000,.5,.5,s,1,1,1,none,false);'
        proofs=self.proofs(text)
        self.assertTrue(proofs)
        self.assertEqual(proofs[0]['extraBeyondTwo'],1)
        # Two earlier excursions still fit the token upper bound.
        text=self.fixture((1500,3000))+'arc(6001,7000,.5,.5,s,1,1,0,none,false);arc(6001,7000,.5,.5,s,1,1,1,none,false);'
        self.assertEqual(self.proofs(text),[])

    def test_single_color_packet_multiplicity_exceeds_one_token(self):
        prefix='arc(0,100,0,0,s,1,1,0,none,false);arc(500,6000,0,0,s,1,1,0,none,false);'
        pair=lambda t:f'({t},1);({t},4);'
        self.assertEqual(self.proofs(chart(prefix+pair(1500))),[])
        proofs=self.proofs(chart(prefix+pair(1500)+pair(3000)))
        self.assertTrue(proofs)
        p=next(p for p in proofs if p['lockedColorCount']==1)
        self.assertEqual((p['minimumDistinctFingers'],p['extraBeyondTwo'],p['tokenUpperBound']),(3,1,1))
        self.assertEqual(p['packetMultiplicities'],[2,2])
        self.assertEqual(p['requiredColoredLifts'],2)

    def test_dual_color_mixed_packet_multiplicity_exceeds_two_tokens(self):
        text=self.fixture((1500,3000))+'(3000,1);'
        proofs=self.proofs(text)
        p=next(p for p in proofs if p['lockedColorCount']==2)
        self.assertEqual(p['packetMultiplicities'],[1,2])
        self.assertEqual((p['requiredColoredLifts'],p['tokenUpperBound']),(3,2))
        self.assertEqual((p['minimumDistinctFingers'],p['extraBeyondTwo']),(3,1))


class Round25PrefixHorizonTest(unittest.TestCase):
    def proofs(self, clear):
        text=chart('arc(0,100,0,0,s,1,1,0,none,false);arc(0,100,1,1,s,1,1,1,none,false);'
                   'arc(500,6000,0,0,s,1,1,0,none,false);arc(500,6000,1,1,s,1,1,1,none,false);'
                   f'arc({clear-50},{clear},2,2,s,1,1,0,none,false);'+
                   ''.join(f'({t},2);' for t in (1500,3000,4500)))
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[]))
        return [c for c in p['fingerPolicy']['certificates'] if c['kind']=='protection-budget-excursion-bound']

    def test_distant_clear_allows_earlier_supported_prefix(self):
        proofs=self.proofs(5500)
        self.assertTrue(proofs)
        self.assertTrue(all(p['supportSpanMs'][1]<5500 for p in proofs))

    def test_clear_inside_refutation_horizon_rejects(self):
        self.assertFalse(self.proofs(4600))

    def test_final_tick_late_tap_is_not_a_necessity_certificate(self):
        text=chart('arc(0,800,0,0,s,1,1,0,none,false);(700,4);')
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[]))
        self.assertFalse([c for c in p['fingerPolicy']['certificates'] if c['kind']=='protection-budget-excursion-bound'])

    def test_single_down_single_lock_has_no_false_three_finger_bound(self):
        text=chart('arc(0,100,0,0,s,1,1,0,none,false);'
                   'arc(500,6000,0,0,s,1,1,0,none,false);'
                   'arc(1500,1501,.5,.5,s,.5,.5,0,none,true)[arctap(1500)];')
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[]))
        self.assertFalse([c for c in p['fingerPolicy']['certificates'] if c['kind']=='protection-budget-excursion-bound'])

class SchemeADualTrackTest(unittest.TestCase):
    def ergonomic(self,p):
        return [c for c in p['fingerPolicy']['certificates'] if c['basis']=='ergonomic']

    def test_sustained_four_holds_and_boundaries(self):
        for duration,count,expected in [(1000,4,True),(149,4,False),(1000,2,False)]:
            text=chart(''.join(f'hold(1000,{1000+duration},{lane});' for lane in range(1,count+1)))
            p=engine('solve',text)
            certs=self.ergonomic(p)
            self.assertEqual(bool(certs),expected)
            if expected:
                self.assertEqual(p['report']['physicalContactPeak'],4)
                self.assertTrue(p['fingerPolicy']['accepted'])
                self.assertTrue(p['fingerPolicy']['fingerScopeSupported'])
                self.assertTrue(any(s['usedInPlan'] for s in p['fingerPolicy']['multiFingerSegments']))
                self.assertEqual({c['finger'] for c in p['contacts']},{'L.index','R.index','L.thumb','R.thumb'})

    def test_fast_and_slow_alternating_chords(self):
        for gap in (79,150,225):
            notes=''
            for k in range(9):
                t=1000+k*gap;left=k%2==0;lane=1 if left else 4;x=0 if left else 1
                notes+=f'({t},{lane});arc({t},{t+1},{x},{x},s,1,1,0,none,true)[arctap({t})];'
            p=engine('solve',chart(notes));certs=self.ergonomic(p)
            self.assertTrue(certs, gap)
            self.assertTrue(all(c['costReductionRatio']>=.35 for c in certs))
            self.assertTrue(p['fingerPolicy']['accepted'])
            self.assertTrue(p['fingerPolicy']['fingerScopeSupported'])
            self.assertEqual({c['finger'] for c in p['contacts']},{'L.index','R.index','L.thumb','R.thumb'})
            self.assertTrue(any(s['usedInPlan'] for s in p['fingerPolicy']['multiFingerSegments']))
            for c in p['contacts']:
                self.assertTrue(c['finger'].endswith('.thumb') if c['path'][0]['point'][1]==0 else c['finger'].endswith('.index'))

    def test_ordinary_stream_cross_screen_and_isolated_doubles(self):
        cases=[''.join(f'({1000+k*100},{1+k%4});' for k in range(12)),
               ''.join(f'({1000+k*100},1);({1000+k*100},4);' for k in range(9)),
               ''.join(f'({1000+k*1000},1);({1000+k*1000},2);' for k in range(4))]
        for notes in cases:
            p=engine('solve',chart(notes));self.assertEqual(self.ergonomic(p),[])
            self.assertLessEqual(p['report']['physicalContactPeak'],2)
            self.assertTrue(all(c['finger'] in ('L.index','R.index') for c in p['contacts']))

class Round32ErgonomicClosureTest(unittest.TestCase):
    def test_embedded_four_chord_covers_both_alternating_runs(self):
        notes=''
        for k in range(9):
            t=1000+k*150;left=k%2==0;lane=1 if left else 4;x=0 if left else 1
            notes+=f'({t},{lane});arc({t},{t+1},{x},{x},s,1,1,0,none,true)[arctap({t})];'
            if k==4:notes+=f'({t},2);({t},3);'
        text=chart(notes);source=engine('judgment',text)
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[]))
        certs=[c for c in p['fingerPolicy']['certificates'] if c['kind']=='ergonomic-chord-alternation']
        covered={sid for c in certs for sid in c['downSources']}
        self.assertTrue(certs)
        self.assertLessEqual({o['id'] for o in source['objects'] if o['kind'] in ('tap','sky')},covered)
        self.assertTrue(all(c['minimumDistinctFingers']==4 for c in certs))

    def test_repair_adopts_only_certified_sustained_peak_increase(self):
        text=chart(''.join(f'hold(1000,3000,{lane});' for lane in range(1,5)))
        solved=engine('solve',text)
        repaired=engine('repair',text,plan=solved)
        self.assertTrue(repaired['fingerPolicy']['fingerScopeSupported'])
        self.assertEqual(repaired['report']['physicalContactPeak'],4)
        self.assertEqual(repaired['report'],engine('check',text,plan=repaired)['report'])
        self.assertTrue(any(s['basis']=='ergonomic' and s['usedInPlan'] for s in repaired['fingerPolicy']['multiFingerSegments']))

    def test_alternating_auxiliary_contacts_count_below_three_simultaneous(self):
        text=chart(''.join(f'({1000+k*150},{1 if k%2==0 else 4});arc({1000+k*150},{1001+k*150},{0 if k%2==0 else 1},{0 if k%2==0 else 1},s,1,1,0,none,true)[arctap({1000+k*150})];' for k in range(9)))
        p=engine('solve',text)
        self.assertEqual(p['report']['physicalContactPeak'],2)
        self.assertTrue(any(c['finger'].endswith('.thumb') for c in p['contacts']))
        d=engine('demands',text,plan=p)
        self.assertGreater(d['evidence']['multi']['extraStarts'],0)
        self.assertGreater(d['evidence']['multi']['score'],0)
        control=chart('(1000,1);(1000,4);(1300,1);(1300,4);')
        ordinary=engine('demands',control,plan=engine('solve',control))
        self.assertEqual(ordinary['evidence']['multi']['score'],0)

class Round33FastRollTest(unittest.TestCase):
    def e3(self,p):
        return [c for c in p['fingerPolicy']['certificates'] if c['kind']=='ergonomic-fast-roll']

    def test_fast_roll_and_four_triangle_cost_rejection(self):
        patterns=[([(1.75,0),(.95,.97),(.25,0),(.75,0),(.05,.97),(-.75,0)],True),
                  ([(1.75,0),(-.25,0),(.87,.97),(-.75,0),(1.25,0),(.14,.97),
                    (1.75,0),(.75,0),(1.50,.97),(-.75,0),(.25,0),(-.50,.97)],False)]
        for points,expected in patterns:
            notes=''
            for k,(x,y) in enumerate(points):
                t=1000+56*k
                if y:notes+=f'arc({t},{t+1},{x},{x},s,{y},{y},0,none,true)[arctap({t})];'
                else:notes+=f'({t},{round(x*2+1.5)});'
            p=engine('check',chart(notes),plan=dict(format='execution-plan/2',contacts=[]))
            self.assertEqual(bool(self.e3(p)),expected)
            for c in self.e3(p):self.assertGreaterEqual(c['costReductionRatio'],.40)

    def test_two_index_controls_stay_uncertified(self):
        for gap in (56,70,100):
            notes=''.join(f'({1000+k*gap},{1 if k%2 else 4});' for k in range(12))
            p=engine('solve',chart(notes))
            self.assertEqual(self.e3(p),[])
            self.assertEqual(p['report']['physicalContactPeak'],1)
            self.assertTrue(all(c['finger'] in ('L.index','R.index') for c in p['contacts']))

class Round33GeometryTest(unittest.TestCase):
    def test_certified_alternation_geometry_and_two_index_zero(self):
        notes=''.join(f'({1000+k*150},{1 if k%2==0 else 4});arc({1000+k*150},{1001+k*150},{0 if k%2==0 else 1},{0 if k%2==0 else 1},s,1,1,0,none,true)[arctap({1000+k*150})];' for k in range(9))
        text=chart(notes);p=engine('solve',text);d=engine('demands',text,plan=p)
        self.assertGreater(d['evidence']['multi']['score'],0)
        self.assertGreater(d['evidence']['multi_geometry']['score'],0)
        text=chart('(1000,1);(1000,4);(1300,1);(1300,4);')
        d=engine('demands',text,plan=engine('solve',text))
        self.assertEqual(d['evidence']['multi_geometry']['score'],0)


class Round35OccupancyTest(unittest.TestCase):
    def test_color_aware_occupancy_and_expired_tail(self):
        for end,expected in [(2000,True),(900,False)]:
            text=chart(f'arc(0,{end},.5,.5,s,1,1,0,none,false);arc(0,{end},.5,.5,s,1,1,1,none,false);(1000,1);(1000,4);')
            p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[]))
            certs=[c for c in p['fingerPolicy']['certificates'] if c['kind']=='ergonomic-concurrent-occupancy']
            self.assertEqual(bool(certs),expected)
            if expected:
                self.assertEqual(certs[0]['extraBeyondTwo'],2)
                self.assertEqual(certs[0]['basis'],'ergonomic')
                self.assertEqual(len(certs[0]['downSources']),2)
                self.assertEqual(len(certs[0]['continuousSources']),2)

    def test_occupancy_repair_preserves_full_ledger(self):
        text=chart('arc(0,2000,0,0,s,1,1,0,none,false);arc(0,2000,1,1,s,1,1,1,none,false);(1000,2);(1000,3);')
        source=engine('judgment',text);arcs=[o for o in source['objects'] if o['kind']=='arc']
        cs=[contact(i,('L.index','R.index')[i],0,2000,o['point']) for i,o in enumerate(arcs)]
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs));q=engine('complete',text,plan=p)
        self.assertFalse(q['report']['issues'])
        self.assertTrue(q['fingerPolicy']['accepted'])
        self.assertEqual(q['report']['physicalContactPeak'],4)
        self.assertLessEqual({h['judgment'] for h in p['report']['judgmentHits']},{h['judgment'] for h in q['report']['judgmentHits']})

    def test_carrier_closure_requires_same_physical_episode(self):
        text=chart('hold(0,1500,1);hold(0,1500,4);'
                   'arc(0,2000,0,0,s,1,1,0,none,false);'
                   'arc(0,2000,1,1,s,1,1,1,none,false);'
                   'arc(2000,2600,0,0,s,1,1,0,none,false);')
        source=engine('judgment',text);objects=source['objects'];cs=[]
        for i,o in enumerate(objects[:4]):
            end=2600 if i==2 else o['endMs']
            cs.append(contact(i,('L.index','R.index','L.thumb','R.thumb')[i],0,end,o['point']))
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertTrue(p['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(p['fingerPolicy']['accepted'])
        import copy
        split=copy.deepcopy(cs);split[2]['endMs']=2000;split[2]['path'][-1]['timeMs']=2000
        split.append(contact(4,'L.thumb',2000,2600,objects[-1]['point']))
        q=engine('check',text,plan=dict(format='execution-plan/2',contacts=split))
        self.assertFalse(q['fingerPolicy']['fingerScopeSupported'])
