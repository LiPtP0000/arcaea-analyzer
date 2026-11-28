"""A common idle boundary can reset roles without changing actual inputs."""
import unittest
from contextlib import contextmanager
from pathlib import Path
from tests.judgment.test_source import engine,chart
from tests.execution.test_schedule import contact


class RoleOptimizationTest(unittest.TestCase):
    def test_composed_feedback_reconstructs_complete_checked_state_and_actual_objective(self):
        import copy
        text,seed=self.joint_fixture(blocks=2);source=engine('judgment',text);before=engine('check',text,plan=seed)
        with self.joint_settings(enabled=True,maximumExactProposals=16,maximumRounds=2,
                feedbackRegions={'enabled':True,'maximumStrata':8,'carryAcceptedState':True},retainReplayPassingAlternatives=True):
            after=engine('roles',text,plan=seed)
        joint=after['roleOptimization']['adjacentWindows']
        self.assertEqual(after['report'],before['report']);self.assertLessEqual(joint['exactProposals'],16)
        alternatives=joint['replayPassingAlternatives'];combined=[a for a in alternatives if a['composedOnCheckedIncumbent']]
        self.assertTrue(combined)
        objects={o['id']:o for o in source['objects']}
        for index,a in enumerate(alternatives):
            restored=copy.deepcopy(seed);assignments={c['contact']:c['finger'] for c in a['fingerChangesFromInput']}
            for c in restored['contacts']:
                if c['id'] in assignments:c['finger']=assignments[c['id']]
            actual=engine('check',text,plan=restored);self.assertEqual(actual['report'],before['report'])
            self.assertEqual(actual['fingerPolicy'],before['fingerPolicy'])
            self.assertAlmostEqual(actual['measurements']['cost']['total'],a['W'],places=8)
            self.assertAlmostEqual(actual['measurements']['tail2s'],a['tail2s'],places=8)
            self.assertAlmostEqual(actual['measurements']['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds'],a['actualSideExposureCoordinateSquaredSeconds'],places=8)
            contacts={c['id']:c for c in restored['contacts']};packets={}
            for h in actual['report']['judgmentHits']:
                o=objects[h['source']];packets.setdefault(o['timeMs'],[]).append(contacts[h['contact']])
            crossed=sum(1 for packet in packets.values() for l in packet for r in packet
                if l['finger']=='L.index' and r['finger']=='R.index' and l['path'][0]['point'][0]>r['path'][0]['point'][0]+1e-7)
            self.assertEqual(crossed,a['actualCrossedPackets'])
            if a['composedOnCheckedIncumbent']:
                self.assertIsNotNone(a['parentAlternativeIndex']);self.assertLess(a['parentAlternativeIndex'],index)
                self.assertTrue(a['fullTimelineAndFrozenPolicyReplayed'])

    def test_composed_feedback_preserves_mirror_shift_order_and_fixed_scope(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,seed=self.joint_fixture(**options)
            with self.joint_settings(enabled=True,feedbackRegions={'enabled':True,'maximumStrata':8,'carryAcceptedState':True}):
                after=engine('roles',text,plan=seed)
            self.assertEqual(after['report']['status'],'valid');self.assertLessEqual(after['roleOptimization']['adjacentWindows']['exactProposals'],32)
            values.append((after['measurements']['cost']['total'],after['measurements']['tail2s']))
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)
        text,seed=self.frozen_fixture(zero_score=True);seed['contacts'][0]['finger']='L.middle'
        before=engine('check',text,plan=seed)
        with self.joint_settings(role_changes={'frozenCertifiedExtras':{'enabled':True,'diagnosticOnly':{'enabled':True}}},
                feedbackRegions={'enabled':True,'maximumStrata':8,'carryAcceptedState':True},retainReplayPassingAlternatives=True):
            after=engine('roles',text,plan=seed)
        self.assertEqual(after['report'],before['report']);self.assertEqual(after['fingerPolicy'],before['fingerPolicy'])
        self.assertFalse(after['fingerPolicy']['accepted'])

    def test_feedback_retains_reconstructable_full_role_alternatives_within_exact_cap(self):
        import copy
        text,seed=self.joint_fixture();before=engine('check',text,plan=seed)
        with self.joint_settings(enabled=True,maximumExactProposals=8,maximumRounds=2,
                feedbackRegions={'enabled':True,'maximumStrata':8},retainReplayPassingAlternatives=True):
            after=engine('roles',text,plan=seed)
        joint=after['roleOptimization']['adjacentWindows']
        self.assertEqual(before['report'],after['report']);self.assertLessEqual(joint['exactProposals'],8)
        self.assertTrue(joint['replayPassingAlternatives'])
        for round in joint['rounds']:
            self.assertLessEqual(round['exactProposals'],4)
            reserved=[r for r in joint['feedbackRegions']['reservedWindows'] if r['round']==round['round']]
            self.assertLessEqual(len(reserved),2)
            self.assertEqual(len({r['firstComponent'] for r in reserved}),len(reserved))
            self.assertTrue(all(r['regionSideGainCoordinateSquaredSeconds']>0 for r in reserved))
        for alternative in joint['replayPassingAlternatives']:
            complete=copy.deepcopy(seed);changes={c['contact']:c['finger'] for c in alternative['fingerChangesFromInput']}
            for c in complete['contacts']:
                if c['id'] in changes:c['finger']=changes[c['id']]
            actual=engine('check',text,plan=complete)
            self.assertEqual(actual['report'],before['report'])
            self.assertEqual(actual['fingerPolicy'],before['fingerPolicy'])
            self.assertAlmostEqual(actual['measurements']['cost']['total'],alternative['W'],places=8)
            self.assertAlmostEqual(actual['measurements']['tail2s'],alternative['tail2s'],places=8)
            self.assertTrue(alternative['independentPolicyAndWholePoolSelectionRequired'])
            self.assertFalse(alternative['bAccepted'])

    def test_feedback_preserves_mirror_translation_and_event_order(self):
        values=[];reserved=0
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,seed=self.joint_fixture(**options)
            with self.joint_settings(enabled=True,feedbackRegions={'enabled':True,'maximumStrata':8}):
                after=engine('roles',text,plan=seed)
            joint=after['roleOptimization']['adjacentWindows'];reserved+=len(joint['feedbackRegions']['reservedWindows'])
            self.assertLessEqual(joint['exactProposals'],32)
            self.assertEqual(after['report']['status'],'valid')
            values.append((after['measurements']['cost']['total'],after['measurements']['tail2s']))
        self.assertGreater(reserved,0)
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)

    def test_feedback_cannot_expand_zero_or_single_exact_slot_budgets(self):
        text,seed=self.joint_fixture()
        before=engine('check',text,plan=seed)
        for carry in (False,True):
            for limit in (0,1):
                with self.joint_settings(enabled=True,maximumExactProposals=limit,maximumRounds=1,
                        feedbackRegions={'enabled':True,'maximumStrata':8,'carryAcceptedState':carry},retainReplayPassingAlternatives=True):
                    after=engine('roles',text,plan=seed)
                joint=after['roleOptimization']['adjacentWindows']
                self.assertEqual(after['report'],before['report'])
                self.assertLessEqual(joint['exactProposals'],limit)
                self.assertLessEqual(len(joint['replayPassingAlternatives']),limit)
                self.assertEqual(joint['feedbackRegions']['reservedWindows'],[])

    def test_feedback_keeps_zero_score_and_unproved_extra_fingers_frozen(self):
        for unknown in (False,True):
            text,seed=self.frozen_fixture(zero_score=True)
            if unknown:seed['contacts'][0]['finger']='L.middle'
            before=engine('check',text,plan=seed)
            with self.joint_settings(role_changes={'frozenCertifiedExtras':{'enabled':True,'diagnosticOnly':{'enabled':True}}},
                    feedbackRegions={'enabled':True,'maximumStrata':8},retainReplayPassingAlternatives=True):
                after=engine('roles',text,plan=seed)
            self.assertEqual(after['report'],before['report']);self.assertEqual(after['fingerPolicy'],before['fingerPolicy'])
            self.assertEqual(after['report']['timelineAudit']['physicalInputConsumptions'],before['report']['timelineAudit']['physicalInputConsumptions'])
            self.assertEqual([c for c in before['contacts'] if 'index' not in c['finger']],
                             [c for c in after['contacts'] if 'index' not in c['finger']])
            if unknown:self.assertFalse(after['fingerPolicy']['accepted'])

    @contextmanager
    def joint_settings(self,role_changes=None,**changes):
        import os,tempfile
        from unittest.mock import patch
        from arcaea.app.pipeline import configuration,rule_definitions
        from arcaea.common import json_codec as json
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);decks=rule_definitions();decks['execution.json']['search']['roleOptimization']['adjacentWindows'].update(changes)
            if role_changes:decks['execution.json']['search']['roleOptimization'].update(role_changes)
            for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
            profile=configuration();profile['rules']=str(folder);path=folder/'profile.json';path.write_text(json.dumps(profile))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(path)):yield

    def joint_fixture(self,shift=0,mirror=False,reverse=False,scale=1,blocks=1):
        from arcaea.common import json_codec as json
        fixture=json.loads((Path(__file__).resolve().parents[1]/'fixtures/adjacent-roles.json').read_bytes())
        notes=[dict(time=(n['time']+block*6000)*scale+shift,lane=5-n['lane'] if mirror else n['lane']) for block in range(blocks) for n in fixture['notes']]
        text=chart(''.join(f'({n["time"]},{n["lane"]});' for n in (reversed(notes) if reverse else notes)))
        source=engine('judgment',text);assignments={(a['time'],a['lane']):a['finger'] for a in fixture['assignments']};cs=[]
        for o in source['objects']:
            lane=round((o['point'][0]+.75)*2);original_lane=5-lane if mirror else lane
            raw=o['timeMs']+source['timeOriginMs'];original_time=round((raw-shift)/scale)%6000
            hand=assignments[original_time,original_lane]
            if mirror:hand='R.index' if hand=='L.index' else 'L.index'
            cs.append(contact(len(cs),hand,o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        return text,dict(format='execution-plan/2',contacts=cs)

    def test_joint_windows_improve_pressure_without_changing_inputs(self):
        text,seed=self.joint_fixture()
        with self.joint_settings(enabled=False):before=engine('roles',text,plan=seed)
        with self.joint_settings(enabled=True):after=engine('roles',text,plan=seed)
        self.assertEqual(after['report']['status'],'valid')
        self.assertEqual(after['report'],before['report'])
        self.assertLess(after['measurements']['tail2s'],before['measurements']['tail2s'])
        roles=after['roleOptimization'];self.assertLessEqual(roles['workAfter'],roles['minimumCandidateBurden']*roles['burdenBudget']+1e-8)
        joint=roles['adjacentWindows'];self.assertEqual(joint['status'],'reassigned')
        self.assertLessEqual(joint['exactProposals'],32);self.assertEqual(joint['replayRejected'],0)
        self.assertTrue(all(2<=p['endComponentExclusive']-p['firstComponent']<=4 for p in joint['accepted']))
        for a,b in zip(before['contacts'],after['contacts']):
            for key in ('id','path','startMs','endMs','pressSource'):self.assertEqual(a[key],b[key])
        self.assertEqual([c['finger'] for c in after['contacts'][:2]],[c['finger'] for c in seed['contacts'][:2]])

    def test_joint_windows_preserve_mirror_shift_and_statement_order(self):
        measurements=[]
        for options in ({},{'shift':2000,'mirror':True},{'reverse':True}):
            text,seed=self.joint_fixture(**options)
            with self.joint_settings(enabled=True):after=engine('roles',text,plan=seed)
            self.assertEqual(after['report']['status'],'valid')
            self.assertEqual(after['report']['coverage'],1)
            measurements.append((after['measurements']['cost']['total'],after['measurements']['tail2s']))
        for measured in measurements[1:]:
            for a,b in zip(measured,measurements[0]):self.assertAlmostEqual(a,b,places=8)

    def test_joint_preview_and_exact_budgets_preserve_the_full_ledger(self):
        text,seed=self.joint_fixture(scale=8)
        with self.joint_settings(enabled=False):before=engine('roles',text,plan=seed)
        with self.joint_settings(enabled=True,maximumPreviewEvents=1):limited=engine('roles',text,plan=seed)
        self.assertEqual(limited['contacts'],before['contacts'])
        self.assertEqual(limited['report'],before['report'])
        self.assertEqual(limited['roleOptimization']['adjacentWindows']['status'],'preview-event-budget-exhausted')
        self.assertTrue(limited['roleOptimization']['adjacentWindows']['previewEventsTruncated'])
        with self.joint_settings(enabled=True,maximumPreviewWindows=1,maximumPreviewSamples=32,maximumExactProposals=1,maximumRounds=1):
            bounded=engine('roles',text,plan=seed)
        joint=bounded['roleOptimization']['adjacentWindows']
        self.assertLessEqual(joint['exactProposals'],1);self.assertLessEqual(joint['previewSamples'],32)
        self.assertGreater(joint['rounds'][0]['unscoredWindowsDueBudget'],0)
        self.assertEqual(bounded['report'],before['report'])

    def test_later_unnecessary_crossed_chord_is_reassigned_without_moving_inputs(self):
        text=chart('(0,1);(0,4);(1000,1);(1000,4);');source=engine('judgment',text)
        ids={(o['timeMs'],o['point'][0]):o['id'] for o in source['objects']}
        cs=[contact(0,'L.index',0,8,[-.25,0],ids[0,-.25]),contact(1,'R.index',0,8,[1.25,0],ids[0,1.25]),
            contact(2,'L.index',1000,1008,[1.25,0],ids[1000,1.25]),contact(3,'R.index',1000,1008,[-.25,0],ids[1000,-.25])]
        plan=dict(format='execution-plan/2',contacts=cs);before=engine('check',text,plan=plan);after=engine('roles',text,plan=plan)
        self.assertEqual(after['report'],before['report'])
        self.assertEqual(after['roleOptimization']['crossedPacketsBefore'],1)
        self.assertEqual(after['roleOptimization']['crossedPacketsAfter'],0)
        self.assertLessEqual(after['roleOptimization']['workAfter'],after['roleOptimization']['minimumCandidateBurden']*after['roleOptimization']['burdenBudget']+1e-8)
        self.assertEqual([c['path'] for c in after['contacts']],[c['path'] for c in cs])

    def test_crossed_first_packet_is_legal_and_global_hand_anchor_is_preserved(self):
        text=chart('(0,1);arc(0,1,1,1,s,1,1,0,none,true)[arctap(0)];');source=engine('judgment',text)
        tap=next(o['id'] for o in source['objects'] if o['kind']=='tap');sky=next(o['id'] for o in source['objects'] if o['kind']=='sky')
        cs=[contact(0,'L.index',-5,3,[1,550/850],sky),contact(1,'R.index',5,13,[-.25,0],tap)]
        p=engine('roles',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(p['report']['status'],'valid')
        self.assertEqual(p['roleOptimization']['components'],1)
        self.assertEqual(p['roleOptimization']['crossedPacketsBefore'],1)
        self.assertEqual(p['roleOptimization']['crossedPacketsAfter'],1)
        self.assertEqual([c['finger'] for c in p['contacts']],['L.index','R.index'])

    def test_unresolved_shortcut_is_preserved_while_other_roles_can_improve(self):
        text=chart(''.join(f'({i*100},1);' for i in range(16))+
            'arc(5000,5100,0,0,s,1,1,0,none,false);arc(5100,5101,0,0,s,1,1,0,none,true)[arctap(5100)];')
        source=engine('judgment',text)
        taps=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['timeMs'])
        cs=[contact(i,'L.index',i*100,i*100+8,[-.25,0],o['id']) for i,o in enumerate(taps)]
        sky=next(o['id'] for o in source['objects'] if o['kind']=='sky')
        cs.append(contact(16,'R.index',5100,5108,[0,550/850],sky))
        plan=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=plan);after=engine('roles',text,plan=plan)
        self.assertTrue(any(e['rule']=='T003' for e in before['report']['issues']))
        self.assertEqual(after['report'],before['report'])
        self.assertEqual(after['roleOptimization']['status'],'reassigned')
        self.assertEqual(after['fingerPolicy']['status'],'two-index-search-unresolved')

    def test_free_index_is_used_instead_of_unnecessary_same_hand_work(self):
        text=chart(''.join(f'({i*100},1);' for i in range(16)))
        source=engine('judgment',text)
        cs=[contact(i,'L.index',i*100,i*100+8,[-.25,0],o['id']) for i,o in enumerate(source['objects'])]
        original=dict(format='execution-plan/2',contacts=cs)
        before=engine('check',text,plan=original);after=engine('roles',text,plan=original)
        self.assertEqual(after['report'],before['report'])
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        self.assertEqual(after['contacts'][0]['finger'],'L.index')
        self.assertTrue(all(a['finger']!=b['finger'] for a,b in zip(after['contacts'],after['contacts'][1:])))
        self.assertEqual(after['roleOptimization']['status'],'reassigned')
        self.assertLess(after['roleOptimization']['workAfter'],after['roleOptimization']['workBefore'])
        for a,b in zip(cs,after['contacts']):
            self.assertEqual(a['path'],b['path'])
            self.assertEqual((a['startMs'],a['endMs'],a['pressSource']),
                             (b['startMs'],b['endMs'],b['pressSource']))

    def test_pure_phase_gap_does_not_split_a_nominal_chord(self):
        text=chart('(0,1);arc(0,1,1,1,s,1,1,0,none,true)[arctap(0)];')
        source=engine('judgment',text)
        tap=next(o['id'] for o in source['objects'] if o['kind']=='tap')
        sky=next(o['id'] for o in source['objects'] if o['kind']=='sky')
        cs=[contact(0,'L.index',-5,3,[-.25,0],tap),contact(1,'R.index',5,13,[1,550/850],sky)]
        p=engine('roles',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'])
        self.assertEqual(p['roleOptimization']['components'],1)
        self.assertEqual([c['finger'] for c in p['contacts']],['L.index','R.index'])

    def test_continuous_episode_roles_cannot_change_inside_a_busy_component(self):
        text=chart('arc(0,1000,0,1,s,1,1,0,none,false);arc(0,1000,1,0,s,1,1,1,none,false);')
        cs=[contact(0,'L.index',0,1000,[0,550/850],path=[dict(timeMs=0,point=[0,550/850]),dict(timeMs=1000,point=[1,550/850])]),
            contact(1,'R.index',1,1000,[.999,550/850],path=[dict(timeMs=1,point=[.999,550/850]),dict(timeMs=1000,point=[0,550/850])])]
        p=engine('roles',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(p['roleOptimization']['components'],1)
        self.assertEqual([c['finger'] for c in p['contacts']],['L.index','R.index'])
        self.assertEqual(p['report']['coverage'],1)

    def test_extra_finger_scope_is_left_to_necessity_search(self):
        text=chart('(0,1);(0,2);(0,4);');p=engine('solve',text)
        q=engine('roles',text,plan=p)
        self.assertEqual(q['roleOptimization']['reason'],'extra-finger-scope-is-preserved')
        self.assertEqual(q['contacts'],p['contacts'])
        self.assertEqual(q['fingerPolicy']['status'],'necessary-chord-certified')

    def frozen_fixture(self,mirror=False,shift=0,reverse=False,zero_score=False):
        notes=[f'({i*100+shift},1);' for i in range(16)]
        notes += [f'({3000+shift},2);',f'({3000+shift},4);']
        notes += ([f'arc({3000+shift},{3001+shift},0,0,s,1,1,0,none,designant)[arctap({3000+shift})];'] if zero_score else [f'({3000+shift},1);'])
        if mirror:
            import re
            notes=[re.sub(r'\((\d+),([1-4])\);',lambda m:f'({m[1]},{5-int(m[2])});',n) for n in notes]
        text=chart(''.join(reversed(notes) if reverse else notes));source=engine('judgment',text);cs=[]
        for o in source['objects']:
            if o['auxiliary']:continue
            t=o['timeMs'];point=o['point'];finger='L.index'
            if t==3000:
                if o['kind']=='sky' or point[0]==(1.25 if mirror else -.25):finger='L.middle'
                elif point[0]==(-.25 if mirror else 1.25):finger='R.index'
            if mirror:finger=('R' if finger[0]=='L' else 'L')+finger[1:]
            cs.append(contact(len(cs),finger,t,t+8,point,o['id']))
        return text,dict(format='execution-plan/2',contacts=cs)

    def test_certified_extra_is_frozen_while_base_run_can_alternate(self):
        text,seed=self.frozen_fixture();before=engine('check',text,plan=seed)
        self.assertEqual(before['fingerPolicy']['status'],'necessary-chord-certified')
        with self.joint_settings(role_changes={'frozenCertifiedExtras':{'enabled':True}}):after=engine('roles',text,plan=seed)
        self.assertEqual(after['report'],before['report'])
        self.assertEqual(after['fingerPolicy'],before['fingerPolicy'])
        self.assertLess(after['measurements']['cost']['total'],before['measurements']['cost']['total'])
        ordinary=sorted((c for c in after['contacts'] if c['startMs']<3000),key=lambda c:c['startMs'])
        self.assertTrue(all(a['finger']!=b['finger'] for a,b in zip(ordinary,ordinary[1:])))
        for a,b in zip(seed['contacts'],after['contacts']):
            if 'index' not in a['finger']:self.assertEqual(a,b)
            self.assertEqual({k:v for k,v in a.items() if k!='finger'},{k:v for k,v in b.items() if k!='finger'})
        proof=after['roleOptimization']['frozenExtras'];self.assertEqual(len(proof['actualConsumption']),1)
        self.assertAlmostEqual(proof['geometryBefore']['sameHandPairSeconds'],.008)
        self.assertAlmostEqual(proof['geometryBefore']['squaredSpanCoordinateSeconds'],.002)
        self.assertAlmostEqual(proof['geometryBefore']['peakSpanCoordinates'],.5)
        for key,value in proof['geometryBefore'].items():self.assertLessEqual(proof['geometryAfter'][key],value+1e-9)

    def test_frozen_scope_mirror_shift_and_equivalent_event_order(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,seed=self.frozen_fixture(**options)
            with self.joint_settings(role_changes={'frozenCertifiedExtras':{'enabled':True}}):after=engine('roles',text,plan=seed)
            self.assertEqual(after['report']['status'],'valid')
            self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
            values.append((after['measurements']['cost']['total'],after['measurements']['tail2s'],after['roleOptimization']['frozenExtras']['geometryAfter']))
        for work,tail,geometry in values[1:]:
            self.assertAlmostEqual(work,values[0][0],places=8);self.assertAlmostEqual(tail,values[0][1],places=8)
            for key,value in geometry.items():self.assertAlmostEqual(value,values[0][2][key],places=8)

    def test_optional_extra_cannot_be_admitted_by_supplied_certificates(self):
        text=chart('(0,1);(1000,4);');source=engine('judgment',text)
        seed=dict(format='execution-plan/2',contacts=[contact(i,'L.middle' if i else 'L.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate(source['objects'])],fingerPolicy=dict(fingerScopeSupported=True,status='necessary-chord-certified'))
        with self.joint_settings(role_changes={'frozenCertifiedExtras':{'enabled':True}}):after=engine('roles',text,plan=seed)
        self.assertEqual(after['contacts'],seed['contacts'])
        self.assertEqual(after['roleOptimization']['reason'],'extra-finger-necessity-unresolved')
        self.assertFalse(after['fingerPolicy']['fingerScopeSupported'])

    def test_zero_score_extra_consumption_is_preserved(self):
        text,seed=self.frozen_fixture(zero_score=True)
        before=engine('check',text,plan=seed)
        with self.joint_settings(role_changes={'frozenCertifiedExtras':{'enabled':True}}):after=engine('roles',text,plan=seed)
        self.assertEqual(before['report'],after['report']);self.assertTrue(after['fingerPolicy']['fingerScopeSupported'])
        proof=after['roleOptimization']['frozenExtras'];self.assertTrue(proof['actualConsumptionExactlyPreserved'])
        self.assertEqual(after['measurements']['sourceJudgments'],after['measurements']['scoreCount']+1)

    def test_unresolved_extras_can_only_be_optimized_as_frozen_unaccepted_diagnostics(self):
        text,seed=self.frozen_fixture();seed['contacts'][0]['finger']='L.middle'
        before=engine('check',text,plan=seed)
        self.assertFalse(before['fingerPolicy']['fingerScopeSupported'])
        with self.joint_settings(role_changes={'frozenCertifiedExtras':{'enabled':True,'diagnosticOnly':{'enabled':True}}}):
            after=engine('roles',text,plan=seed)
        self.assertEqual(after['report'],before['report']);self.assertEqual(after['fingerPolicy'],before['fingerPolicy'])
        self.assertFalse(after['fingerPolicy']['accepted']);self.assertFalse(after['fingerPolicy']['fingerScopeSupported'])
        self.assertLess(after['measurements']['cost']['total'],before['measurements']['cost']['total'])
        for old,new in zip(seed['contacts'],after['contacts']):
            if 'index' not in old['finger']:self.assertEqual(old,new)
        proof=after['roleOptimization']['frozenExtras'];self.assertTrue(after['roleOptimization']['diagnosticOnly'])
        self.assertTrue(proof['scopeRemainsUnresolved']);self.assertTrue(proof['completeFingerPolicyExactlyPreserved'])
        self.assertEqual(proof['extraEpisodes'],before['fingerPolicy']['extraEpisodes'])

    def test_diagnostic_flag_does_not_enable_the_normal_frozen_branch_or_admit_forged_scope(self):
        text,seed=self.frozen_fixture();seed['contacts'][0]['finger']='L.middle'
        seed['fingerPolicy']=dict(accepted=True,fingerScopeSupported=True,status='necessary-chord-certified')
        with self.joint_settings(role_changes={'frozenCertifiedExtras':{'enabled':False,'diagnosticOnly':{'enabled':True}}}):
            after=engine('roles',text,plan=seed)
        self.assertEqual(after['contacts'],seed['contacts']);self.assertFalse(after['fingerPolicy']['accepted'])
        self.assertEqual(after['roleOptimization']['reason'],'extra-finger-scope-is-preserved')

    def test_frozen_diagnostic_mirror_shift_and_order_preserve_unknown_status(self):
        values=[]
        for kw in ({},dict(mirror=True,shift=2000),dict(reverse=True)):
            text,seed=self.frozen_fixture(**kw)
            seed['contacts'][0]['finger']='R.middle' if kw.get('mirror') else 'L.middle'
            before=engine('check',text,plan=seed)
            with self.joint_settings(role_changes={'frozenCertifiedExtras':{'enabled':True,'diagnosticOnly':{'enabled':True}},'globalOrientation':{'enabled':True}}):
                after=engine('roles',text,plan=seed)
            self.assertEqual(after['fingerPolicy'],before['fingerPolicy']);self.assertFalse(after['fingerPolicy']['accepted'])
            values.append((after['measurements']['cost']['total'],after['measurements']['tail2s']))
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)

    def test_global_orientation_can_correct_initial_sustained_wrong_side(self):
        text=chart('arc(0,1000,1,1,s,1,1,0,none,false);(500,1);')
        source=engine('judgment',text);tap=next(o for o in source['objects'] if o['kind']=='tap')
        seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[1,550/850]),contact(1,'R.index',500,508,tap['point'],tap['id'])])
        before=engine('roles',text,plan=seed)
        self.assertEqual([c['finger'] for c in before['contacts']],['L.index','R.index'])
        with self.joint_settings(role_changes={'globalOrientation':{'enabled':True}}):after=engine('roles',text,plan=seed)
        self.assertEqual(after['report'],before['report'])
        self.assertEqual([c['finger'] for c in after['contacts']],['R.index','L.index'])
        audit=after['roleOptimization']['globalOrientation']
        self.assertAlmostEqual(audit['exposureBefore'],.25+.008*.75**2)
        self.assertAlmostEqual(audit['exposureAfter'],0)
        self.assertLessEqual(after['measurements']['tail2s'],audit['fixedTailLimit']+1e-9)
        self.assertFalse(after['roleOptimization']['firstComponentAnchored'])

    def test_side_integral_midline_root_and_equivalent_path_subdivision(self):
        text=chart('arc(0,1000,0,1,s,1,1,0,none,false);')
        values=[]
        for middle in (False,True):
            path=[dict(timeMs=0,point=[0,550/850])]
            if middle:path.append(dict(timeMs=500,point=[.5,550/850]))
            path.append(dict(timeMs=1000,point=[1,550/850]))
            seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[0,550/850],path=path)])
            with self.joint_settings(role_changes={'globalOrientation':{'enabled':True}}):after=engine('roles',text,plan=seed)
            values.append(after['roleOptimization']['globalOrientation']['exposureBefore'])
            self.assertAlmostEqual(values[-1],1/24,places=10)
            self.assertEqual(after['report']['status'],'valid')
            raw=after['measurements']['ergonomics'];self.assertAlmostEqual(raw['contactTravelCoordinates'],1)
            self.assertAlmostEqual(raw['inContactMotionSeconds'],1);self.assertAlmostEqual(raw['peakInContactSpeedCoordinatesPerSecond'],1)
        self.assertEqual(values[0],values[1])

    def test_global_and_frozen_frontiers_preserve_mirror_shift_order(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,seed=self.frozen_fixture(**options)
            with self.joint_settings(role_changes={'globalOrientation':{'enabled':True},'frozenCertifiedExtras':{'enabled':True}}):after=engine('roles',text,plan=seed)
            before=engine('check',text,plan=seed);self.assertEqual(after['report'],before['report'])
            self.assertEqual(after['fingerPolicy'],before['fingerPolicy'])
            audit=after['roleOptimization']['globalOrientation'];values.append((after['measurements']['cost']['total'],after['measurements']['tail2s'],audit['exposureAfter']))
        for other in values[1:]:
            for x,y in zip(values[0],other):self.assertAlmostEqual(x,y,places=8)

    def test_same_distance_slower_contact_has_lower_speed_but_same_travel(self):
        values=[]
        for duration in (1000,2000):
            text=chart(f'arc(0,{duration},0,1,s,1,1,0,none,false);')
            path=[dict(timeMs=0,point=[0,550/850]),dict(timeMs=duration,point=[1,550/850])]
            p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,duration,[0,550/850],path=path)]))
            self.assertEqual(p['report']['status'],'valid');values.append(p['measurements']['ergonomics'])
        self.assertEqual(values[0]['contactTravelCoordinates'],values[1]['contactTravelCoordinates'])
        self.assertAlmostEqual(values[1]['peakInContactSpeedCoordinatesPerSecond'],values[0]['peakInContactSpeedCoordinatesPerSecond']/2)
        self.assertAlmostEqual(values[1]['baseIndexSideExposureCoordinateSquaredSeconds'],2*values[0]['baseIndexSideExposureCoordinateSquaredSeconds'])

    def test_alternating_crossed_posture_is_measured_even_without_a_chord(self):
        text=chart('(0,1);(100,4);(200,1);(300,4);');source=engine('judgment',text)
        cs=[contact(i,'R.index' if o['point'][0]<.5 else 'L.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate(source['objects'])]
        before=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(before['report']['status'],'valid')
        self.assertAlmostEqual(before['measurements']['ergonomics']['estimatedIndexCrossingCoordinateSquaredSeconds'],1.5**2*.108)
        with self.joint_settings(role_changes={'globalOrientation':{'enabled':True,'airCrossing':{'enabled':True}}}):after=engine('roles',text,plan=before)
        self.assertEqual(after['report'],before['report'])
        self.assertAlmostEqual(after['measurements']['ergonomics']['estimatedIndexCrossingCoordinateSquaredSeconds'],0)
        self.assertEqual(after['roleOptimization']['crossedPacketsBefore'],0)
        self.assertTrue(after['roleOptimization']['globalOrientation']['airCrossing']['enabled'])

    def air_fixture(self,mirror=False,shift=0,reverse=False):
        # E=.3125*.0128=.5*.008 in the two orientations, but their exact
        # crossing integrals differ (different separation amplitudes).
        events=[(0,1,'L.index'),(0,.25,'R.index'),(1000,0,'L.index'),(1000,1,'R.index')]
        notes=[]
        for t,x,hand in events:
            if mirror:x=1-x
            notes.append(f'arc({t+shift},{t+shift+1},{x},{x},s,1,1,0,none,true)[arctap({t+shift})];')
        text=chart(''.join(reversed(notes) if reverse else notes));source=engine('judgment',text);cs=[]
        for o in source['objects']:
            if o['auxiliary']:continue
            t=o['timeMs'];x=1-o['point'][0] if mirror else o['point'][0]
            hand=next(hand for et,ex,hand in events if et==t and abs(ex-x)<1e-9)
            if mirror:hand=('R' if hand[0]=='L' else 'L')+hand[1:]
            cs.append(contact(len(cs),hand,t,t+(12.8 if t==0 else 8),o['point'],o['id']))
        return text,dict(format='execution-plan/2',contacts=cs)

    def test_air_frontier_distinguishes_equal_side_exposure_and_preserves_symmetry(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,seed=self.air_fixture(**options);before=engine('check',text,plan=seed)
            flipped={**seed,'contacts':[{**c,'finger':'R.index' if c['finger']=='L.index' else 'L.index'} for c in seed['contacts']]}
            other=engine('check',text,plan=flipped)
            self.assertAlmostEqual(before['measurements']['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds'],other['measurements']['ergonomics']['baseIndexSideExposureCoordinateSquaredSeconds'])
            # Start with the analytically worse of the two equal-side poses;
            # a named layer orientation is not automatically less crossed.
            if other['measurements']['ergonomics']['estimatedIndexCrossingCoordinateSquaredSeconds']>before['measurements']['ergonomics']['estimatedIndexCrossingCoordinateSquaredSeconds']:seed,before=flipped,other
            with self.joint_settings(role_changes={'globalOrientation':{'enabled':True,'airCrossing':{'enabled':True}}}):after=engine('roles',text,plan=seed)
            self.assertEqual(after['report'],before['report'])
            self.assertLess(after['measurements']['ergonomics']['estimatedIndexCrossingCoordinateSquaredSeconds'],before['measurements']['ergonomics']['estimatedIndexCrossingCoordinateSquaredSeconds'])
            values.append((after['measurements']['cost']['total'],after['measurements']['tail2s'],after['measurements']['ergonomics']['estimatedIndexCrossingCoordinateSquaredSeconds']))
        for other in values[1:]:
            for x,y in zip(values[0],other):self.assertAlmostEqual(x,y,places=8)

    def test_air_transfer_speed_uses_actual_available_gap_and_keeps_distance(self):
        values=[]
        for t in (1000,2000):
            text=chart(f'(0,1);({t},4);');source=engine('judgment',text)
            seed=dict(format='execution-plan/2',contacts=[contact(i,'L.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate(source['objects'])])
            value=engine('check',text,plan=seed)['measurements']['ergonomics'];values.append(value)
            self.assertAlmostEqual(value['availableTransferSeconds'],(t-8)/1000)
            self.assertEqual(value['estimatedIndexCrossingCoordinateSquaredSeconds'],0)
            self.assertEqual(value['estimatedIndexCrossingMeasuredEnvelopeSeconds'],0)
        self.assertAlmostEqual(values[0]['freeTransferDistanceCoordinates'],values[1]['freeTransferDistanceCoordinates'])
        self.assertLess(values[1]['estimatedPeakTransferSpeedCoordinatesPerSecond'],values[0]['estimatedPeakTransferSpeedCoordinatesPerSecond'])

    def test_crossing_integral_splits_at_exact_root_and_path_subdivision(self):
        text=chart('arc(0,1000,1,0,s,1,1,0,none,false);arc(0,1000,.5,.5,s,1,1,1,none,false);')
        for subdivide in (False,True):
            path=[dict(timeMs=0,point=[1,550/850])]
            if subdivide:path.append(dict(timeMs=500,point=[.5,550/850]))
            path.append(dict(timeMs=1000,point=[0,550/850]))
            seed=dict(format='execution-plan/2',contacts=[contact(0,'L.index',0,1000,[1,550/850],path=path),contact(1,'R.index',0,1000,[.5,550/850])])
            value=engine('check',text,plan=seed)['measurements']['ergonomics']
            self.assertAlmostEqual(value['estimatedIndexCrossingCoordinateSquaredSeconds'],1/24,places=10)
