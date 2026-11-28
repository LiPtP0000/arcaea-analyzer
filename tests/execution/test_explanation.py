"""Separate layout, selected hand method, necessity and replay completeness."""
import copy
import unittest
from arcaea.app.pipeline import rule_definitions
from arcaea.execution.explain import explain
from tests.judgment.test_source import engine,chart

class TechniqueExplanationTest(unittest.TestCase):
    def result(self,text,transform=None):
        source=engine('judgment',text);plan=engine('solve',text)
        if transform:transform(plan)
        replayed=engine('check',text,plan=plan)
        return explain(source,replayed,replayed['report'],rule_definitions()['techniques.json'])

    def test_trace_ledger_is_separate_from_technique_necessity(self):
        r=self.result(chart('(0,1);(200,2);(400,3);(600,4);'))
        self.assertEqual(r['traceLedgerStatus'],'complete')
        self.assertFalse(r['bAccepted'])
        self.assertIn(r['techniqueProofStatus'],('unresolved','registered-motifs-accounted'))

    def test_alternation_and_same_lane_alternating_jack(self):
        for notes,kind in [(''.join(f'({i*100},{1 if i%2==0 else 4});' for i in range(8)),'alternation'),(''.join(f'({i*100},1);' for i in range(8)),'alternating-jack')]:
            r=self.result(chart(notes));self.assertIn(kind,[m['kind'] for m in r['motifs']])
            self.assertEqual(r['handPolicy'],'two-index-witness');self.assertEqual(r['ledger']['missingJudgments'],[])
            self.assertFalse(r['bAccepted'])

    def test_same_hand_does_not_alone_prove_forced_repetition(self):
        text=chart(''.join(f'({i*200},1);' for i in range(5)))
        def same(plan):
            for c in plan['contacts']:c['finger']='L.index'
        r=self.result(text,same);m=next(m for m in r['motifs'] if m['kind']=='same-hand-jack')
        self.assertIsNone(m['forced']);self.assertEqual(m['necessity'],'not-forced-by-continuous-occupation')

    def test_whole_selected_control_method_retains_force_uncertainty(self):
        text=chart('arc(0,15000,0,.5,s,1,1,0,none,false);'+
            'timinggroup(noinput){arc(0,15000,0,.5,s,1,1,1,none,false);};'+
            ''.join(f'({1000+i*900},{3+i%2});' for i in range(11)))
        result=self.result(text)
        methods=[m for m in result['comparisonMethods'] if m['outputMethod']=='single-hand-ground-stream']
        self.assertTrue(methods)
        method=max(methods,key=lambda m:len(m['events']))
        self.assertEqual(len(method['events']),11)
        self.assertGreater(method['nominalSpanMs'][1]-method['nominalSpanMs'][0],8000)
        self.assertTrue(method['completeDiscreteSpan'])
        self.assertEqual(method['descriptionStatus'],'complete-selected-comparison')
        self.assertEqual(method['necessityStatus'],'separate-evidence-required')
        self.assertTrue(method['controlComposition'])
        self.assertTrue(result['unresolvedMotifs'])
        self.assertEqual(result['explanationStatus'],'unresolved')
        self.assertFalse(method['wholeChartAcceptance'])

    def test_whole_method_keeps_missing_zero_score_input_in_the_span(self):
        from tests.execution.test_schedule import contact
        text=chart('(0,1);arc(100,101,0,0,s,1,1,0,none,designant)[arctap(100)];(200,2);(300,3);')
        source=engine('judgment',text)
        cs=[contact(i,'L.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate(source['objects']) if o['kind']=='tap']
        plan=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        result=explain(source,plan,plan['report'],rule_definitions()['techniques.json'])
        method=next(m for m in result['comparisonMethods'] if m['outputMethod']=='single-hand-ground-stream')
        missing=next(o['id'] for o in source['objects'] if o['kind']=='sky')
        self.assertEqual(method['missingDiscreteSources'],[missing])
        self.assertFalse(method['completeDiscreteSpan'])
        self.assertEqual(method['descriptionStatus'],'partial-selected-comparison')
        self.assertEqual(result['physicalInputLedger']['zeroScoreDiscreteInputs'],1)
        self.assertEqual(result['physicalInputLedger']['consumedZeroScoreDiscreteInputs'],0)

    def test_ground_sky_sequence_is_not_a_simultaneous_chord(self):
        notes='(0,1);arc(200,201,1,1,s,1,1,0,none,true)[arctap(200)];(400,1);arc(600,601,1,1,s,1,1,0,none,true)[arctap(600)];'
        r=self.result(chart(notes));self.assertIn('ground-sky-alternation',[m['kind'] for m in r['motifs']])
        chord=''.join(f'({i*200},1);arc({i*200},{i*200+1},1,1,s,1,1,0,none,true)[arctap({i*200})];' for i in range(4))
        r=self.result(chart(chord));self.assertNotIn('ground-sky-alternation',[m['kind'] for m in r['motifs']])

    def test_necessary_packet_and_uncertified_extra_are_distinct(self):
        r=self.result(chart('(0,1);(0,2);(0,4);'))
        self.assertEqual(r['handPolicy'],'necessary-chord-certified')
        self.assertEqual(r['policyEvidence']['certificates'][0]['minimumDistinctFingers'],3)
        def extra(plan):plan['contacts'][0]['finger']='L.middle'
        r=self.result(chart('(0,1);(100,4);'),extra)
        self.assertEqual(r['handPolicy'],'two-index-search-unresolved')
        self.assertEqual(r['policyEvidence']['certificates'],[])

    def test_source_lock_and_actual_endpoint_owner_certify_forced_repetition(self):
        r=self.result(chart('arc(0,2000,0,0,s,1,1,0,none,false);(600,4);(750,4);(900,4);'))
        repeats=[m for m in r['motifs'] if m['kind']=='same-hand-jack']
        self.assertTrue(repeats)
        self.assertTrue(any(m['overlappingControls'] for m in repeats))
        self.assertTrue(all(m['forced'] is True for m in repeats))
        self.assertTrue(all(len(m['forceEvidence'])==3 for m in repeats))
        self.assertEqual(r['explanationStatus'],'trace-complete')
        self.assertTrue(r['controlLockWitnesses'])

    def test_occupied_other_hand_without_a_source_lock_is_not_a_force_certificate(self):
        notes='arc(0,2000,0,0,s,1,1,0,none,false);(500,4);(650,4);(800,4);'
        notes+='timinggroup(noinput){arc(0,2000,0,0,s,1,1,1,none,false);};'
        r=self.result(chart(notes))
        repeats=[m for m in r['motifs'] if m['kind']=='same-hand-jack']
        self.assertTrue(repeats)
        self.assertTrue(any(m['overlappingControls'] for m in repeats))
        self.assertTrue(all(m['forced'] is None for m in repeats))
        self.assertEqual(r['explanationStatus'],'unresolved')

    def test_repetition_outside_the_mandatory_lock_span_stays_unresolved(self):
        r=self.result(chart('arc(0,2000,0,0,s,1,1,0,none,false);(500,4);(650,4);(800,4);'))
        repeats=[m for m in r['motifs'] if m['kind']=='same-hand-jack']
        self.assertTrue(repeats)
        self.assertTrue(all(m['forced'] is None for m in repeats))

    def test_score_zero_physical_input_is_still_explained(self):
        r=self.result(chart('arc(0,1000,.5,.5,s,1,1,0,none,designant)[arctap(500)];'))
        self.assertEqual(r['ledger']['scoreCount'],0)
        self.assertEqual(r['ledger']['physicalDiscreteInputs'],1)
        self.assertEqual(r['ledger']['scoreZeroPhysicalInputs'],1)
        self.assertEqual(len(r['events']),1)
        self.assertIn(r['events'][0]['contact'],r['contactTable'])
        self.assertEqual(r['scoringLedger']['expectedScoreWeight'],0);self.assertEqual(r['scoringLedger']['replayedScoreWeight'],0)
        self.assertEqual(r['physicalInputLedger']['expectedDiscreteInputs'],1);self.assertEqual(r['physicalInputLedger']['consumedDiscreteInputs'],1)
        self.assertEqual(r['physicalInputLedger']['consumedZeroScoreDiscreteInputs'],1)
        segment=next(s for s in r['sourceSegments'] if s['kind']=='sky')
        self.assertTrue(segment['physicalDiscreteInputExpected']);self.assertTrue(segment['physicalDiscreteInputConsumed'])
        self.assertIsNone(segment['scoringCoverage']);self.assertFalse(segment['wholeChartAcceptance'])

    def test_control_shape_and_selected_single_input_do_not_certify_force(self):
        for end_x,expected in ((0,'stationary-snake'),(.5,'moving-snake')):
            text=chart(f'arc(0,2000,0,{end_x},s,1,1,0,none,false);(600,4);')
            result=self.result(text);blocks=[b for b in result['controls'] if b['shape']==expected]
            self.assertTrue(blocks);self.assertTrue(any(b['selectedMethod']==expected+'-with-single-inputs' for b in blocks))
            self.assertTrue(all(b['necessity']=='not-inferred-from-selected-control' for b in blocks))

    def test_unhit_source_and_auxiliary_geometry_keep_their_segment_records(self):
        text=chart('hold(0,1000,1);timinggroup(noinput){arc(0,1000,0,1,s,1,1,0,none,false);};')
        source=engine('judgment',text);plan=engine('check',text,plan=dict(format='execution-plan/2',contacts=[]))
        result=explain(source,plan,plan['report'],rule_definitions()['techniques.json'])
        hold=next(s for s in result['sourceSegments'] if s['kind']=='hold');aux=next(s for s in result['sourceSegments'] if s['auxiliary'])
        self.assertEqual(len(hold['missingJudgments']),len(hold['judgments']));self.assertTrue(hold['missingJudgments'])
        self.assertEqual(hold['explanationStatus'],'unresolved-judgment');self.assertEqual(hold['controllers'],[])
        self.assertEqual(aux['explanationStatus'],'auxiliary-geometry');self.assertFalse(aux['physicalDiscreteInputExpected'])
        self.assertEqual(aux['expectedScoreWeight'],0);self.assertEqual(aux['judgments'],[])
