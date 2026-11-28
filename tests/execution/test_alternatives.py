"""Actual alternating executions can disprove an exact run's unavoidability."""
import copy
import unittest
from arcaea.app.pipeline import rule_definitions
from arcaea.execution.explain import explain
from tests.judgment.test_source import engine,chart
from tests.execution.test_schedule import contact


class RoleAlternativesTest(unittest.TestCase):
    def fixture(self,protection=True,four=False,mirror=False,shift=0,reverse=False):
        x=0 if mirror else 1;notes=[f'arc({shift},{shift+2000},{x},{x},s,1,1,1,none,false);']
        if protection:notes.append(f'arc({shift},{shift+300},{x},{x},s,1,1,1,none,false);')
        downs=[(800,2),(1000,4),(1200,2)]+([(1400,4)] if four else [])
        notes.extend(f'({shift+t},{5-lane if mirror else lane});' for t,lane in downs)
        text=chart(''.join(reversed(notes) if reverse else notes));source=engine('judgment',text);origin=source['timeOriginMs']
        c=contact(0,'L.index' if mirror else 'R.index',shift-origin,shift+2000-origin,[x,550/850]);c['sources']=[o['id'] for o in source['objects'] if o['kind']=='arc'];cs=[c]
        for t,lane in downs:
            o=next(o for o in source['objects'] if o['kind']=='tap' and o['timeMs']==shift+t-origin)
            c=contact(len(cs),'R.index' if mirror else 'L.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']);c['sources']=[o['id']];cs.append(c)
        return text,source,dict(format='execution-plan/2',contacts=cs)

    def explanation(self,source,plan):
        return explain(source,plan,plan['report'],rule_definitions()['techniques.json'])

    def test_verified_whole_run_alternative_preserves_selected_execution(self):
        text,source,seed=self.fixture();before=engine('check',text,plan=seed);after=engine('alternatives',text,plan=seed)
        self.assertEqual(before['report']['status'],'valid',before['report']['issues'])
        self.assertEqual(self.explanation(source,before)['explanationStatus'],'unresolved')
        self.assertEqual(after['contacts'],before['contacts'])
        self.assertEqual(after['measurements'],before['measurements'])
        for key in ('judgmentHits','issues','warnings','timelineAudit','coverage','counts','physicalContactPeak'):
            self.assertEqual(after['report'][key],before['report'][key])
        proof=after['report']['roleAlternativeAudit']['accepted'][0]
        self.assertEqual(proof['timingVariantsChecked'],9)
        self.assertEqual(proof['nominal']['hands'],['L','R','L'])
        self.assertTrue(all(v['valid'] and v['wholeRunAlternates'] and v['actualProtectedUp'] for v in proof['phaseVariants']))
        self.assertTrue(any(v['duplicateTemporalProbeIds'] for v in proof['phaseVariants']))
        value=self.explanation(source,after);self.assertEqual(value['explanationStatus'],'trace-complete')
        motif=next(m for m in value['motifs'] if m.get('alternativeEvidence')==proof['id'])
        self.assertFalse(motif['forced']);self.assertEqual(motif['necessity'],'stable-alternating-counterexample')
        self.assertFalse(value['bAccepted'])
        self.assertEqual(engine('check',text,plan=after)['report'],after['report'])

    def test_absent_protection_keeps_actual_forced_repetition(self):
        text,source,seed=self.fixture(protection=False);after=engine('alternatives',text,plan=seed)
        self.assertEqual(after['report']['status'],'valid')
        self.assertFalse(after['report']['roleAlternativeAudit']['accepted'])
        self.assertTrue(any(m.get('forced') is True for m in self.explanation(source,after)['motifs']))

    def test_colour_free_hold_lift_needs_no_arc_end_token(self):
        text=chart('hold(0,2000,4);(800,2);(1000,4);(1200,2);');source=engine('judgment',text)
        c=contact(0,'R.index',0,2000,[1.25,0]);c['sources']=[o['id'] for o in source['objects'] if o['kind']=='hold'];cs=[c]
        for o in (o for o in source['objects'] if o['kind']=='tap'):
            c=contact(len(cs),'L.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']);c['sources']=[o['id']];cs.append(c)
        seed=dict(format='execution-plan/2',contacts=cs);before=engine('check',text,plan=seed);after=engine('alternatives',text,plan=seed)
        self.assertEqual(before['report']['status'],'valid')
        self.assertEqual(self.explanation(source,before)['explanationStatus'],'unresolved')
        proof=after['report']['roleAlternativeAudit']['accepted'][0]
        self.assertEqual(proof['timingVariantsChecked'],9)
        self.assertTrue(all(v['valid'] and v['colorFreeRelease'] and not v['actualProtectedUp'] and not v['unprotectedColoredUp'] for v in proof['phaseVariants']))
        self.assertEqual(self.explanation(source,after)['explanationStatus'],'trace-complete')
        self.assertEqual(after['contacts'],before['contacts'])
        self.assertEqual(after['measurements'],before['measurements'])

    def test_forged_recipe_and_supplied_verified_report_are_not_trusted(self):
        text,source,seed=self.fixture();after=engine('alternatives',text,plan=seed);forged=copy.deepcopy(after)
        forged['roleAlternativeClaims'][0]['heldContact']='missing-contact'
        forged['roleAlternativeClaims'][0]['verified']=True
        checked=engine('check',text,plan=forged)
        self.assertFalse(checked['report']['roleAlternativeAudit']['accepted'])
        self.assertTrue(checked['report']['roleAlternativeAudit']['rejected'])
        self.assertEqual(self.explanation(source,checked)['explanationStatus'],'unresolved')

    def test_partial_three_event_claim_never_resolves_a_four_event_run(self):
        text,source,seed=self.fixture(four=True);original=engine('check',text,plan=seed)
        motif=next(m for m in self.explanation(source,original)['motifs'] if m.get('necessity')=='unresolved')
        self.assertEqual(len(motif['sources']),4)
        seed['roleAlternativeClaims']=[dict(sources=motif['sources'][:3],heldContact='c0',pressContact='c2',leadMs=48)]
        checked=engine('check',text,plan=seed)
        self.assertFalse(checked['report']['roleAlternativeAudit']['accepted'])
        self.assertIn('complete maximal',checked['report']['roleAlternativeAudit']['rejected'][0]['reason'])
        self.assertEqual(self.explanation(source,checked)['explanationStatus'],'unresolved')

    def test_display_duration_cannot_turn_the_tail_of_a_long_run_into_a_whole_proof(self):
        text=chart('hold(0,12000,4);'+''.join(f'({800+i*700},4);' for i in range(15)))
        source=engine('judgment',text);held=contact(0,'R.index',0,12000,[1.25,0]);held['sources']=[o['id'] for o in source['objects'] if o['kind']=='hold'];cs=[held]
        taps=sorted((o for o in source['objects'] if o['kind']=='tap'),key=lambda o:o['timeMs'])
        for o in taps:cs.append(contact(len(cs),'L.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']))
        seed=dict(format='execution-plan/2',contacts=cs,roleAlternativeClaims=[dict(sources=[o['id'] for o in taps[-3:]],heldContact='c0',pressContact='c14',leadMs=48)])
        checked=engine('check',text,plan=seed);self.assertEqual(checked['report']['status'],'valid')
        audit=checked['report']['roleAlternativeAudit'];self.assertFalse(audit['accepted'])
        self.assertTrue(audit['wholeMaximalRunRequired']);self.assertIn('complete maximal',audit['rejected'][0]['reason'])
        explanation=self.explanation(source,checked);spans=[c for c in explanation['comparisonSegments'] if c['mode']=='repeat']
        self.assertEqual(len(spans),1);self.assertEqual(len(spans[0]['events']),15)
        self.assertTrue(spans[0]['completeDiscreteSpan'])
        chunks=[m for m in explanation['motifs'] if 'forced' in m]
        self.assertTrue(any(len(m['events'])==3 for m in chunks));self.assertTrue(all(not m['coversWholeComparison'] for m in chunks))
        self.assertTrue(all(m.get('necessity')!='stable-alternating-counterexample' for m in chunks))

    def test_stale_proof_is_rechecked_after_parent_contacts_change(self):
        text,_,seed=self.fixture();after=engine('alternatives',text,plan=seed)
        self.assertTrue(after['report']['roleAlternativeAudit']['accepted'])
        after['contacts'][0]['finger']='L.index'
        checked=engine('check',text,plan=after)
        self.assertEqual(checked['report']['status'],'unresolved')
        self.assertFalse(checked['report']['roleAlternativeAudit']['accepted'])

    def test_missing_parent_judgment_cannot_borrow_an_old_proof(self):
        text,_,seed=self.fixture();after=engine('alternatives',text,plan=seed)
        after['contacts']=[c for c in after['contacts'] if c['id']!='c1']
        checked=engine('check',text,plan=after)
        self.assertEqual(checked['report']['status'],'unresolved')
        self.assertFalse(checked['report']['roleAlternativeAudit']['accepted'])

    def test_mirror_time_shift_and_statement_order_preserve_proof(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,source,seed=self.fixture(**options);after=engine('alternatives',text,plan=seed)
            proof=after['report']['roleAlternativeAudit']['accepted'][0]
            self.assertEqual(self.explanation(source,after)['explanationStatus'],'trace-complete')
            values.append((proof['WBefore'],proof['WAlternative'],proof['tailAlternative']))
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)

    def test_handoff_selection_improves_fixed_work_and_tail(self):
        text,source,seed=self.fixture();before=engine('check',text,plan=seed);after=engine('handoffs',text,plan=seed)
        audit=after['handoffOptimization']
        self.assertEqual(audit['status'],'improved')
        self.assertEqual(audit['appliedHandoffs'],1)
        self.assertEqual(audit['selectedEvidence']['timingVariantsChecked'],9)
        self.assertLess(after['measurements']['cost']['total'],before['measurements']['cost']['total'])
        self.assertLess(after['measurements']['tail2s'],before['measurements']['tail2s'])
        self.assertEqual(after['report']['counts'],dict(error=0,risk=0))
        self.assertEqual({h['judgment'] for h in after['report']['judgmentHits']},{h['judgment'] for h in before['report']['judgmentHits']})
        self.assertEqual(after['fingerPolicy']['status'],'two-index-witness')
        self.assertEqual(self.explanation(source,after)['explanationStatus'],'trace-complete')
        self.assertFalse(audit['globalOptimalityClaim'])
        self.assertEqual(engine('check',text,plan=after)['report'],after['report'])
        again=engine('handoffs',text,plan=after)
        self.assertEqual(again['contacts'],after['contacts'])
        self.assertEqual(again['handoffOptimization'],after['handoffOptimization'])

    def test_handoff_optimizer_preserves_an_unprotected_coloured_control(self):
        text,_,seed=self.fixture(protection=False);before=engine('check',text,plan=seed);after=engine('handoffs',text,plan=seed)
        self.assertEqual(after['handoffOptimization']['appliedHandoffs'],0)
        self.assertEqual(after['contacts'],before['contacts'])
        self.assertEqual(after['measurements'],before['measurements'])

    def test_handoff_selection_mirror_shift_order_and_solve_integration(self):
        values=[]
        for options in ({},{'mirror':True,'shift':2000},{'reverse':True}):
            text,_,seed=self.fixture(**options);after=engine('handoffs',text,plan=seed)
            self.assertEqual(after['handoffOptimization']['appliedHandoffs'],1)
            values.append((after['measurements']['cost']['total'],after['measurements']['tail2s']))
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)
        automatic=engine('solve',text)
        self.assertEqual(automatic['report']['status'],'valid')
        self.assertIn('handoffOptimization',automatic)
