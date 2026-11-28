import unittest
from arcaea.execution.selection import physical_input_quality, choose_portfolio, choose_quality_portfolio


class PortfolioSelectionTest(unittest.TestCase):
    cost = dict(burdenBudget=1.03, nearTieFraction=.01)

    def test_modern_physical_ledger_is_independent_of_target_hits(self):
        source=dict(objects=[dict(id='a',kind='sky',auxiliary=False)],judgments=[dict(id='j',source='a',scoreWeight=0)])
        report=dict(judgmentHits=[],timelineAudit=dict(physicalInputConsumptions=[dict(source='a',contact='c',timeMs=26,targetJudgmentHit=False)]))
        actual=physical_input_quality(source,report)
        self.assertTrue(actual['complete']);self.assertEqual(actual['consumed'],1)
        self.assertEqual(actual['missingTargetJudgments'],['j'])
        # An authoritative empty physical ledger cannot be replaced by a
        # contradictory target-hit claim, even if that would improve coverage.
        report['timelineAudit']['physicalInputConsumptions']=[];report['judgmentHits']=[dict(judgment='j',source='a')]
        self.assertFalse(physical_input_quality(source,report)['complete'])

    def test_legacy_off_target_evidence_keeps_unknown_actor_explicit(self):
        from arcaea.execution.selection import physical_input_consumptions
        source=dict(objects=[dict(id='a',kind='tap',auxiliary=False)],judgments=[dict(id='j',source='a')])
        report=dict(judgmentHits=[],issues=[dict(rule='J006',sources=['a'],startMs=26)])
        entries,method=physical_input_consumptions(source,report)
        self.assertEqual(len(entries),1);self.assertIsNone(entries[0]['contact'])
        self.assertFalse(entries[0]['targetJudgmentHit']);self.assertIn('legacy',method)
        self.assertTrue(physical_input_quality(source,report)['complete'])

    def candidate(self, order, missing=(), scoped=True, errors=0, work=1):
        return dict(order=order, physicalInputs=dict(complete=not missing, missing=list(missing)),
                    metrics=dict(scopeSupported=scoped, constraints=errors,
                                 riskJudgments=0, W=work, tail2s=1))

    def test_zero_score_inputs_and_equal_count_different_sources(self):
        source = dict(objects=[dict(id=x, kind='sky', auxiliary=False) for x in ('a', 'b')],
                      judgments=[dict(id=x, source=x, scoreWeight=0 if x == 'b' else 1) for x in ('a', 'b')])
        q = physical_input_quality(source, dict(judgmentHits=[dict(judgment='a')]))
        self.assertEqual(q['missing'], ['b']); self.assertFalse(q['complete'])
        q = physical_input_quality(source, dict(judgmentHits=[dict(judgment='b')]))
        self.assertEqual(q['missing'], ['a']); self.assertEqual(q['consumed'], 1)

    def test_scope_or_cost_cannot_displace_required_inputs(self):
        full = self.candidate(0, scoped=False, errors=50, work=100)
        partial = self.candidate(1, missing=['zero-score'], work=.01)
        chosen, audit = choose_portfolio([partial, full], self.cost)
        self.assertIs(chosen, full); self.assertEqual(audit['physicalInputSelection'], 'complete')
        self.assertFalse(chosen['metrics']['scopeSupported']); self.assertFalse(audit['gameAcceptance'])

    def test_no_complete_plan_stays_unresolved(self):
        chosen, audit = choose_portfolio([self.candidate(0, ['a', 'b']), self.candidate(1, ['a'])], self.cost)
        self.assertEqual(chosen['order'], 1)
        self.assertEqual(audit['physicalInputSelection'], 'unresolved')

    def test_hard_constraints_precede_cost_within_full_input_pool(self):
        good = self.candidate(0, work=100)
        bad = self.candidate(1, errors=1, work=.01)
        self.assertIs(choose_portfolio([bad, good], self.cost)[0], good)

    def quality_candidate(self,order,work=100,tail=10,late=0,side=0,hand='L',errors=0):
        c=self.candidate(order,work=work,errors=errors);c['metrics'].update(tail2s=tail,missingJudgments=0,sideExposure=side)
        c['plan']=dict(contacts=[dict(id='input',finger=hand+'.index')],executionQualityMeasurements=dict(continuousJudgmentLatenessSeconds=late,colorRoles=dict(anchors=[],acquisitions=[dict(color=7,contact='input')])))
        return c

    def test_quality_uses_fixed_initial_anchors_and_ignores_candidate_claims(self):
        initial=dict(colorRoles=dict(anchors=[dict(color=7,preferredHand='L')]))
        wrong=self.quality_candidate(0,hand='R');wrong['plan']['executionQualityMeasurements']['colorRoles']['anchors']=[dict(color=7,preferredHand='R')]
        right=self.quality_candidate(1,hand='L')
        chosen,audit=choose_quality_portfolio([wrong,right],self.cost,initial)
        self.assertIs(chosen,right);self.assertEqual(audit['initialKnownColorHands'],{7:'L'})
        unknown=dict(colorRoles=dict(anchors=[]));right['metrics']['sideExposure']=1
        self.assertIs(choose_quality_portfolio([wrong,right],self.cost,unknown)[0],wrong)
        self.assertFalse(audit['gameAcceptance'])

    def test_quality_budget_is_one_pool_not_composed_stage_allowances(self):
        initial=dict(colorRoles=dict(anchors=[]));base=self.quality_candidate(0,late=10)
        twice=self.quality_candidate(1,work=106.09,late=0)
        chosen,audit=choose_quality_portfolio([twice,base],self.cost,initial)
        self.assertIs(chosen,base);self.assertAlmostEqual(audit['fixedWorkBudget'],103)
        self.assertFalse(audit['stageBudgetCompounding'])

    def test_quality_infeasible_pressure_cannot_set_the_tail_band(self):
        initial=dict(colorRoles=dict(anchors=[]));bad=self.quality_candidate(0,work=120,tail=0)
        good=self.quality_candidate(1,work=100,tail=10)
        for pool in ([bad,good],[good,bad]):
            selected,audit=choose_quality_portfolio(pool,self.cost,initial);self.assertIs(selected,good)
            self.assertEqual(audit['minimumFeasibleTail'],10)

    def test_quality_does_not_trade_a_game_error_for_low_work_or_lateness(self):
        initial=dict(colorRoles=dict(anchors=[]));bad=self.quality_candidate(0,work=1,errors=1)
        good=self.quality_candidate(1,late=10,side=10)
        self.assertIs(choose_quality_portfolio([bad,good],self.cost,initial)[0],good)

    def test_quality_can_retain_a_clearer_schedule_within_fixed_work_and_tail(self):
        initial=dict(colorRoles=dict(anchors=[]));late=self.quality_candidate(0,late=.04,side=.2)
        early=self.quality_candidate(1,work=100.5,late=0,side=0)
        self.assertIs(choose_quality_portfolio([late,early],self.cost,initial)[0],early)

    def test_experimental_motion_tie_break_preserves_all_prior_objective_axes(self):
        initial=dict(colorRoles=dict(anchors=[]));old=self.quality_candidate(0);smooth=self.quality_candidate(1)
        for c,energy in [(old,10),(smooth,5)]:
            c['plan']['measurements']=dict(ergonomics=dict(contactMotion=dict(allContacts=dict(measurementComplete=True,energyCoordinateSquaredPerSecond=energy))))
        self.assertIs(choose_quality_portfolio([old,smooth],self.cost,initial)[0],old)
        selected,audit=choose_quality_portfolio([old,smooth],self.cost,initial,motion_tie_break=True)
        self.assertIs(selected,smooth);self.assertTrue(audit['experimentalMotionTieBreak'])
        for key in ('constraints','riskJudgments','missingJudgments','sideExposure','W'):
            smooth['metrics'][key]+=1
            self.assertIs(choose_quality_portfolio([old,smooth],self.cost,initial,motion_tie_break=True)[0],old)
            smooth['metrics'][key]-=1
        smooth['plan']['measurements']['ergonomics']['contactMotion']['allContacts']['measurementComplete']=False
        with self.assertRaises(ValueError):choose_quality_portfolio([old,smooth],self.cost,initial,motion_tie_break=True)
