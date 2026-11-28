"""User-defined zero anchors for extra inter-hand rhythmic coordination."""
import copy
import unittest
import numpy as np

from arcaea.demands.coordination_irregular import PARAMETERS, deviation, measure
from tests.demands.test_coordination_dependency import data


def fixture(left,right):
    source,plan,local=data(left,right)
    by_source={c['pressSource']:c for c in plan['contacts']}
    for obj in source['objects']:
        obj['timeMs']=by_source[obj['id']]['startMs']
    source['judgments']=[dict(id=h['judgment'],source=h['source']) for h in plan['report']['judgmentHits']]
    plan['report']['timelineAudit']=dict(physicalInputConsumptions=[
        dict(source=h['source'],contact=h['contact'],timeMs=h['timeMs'],targetJudgmentHit=True)
        for h in plan['report']['judgmentHits']])
    return source,plan,local


class IrregularCoordinationTests(unittest.TestCase):
    def value(self,left,right):
        return measure(*fixture(left,right))['aggregate']()['value']

    def test_even_alternation_is_exact_zero(self):
        self.assertEqual(self.value(range(0,5500,500),range(250,5500,500)),0.)

    def test_all_double_presses_are_zero_even_with_irregular_shared_rhythm(self):
        for times in [list(range(0,5500,500)),[0,175,500,625,1150,1675,1800,2500,3100,3500,4250,5000]]:
            self.assertEqual(self.value(times,times),0.)

    def test_single_hand_irregularity_alone_is_not_interhand_coordination(self):
        self.assertEqual(self.value([0,175,500,625,1150,1675,1800,2500,3100,3500,4250,5000],[]),0.)

    def test_unequal_alternating_gaps_are_positive(self):
        self.assertGreater(self.value(range(0,5500,500),range(125,5500,500)),.9)

    def test_one_to_two_simple_sync_and_half_phase_is_zero(self):
        self.assertEqual(self.value(range(0,5500,250),range(0,5500,500)),0.)

    def test_irregular_hand_assignment_can_differ_with_identical_global_onsets(self):
        times=list(range(0,5500,250))
        even=self.value(times[::2],times[1::2])
        uneven=self.value([t for i,t in enumerate(times) if i%4<2],
                          [t for i,t in enumerate(times) if i%4>=2])
        self.assertEqual(even,0.);self.assertGreater(uneven,0.)

    def test_solver_timing_shifts_do_not_change_the_authored_rhythm(self):
        source,plan,local=fixture(range(0,5500,500),range(250,5500,500))
        for i,contact in enumerate(plan['contacts']):
            shift=10. if i%2 else -10.
            contact['startMs']+=shift;contact['endMs']+=shift
            for p in contact['path']:p['timeMs']+=shift
        self.assertEqual(measure(source,plan,local)['aggregate']()['value'],0.)

    def test_one_millisecond_quantization_of_even_alternation_stays_zero(self):
        self.assertEqual(self.value(range(0,5500,333),range(166,5500,333)),0.)

    def test_mirror_with_hand_swap_and_time_translation_preserve_the_curve(self):
        source,plan,local=fixture(range(0,5500,500),range(125,5500,500))
        original=measure(source,plan,local)
        shifted_source=copy.deepcopy(source);shifted_plan=copy.deepcopy(plan);shifted_local=copy.deepcopy(local)
        shifted_source['timeOriginMs']=12345.
        for c in shifted_plan['contacts']:c['finger']=('R.' if c['finger'][0]=='L' else 'L.')+'index'
        for frame in shifted_local['evidence']:frame['startMs']+=12345;frame['endMs']+=12345
        changed=measure(shifted_source,shifted_plan,shifted_local)
        np.testing.assert_allclose(original['curve'],changed['curve'])

    def test_missing_or_duplicate_physical_consumption_stays_unknown(self):
        for duplicate in (False,True):
            source,plan,local=fixture(range(0,5500,500),range(125,5500,500))
            ledger=plan['report']['timelineAudit']['physicalInputConsumptions']
            if duplicate:ledger.append(copy.deepcopy(ledger[4]))
            else:ledger.pop(4)
            result=measure(source,plan,local)
            self.assertTrue(result['missing']);self.assertIsNone(result['aggregate']()['value'])
            self.assertTrue(any(value is None for value in result['curve']))

    def test_zero_score_physical_inputs_are_not_dropped(self):
        source,plan,local=fixture(range(0,5500,500),range(125,5500,500))
        for obj in source['objects']:obj['scoreWeight']=0
        self.assertGreater(measure(source,plan,local)['aggregate']()['value'],.9)

    def test_unknown_local_or_unshown_context_is_not_filled_with_a_value(self):
        source,plan,local=fixture(range(0,5500,500),range(125,5500,500))
        local['evidence'][4]['values']['coordination']=None
        self.assertIsNone(measure(source,plan,local)['aggregate']()['value'])
        source,plan,local=fixture([250],[0,1000]);result=measure(source,plan,local)
        self.assertGreater(result['aggregate'](dict(startMs=0,endMs=1000))['value'],0.)
        self.assertEqual(result['aggregate'](dict(startMs=200,endMs=500))['value'],0.)

    def test_deviation_is_symmetric_bounded_and_zero_at_three_neutral_phases(self):
        for phase in [0.,.5,1.]:self.assertEqual(deviation(phase,1000.,2.),0.)
        self.assertEqual(deviation(.25,1000.,2.),1.)
        for phase in np.linspace(0,1,101):
            value=deviation(phase,1000.,2.)
            self.assertGreaterEqual(value,0.);self.assertLessEqual(value,1.)
            self.assertAlmostEqual(value,deviation(1-phase,1000.,2.))
