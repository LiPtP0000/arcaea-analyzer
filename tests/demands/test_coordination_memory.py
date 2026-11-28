"""No crossing-transition cost can survive loss of the joint context."""
import copy,sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.demands.coordination_memory import spatial,measure,PARAMETERS
from arcaea.demands.coordination_dependency import measure as previous
from tests.demands.test_coordination_dependency import data


def crossed(plan):
    for c in plan['contacts']:
        for p in c['path']:p['point'][0]=.8 if c['finger'].startswith('L.') else .2


class CoordinationMemoryTests(unittest.TestCase):
    def test_lone_hand_work_cannot_carry_old_cross_into_uncrossed_reentry(self):
        s,p,l=data([0,200,400,600,800,1000],[0,1000]);crossed(p)
        for c in p['contacts']:
            if c['startMs']==1000:
                for q in c['path']:q['point'][0]=.2 if c['finger'].startswith('L.') else .8
        old=previous(s,p,l);m=measure(s,p,l,old)
        self.assertGreater(old['events']['batched'][-1]['value'],0.);self.assertEqual(m['events']['joint'][-1]['value'],0.);self.assertTrue(m['events']['joint'][-1]['stateReset']);self.assertTrue(m['resets'])

    def test_first_or_newly_available_cross_has_depth_without_fabricated_transition(self):
        s,p,l=data([0,4000],[0,4000]);crossed(p);old=previous(s,p,l);m=measure(s,p,l,old)
        for e in m['events']['joint']:self.assertAlmostEqual(e['value'],.6);self.assertEqual(e['transition'],0.);self.assertIsNone(e['previousCross'])

    def test_recent_joint_transition_is_preserved(self):
        s,p,l=data([0,200],[0,200]);crossed(p)
        for c in p['contacts']:
            if c['startMs']==200:
                for q in c['path']:q['point'][0]=.2 if c['finger'].startswith('L.') else .8
        m=measure(s,p,l,previous(s,p,l));e=m['events']['joint'][-1];self.assertAlmostEqual(e['transition'],.6);self.assertFalse(e['stateReset'])

    def test_continuous_joint_support_does_not_expire_only_because_no_new_down(self):
        s,p,l=data([0,2000],[0,2000]);crossed(p)
        for c in p['contacts']:
            if c['startMs']==0:c['endMs']=2500.;c['path'][-1]['timeMs']=2500.;c['finger']=c['finger'].split('.')[0]+'.middle'
        m=measure(s,p,l,previous(s,p,l));self.assertFalse(m['events']['joint'][-1]['stateReset']);self.assertFalse(m['resets'])

    def test_visible_context_cannot_import_prior_transition(self):
        s,p,l=data([0,200],[0,200]);crossed(p)
        for c in p['contacts']:
            if c['startMs']==200:
                for q in c['path']:q['point'][0]=.2 if c['finger'].startswith('L.') else .8
        m=measure(s,p,l,previous(s,p,l));part=dict(startMs=100,endMs=300)
        self.assertGreater(m['aggregate'](part,'joint-memory')['value'],m['aggregate'](part,'visible-context')['value'])

    def test_cross_only_has_no_transition_even_when_recent(self):
        s,p,l=data([0,200],[0,200]);crossed(p);m=measure(s,p,l,previous(s,p,l))
        self.assertTrue(all(e['transition']==0. for e in m['events']['crossOnly']))

    def test_one_hand_and_uncrossed_synchronous_true_zero(self):
        for left,right in [([0,200,400],[]),([0,200,400],[0,200,400])]:
            s,p,l=data(left,right);m=measure(s,p,l,previous(s,p,l));self.assertEqual(m['aggregate']({},'visible-context')['value'],0.)

    def test_unknown_local_evidence_stays_unknown_and_phase_is_unchanged(self):
        s,p,l=data(range(0,5500,500),range(250,5500,500));old=previous(s,p,l);m=measure(s,p,l,old);np.testing.assert_allclose(m['curves']['visible-context'],old['curves']['spatial-phase'])
        l['evidence'][3]['values']['coordination']=None;old=previous(s,p,l);m=measure(s,p,l,old);self.assertIsNone(m['aggregate']({},'visible-context')['value'])

    def test_contact_order_and_mirror_hand_swap_preserve_result(self):
        s,p,l=data([0,200,1000],[0,1000]);crossed(p);m=measure(s,p,l,previous(s,p,l));other=copy.deepcopy(p);other['contacts'].reverse()
        for c in other['contacts']:
            c['finger']=('R.' if c['finger'].startswith('L.') else 'L.')+'index'
            for q in c['path']:q['point'][0]=1-q['point'][0]
        changed=measure(s,other,l,previous(s,other,l));np.testing.assert_allclose(m['curves']['visible-context'],changed['curves']['visible-context'])


if __name__=='__main__':unittest.main()
