"""Zero anchors and geometry ownership for the isolated hand study."""
import copy
import unittest
import numpy as np
from arcaea.demands.parta_v4_hand import coordination,contexts,backhand,hardcarry
from tests.demands.test_coordination_irregular import fixture


def data(left,right):
    source,plan,local=fixture(left,right)
    for f in local['evidence']:f['values'].update(aim=0.,burst=0.)
    local['invalidContacts']=[]
    return source,plan,local


def mirrored(source,plan):
    s,p=copy.deepcopy(source),copy.deepcopy(plan)
    for o in s['objects']:
        if 'point' in o:o['point'][0]=1-o['point'][0]
        if 'color' in o and o['color'] in (0,1):o['color']=1-o['color']
    for c in p['contacts']:
        c['finger']=('R.' if c['finger'].startswith('L.') else 'L.')+c['finger'].split('.')[1]
        for v in c['path']:v['point'][0]=1-v['point'][0]
    return s,p


class PartAV4HandTests(unittest.TestCase):
    def test_point_best_with_ci_crossing_zero_is_not_an_integration_recommendation(self):
        from arcaea.model.parta_v4_hand_study import confidence_recommendations
        point=dict(name='replace:coordination_rate_R3',status='evaluated',useful=True,communityMAE=.2,officialOnlyMAE=.2,replacements=dict(coordination='coordination_rate_R3'),addition=None,
                   pairedVsBaseline=dict(community=dict(ci95=[-.05,.01]),officialOnly=dict(ci95=[-.01,.01])))
        cv=confidence_recommendations(dict(selected=point,table=[point]))
        self.assertEqual(cv['selectedReplacements'],{})
        self.assertIsNone(cv['confidenceSupportedChoice'])
        self.assertEqual(cv['pointEstimateBest'],point)

    def test_supported_addition_is_explicit_and_does_not_become_a_replacement(self):
        from arcaea.model.parta_v4_hand_study import confidence_recommendations
        point=dict(name='add:hardcarry_rate',status='evaluated',useful=True,communityMAE=.2,officialOnlyMAE=.2,replacements={},addition='hardcarry_rate',
                   pairedVsBaseline=dict(community=dict(ci95=[-.05,-.01]),officialOnly=dict(ci95=[-.01,.01])))
        cv=confidence_recommendations(dict(selected=point,table=[point]))
        self.assertEqual(cv['selectedReplacements'],{})
        self.assertEqual(cv['selectedAdditions'],['hardcarry_rate'])

    def test_all_four_coordination_variants_preserve_required_zero_anchors(self):
        shared=[0,175,500,625,1150,1675,1800,2500,3100,3500,4250,5000]
        for left,right in [(range(0,5500,500),range(250,5500,500)),(shared,shared),(shared,[])]:
            curves,_=coordination(*data(left,right))
            for value in curves.values():np.testing.assert_array_equal(value,0.)

    def test_coordination_rate_grows_with_unequal_repetition_rate(self):
        slow,_=coordination(*data(range(0,10000,1000),range(250,10000,1000)))
        fast,audit=coordination(*data(range(0,10000,500),range(125,10000,500)))
        self.assertGreater(np.mean(fast['coordination_rate_R3']),1.7*np.mean(slow['coordination_rate_R3']))
        self.assertTrue(audit['R3R4Identical'])
        self.assertGreater(audit['phaseJMass'].get('quarter',0),0)

    def test_unknown_coordination_stays_nan(self):
        source,plan,local=data(range(0,5500,500),range(125,5500,500))
        local['evidence'][4]['values']['coordination']=None
        for curve in coordination(source,plan,local)[0].values():self.assertTrue(np.isnan(curve).any())

    def test_coordination_mirror_time_translation_and_bpm_notation_invariance(self):
        source,plan,local=data(range(0,5500,500),range(125,5500,500));original=coordination(source,plan,local)[0]
        s,p=mirrored(source,plan);s['timeOriginMs']=17000.;s['bpm']=99999.;local=copy.deepcopy(local)
        for frame in local['evidence']:frame['startMs']+=17000;frame['endMs']+=17000
        changed=coordination(s,p,local)[0]
        for key in original:np.testing.assert_allclose(original[key],changed[key])

    def held_arc(self):
        source,plan,local=data([],range(0,5500,100))
        for c in plan['contacts']:
            for point in c['path']:point['point'][0]=.2
        source['objects'].append(dict(id='held-arc',kind='arc',auxiliary=False,timeMs=-10.,endMs=6000.,point=[.8,.8]))
        arc=dict(id='arc-holder',finger='L.index',startMs=-10.,endMs=6000.,path=[dict(timeMs=-10.,point=[.8,.8]),dict(timeMs=6000.,point=[.8,.8])])
        plan['contacts'].append(arc);plan['report']['judgmentHits'].append(dict(contact='arc-holder',source='held-arc',timeMs=100.,judgment='arc-hit'))
        return source,plan,local

    def test_backhand_affects_positioning_hand_opposite_active_arc_holder(self):
        source,plan,_=self.held_arc();context=contexts(source,plan,[1000.])[0]
        self.assertAlmostEqual(context['depth'],.6)
        self.assertEqual(context['affected'][0],0.)
        self.assertAlmostEqual(context['affected'][1],.6)
        self.assertEqual(context['holders'],['arc-holder'])

    def test_released_arc_pose_does_not_fabricate_active_holder(self):
        source,plan,_=self.held_arc();arc=plan['contacts'][-1];arc['endMs']=900.;arc['path'][-1]['timeMs']=900.
        context=contexts(source,plan,[1000.])[0]
        self.assertGreater(context['depth'],0.)
        self.assertEqual(context['affected'],[0.,0.])

    def test_uncrossed_arc_and_lone_arc_are_exact_zero(self):
        source,plan,_=self.held_arc()
        for point in plan['contacts'][-1]['path']:point['point'][0]=.1
        self.assertEqual(contexts(source,plan,[1000.])[0]['affected'],[0.,0.])
        plan['contacts']=plan['contacts'][-1:]
        self.assertEqual(contexts(source,plan,[1000.])[0]['depth'],0.)

    def test_backhand_curves_mirror_and_modifier_zero_when_no_arc_holder(self):
        source,plan,local=self.held_arc();contact=next(c for c in plan['contacts'] if c['finger']=='R.index' and c['startMs']>1000)
        entry=dict(partitionEntries=[dict(endMs=contact['startMs'],contactIds=[contact['id']],preferredLoad=dict(value=5.),observed=True)])
        curves,points,audit=backhand(source,plan,local,entry,dict(burstRate=5.))
        s,p=mirrored(source,plan);changed,changed_points,_=backhand(s,p,local,entry,dict(burstRate=5.))
        for k in curves:np.testing.assert_allclose(curves[k],changed[k],atol=1e-12)
        for k in points:self.assertAlmostEqual(points[k],changed_points[k])
        self.assertEqual(audit['affectedAimOpportunities'],1)
        self.assertGreater(points['aim_backhand_k050'],5./8)

    def test_hardcarry_repetition_zero_slow_positive_fast_and_invariant(self):
        slow=hardcarry(*data([],range(0,5500,500)))[0]
        for curve in slow.values():np.testing.assert_array_equal(curve,0.)
        source,plan,local=data([],range(0,5500,100));fast,audit=hardcarry(source,plan,local)
        self.assertGreater(np.max(fast['hardcarry_rate']),0.)
        self.assertGreater(audit['rapidSameFingerPresses'],0)
        s,p=mirrored(source,plan);s['timeOriginMs']=1000.;s['bpm']=1.;shifted=copy.deepcopy(local)
        for frame in shifted['evidence']:frame['startMs']+=1000;frame['endMs']+=1000
        changed=hardcarry(s,p,shifted)[0]
        for k in fast:np.testing.assert_allclose(fast[k],changed[k])

    def test_backhand_time_translation_bpm_invariance_and_no_holder_identity(self):
        source,plan,local=self.held_arc();contact=next(c for c in plan['contacts'] if c['finger']=='R.index' and c['startMs']>1000)
        entry=dict(partitionEntries=[dict(endMs=contact['startMs'],contactIds=[contact['id']],preferredLoad=dict(value=5.),observed=True)])
        curves,_,_=backhand(source,plan,local,entry,dict(burstRate=5.))
        s=copy.deepcopy(source);s['timeOriginMs']=17000.;s['bpm']=900.;shift=copy.deepcopy(local)
        for frame in shift['evidence']:frame['startMs']+=17000.;frame['endMs']+=17000.
        shifted_entry=copy.deepcopy(entry);shifted_entry['partitionEntries'][0]['endMs']+=17000.
        changed,_,_=backhand(s,plan,shift,shifted_entry,dict(burstRate=5.))
        for k in curves:np.testing.assert_allclose(curves[k],changed[k],atol=1e-12)
        # Same contact history, remove the Arc obligation. Burst must be exactly
        # the production per-hand contact-rate excess, for every kappa.
        source['objects']=[o for o in source['objects'] if o['id']!='held-arc']
        identity,points,_=backhand(source,plan,local,entry,dict(burstRate=5.))
        from arcaea.demands.parta_v4_hand import rate
        ends=np.asarray([e['endMs'] for e in local['evidence']])
        expected=np.maximum(*[np.maximum(0,rate([c['startMs'] for c in plan['contacts'] if c['finger'].startswith(side)],ends)-5.) for side in ('L.','R.')])
        for k in ('025','050','100'):np.testing.assert_array_equal(identity['burst_backhand_k'+k],expected)
        for value in points.values():self.assertEqual(value,5./8.)


if __name__=='__main__':unittest.main()
