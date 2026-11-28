"""Construct evidence for spatial dependence and rate-free phase structure."""
import copy
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.demands.coordination_dependency import PARAMETERS,measure,phase_cycles,cycle_curve,packets


def data(left,right,period=500.):
    source=dict(objects=[],timeOriginMs=0.);plan=dict(contacts=[],report=dict(judgmentHits=[]))
    for hand,times in [('L',left),('R',right)]:
        for t in times:
            name=hand+str(t);sid='s'+name;cid='c'+name;point=[.2 if hand=='L' else .8,0.]
            source['objects'].append(dict(id=sid,kind='tap'))
            plan['contacts'].append(dict(id=cid,finger=hand+'.index',startMs=float(t),endMs=float(t+20),pressSource=sid,path=[dict(timeMs=float(t),point=point.copy()),dict(timeMs=float(t+20),point=point.copy())]))
            plan['report']['judgmentHits'].append(dict(contact=cid,source=sid,timeMs=float(t),judgment='j'+name))
    local=dict(evidence=[dict(startMs=float(t),endMs=float(t+250),values=dict(coordination=0.)) for t in range(0,6000,250)],invalidContacts=[])
    return source,plan,local


class DependencyTests(unittest.TestCase):
    def test_true_zero_one_hand_and_synchronous_uncrossed_pressing(self):
        for left,right in [(range(0,5500,500),[]),(range(0,5500,500),range(0,5500,500))]:
            s,p,l=data(left,right);m=measure(s,p,l)
            self.assertEqual(m['aggregate']({},'spatial-phase')['value'],0.)

    def test_same_density_interleaving_changes_only_hand_phase(self):
        s,p,l=data(range(0,5500,500),range(250,5500,500));m=measure(s,p,l)
        self.assertGreater(m['aggregate']({},'spatial-phase')['value'],.9)
        self.assertEqual(m['aggregate']({},'spatial-only')['value'],0.)
        self.assertTrue(all(c['sourceIds'] and c['contactIds'] for c in m['cycles']))

    def test_phase_curve_is_exact_overlap_integral_not_event_count(self):
        cycles=[dict(startMs=0.,endMs=100.,value=1.),dict(startMs=50.,endMs=150.,value=0.)]
        np.testing.assert_allclose(cycle_curve(cycles,np.array([0.]),np.array([200.])),[.375])
        np.testing.assert_allclose(cycle_curve(cycles*2,np.array([0.]),np.array([200.])),[.375])

    def test_phase_is_invariant_to_uniform_time_scaling_and_translation(self):
        s,p,l=data(range(0,5500,500),range(250,5500,500));es,_=packets(s,p,PARAMETERS);original=phase_cycles(es,PARAMETERS)
        translated=[dict(e,timeMs=e['timeMs']*.5+12345) for e in es];changed=phase_cycles(translated,PARAMETERS)
        self.assertEqual([c['value'] for c in original],[c['value'] for c in changed])

    def test_independent_noninterfering_motion_has_no_spatial_coordination(self):
        s,p,l=data([],[])
        for hand,a,b in [('L',.2,0.),('R',.8,1.)]:
            p['contacts'].append(dict(id=hand,finger=hand+'.index',startMs=0.,endMs=6000.,path=[dict(timeMs=0.,point=[a,.4]),dict(timeMs=6000.,point=[b,.4])]))
        m=measure(s,p,l)
        self.assertGreater(sum(m['curves']['rest-reset']),0.)
        self.assertEqual(sum(m['curves']['spatial-only']),0.)
        self.assertEqual(sum(m['curves']['spatial-phase']),0.)

    def test_cross_memory_resets_after_full_rest(self):
        s,p,l=data([0,4000],[0,4000])
        for c in p['contacts']:
            for point in c['path']:point['point'][0]=.8 if c['finger'].startswith('L') else .2
            if c['startMs']>=4000:
                for point in c['path']:point['point'][0]=.2 if c['finger'].startswith('L') else .8
        m=measure(s,p,l);old=m['events']['currentTime'][-1];new=m['events']['reset'][-1]
        self.assertGreater(old['value'],new['value']);self.assertEqual(new['value'],0.);self.assertTrue(new['stateReset'])

    def test_mirror_and_hand_swap_preserve_full_index(self):
        s,p,l=data(range(0,5500,500),range(250,5500,500));a=measure(s,p,l);other=copy.deepcopy(p)
        for c in other['contacts']:
            c['finger']=('R.' if c['finger'].startswith('L.') else 'L.')+'index'
            for point in c['path']:point['point'][0]=1-point['point'][0]
        b=measure(s,other,l);np.testing.assert_allclose(a['curves']['spatial-phase'],b['curves']['spatial-phase'])

    def test_missing_press_provenance_is_unknown_not_zero(self):
        s,p,l=data(range(0,5500,500),range(250,5500,500));p['contacts'][2]['pressSource']=None;m=measure(s,p,l)
        self.assertTrue(m['missingPressProvenance']);self.assertIsNone(m['aggregate']({},'spatial-phase')['value'])

    def test_dirty_cycle_context_stays_unknown(self):
        s,p,l=data(range(0,5500,500),range(250,5500,500));l['evidence'][4]['values']['coordination']=None;m=measure(s,p,l)
        self.assertIsNone(m['aggregate'](dict(startMs=1000,endMs=2000),'spatial-phase')['value'])

    def test_fixed_clip_cannot_import_unshown_phase_brackets(self):
        s,p,l=data([500],[0,1000]);m=measure(s,p,l)
        self.assertGreater(m['aggregate'](dict(startMs=0,endMs=1000),'spatial-phase')['value'],0.)
        self.assertEqual(m['aggregate'](dict(startMs=250,endMs=750),'spatial-phase')['value'],0.)

    def test_same_hand_simultaneous_multi_press_is_one_phase_packet(self):
        s,p,l=data([500],[0,1000]);extra=copy.deepcopy(p['contacts'][0]);extra['id']='extra';extra['finger']='L.middle';extra['pressSource']='extra-source';p['contacts'].append(extra)
        s['objects'].append(dict(id='extra-source',kind='tap'));p['report']['judgmentHits'].append(dict(contact='extra',source='extra-source',timeMs=500.,judgment='extra-judge'))
        es,missing=packets(s,p,PARAMETERS);self.assertFalse(missing);self.assertEqual(sum(e['hand']==0 for e in es),1)
        self.assertEqual(phase_cycles(es,PARAMETERS)[0]['value'],1.)

    def test_simultaneous_common_translation_has_no_stale_other_hand_crossing(self):
        s,p,l=data([0,200],[0,200])
        for c in p['contacts']:
            x=(.1 if c['finger'].startswith('L') else .4)+(.4 if c['startMs'] else 0.)
            for point in c['path']:point['point'][0]=x
        a=measure(s,p,l);self.assertGreater(sum(a['curves']['spatial-only']),0.)
        self.assertEqual(sum(a['curves']['spatial-phase']),0.)
        p['contacts'].reverse();b=measure(s,p,l);np.testing.assert_allclose(a['curves']['spatial-phase'],b['curves']['spatial-phase'])

    def test_constraint_magnitude_is_monotone_and_phase_is_symmetric(self):
        phase_values=[];spatial_values=[]
        for phase in np.linspace(0,.5,11):
            s,p,l=data([phase*1000],[0,1000]);events,_=packets(s,p,PARAMETERS);v=phase_cycles(events,PARAMETERS)[0]['value'];phase_values.append(v)
            s,p,l=data([(1-phase)*1000],[0,1000]);events,_=packets(s,p,PARAMETERS);self.assertAlmostEqual(v,phase_cycles(events,PARAMETERS)[0]['value'])
        for depth in np.linspace(0,.5,11):
            s,p,l=data([],[])
            for hand,x in [('L',.5+depth),('R',.5)]:p['contacts'].append(dict(id=hand,finger=hand+'.index',startMs=0.,endMs=6000.,path=[dict(timeMs=0.,point=[x,.4]),dict(timeMs=6000.,point=[x,.4])]))
            spatial_values.append(measure(s,p,l)['aggregate']({},'batch-spatial')['value'])
        self.assertTrue((np.diff(phase_values)>=-1e-12).all());self.assertTrue((np.diff(spatial_values)>=-1e-12).all())


if __name__=='__main__':unittest.main()
