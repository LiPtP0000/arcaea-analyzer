"""Frozen Source geometry and disjoint positioning/control semantics."""
import copy
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.demands.entry_control import SourceGeometry,entry_load,preferred_load,measure,PARAMETERS


def fixture():
    arc=dict(id='arc',kind='arc',timeMs=0.,endMs=1000.,group=0,point=[.5,.4],geometry=dict(x0=.5,x1=.5,y0=(.4*8.5-1)/4.5,y1=(.4*8.5-1)/4.5,curve='s'))
    source=dict(objects=[dict(id='tap',kind='tap',timeMs=100.,endMs=100.,group=0,point=[0.,0.]),arc],connections=[],timeOriginMs=0.)
    c=dict(id='c',finger='L.index',startMs=100.,endMs=1000.,path=[dict(timeMs=100.,point=[0.,0.]),dict(timeMs=300.,point=[.5,.4]),dict(timeMs=1000.,point=[.5,.4])])
    hits=[dict(contact='c',source='tap' if t==100 else 'arc',judgment='j'+str(t),timeMs=float(t)) for t in (100,300,500,700,900)]
    local=dict(evidence=[dict(startMs=float(t),endMs=float(t+250),values=dict(aim=0.)) for t in range(0,1000,250)],dirtyIntervals=[],unlocalized=[],invalidContacts=[])
    return source,dict(contacts=[c],report=dict(judgmentHits=hits)),local,'AudioOffset:0\n-\ntiming(0,120,4);\n'


class GeometryTests(unittest.TestCase):
    def test_scroll_reversal_maps_post_tail_target_instead_of_clamping(self):
        s,p,l,text=fixture();s['objects'][1]['geometry'].update(x0=0.,x1=1.)
        g=SourceGeometry(s,text+'timing(1000,-120,4);',PARAMETERS);arc=s['objects'][1]
        self.assertTrue(g.present(arc,1500));self.assertAlmostEqual(g.target(arc,1500)[0],.5)
        self.assertFalse(g.present(arc,2500));self.assertIsNone(g.region(arc,2500))

    def test_rectangular_ray_width_and_vertical_motion_real_zero(self):
        a=entry_load([-1.,-1.],[0.,1.,0.,1.],1.,PARAMETERS)
        self.assertAlmostEqual(a['directionalWidth'],np.sqrt(2));self.assertAlmostEqual(a['value'],np.sqrt(2)+1)
        b=entry_load([.25,1.],[0.,.5,-np.inf,.329],1.,PARAMETERS)
        self.assertGreater(b['movement'],0);self.assertEqual(b['precision'],0);self.assertGreater(b['value'],0)
        z=entry_load([.25,.1],[0.,.5,-np.inf,.329],1.,PARAMETERS);self.assertEqual(z['value'],0)

    def test_displacement_precision_time_and_nonpositive_budget(self):
        wide=entry_load([0.,0.],[.5,1.5,.2,.8],.2,PARAMETERS);narrow=entry_load([0.,0.],[.8,1.2,.3,.7],.2,PARAMETERS)
        self.assertGreater(narrow['value'],wide['value'])
        slow=entry_load([0.,0.],[.8,1.2,.3,.7],.4,PARAMETERS);self.assertAlmostEqual(slow['value']*2,narrow['value'])
        self.assertIsNone(entry_load([0.,0.],[.5,1.5,.2,.8],0.,PARAMETERS))

    def test_group_fallback_and_aff_origin_translation(self):
        s,p,l,text=fixture();s['objects'][1]['group']=7;g=SourceGeometry(s,text,PARAMETERS);r=g.region(s['objects'][1],500)
        shifted=copy.deepcopy(s);shifted['timeOriginMs']=10000
        h=SourceGeometry(shifted,text.replace('timing(0,','timing(10000,'),PARAMETERS);np.testing.assert_allclose(r,h.region(shifted['objects'][1],500))

    def test_feasibility_zero_is_distinct_from_a_margin_seeking_pose(self):
        bounds=[0.,1.,0.,1.];p=[.01,.5]
        self.assertEqual(entry_load(p,bounds,1.,PARAMETERS)['value'],0.)
        self.assertGreater(preferred_load(p,bounds,[.5,.5],1.,PARAMETERS)['value'],0.)
        self.assertEqual(preferred_load([.5,.5],bounds,[.5,.5],1.,PARAMETERS)['value'],0.)

    def test_preferred_pose_keeps_displacement_precision_time_and_mirror_separate(self):
        bounds=[.8,1.2,.3,.7];a=preferred_load([0.,0.],bounds,[1.,.5],.2,PARAMETERS);b=preferred_load([0.,0.],bounds,[1.,.5],.4,PARAMETERS)
        self.assertGreater(a['movement'],0.);self.assertGreater(a['precision'],0.);self.assertAlmostEqual(a['value'],2*b['value'])
        mirrored=preferred_load([1.,0.],[-.2,.2,.3,.7],[0.,.5],.2,PARAMETERS)
        self.assertAlmostEqual(a['value'],mirrored['value'])

    def test_same_source_goal_does_not_manufacture_recentring_at_every_repeat(self):
        s,p,l,text=fixture();s['objects']=[];p['contacts']=[];p['report']['judgmentHits']=[]
        for t in (100,300,500):
            sid='tap-'+str(t);cid='c-'+str(t);s['objects'].append(dict(id=sid,kind='tap',timeMs=float(t),endMs=float(t),group=0,point=[0.,0.]))
            p['contacts'].append(dict(id=cid,finger='L.index',pressSource=sid,startMs=float(t),endMs=float(t+20),path=[dict(timeMs=float(t),point=[.2,.1]),dict(timeMs=float(t+20),point=[.2,.1])]))
            p['report']['judgmentHits'].append(dict(contact=cid,source=sid,judgment='j'+str(t),timeMs=float(t)))
        r=measure(s,p,text,l,PARAMETERS)
        self.assertEqual(r['partitionPreferredAim'](0,1000)['value'],0.)


class BoundaryTests(unittest.TestCase):
    def test_in_contact_target_entry_is_aim_and_arc_control_starts_after_entry(self):
        s,p,l,text=fixture();r=measure(s,p,text,l,PARAMETERS)
        self.assertFalse(r['geometryFailures']);self.assertFalse(r['contactEntries'])
        self.assertEqual(len(r['partitionEntries']),1);e=r['partitionEntries'][0]
        self.assertEqual((e['startMs'],e['endMs']),(100.,300.));self.assertGreater(e['load']['value'],0)
        self.assertTrue(all(v['startMs']>=300 and v['endMs']<=900 for v in r['arcLedger']))
        self.assertEqual(r['arc'](0,1000)['value'],0.)
        for span in r['controlSpans']:self.assertLessEqual(e['endMs'],span['startMs'])

    def test_unknown_or_invalid_geometry_is_not_a_zero_entry(self):
        s,p,l,text=fixture();l['dirtyIntervals']=[dict(startMs=200.,endMs=210.)]
        r=measure(s,p,text,l,PARAMETERS);self.assertIsNone(r['partitionAim'](0,1000)['value'])
        s,p,l,text=fixture();p['contacts'][0]['path'][1]['point']=[2.,2.]
        r=measure(s,p,text,l,PARAMETERS);self.assertTrue(r['geometryFailures']);self.assertIsNone(r['partitionAim'](0,1000)['value'])

    def test_redundant_coincident_arc_judgments_do_not_increase_entry_mass(self):
        s,p,l,text=fixture();a=measure(s,p,text,l,PARAMETERS)
        extra=copy.deepcopy(p['report']['judgmentHits'][1:])
        for hit in extra:hit['judgment']+='-second-tick'
        p['report']['judgmentHits']+=extra;b=measure(s,p,text,l,PARAMETERS)
        self.assertAlmostEqual(a['partitionAim'](0,1000)['value'],b['partitionAim'](0,1000)['value'])

    def test_mirror_with_hand_swap_preserves_positioning_and_control(self):
        s,p,l,text=fixture();a=measure(s,p,text,l,PARAMETERS);ss=copy.deepcopy(s);pp=copy.deepcopy(p)
        for o in ss['objects']:
            o['point'][0]=1-o['point'][0]
            if 'geometry' in o:
                o['geometry']['x0']=1-o['geometry']['x0'];o['geometry']['x1']=1-o['geometry']['x1']
        for c in pp['contacts']:
            c['finger']='R.index'
            for point in c['path']:point['point'][0]=1-point['point'][0]
        b=measure(ss,pp,text,l,PARAMETERS);self.assertAlmostEqual(a['partitionAim'](0,1000)['value'],b['partitionAim'](0,1000)['value']);np.testing.assert_allclose(a['arcValues'],b['arcValues'])

    def test_zero_gap_compatible_control_partition_does_not_change_measured_path(self):
        s,p,l,text=fixture();c=p['contacts'][0]
        c['path']=[dict(timeMs=t,point=[x,.4 if t>=300 else 0.]) for t,x in [(100,0.),(300,.5),(500,.6),(700,.4),(900,.5),(1000,.5)]]
        a=measure(s,p,text,l,PARAMETERS);left=copy.deepcopy(c);right=copy.deepcopy(c);mid=[.5,.4]
        left.update(endMs=600.,path=[q for q in c['path'] if q['timeMs']<600]+[dict(timeMs=600.,point=mid)])
        right.update(id='second',startMs=600.,path=[dict(timeMs=600.,point=mid)]+[q for q in c['path'] if q['timeMs']>600])
        pp=copy.deepcopy(p);pp['contacts']=[left,right]
        for h in pp['report']['judgmentHits']:
            if h['timeMs']>600:h['contact']='second'
        b=measure(s,pp,text,l,PARAMETERS)
        np.testing.assert_allclose(a['arcValues'],b['arcValues'],atol=1e-10);self.assertGreater(sum(a['arcValues']),0.)
        self.assertAlmostEqual(a['partitionAim'](0,1000)['value'],b['partitionAim'](0,1000)['value'])
        self.assertEqual(len(b['phaseContacts'][0]['rawContactIds']),2)


if __name__=='__main__':unittest.main()
