"""Construct and relaxation evidence independent of total difficulty labels."""
import copy,math,sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.demands.multi_geometry import PARAMETERS,PRIMARY,bound,measure,rectangle_distance,partitions
from tests.demands.test_multi_evidence import fixture,control_fixture
from arcaea.demands.entry_control import SourceGeometry


class MultiGeometryTest(unittest.TestCase):
    def test_true_zeros_for_two_tasks_and_overlapping_wide_targets(self):
        box=[0.,1.,0.,1.]
        self.assertEqual(bound([box]*2,[0.]*2,PARAMETERS)['joint'],0.)
        self.assertEqual(bound([box]*3,[0.]*3,PARAMETERS)['joint'],0.)

    def test_same_count_distinguishes_extent_and_width(self):
        boxes=[[x,x+.1,0.,.1] for x in (0.,.5,1.)];a=bound(boxes,[0.]*3,PARAMETERS)
        farther=[[r[0]*2,r[1]*2,r[2],r[3]] for r in boxes];self.assertGreater(bound(farther,[0.]*3,PARAMETERS)['span'],a['span'])
        self.assertGreater(bound(boxes,[.5]*3,PARAMETERS)['joint'],a['joint'])

    def test_independent_component_minima_do_not_replace_a_joint_partition(self):
        boxes=[[x,x,0.,0.] for x in (0.,.1,1.)];b=bound(boxes,[2.,2.,0.],PARAMETERS)
        self.assertGreater(b['joint'],b['span']+b['precision']);chosen=next(q for q in b['alternatives'] if q['partition']==b['partition']);self.assertEqual(chosen['joint'],b['joint'])

    def test_bound_below_sampled_feasible_target_extent_and_extra_precision(self):
        rng=np.random.default_rng(5)
        for n in (3,4,5):
            for _ in range(20):
                lo=rng.uniform(-1,1,(n,2));width=rng.uniform(.05,.4,(n,2));boxes=[[x,x+w,y,y+h] for (x,y),(w,h) in zip(lo,width)];prec=rng.uniform(0,1,n);b=bound(boxes,prec,PARAMETERS)
                for grouping in partitions(n,PARAMETERS['maximumPerHand']):
                    points=lo+rng.random((n,2))*width;actual_prec=prec+rng.uniform(0,1,n);extent=max(np.linalg.norm(points[i]-points[j]) for group in grouping for i in group for j in group);cost=math.log2(1+extent/PARAMETERS['distanceReference'])+actual_prec.sum()-sum(max(actual_prec[i] for i in group) for group in grouping)
                    self.assertLessEqual(b['joint'],cost+1e-12)

    def test_expanding_regions_and_relaxing_precision_cannot_raise_lower_bound(self):
        a=[[x,x+.1,0.,.2] for x in (0.,.6,1.2,1.8)];b=[[r[0]-.1,r[1]+.1,r[2]-.1,r[3]+.1] for r in a]
        self.assertLessEqual(bound(b,[.2]*4,PARAMETERS)['joint'],bound(a,[.5]*4,PARAMETERS)['joint'])

    def test_mirror_translation_and_task_permutation_preserve_bound(self):
        boxes=[[x,x+.2,y,y+.1] for x,y in [(0,0),(.5,.5),(1.,0),(.7,1.)]];p=[0.,1.,.5,1.5];a=bound(boxes,p,PARAMETERS)['joint']
        mirrored=[[2-r[1],2-r[0],r[2]+3,r[3]+3] for r in boxes];self.assertAlmostEqual(a,bound(mirrored,p,PARAMETERS)['joint']);self.assertAlmostEqual(a,bound(boxes[::-1],p[::-1],PARAMETERS)['joint'])

    def test_unbounded_ground_height_is_not_missing_or_infinite_precision(self):
        a=[0.,.5,-math.inf,.3];b=[1.,1.5,-math.inf,.3];self.assertAlmostEqual(rectangle_distance(a,b),.5)
        s,p,t,r,l=fixture();m=measure(s,t,p['fingerPolicy']['certificates'],r['evidence']);self.assertTrue(all(math.isfinite(q) for q in m['features'].values()))

    def test_b_paths_and_quality_do_not_enter_aff_geometry(self):
        s,p,t,r,l=fixture();a=measure(s,t,p['fingerPolicy']['certificates'],r['evidence']);pp=copy.deepcopy(p)
        for c in pp['contacts']:
            c['finger']='unknown'
            for point in c['path']:point['point']=[999.,999.]
        pp['report']['issues']=[dict(rule='bad')];b=measure(s,t,pp['fingerPolicy']['certificates'],r['evidence']);self.assertEqual(a['features'],b['features'])

    def test_missing_premise_or_outside_profile_stays_unknown(self):
        s,p,t,r,l=fixture();p['fingerPolicy']['certificates'][0]['minimumDistinctFingers']=6
        self.assertIsNone(measure(s,t,p['fingerPolicy']['certificates'],r['evidence'])['features'][PRIMARY])

    def test_no_certificate_zero_is_a_lower_bound_not_an_actual_multi_observation(self):
        s,p,t,r,l=fixture();m=measure(s,t,[],r['evidence']);self.assertEqual(m['features'][PRIMARY],0.)
        self.assertIn('not observed absence',m['aggregate']({},PRIMARY)['scope']);self.assertIsNone(r['features']['multi'])

    def test_control_envelope_is_conservative_and_continuous_support_is_retained(self):
        from arcaea.demands.multi_geometry import envelope
        s,p,t,r,l=control_fixture();g=SourceGeometry(s,t,PARAMETERS);o=s['objects'][0];o['geometry']['x1']=.8
        env=envelope(g,[o['id']],2500,0.)['region']
        for time in np.linspace(0,5000,21):
            region=g.region(o,time);self.assertLessEqual(env[0],region[0]);self.assertGreaterEqual(env[1],region[1]);self.assertLessEqual(env[2],region[2]);self.assertGreaterEqual(env[3],region[3])
        m=measure(s,t,p['fingerPolicy']['certificates'],r['evidence']);self.assertEqual(m['witnesses'][0]['requiredSpanMs'],[0.,5000.])

    def test_parameter_changes_are_explicit_and_invalid_references_rejected(self):
        s,p,t,r,l=fixture();a=measure(s,t,p['fingerPolicy']['certificates'],r['evidence'],dict(PARAMETERS,marginFraction=0.));self.assertEqual(a['features']['margin-sensitivity'],a['features'][PRIMARY])
        with self.assertRaises(ValueError):measure(s,t,[],r['evidence'],dict(PARAMETERS,distanceReference=0.))


if __name__=='__main__':unittest.main()

class ErgonomicGeometryHookTest(unittest.TestCase):
    def test_executed_pair_adds_geometry_but_unused_certificate_does_not(self):
        s,p,t,r,l=control_fixture()
        import copy
        p=copy.deepcopy(p)
        a,b=p['contacts'][:2]
        a['finger']='L.thumb';b['finger']='L.index'
        b['startMs']=a['startMs'];b['endMs']=a['endMs']
        b['path'][0]['point']=[a['path'][0]['point'][0]+.5,a['path'][0]['point'][1]]
        p.setdefault('fingerPolicy',{})['multiFingerSegments']=[dict(basis='ergonomic',usedInPlan=True,startMs=a['startMs'],endMs=a['endMs'])]
        m=measure(s,t,[],r['evidence'],plan=p)
        self.assertTrue(m['ergonomicPairs'])
        self.assertGreater(m['features'][PRIMARY],0)
        p['fingerPolicy']['multiFingerSegments'][0]['usedInPlan']=False
        self.assertEqual(measure(s,t,[],r['evidence'],plan=p)['features'][PRIMARY],0)
