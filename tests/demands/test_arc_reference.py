"""Accepted-region reference geometry, without human difficulty labels."""
import copy,math,sys,unittest
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.demands.arc_reference import PARAMETERS,PRIMARY,minimum_axis_variation,travel_bound,roles,reference_window,measure
from arcaea.demands.entry_control import SourceGeometry
from tests.demands.test_entry_control import fixture


def data(end=1000.,x1=1.):
    source,plan,local,text=fixture();arc=source['objects'][1];arc.update(timeMs=0.,endMs=float(end));arc['geometry'].update(x0=0.,x1=x1,curve='s');source['objects']=[arc]
    evidence=[dict(startMs=float(t),endMs=float(min(t+250,end)),values=dict(trajectory=0.)) for t in np.arange(0,end,250)]
    return source,text,evidence


class ArcReferenceTests(unittest.TestCase):
    def test_interval_variation_matches_independent_linear_program(self):
        rng=np.random.default_rng(1201)
        for n in (2,3,7,15):
            for _ in range(5):
                lo=rng.uniform(-1,1,n);hi=lo+rng.uniform(.01,1,n);a=[];b=[]
                for i in range(n-1):
                    row=np.zeros(2*n-1);row[i]=-1;row[i+1]=1;row[n+i]=-1;a.extend([row.copy()]);row[:n]*=-1;a.append(row);b.extend([0.,0.])
                solution=linprog(np.r_[np.zeros(n),np.ones(n-1)],A_ub=a,b_ub=b,bounds=list(zip(lo,hi))+[(0,None)]*(n-1),method='highs')
                self.assertTrue(solution.success);self.assertAlmostEqual(minimum_axis_variation(list(zip(lo,hi)))[0],solution.fun,places=8)

    def test_forced_move_keeps_nearest_endpoint_instead_of_free_widening(self):
        self.assertEqual(minimum_axis_variation([[0,0],[1,2],[2,2]])[0],2.)
        self.assertEqual(minimum_axis_variation([[0,2],[1,3],[3,4]])[0],1.)

    def test_planar_bound_is_below_every_sampled_feasible_path(self):
        rng=np.random.default_rng(1202)
        for n in (3,6,10):
            lo=rng.uniform(-1,1,(n,2));width=rng.uniform(.05,.5,(n,2));rs=[[x,x+w,y,y+h] for (x,y),(w,h) in zip(lo,width)];bound=travel_bound(rs)['distance']
            for _ in range(20):
                points=lo+rng.random((n,2))*width;self.assertLessEqual(bound,np.linalg.norm(np.diff(points,axis=0),axis=1).sum()+1e-12)
        # The relaxation is deliberately not claimed to be the exact 2-D path.
        self.assertAlmostEqual(travel_bound([[0,0,0,0],[1,1,0,0],[1,1,1,1]])['distance'],math.sqrt(2))

    def test_wider_regions_cannot_raise_bound_and_more_constraints_cannot_lower_it(self):
        rs=[[0,.1,0,.1],[1,1.1,.5,.6],[.5,.6,1,1.1]];expanded=[[a-.2,b+.2,c-.2,d+.2] for a,b,c,d in rs]
        self.assertLessEqual(travel_bound(expanded)['distance'],travel_bound(rs)['distance']);self.assertGreaterEqual(travel_bound(rs)['distance'],travel_bound(rs[::2])['distance'])

    def test_unbounded_axis_is_zero_constraint_and_invalid_regions_are_rejected(self):
        self.assertEqual(travel_bound([[0,.5,-math.inf,1],[1,1.5,-math.inf,.3]])['axisVariation'],[.5,0.])
        with self.assertRaises(ValueError):minimum_axis_variation([[1.,0.]])
        with self.assertRaises(ValueError):minimum_axis_variation([[0.,math.nan]])

    def test_small_center_movement_has_true_zero_accepted_region_travel(self):
        s,text,e=data(x1=.2);g=SourceGeometry(s,text,PARAMETERS);q=reference_window(g,roles(s)[0],0.,1000.,PARAMETERS)
        self.assertGreater(q['centerTravel'],0.);self.assertEqual(q['distanceLowerBound'],0.);self.assertEqual(measure(s,text,e)['features'][PRIMARY],0.)

    def test_same_geometry_different_time_and_tolerance_change_reference_requirement(self):
        s,text,e=data();g=SourceGeometry(s,text,PARAMETERS);q=reference_window(g,roles(s)[0],0.,1000.,PARAMETERS);ss=copy.deepcopy(s);ss['objects'][0]['endMs']=2000.;gg=SourceGeometry(ss,text,PARAMETERS);qq=reference_window(gg,roles(ss)[0],0.,2000.,PARAMETERS)
        self.assertAlmostEqual(q['distanceLowerBound'],qq['distanceLowerBound']);self.assertAlmostEqual(q['referenceSpeedLowerBound'],2*qq['referenceSpeedLowerBound'])
        narrow=dict(PARAMETERS,skyHalfX=PARAMETERS['skyHalfX']/2);n=reference_window(SourceGeometry(s,text,narrow),roles(s)[0],0.,1000.,narrow);self.assertGreater(n['distanceLowerBound'],q['distanceLowerBound'])

    def test_collinear_connected_segmentation_and_duplicate_role_preserve_descriptor(self):
        s,text,e=data();old=measure(s,text,e)['features'][PRIMARY];a=copy.deepcopy(s['objects'][0]);b=copy.deepcopy(a);a['endMs']=500.;a['geometry']['x1']=.5;b.update(id='second',timeMs=500.);b['geometry']['x0']=.5;s['objects']=[a,b];s['connections']=[dict(from_=a['id'],to=b['id'])];s['connections'][0]['from']=s['connections'][0].pop('from_')
        self.assertAlmostEqual(measure(s,text,e)['features'][PRIMARY],old)
        duplicate=copy.deepcopy(s);aa=copy.deepcopy(a);bb=copy.deepcopy(b);aa['id']='copy-a';bb['id']='copy-b';duplicate['objects'] += [aa,bb];duplicate['connections'].append({'from':'copy-a','to':'copy-b'})
        self.assertAlmostEqual(measure(duplicate,text,e)['features'][PRIMARY],old)

    def test_no_arc_zero_and_unrelated_b_path_or_quality_never_enters_input(self):
        s,text,e=data();s['objects']=[];self.assertEqual(measure(s,text,e)['features'][PRIMARY],0.)
        s,text,e=data();a=measure(s,text,e);s['Bquality']='bad';s['execution']={'point':[999,999]};self.assertEqual(a['features'],measure(s,text,e)['features'])

    def test_mirror_and_translation_invariance_without_skyline_change(self):
        rs=[[0,.2,.7,1.],[.8,1.,.9,1.2],[.3,.5,.6,.9]];mirrored=[[2-b,2-a,c+3,d+3] for a,b,c,d in rs];self.assertAlmostEqual(travel_bound(rs)['distance'],travel_bound(mirrored)['distance'])

    def test_vanishing_duration_spike_cannot_keep_a_finite_chart_contribution(self):
        values=[]
        for duration in (10.,1.,.1):
            s,text,e=data(end=1000.);s['objects'][0]['endMs']=duration;values.append(measure(s,text,e)['features'][PRIMARY])
        self.assertGreater(values[0],values[1]);self.assertGreater(values[1],values[2]);self.assertLess(values[-1],.001)

    def test_clip_cannot_import_reference_travel_from_outside_visible_context(self):
        s,text,e=data();m=measure(s,text,e);self.assertGreater(m['features'][PRIMARY],0.)
        self.assertEqual(m['aggregate'](dict(startMs=500.,endMs=600.),PRIMARY)['value'],0.)
        self.assertEqual(m['aggregate'](dict(startMs=500.,focusStartMs=800.,endMs=900.),PRIMARY)['value'],0.)

    def test_local_window_zero_does_not_prove_a_slow_whole_role_stationary(self):
        s,text,e=data(end=10000.);m=measure(s,text,e);q=reference_window(SourceGeometry(s,text,PARAMETERS),roles(s)[0],0.,10000.,PARAMETERS)
        self.assertEqual(m['features'][PRIMARY],0.);self.assertGreater(q['distanceLowerBound'],.5)


if __name__=='__main__':unittest.main()
