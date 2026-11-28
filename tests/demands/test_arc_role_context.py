"""Slow-role coverage must not borrow unseen motion or fabricate actual hands."""
import copy,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.demands.arc_reference import measure as local_measure
from arcaea.demands.arc_role_context import measure,PARAMETERS,PRIMARY
from tests.demands.test_arc_reference import data


class ArcRoleContextTests(unittest.TestCase):
    def test_slow_role_has_context_motion_even_when_every_local_window_is_zero(self):
        s,t,e=data(end=10000.);m=measure(s,t,e,local_measure(s,t,e));self.assertEqual(m['features']['local-only'],0.);self.assertGreater(m['features'][PRIMARY],0.);self.assertAlmostEqual(m['ledger'][0]['distanceLowerBound'],1-2*PARAMETERS['skyHalfX']);self.assertIn('not required instantaneous',m['ledger'][0]['allocation'])

    def test_common_stationary_reference_is_true_zero_in_both_contexts(self):
        s,t,e=data(end=10000.,x1=.2);m=measure(s,t,e,local_measure(s,t,e));self.assertEqual(m['features'][PRIMARY],0.)

    def test_context_clip_cannot_import_whole_role_future_or_previous_motion(self):
        s,t,e=data(end=10000.);m=measure(s,t,e,local_measure(s,t,e));self.assertGreater(m['features'][PRIMARY],0.)
        self.assertEqual(m['aggregate'](dict(startMs=4000.,endMs=5000.),PRIMARY)['value'],0.);self.assertEqual(m['aggregate'](dict(startMs=3000.,focusStartMs=4000.,endMs=5000.),PRIMARY)['value'],0.)

    def test_same_geometry_more_time_halves_role_mean_speed_before_log(self):
        speeds=[]
        for end in (10000.,20000.):
            s,t,e=data(end=end);m=measure(s,t,e,local_measure(s,t,e));speeds.append(m['ledger'][0]['referenceSpeedLowerBound'])
        self.assertAlmostEqual(speeds[0],2*speeds[1])

    def test_duplicate_role_does_not_count_compatible_motion_twice(self):
        s,t,e=data(end=10000.);a=measure(s,t,e,local_measure(s,t,e));o=copy.deepcopy(s['objects'][0]);o['id']='duplicate';s['objects'].append(o);b=measure(s,t,e,local_measure(s,t,e));self.assertEqual(a['features'][PRIMARY],b['features'][PRIMARY])

    def test_unknown_local_support_remains_unknown(self):
        s,t,e=data(end=10000.);local=local_measure(s,t,e);local['known'][3]=False;m=measure(s,t,e,local);self.assertIsNone(m['features'][PRIMARY]);self.assertEqual(m['features']['center-control'],0.)

    def test_b_paths_and_quality_are_absent_from_reference_contract(self):
        s,t,e=data(end=10000.);a=measure(s,t,e,local_measure(s,t,e));s['Bquality']='failed';s['execution']={'contact':[999.,999.]};b=measure(s,t,e,local_measure(s,t,e));self.assertEqual(a['features'],b['features'])


if __name__=='__main__':unittest.main()
