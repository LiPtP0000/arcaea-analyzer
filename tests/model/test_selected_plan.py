import math
import unittest

from arcaea.demands.multi_evidence import same_hand_arc_control
from arcaea.model.selected_plan import predict


class SelectedPlanModelTests(unittest.TestCase):
    def test_dual_arc_measures_same_hand_differential_motion_once(self):
        source = dict(objects=[
            dict(id=str(color), kind='arc', judgmentCount=2, timeMs=0, endMs=500,
                 geometry=dict(color=color)) for color in range(2)
        ])
        plan = dict(contacts=[
            dict(id=str(color), finger=f'L.{finger}', startMs=0, endMs=500,
                 path=[dict(timeMs=0, point=[color, 0]), dict(timeMs=500, point=[color, color])])
            for color, finger in enumerate(('index', 'middle'))
        ], report=dict(judgmentHits=[dict(source=str(i), contact=str(i)) for i in range(2)]))
        seconds, motion = same_hand_arc_control(source, plan, 140, 20, .5)
        self.assertEqual(seconds, .5)
        self.assertAlmostEqual(motion, .5 * math.log2(5))
        plan['contacts'][1]['finger'] = 'R.middle'
        self.assertEqual(same_hand_arc_control(source, plan, 140, 20, .5), (0., 0.))

    def test_sparse_small_input_and_contributions(self):
        model = dict(features=['burstPeak', 'dualMotion'], reference=[1., 1.], powers=[.5, 1.],
                     coefficients=[2., 1.], intercept=7.)
        empty = predict(dict(burstPeak=0., dualMotion=0.), model)
        row = predict(dict(burstPeak=1., dualMotion=1.), model)
        self.assertEqual(empty['estimate'], 7.)
        self.assertEqual(row['estimate'], 10.)
        self.assertEqual(row['contributions']['burst'], 2.)
        self.assertEqual(row['contributions']['multi'], 1.)
        self.assertEqual(len(row['contributions']), 8)
        self.assertEqual(row['base'] + sum(row['contributions'].values()), row['estimate'])
