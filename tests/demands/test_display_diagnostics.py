from arcaea.common.paths import ROOT as PROJECT_ROOT
import sys,unittest
from pathlib import Path
sys.path.insert(0,str(PROJECT_ROOT/'src'))
from arcaea.demands.display import FEATURES,census,interval_errors,bootstrap_difference

class DisplayDiagnosticsTest(unittest.TestCase):
    def test_census_keeps_unknown_names_and_group_properties(self):
        result=census(dict(groups=[dict(id=0,flags=''),dict(id=1,flags='noinput_anglex30')],events=[
            dict(kind='timing',time=0,bpm=120,group=0),dict(kind='scenecontrol',time=1000,command='hidegroup',group=1,noinput=True),
            dict(kind='scenecontrol',time=1000,command='future-command',group=0),dict(kind='unmodeled',name='future-event',raw='1,2',group=0),dict(kind='tap',time=2000,lane=1,group=0)]))
        self.assertEqual(len(result['values']),len(FEATURES));self.assertEqual(result['features']['scenecontrol']['count'],2)
        self.assertEqual(result['features']['scenecontrol']['subtypes'],2);self.assertEqual(result['features']['noinput']['count'],1)
        self.assertEqual(result['features']['timinggroup']['count'],1);self.assertEqual(result['unresolvedPositions'],1)
        self.assertIn('anglex30_noinput',[p['subtype'] for p in result['positions']]);self.assertEqual(result['onsets'],1)
    def test_primary_metric_does_not_expand_official_tolerance(self):
        self.assertEqual(interval_errors([7.3,9.5],[7.9,9.8]).round(4).tolist(),[0.,.3])
        result=bootstrap_difference([9.,10.],[9.2,10.2],[9.1,10.1],['a','b'],iterations=20)
        self.assertAlmostEqual(result['mean'],-.1);self.assertLess(result['ci95'][1],0)
