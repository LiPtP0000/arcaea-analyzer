"""Independent mechanism fixtures from pinned wiki revisions, not fit outputs."""
from pathlib import Path
import tempfile
import unittest
from arcaea.app.pipeline import native


def chart(notes='', bpm=150, header=''):
    return f'AudioOffset:0\n{header}-\ntiming(0,{bpm},4);{notes}'


def engine(command,text,**kwargs):
    with tempfile.TemporaryDirectory() as folder:
        path=Path(folder)/'fixture.aff';path.write_text(text)
        return native(command,path,**kwargs)


class SourceRulesTest(unittest.TestCase):
    def source(self,notes='',**kwargs):return engine('judgment',chart(notes,**kwargs))

    def test_long_ticks_and_deadlines(self):
        s=self.source('hold(0,1000,1);')
        self.assertEqual([t['timeMs'] for t in s['judgments']],[100,300,500,700])
        self.assertEqual([t['deadlineMs'] for t in s['judgments']],[500,700,900,1100])
        self.assertEqual(s['judgments'][-1]['contactWindows'],[[700,1000]])
        self.assertEqual(s['scoreCount'],4)




    def test_auxiliary_and_physical_score_ledgers(self):
        s=self.source('timinggroup(noinput){arc(0,1000,0,1,s,1,1,1,none,false);};arc(0,1000,0,1,s,1,1,0,none,designant)[arctap(500)];')
        self.assertEqual(len(s['objects']),2)
        self.assertEqual(len(s['judgments']),1)
        self.assertEqual(s['scoreCount'],0)
        self.assertTrue(any(o['auxiliary'] for o in s['objects']))

    def test_designant_modes_exclude_or_require_arc_taps(self):
        notes = ('(0,1);(200,2);'
                 'arc(500,1000,0,1,s,1,1,0,none,designant)[arctap(750)];')
        normal = self.source(notes, header='DesignantMode:normal\n')
        anomaly = self.source(notes, header='DesignantMode:anomaly\n')
        self.assertEqual(len(normal['judgments']), 2)
        self.assertEqual(len(anomaly['judgments']), 3)
        self.assertEqual(normal['scoreCount'], anomaly['scoreCount'])

    def test_no_mode_preserves_authored_designant_input_semantics(self):
        notes='arc(0,1000,0,1,s,1,1,0,none,designant)[arctap(500)];'
        self.assertEqual(len(self.source(notes)['judgments']),1)
        self.assertEqual(len(self.source('timinggroup(noinput){'+notes+'};')['judgments']),0)

    def test_green_arc_mode_excludes_only_the_optional_green_arc(self):
        notes = ('(0,1);arc(0,1000,0,0,s,0,0,0,none,false);'
                 'arc(0,1000,1,1,s,0,0,2,none,false);')
        normal = self.source(notes, header='GreenArcMode:normal\n')
        anomaly = self.source(notes, header='GreenArcMode:anomaly\n')
        authored = self.source(notes)
        self.assertEqual(len(normal['objects']), 2)
        self.assertEqual(len(anomaly['objects']), 3)
        def unchanged_judgments(source):
            return [{k: v for k, v in row.items() if k != 'id'}
                    for row in source['judgments'] if row['source'] != 'object-2']
        self.assertEqual(unchanged_judgments(normal), unchanged_judgments(anomaly))
        self.assertLess(normal['scoreCount'], anomaly['scoreCount'])
        self.assertEqual(anomaly, authored)
