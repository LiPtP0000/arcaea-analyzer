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

    def test_exact_256_bpm_boundary_and_density(self):
        counts=[len(self.source('hold(0,1000,1);',bpm=b)['judgments']) for b in (254.999,255,255.999,256)]
        self.assertEqual(counts,[7,7,7,3])
        self.assertEqual(len(self.source('hold(0,1000,1);',header='TimingPointDensityFactor:2\n')['judgments']),9)

    def test_beat_branches(self):
        for duration,times in ((0,[]),(100,[0]),(200,[0]),(300,[50]),(400,[100]),(600,[100,300]),(800,[100,300,500])):
            with self.subTest(duration=duration):
                self.assertEqual([t['timeMs'] for t in self.source(f'hold(0,{duration},1);')['judgments']],times)

    def test_connection_strict_boundaries_and_independent_color_group(self):
        a='arc(0,800,0,.5,s,1,1,0,none,false);'
        def edges(x='.599',y='1',start=809):
            return self.source(a+f'timinggroup(){{arc({start},1600,{x},.8,s,{y},1,1,none,false);}};')['connections']
        self.assertEqual(len(edges()),1)
        self.assertEqual(edges(x='.6'),[])
        self.assertEqual(edges(start=810),[])
        self.assertEqual(edges(y='1.000001'),[])
        s=self.source(a+'arc(800,1200,.5,.7,s,1,1,0,none,false);arc(800,1200,.55,.9,s,1,1,1,none,false);')
        self.assertEqual(len(s['connections']),2)
        self.assertEqual([t['timeMs'] for t in s['judgments'][:3]],[100,300,300])

    def test_auxiliary_and_physical_score_ledgers(self):
        s=self.source('timinggroup(noinput){arc(0,1000,0,1,s,1,1,1,none,false);};arc(0,1000,0,1,s,1,1,0,none,designant)[arctap(500)];')
        self.assertEqual(len(s['objects']),2)
        self.assertEqual(len(s['judgments']),1)
        self.assertEqual(s['scoreCount'],0)
        self.assertTrue(any(o['auxiliary'] for o in s['objects']))

    def test_color_groups_keep_score_connections_independent_and_end_ties_stable(self):
        s=self.source('arc(0,800,0,.5,s,1,1,0,none,false);arc(800,1600,.5,.8,s,1,1,0,none,false);'
                      'arc(800,1600,.55,.9,s,1,1,1,none,false);arc(0,300,0,0,s,1,1,0,none,false);'
                      'timinggroup(noinput){arc(0,100,0,0,s,1,1,0,none,false);};')
        groups=s['colorGroups'];self.assertEqual(len(groups),3)
        joined=next(g for g in groups if len(g['sources'])==2)
        blue=[o for o in s['objects'] if o['kind']=='arc' and o['geometry']['color']==0 and o['endMs']>=800]
        self.assertEqual(joined,dict(color=0,sources=[o['id'] for o in blue],endMs=1600,lastSource=blue[-1]['id']))
        self.assertEqual(len(s['connections']),2)
        auxiliary=next(o['id'] for o in s['objects'] if o['auxiliary'])
        self.assertTrue(all(auxiliary not in g['sources'] for g in groups))
        tied=self.source('arc(0,800,0,.5,s,1,1,0,none,false);arc(800,1600,.5,.8,s,1,1,0,none,false);arc(800,1600,.55,.9,s,1,1,0,none,false);')
        first_tail=next(o['id'] for o in tied['objects'] if o['endMs']==1600)
        self.assertEqual(tied['colorGroups'][0]['lastSource'],first_tail)
        self.assertEqual(self.source()['scoreCount'],0)

    def test_special_timing_remains_explicit(self):
        for header,bpm,notes in (('TimingPointDensityFactor:0\n',150,'hold(0,1000,1);'),('TimingPointDensityFactor:-1\n',150,'hold(0,1000,1);'),('',0,'arc(0,1000,0,1,s,1,1,0,none,false);')):
            with self.subTest(header=header,bpm=bpm):self.assertTrue(self.source(notes,header=header,bpm=bpm)['issues'])

    def test_post_tail_presence_depends_on_scroll(self):
        normal=self.source('hold(0,1000,1);')
        stopped=self.source('hold(0,1000,1);timing(1000,0,4);')
        self.assertEqual(normal['judgments'][-1]['deadlineMs'],stopped['judgments'][-1]['deadlineMs'])
        self.assertEqual(stopped['judgments'][-1]['contactWindows'],[[700,1100]])
