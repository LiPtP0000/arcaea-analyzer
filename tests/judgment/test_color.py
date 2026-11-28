"""Published game-plane radius, independent AFF-axis boundary witnesses."""
import unittest
from tests.judgment.test_source import engine,chart
from tests.execution.test_schedule import contact,replay

class ColorReleaseTest(unittest.TestCase):
    def pair(self,dx=0,dy=0,color=1,aux=False):
        a='arc(0,1000,.2,.2,s,.2,.2,0,none,false);'
        b=f'arc(0,1000,{.2+dx},{.2+dx},s,{.2+dy},{.2+dy},{color},none,false);'
        if aux:b='timinggroup(noinput){'+b+'};'
        text=chart(a+b)
        p=[.2+dx/2,(100+450*(.2+dy/2))/850]
        return text,contact(0,'L.index',0,1000,p)

    def test_horizontal_game_units_and_strict_boundary(self):
        for units,valid in ((199,True),(200,False),(201,False)):
            text,c=self.pair(dx=units/850)
            self.assertEqual(replay(text,[c])['status']=='valid',valid,units)

    def test_vertical_scale_differs_from_raw_aff_x_scale(self):
        for units,valid in ((199,True),(200,False),(201,False)):
            text,c=self.pair(dy=units/450)
            self.assertEqual(replay(text,[c])['status']=='valid',valid,units)

    def test_two_dimensional_distance_and_same_color(self):
        for dx,dy,valid in ((.15,.30,True),(.20,.30,False)):
            text,c=self.pair(dx=dx,dy=dy)
            self.assertEqual(replay(text,[c])['status']=='valid',valid)
        text,c=self.pair(dx=201/850,color=0)
        self.assertEqual(replay(text,[c])['status'],'valid')

    def test_noinput_preserves_physical_score_accounting(self):
        text,c=self.pair(dx=201/850)
        self.assertNotEqual(replay(text,[c])['status'],'valid')
        x=.2+201/850
        auxiliary=f'timinggroup(noinput){{arc(0,1000,{x},{x},s,.2,.2,0,none,false);}};'
        text+=auxiliary
        source=engine('judgment',text)
        self.assertEqual(source['scoreCount'],8)
        self.assertEqual(len(source['judgments']),8)
        self.assertTrue(any(o['auxiliary'] for o in source['objects']))
        self.assertEqual(replay(text,[c])['status'],'valid')
