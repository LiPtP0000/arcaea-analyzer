"""Actual down consumption, joint control and physical-finger DRC witnesses."""
import copy
import unittest
from tests.judgment.test_source import engine,chart


def contact(i,finger,start,end,point,source=None,path=None):
    return dict(id=f'c{i}',finger=finger,startMs=start,endMs=end,method='explicit',sources=[],judgmentHits=[],pressSource=source,
                path=path or [dict(timeMs=start,point=point),dict(timeMs=end,point=point)])


def replay(text,contacts):return engine('check',text,plan=dict(format='execution-plan/2',contacts=contacts))['report']


class ScheduleRulesTest(unittest.TestCase):
    def test_check_recomputes_supplied_cost_and_source_ledger(self):
        text=chart('(0,1);');source=engine('judgment',text);tap=source['objects'][0]['id']
        c=contact(0,'L.index',0,8,[-.25,0],tap);c['sources']=[tap]
        seed=dict(format='execution-plan/2',contacts=[c],measurements=dict(cost=dict(total=-1000,activation=999),sourceJudgments=999,scoreCount=-1000))
        checked=engine('check',text,plan=seed);measured=checked['measurements']
        self.assertEqual(checked['report']['status'],'valid')
        self.assertEqual(measured['sourceJudgments'],1)
        self.assertEqual(measured['scoreCount'],1)
        self.assertEqual(measured['cost']['activation'],1)
        self.assertGreaterEqual(measured['cost']['total'],1)
        self.assertEqual(measured,engine('repair',text,plan=seed)['measurements'])

    def solve(self,notes,**kwargs):return engine('solve',chart(notes,**kwargs))
    def assertValid(self,p):
        self.assertEqual(p['report']['status'],'valid',p['report']['issues'][:4]);self.assertEqual(p['report']['coverage'],1)








    def test_one_down_consumes_sky_before_ground(self):
        text=chart('(0,1);arc(0,1,-.25,-.25,s,0,0,0,none,true)[arctap(0)];')
        # Canonical source order: ground object-0 then sky object-1.
        r=replay(text,[contact(0,'L.index',0,8,[-.25,0],'object-0')])
        self.assertEqual(r['coverage'],.5)
        self.assertTrue(any(i['rule']=='J007' for i in r['issues']))
        p=engine('solve',text);self.assertValid(p);self.assertEqual(len(p['contacts']),2)
