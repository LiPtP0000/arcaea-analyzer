"""TA is certified from real native support, independently of contact labels."""
import copy
import unittest
from tests.judgment.test_source import chart,engine
from tests.execution.test_schedule import contact


class StatefulSupportTest(unittest.TestCase):
    def fixture(self):
        text=chart('(0,1);arc(200,1200,.5,.5,s,1,1,0,none,false);'
                   'timinggroup(noinput){arc(200,1200,.5,.5,s,1,1,1,none,false);};')
        records=[contact(0,'L.index',0,8,[-.25,0]),
                 contact(1,'R.index',160,1220,[.7212941176470589,5.5/8.5]),
                 contact(2,'L.index',180,1220,[.5,5.5/8.5])]
        records[0]['pressSource']='object-0'
        records[1]['sources']=['object-1']
        return text,dict(format='execution-plan/2',contacts=records)

    def test_eight_metadata_variants_keep_stateful_ta_and_physical_ledgers(self):
        text,plan=self.fixture()
        reference=None
        for variant in range(8):
            p=copy.deepcopy(plan)
            for c in p['contacts']:
                c['sources']=([] if variant%3==0 else ['forged'] if variant%3==1 else ['object-1','object-1'])
                c['judgmentHits']=[dict(judgment='forged',nativeColorReleased=True,timeMs=-999)]
            if variant%2:
                p['contacts'][1]['sources']=[];p['contacts'][2]['sources']=['object-1']
            if variant>=4:p['contacts'].reverse()
            p['report']=dict(status='valid',judgmentHits=[],issues=[])
            p['executionQualityMeasurements']=dict(touchAreaStability=dict(minimumStability=0))
            checked=engine('check',text,plan=p)
            ta=checked['executionQualityMeasurements']['touchAreaStability']
            physical=checked['report']['timelineAudit']
            evidence=(ta,physical['physicalInputConsumptions'],physical['dye'])
            with self.subTest(variant=variant):
                self.assertEqual(checked['report']['coverage'],1)
                self.assertEqual(ta['minimumStability'],1)
                self.assertEqual(ta['belowThresholdCount'],0)
                if reference is None:reference=evidence
                else:self.assertEqual(evidence,reference)

    def test_later_native_support_does_not_rewrite_first_consumer(self):
        text,plan=self.fixture();checked=engine('check',text,plan=plan)
        arc_hits=[h for h in checked['report']['judgmentHits'] if h['source']=='object-1']
        self.assertEqual({h['contact'] for h in arc_hits},{plan['contacts'][1]['id']})
        self.assertEqual(checked['executionQualityMeasurements']['touchAreaStability']['minimumStability'],1)

    def test_missing_hold_activation_cannot_be_forged_by_labels(self):
        text=chart('hold(0,1000,1);')
        c=contact(0,'L.index',0,1020,None,path=[dict(timeMs=0,point=[2,0]),dict(timeMs=150,point=[-.25,0]),dict(timeMs=1020,point=[-.25,0])])
        c['sources']=['object-0'];c['judgmentHits']=[dict(judgment='judge-0')]
        checked=engine('check',text,plan=dict(format='execution-plan/2',contacts=[c]))
        self.assertEqual(checked['report']['coverage'],0)
        self.assertTrue(checked['report']['issues'])

    def test_fake_contact_report_cannot_supply_missing_support(self):
        checked=engine('check',chart('arc(200,1200,.5,.5,s,1,1,0,none,false);'),plan=dict(
            format='execution-plan/2',contacts=[],report=dict(coverage=1,judgmentHits=[dict(contact='fake',source='object-0')],issues=[])))
        self.assertEqual(checked['report']['coverage'],0)
        self.assertTrue(checked['report']['issues'])
