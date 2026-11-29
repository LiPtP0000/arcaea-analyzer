"""Audit-definition checks: conservation, chord identity, boundaries and probes."""
import unittest
from audit import *
class AuditChecks(unittest.TestCase):
    def test_raw_syntax_conserves_duplicate_chord_and_excludes_noinput(self):
        events=parse_aff('AudioOffset:0\n-\ntiming(0,120,4);(100,1);(100,1);timinggroup(noinput){(50,2);};arc(200,201,.5,.5,s,1,1,0,none,designant)[arctap(200)];')
        objects=raw_objects(events)
        self.assertEqual([o['kind'] for o in objects],['tap','tap','sky'])
        self.assertEqual([o['score'] for o in objects],[1,1,0])
        self.assertEqual(sum(e['noinput'] for e in events),1)
        self.assertEqual(len({o['sourceIndex'] for o in objects}),3)
    def test_canonical_actions_keep_simultaneous_fingers_and_zero_score_down(self):
        def contact(cid,finger):return dict(id=cid,finger=finger,startMs=10,endMs=18,path=[dict(timeMs=10,point=[0,0]),dict(timeMs=18,point=[0,0])])
        p=dict(contacts=[contact('a','L.index'),contact('b','R.index')],fingerPolicy=dict(accepted=True),report=dict(status='valid',coverage=1,issues=[],sourceIssues=[],judgmentHits=[dict(contact='a',source='tap',timeMs=10)],timelineAudit=dict(ambiguities=[],dye=[],physicalInputConsumptions=[dict(contact='a',timeMs=10),dict(contact='b',timeMs=10)])))
        d=f.canonical(p,{'tap':'tap'})
        self.assertEqual(d['actions'],[('L.index',0),('R.index',0)])
        self.assertEqual(d['originMs'],10)
    def test_peak_count_is_event_count_not_hand_division(self):
        p=event_peak([1_000_000,1_000_000,2_000_000],duration=12_000_000)
        self.assertEqual(p['value'],.3);self.assertEqual(p['count'],3)
    def test_raw_negative_motor_origin_still_has_full_source_window(self):
        p=event_peak([-100000,0,9_899_999],duration=12_000_000,domain_start=-100001)
        self.assertEqual(p['count'],3);self.assertLess(p['start_ms'],0)
    def test_occupation_short_third_finger_is_not_lost_in_250ms_grid(self):
        cs=[dict(finger='L.index',start=0,end=2_000_000),dict(finger='R.index',start=0,end=2_000_000),dict(finger='L.thumb',start=1_000_000,end=1_008_000)]
        o=occupation(cs,12_000_000)
        self.assertEqual(o['peak_fingers'],3);self.assertAlmostEqual(o['three_seconds'],.008)
        self.assertAlmostEqual(o['mean_fingers']-o['mean_cap2'],.008/12)
    def test_three_classes_and_packet_endpoint_do_not_make_alternation(self):
        chart=Chart.__new__(Chart);chart.cid='synthetic';chart.clicks={'R':np.array([50_000,100_000]),'L':np.array([])}
        base=dict(finger_id='L.index',other_hand='R',other_hand_state='free',other_release_ms=100.,other_target_distance=.2,other_required_speed=2.,other_cross_depth=0.,easy_available=True)
        rows=[dict(base,t_us=0),dict(base,t_us=100000),dict(base,t_us=200000),dict(base,t_us=300000,easy_available=False,other_hand_state='Arc-owned')]
        r=chart.rapid(rows)
        self.assertEqual([q['classification'] for q in r],['alternating_fast_stream','suspicious_false_jack','forced_same_finger_proxy'])
    def test_known_57ms_is_two_hand_chord_boundary_not_easy_idle_hand(self):
        c=Chart('designant:future');rows=c.actions();r=c.rapid(rows);m=min(r,key=lambda x:x['same_finger_ioi_ms'])
        self.assertEqual(len(r),190);self.assertEqual(m['same_finger_ioi_ms'],57.)
        self.assertEqual(m['t_ms'],134681.25);self.assertEqual(m['aff_ms'],136068.)
        self.assertEqual(m['classification'],'forced_same_finger_proxy')
        self.assertIsNone(m['is_alternating'])
        self.assertAlmostEqual(m['other_target_distance'],1.5);self.assertAlmostEqual(m['other_release_ms'],49.)
if __name__=='__main__':unittest.main()
