"""Analytic elicited-rule witnesses and independent native integration checks."""
import copy
import json
from pathlib import Path
import subprocess
import tempfile
import unittest

from arcaea.common.paths import ROOT
from arcaea.execution.hand_standard import (HandStandard, assess_plan, evaluate_aff, load_standard,
                                            select_candidate)
from arcaea.execution.hand_pose import PoseProfile, optimize_hand


def contact(name, finger, point, start=0, end=1000, path=None):
    return dict(id=name,finger=finger,startMs=start,endMs=end,pressSource=None,sources=[],
                path=path or [dict(timeMs=start,point=point),dict(timeMs=end,point=point)])


def source(objects=()):
    return dict(timeOriginMs=0,objects=list(objects))


def obj(name, kind, point, start=0, end=3000, color=0):
    return dict(id=name,kind=kind,point=point,timeMs=start,endMs=end,auxiliary=False,
                geometry=dict(color=color) if kind=='arc' else None)


def plan(contacts, *, hits=(), presses=(), dye=(), work=1, accepted=True):
    return dict(format='execution-plan/2',timeOriginMs=0,contacts=contacts,
                report=dict(status='valid' if accepted else 'unresolved',coverage=1,issues=[],sourceIssues=[],judgmentHits=list(hits),
                            timelineAudit=dict(dye=list(dye),physicalInputConsumptions=list(presses),ambiguities=[])),
                fingerPolicy=dict(accepted=accepted,fingerScopeSupported=True,sameHandGeometryCompliant=True),
                executionQualityMeasurements=dict(motionReview=dict(yellowLineClear=True,invalidRouteConditions=0,route=dict(untimedDisplacements=0)),
                                                  touchAreaStability=dict(minimumStability=1,belowThresholdCount=0)),
                measurements=dict(cost=dict(total=work)))


def anchored(rate, kind='tap', moving_thumb=False, seconds=2):
    y=0 if kind=='tap' else 5.5/8.5
    thumb=contact('thumb','L.thumb',[.25,0],end=4000)
    if moving_thumb:thumb['path'][-1]['point']=[.5,0]
    contacts=[thumb]; objects=[obj('arc','arc',[.25,0],end=4000)]; presses=[]
    for i in range(round(rate*seconds)+1):
        time=100+1000*i/rate; point=[.5+.5*(i%2),y]; name=f'p{i}'
        contacts.append(contact(name,'L.index',point,time,time+8))
        objects.append(obj(name,kind,point,time,time))
        presses.append(dict(source=name,contact=name,timeMs=time))
    hits=[dict(source='arc',contact='thumb',judgment='arc-tick',timeMs=100)]
    dye=[dict(kind='acquire',color=0,contact='thumb',source='arc',timeMs=0)]
    return source(objects),plan(contacts,hits=hits,presses=presses,dye=dye)


class HandStandardTest(unittest.TestCase):
    def setUp(self):self.standard=load_standard()

    def test_units_come_from_native_geometry_and_11_inch_reference(self):
        self.assertEqual(self.standard.data['device']['diagonalInches'],11)
        self.assertEqual(self.standard.lane,.5)
        self.assertAlmostEqual(self.standard.sky,5.5/8.5)
        data=copy.deepcopy(self.standard.data)
        changed=HandStandard.from_dict(data,dict(affYOffset=200,affYScale=900,analyzerUnitScale=850))
        self.assertAlmostEqual(changed.sky,2*self.standard.sky)

    def test_index_thumb_axis_limits_and_diagonal_cost(self):
        s=self.standard; sky=s.sky
        self.assertEqual(s.pair('L.index','L.thumb',[1,0],[0,0])['status'],'routine')
        self.assertEqual(s.pair('L.index','L.thumb',[0,2*sky],[0,0])['status'],'routine')
        self.assertEqual(s.pair('L.index','L.thumb',[1,2*sky],[0,0])['status'],'high-cost')
        self.assertEqual(s.pair('L.index','L.thumb',[1.01,0],[0,0])['issues'],['horizontal-span'])
        self.assertEqual(s.pair('L.index','L.thumb',[0,2.01*sky],[0,0])['issues'],['vertical-span'])

    def test_index_middle_can_use_both_axis_limits_together(self):
        s=self.standard
        self.assertEqual(s.pair('L.index','L.middle',[.5,0],[0,s.sky])['status'],'routine')
        self.assertIn('horizontal-span',s.pair('L.index','L.middle',[.51,0],[0,0])['issues'])

    def test_thumb_both_orders_and_middle_fixed_order_mirror(self):
        s=self.standard
        for a,b in [([.75,0],[.25,0]),([.25,0],[.75,0])]:
            self.assertEqual(s.pair('L.index','L.thumb',a,b)['status'],'routine')
        self.assertEqual(s.pair('L.index','L.middle',[.75,0],[.25,0])['status'],'routine')
        self.assertEqual(s.pair('R.index','R.middle',[.25,0],[.75,0])['status'],'routine')
        self.assertIn('index-middle-order',s.pair('L.index','L.middle',[.25,0],[.75,0])['issues'])

    def test_all_calibrated_pair_geometry_is_mirror_equivariant(self):
        s=self.standard
        for pair in [('index','thumb'),('index','middle')]:
            for a,b in [([.75,.5],[.25,0]),([1.5,1.5],[0,0]),([0,0],[.5,.5])]:
                left=s.pair('L.'+pair[0],'L.'+pair[1],a,b)
                right=s.pair('R.'+pair[0],'R.'+pair[1],[1-a[0],a[1]],[1-b[0],b[1]])
                self.assertEqual(left,right)

    def test_different_hands_do_not_get_same_hand_span_gate(self):
        self.assertEqual(self.standard.pair('L.index','R.index',[-10,0],[10,0])['status'],'different-hands')

    def test_ring_reach_is_not_invented_from_its_priority(self):
        row=self.standard.points({'L.index':[.5,0],'L.ring':[0,0]})
        self.assertEqual(row['status'],'unassessed')
        with self.assertRaises(ValueError):self.standard.points({'L.little':[0,0]})
        p=plan([contact('i','L.index',[.5,0]),contact('r','L.ring',[0,0])])
        row=assess_plan(source(),p)
        self.assertTrue(row['stable']);self.assertFalse(row['calibrationComplete'])
        self.assertEqual(row['nativeGeometryFallbacks'][0]['pair'],'index-ring')
        p['fingerPolicy']['sameHandGeometryCompliant']=False
        self.assertFalse(assess_plan(source(),p)['stable'])

    def test_index_constrains_three_finger_geometry_without_new_thumb_middle_limit(self):
        row=self.standard.points({'L.index':[.5,.5],'L.middle':[0,.5],'L.thumb':[.25,0]})
        self.assertEqual(row['status'],'routine')

    def test_overlap_is_half_open_and_same_finger_overlap_is_rejected(self):
        p=plan([contact('a','L.index',[0,0],0,100),contact('b','L.index',[.5,0],100,200)])
        self.assertTrue(assess_plan(source(),p)['stable'])
        p['contacts'][1]['startMs']=99;p['contacts'][1]['path'][0]['timeMs']=99
        self.assertIn('same-finger-overlap',[x['rule'] for x in assess_plan(source(),p)['issues']])

    def test_relative_motion_is_checked_at_path_knots_not_only_endpoints(self):
        c=contact('i','L.index',[.5,0],path=[dict(timeMs=0,point=[.5,0]),dict(timeMs=500,point=[1.5,0]),dict(timeMs=1000,point=[.5,0])])
        row=assess_plan(source(),plan([c,contact('t','L.thumb',[0,0])]))
        self.assertIn('horizontal-span',[x['rule'] for x in row['issues']])

    def test_combined_exposure_interior_maximum_is_not_missed(self):
        c=contact('i','L.index',[1,0],path=[dict(timeMs=0,point=[1,0]),dict(timeMs=1000,point=[0,2*self.standard.sky])])
        row=assess_plan(source(),plan([c,contact('t','L.thumb',[0,0])]))
        self.assertAlmostEqual(row['combinedSpanExposure'],.25)
        self.assertTrue(row['stable'])

    def test_index_middle_order_reversal_is_excluded(self):
        c=contact('i','L.index',[.5,0],path=[dict(timeMs=0,point=[.5,0]),dict(timeMs=1000,point=[-.25,0])])
        row=assess_plan(source(),plan([c,contact('m','L.middle',[0,0])]))
        self.assertIn('index-middle-order',[x['rule'] for x in row['issues']])

    def test_collinear_knot_insertion_keeps_measured_twist_and_exposure(self):
        p=plan([contact('i','L.index',[.5,0],path=[dict(timeMs=0,point=[.5,0]),dict(timeMs=1000,point=[.5,.5])]),contact('t','L.thumb',[0,0])])
        a=assess_plan(source(),p);p['contacts'][0]['path'].insert(1,dict(timeMs=500,point=[.5,.25]));b=assess_plan(source(),p)
        self.assertAlmostEqual(a['indexThumbTwistRadians'],b['indexThumbTwistRadians'])
        self.assertEqual(a['combinedSpanExposure'],b['combinedSpanExposure'])

    def test_fixed_pair_work_limit_is_explicit(self):
        data=copy.deepcopy(self.standard.data);data['limits']['maximumPairChecks']=1
        limited=HandStandard.from_dict(data,dict(affYOffset=100,affYScale=450,analyzerUnitScale=850))
        row=assess_plan(source(),plan([contact('i','L.index',[.5,.5]),contact('t','L.thumb',[.25,0]),contact('m','L.middle',[0,.5])]),limited)
        self.assertEqual(row['status'],'work-limit');self.assertFalse(row['stable'])
        data['limits']['maximumPairChecks']=100;data['limits']['maximumPointChecks']=1
        limited=HandStandard.from_dict(data,dict(affYOffset=100,affYScale=450,analyzerUnitScale=850))
        row=assess_plan(source(),plan([contact('i','L.index',[.5,0]),contact('t','L.thumb',[0,0])]),limited)
        self.assertEqual(row['status'],'work-limit');self.assertFalse(row['stable'])

    def test_2hz_routine_and_4hz_unstable_only_for_specific_ground_alternation(self):
        for rate,status in [(2,'routine'),(3,'unassessed'),(4,'unstable')]:
            s,p=anchored(rate);row=assess_plan(s,p)
            self.assertEqual(row['anchoredRateObservations'][0]['status'],status)
            self.assertEqual(row['stable'],rate==2)

    def test_arctap_reference_is_not_subject_to_the_ground_rate_limit(self):
        s,p=anchored(6,kind='sky');row=assess_plan(s,p)
        self.assertEqual(row['anchoredRateObservations'],[])
        self.assertTrue(row['stable'])

    def test_a_moving_thumb_or_short_burst_does_not_match_the_negative_rate_task(self):
        for kwargs in [dict(moving_thumb=True),dict(seconds=1)]:
            s,p=anchored(4,**kwargs)
            self.assertEqual(assess_plan(s,p)['anchoredRateObservations'],[])

    def test_fast_two_second_section_is_not_hidden_by_later_slow_presses(self):
        s,p=anchored(4)
        p['contacts'][0]['endMs']=6000;p['contacts'][0]['path'][-1]['timeMs']=6000
        s['objects'][0]['endMs']=6000
        for i,time in enumerate([3100,4100,5100],start=9):
            name=f'p{i}';point=[.5+.5*(i%2),0]
            p['contacts'].append(contact(name,'L.index',point,time,time+8))
            s['objects'].append(obj(name,'tap',point,time,time))
            p['report']['timelineAudit']['physicalInputConsumptions'].append(dict(source=name,contact=name,timeMs=time))
        self.assertEqual(assess_plan(s,p)['anchoredRateObservations'][0]['status'],'unstable')

    def test_two_continuous_arc_controllers_plus_middle_ground_is_excluded(self):
        s=source([obj('a0','arc',[.25,0],color=0),obj('a1','arc',[.5,.25],color=1),obj('tap','tap',[.25,0],500,500)])
        cs=[contact('t','L.thumb',[.25,0],0,3000),contact('i','L.index',[.5,.25],0,3000),contact('m','L.middle',[.25,0],500,508)]
        p=plan(cs,hits=[dict(source='a0',contact='t',timeMs=100),dict(source='a1',contact='i',timeMs=100)],
               presses=[dict(source='tap',contact='m',timeMs=500)],
               dye=[dict(kind='acquire',color=0,contact='t',timeMs=0),dict(kind='acquire',color=1,contact='i',timeMs=0)])
        self.assertIn('two-arc-controllers-plus-middle-ground',[r['rule'] for r in assess_plan(s,p)['issues']])
        # A declared Arc source alone must not create an actual controller.
        p['report']['timelineAudit']['dye']=[]
        self.assertNotIn('two-arc-controllers-plus-middle-ground',[r['rule'] for r in assess_plan(s,p)['issues']])

    def test_thumb_arc_plus_index_middle_ground_chord_is_not_the_accepted_sky_technique(self):
        s=source([obj('a','arc',[.25,0]),obj('i','tap',[.75,0],500,500),obj('m','tap',[.25,0],500,500)])
        p=plan([contact('t','L.thumb',[.25,0],0,3000),contact('i','L.index',[.75,0],500,508),contact('m','L.middle',[.25,0],500,508)],
               hits=[dict(source='a',contact='t',timeMs=100)],
               presses=[dict(source='i',contact='i',timeMs=500),dict(source='m',contact='m',timeMs=500)],
               dye=[dict(kind='acquire',color=0,contact='t',timeMs=0)])
        row=assess_plan(s,p)
        self.assertIn('thumb-arc-plus-index-middle-ground-chord',[r['rule'] for r in row['issues']])

    def test_thumb_above_index_excludes_overlapping_contacts(self):
        p=plan([contact('i','L.index',[.5,0]),contact('t','L.thumb',[.25,.25])])
        row=assess_plan(source(),p)
        self.assertFalse(row['stable'])
        self.assertEqual([issue['rule'] for issue in row['issues']],['thumb-above-index'])
        p['contacts'][1]=contact('t','L.thumb',[.25,.25],1000,1010)
        self.assertTrue(assess_plan(source(),p)['stable'])

    def test_small_thumb_inversion_uses_the_physical_allowance(self):
        raised=.04*self.standard.sky
        p=plan([contact('i','L.index',[.5,0]),contact('t','L.thumb',[.25,raised])])
        self.assertTrue(assess_plan(source(),p)['stable'])
        p['contacts'][1]=contact('t','L.thumb',[.25,.06*self.standard.sky])
        issue=assess_plan(source(),p)['issues'][0]
        self.assertEqual(issue['rule'],'thumb-above-index')
        self.assertAlmostEqual(issue['verticalInversionFloorSkyFraction'],.06)
        self.assertAlmostEqual(issue['verticalInversionLimitFloorSkyFraction'],.05)

    def test_isolated_thumb_cannot_reach_the_height_ceiling(self):
        self.assertEqual(self.standard.points({'L.thumb':[.25,.49]})['status'],'routine')
        self.assertEqual(self.standard.points({'L.thumb':[.25,.5]})['status'],'excluded')
        p=plan([contact('t','L.thumb',[.25,.49],path=[
            dict(timeMs=0,point=[.25,.49]),dict(timeMs=10,point=[.25,.5]),
            dict(timeMs=1000,point=[.25,.49])])])
        self.assertEqual(assess_plan(source(),p)['issues'],
                         [dict(rule='thumb-contact-height',contact='t',timeMs=10)])

    def test_vertical_order_covers_all_pairs_without_requiring_intermediate_fingers(self):
        digits = ('thumb', 'index', 'middle', 'ring')
        allowance = .05*self.standard.sky
        for hand in ('L', 'R'):
            for i, lower in enumerate(digits):
                for upper in digits[i+1:]:
                    with self.subTest(hand=hand, lower=lower, upper=upper):
                        a, b = f'{hand}.{lower}', f'{hand}.{upper}'
                        self.assertEqual(self.standard.pair(a, b, [.5,.15+allowance], [.5,.15])['issues'], [])
                        self.assertIn(f'{lower}-above-{upper}',
                                      self.standard.pair(b, a, [.5,.15], [.5,.15+allowance+.001])['issues'])
                        self.assertEqual(self.standard.pair(a, b, [.5,.15], [.5,.15])['issues'], [])

    def test_no_chart_identifiers_or_withdrawn_double_speed_threshold_in_runtime_profile(self):
        text=json.dumps(self.standard.data)
        for token in ('cataclysmcry','pragmatism','maximumIndexRate','twiceReferenceSpeed'):
            self.assertNotIn(token,text)

    def test_strict_finger_priority_precedes_lower_work(self):
        c1=plan([contact('c','L.index',[0,0])],work=100)
        c2=plan([contact('c','L.thumb',[0,0])],work=10)
        c3=plan([contact('c','L.middle',[0,0])],work=1)
        c4=plan([contact('c','L.ring',[0,0])],work=.01)
        selected=select_candidate(source(),[('ring',c4),('middle',c3),('thumb',c2),('index',c1)])
        self.assertEqual(selected['selected'],'index')
        selected=select_candidate(source(),[('ring',c4),('middle',c3),('thumb',c2)])
        self.assertEqual(selected['selected'],'thumb')

    def test_native_failure_always_blocks_an_otherwise_preferred_plan(self):
        a=plan([contact('a','L.index',[0,0])],accepted=False)
        b=plan([contact('b','L.thumb',[0,0])])
        self.assertEqual(select_candidate(source(),[('index',a),('thumb',b)])['selected'],'thumb')
        b['executionQualityMeasurements']['motionReview']['yellowLineClear']=False
        row=select_candidate(source(),[('index',a),('thumb',b)])
        self.assertEqual(row['report']['status'],'unresolved');self.assertIsNone(row['plan'])

    def test_unfitted_continuous_signals_do_not_overrule_native_work(self):
        ordinary=plan([contact('i','L.index',[.5,.5]),contact('t','L.thumb',[.25,0])],work=100)
        moving=plan([contact('i','L.index',[.5,.5],path=[dict(timeMs=0,point=[.5,.5]),dict(timeMs=1000,point=[.625,.5])]),
                     contact('t','L.thumb',[.25,0])],work=1)
        selected=select_candidate(source(),[('ordinary',ordinary),('moving',moving)])
        self.assertEqual(selected['selected'],'moving')

    def test_existing_coverage_ta_and_motion_requirements_are_not_bypassed(self):
        original=plan([contact('a','L.index',[0,0])])
        bad=[]
        p=copy.deepcopy(original);p['report']['coverage']=.99;bad.append(p)
        p=copy.deepcopy(original);p['executionQualityMeasurements']['touchAreaStability']['minimumStability']=.99;bad.append(p)
        p=copy.deepcopy(original);p['executionQualityMeasurements']['motionReview']['route']['untimedDisplacements']=1;bad.append(p)
        for p in bad:self.assertIsNone(select_candidate(source(),[('p',p)])['selected'])

    def test_callback_entry_rechecks_and_deduplicates_untrusted_native_claims(self):
        supplied=plan([contact('a','L.index',[0,0])]);supplied['twoIndexCandidate']=copy.deepcopy(supplied)
        calls=[]
        def native(command,path,**kwargs):
            calls.append(command)
            if command=='judgment':return source()
            self.assertEqual(command,'check')
            return plan(kwargs['plan']['contacts'],accepted=False)
        row=evaluate_aff(Path('fixture.aff'),plan=supplied,native_call=native)
        self.assertEqual(calls,['judgment','check'])
        self.assertIsNone(row['selected']);self.assertIn('unselectedNativePlan',row)
        self.assertFalse(row['generation']['declaredReportsTrusted'])

    def test_prototype_obeys_calibrated_order_and_reach(self):
        from tests.execution.test_hand_pose import profile
        frames=[dict(timeMs=0,points={'L.index':[0,0],'L.middle':[.25,0]})]
        row=optimize_hand(frames,'L',profile(),standard=self.standard)
        self.assertEqual(row['status'],'standard-excluded');self.assertFalse(row['completed'])

    def test_prototype_continuation_carries_the_same_standard(self):
        from tests.execution.test_hand_pose import profile
        frames=[dict(timeMs=0,points={'L.index':[.5,0]})]
        prefix=optimize_hand(frames,'L',profile(),standard=self.standard)
        next_frames=[dict(timeMs=100,points={'L.index':[.5,0]})]
        continued=optimize_hand(next_frames,'L',profile(),standard=self.standard,entering_states=prefix['exits'])
        self.assertTrue(continued['completed'])
        with self.assertRaises(ValueError):optimize_hand(next_frames,'L',profile(),entering_states=prefix['exits'])

    def test_invalid_paths_and_mismatched_origins_are_rejected(self):
        p=plan([contact('a','L.index',[0,0])]);p['timeOriginMs']=1
        with self.assertRaises(ValueError):assess_plan(source(),p)
        p['timeOriginMs']=0;p['contacts'][0]['path'][1]['timeMs']=0
        with self.assertRaises(ValueError):assess_plan(source(),p)

    def test_real_native_lower_thumb_arc_plus_upper_index_middle_arctaps(self):
        from tests.judgment.test_source import chart,engine
        text=chart('arc(0,2000,.25,.25,s,0,0,0,none,false);'
                   'arc(0,2000,.25,.25,s,1,1,0,none,true)[arctap(500)];'
                   'arc(0,2000,.75,.75,s,1,1,0,none,true)[arctap(500)];')
        s=engine('judgment',text)
        cs=[contact('t','L.thumb',[.25,1/8.5],-20,2020),
            contact('i','L.index',[.75,5.5/8.5],500,508),contact('m','L.middle',[.25,5.5/8.5],500,508)]
        for c in cs[1:]:
            matching=next(o for o in s['objects'] if o['kind']=='sky' and o['point']==c['path'][0]['point'])
            c['pressSource']=matching['id'];c['sources']=[matching['id']]
        checked=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        row=assess_plan(s,checked)
        self.assertTrue(row['stable'],row)
        self.assertEqual(row['techniques'][0]['kind'],'lower-thumb-arc-plus-upper-index-middle-arctaps')

    def test_live_cli_reads_and_checks_an_aff_plan(self):
        with tempfile.TemporaryDirectory(prefix='hand-standard-cli-') as folder:
            folder=Path(folder);aff=folder/'chart.aff';target=folder/'plan.json';out=folder/'result.json'
            aff.write_text('AudioOffset:0\n-\ntiming(0,150,4);(0,1);(500,4);')
            p=dict(format='execution-plan/2',contacts=[contact('a','L.index',[-.25,0],0,8),contact('b','R.index',[1.25,0],500,508)])
            for i,c in enumerate(p['contacts']):c['pressSource']=f'object-{i}';c['sources']=[f'object-{i}']
            target.write_text(json.dumps(p))
            result=subprocess.run([str(ROOT/'analyzer'),'execution','hand-standard','--file',str(aff),'--plan',str(target),'--output',str(out)],
                                  cwd=ROOT,capture_output=True,text=True,timeout=15)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            data=json.loads(out.read_text());self.assertEqual(data['selected'],'primary')
            self.assertTrue(data['generation']['providedPlanChecked'])
            fresh=subprocess.run([str(ROOT/'analyzer'),'execution','hand-standard','--file',str(aff),'--output',str(out)],
                                 cwd=ROOT,capture_output=True,text=True,timeout=15)
            self.assertEqual(fresh.returncode,0,fresh.stdout+fresh.stderr)
            self.assertTrue(json.loads(out.read_text())['generation']['freshAffSearch'])


if __name__=='__main__':unittest.main()
