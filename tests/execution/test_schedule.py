"""Actual down consumption, joint control and physical-finger DRC witnesses."""
import copy
import unittest
import gzip
import json
from pathlib import Path
import tempfile
import time
from unittest.mock import patch
from tests.judgment.test_source import engine,chart


def contact(i,finger,start,end,point,source=None,path=None):
    return dict(id=f'c{i}',finger=finger,startMs=start,endMs=end,method='explicit',sources=[],judgmentHits=[],pressSource=source,
                path=path or [dict(timeMs=start,point=point),dict(timeMs=end,point=point)])


def replay(text,contacts):return engine('check',text,plan=dict(format='execution-plan/2',contacts=contacts))['report']


class ScheduleRulesTest(unittest.TestCase):
    def test_aff_evidence_selects_the_first_search_in_solve_and_draft(self):
        cases=[
            ('(0,1);(0,4);','two-index',set()),
            ('(0,1);(0,3);(0,4);','aff-required-segmented',{'necessary'}),
            ('hold(0,480,1);arc(0,480,0,0,s,1,1,0,none,false);'
             'arc(0,480,1,1,s,1,1,1,none,false);','two-index',{'ergonomic'}),
        ]
        for notes,strategy,bases in cases:
            for draft in (False,True):
                with self.subTest(strategy=strategy,draft=draft,bases=bases):
                    text=chart(notes)
                    plan=engine('solve',text,settings=dict(nativeDraftOnly=draft))
                    first=plan['nativeInitialDraft']['search']
                    self.assertEqual(plan['search']['firstStrategy'],strategy)
                    self.assertEqual(first['firstStrategy'],strategy)
                    self.assertEqual('segmentedCoarse' in first,strategy=='aff-required-segmented')
                    self.assertEqual({p['basis'] for p in plan['fingerPolicy']['certificates']},bases)
                    if strategy=='aff-required-segmented':
                        self.assertNotIn('twoIndexSearch',plan)
                        checked=engine('check',text,plan=dict(format=plan['format'],contacts=plan['contacts']))
                        self.assertTrue(checked['fingerPolicy']['accepted'])
                        self.assertEqual(checked['report']['coverage'],1)
                        self.assertEqual(checked['report']['physicalContactPeak'],3)

    def test_segment_boundary_keeps_the_index_that_acquires_the_arc(self):
        text=chart('(0,1);arc(600,2400,0,0,s,1,1,0,none,false);'
                   '(1600,1);(1600,3);(1600,4);(3100,4);')
        plan=engine('solve',text,settings=dict(compareTwoIndex=True))
        regions=plan['search']['segmentedCoarse']
        self.assertEqual(regions['twoIndexSegments'],2)
        window,=regions['windows']
        self.assertEqual((window['startMs'],window['endMs']),(100,2900))
        self.assertEqual(window['boundaryReplay'],'replayed')
        retention=plan['nativeInitialDraft']['search']['beamRetention']
        self.assertGreater(retention['conservativeSelections'],0)
        self.assertGreater(retention['exchangeSelections'],0)
        self.assertEqual(retention['maximumVariantsPerTopology'],2)
        self.assertTrue(any(c['finger']=='L.index' and c['startMs']<100 and c['endMs']>=2400
                            for c in plan['contacts']))
        self.assertTrue(all(100<=c['startMs']<=c['endMs']<=2900 for c in plan['contacts']
                            if not c['finger'].endswith('.index')))
        checked=engine('check',text,plan=dict(format=plan['format'],contacts=plan['contacts']))
        self.assertTrue(checked['fingerPolicy']['accepted'])
        self.assertEqual(checked['report']['coverage'],1)
        self.assertEqual(checked['report']['timelineAudit']['ambiguities'],[])
        self.assertFalse(plan['twoIndexSearch']['acceptedWitness'])
        comparison=plan['twoIndexCandidate']
        self.assertTrue(all(c['finger'].endswith('.index') for c in comparison['contacts']))
        self.assertNotIn('segmentedCoarse',comparison['nativeInitialDraft']['search'])

    def test_budget_exhaustion_reports_the_unmet_packet(self):
        text=chart('(0,1);(0,3);(0,4);')
        plan=engine('solve',text,settings=dict(compareTwoIndex=True,workBudget=dict(maximumProbeChecks=1)))
        self.assertEqual(plan['selection'],'certified-extra-source-search')
        self.assertNotIn('twoIndexSearch',plan)
        self.assertEqual(plan['twoIndexComparisonSkipped'],'work-budget-exhausted')
        first=plan['unresolvedSelection']['firstUnmetCertificate']
        proof=next(p for p in plan['fingerPolicy']['certificates'] if p['id']==first['certificate'])
        actual={x['source'] for x in plan['report']['timelineAudit']['physicalInputConsumptions']}
        self.assertTrue(first['missingDownSources'])
        self.assertEqual(set(first['missingDownSources']),set(proof['downSources'])-actual)
        self.assertFalse(plan['fingerPolicy']['accepted'])

    def test_unsupported_six_downs_keep_complete_physical_diagnostic(self):
        text=chart('(0,1);(0,2);(0,3);(0,4);'
                   'arc(0,0,-.25,-.25,s,1,1,0,none,true)[arctap(0)];'
                   'arc(0,0,1.25,1.25,s,1,1,0,none,true)[arctap(0)];')
        plan=engine('solve',text)
        self.assertEqual(plan['search']['firstStrategy'],'aff-required-segmented')
        self.assertEqual(plan['selection'],'unsupported-source-demand-preserved')
        self.assertNotIn('twoIndexSearch',plan)
        checked=engine('check',text,plan=dict(format=plan['format'],contacts=plan['contacts']))
        self.assertFalse(checked['fingerPolicy']['accepted'])
        self.assertEqual(len(checked['report']['timelineAudit']['physicalInputConsumptions']),6)
        self.assertTrue(any(issue['rule']=='E004' for issue in checked['report']['issues']))

    def test_dense_connected_arc_calendars_finish_with_clean_replay(self):
        # Long, connected moving duties exercise repeated validity, margin
        # and route probes on growing calendars, without a corpus dependency.
        bpm=180
        duration=60000/bpm/8
        notes=[]
        for i in range(480):
            begin,end=round(i*duration),round((i+1)*duration)
            for color in range(2):
                x=.2 if color==0 else .8
                delta=.04 if color==0 else -.04
                a,b=(x,x+delta) if i%2==0 else (x+delta,x)
                notes.append(f'arc({begin},{end},{a},{b},s,.5,.5,{color},none,false);')
        text=chart(''.join(notes),bpm=bpm)
        started=time.monotonic()
        plan=engine('solve',text,settings=dict(maximumSeconds=8,beamWidth=4,prefixCheckpoints=0),timeout=10)
        self.assertLess(time.monotonic()-started,6)
        self.assertTrue(plan['search']['generationCompleted'])
        self.assertFalse(plan['search']['generationBudget']['workBudgetReached'])
        self.assertEqual(plan['search']['generationBudget']['deterministicStops'],0)
        self.assertValid(plan)
        self.assertLessEqual(plan['report']['physicalContactPeak'],2)
        self.assertTrue(plan['fingerPolicy']['accepted'])
        self.assertValid(engine('check',text,plan=plan,timeout=8))

    def test_work_exhausted_dense_generation_returns_replayable_checkpoint(self):
        bpm=180
        duration=60000/bpm/8
        text=chart(''.join(
            f'arc({round(i*duration)},{round((i+1)*duration)},.2,.2,s,.5,.5,0,none,false);'
            for i in range(320)),bpm=bpm)
        started=time.monotonic()
        plan=engine('solve',text,settings=dict(maximumSeconds=.1,workBudget=dict(maximumProbeChecks=1)),timeout=10)
        self.assertFalse(plan['search']['generationCompleted'])
        self.assertTrue(plan['search']['generationBudget']['workBudgetReached'])
        self.assertFalse(plan['fingerPolicy']['accepted'])
        checked=engine('check',text,plan=plan,timeout=3)
        self.assertEqual(plan['report'],checked['report'])

    def test_native_draft_is_observed_before_internal_repair(self):
        text=chart('(0,1);(180,4);arc(200,900,.8,.2,s,.5,.5,0,none,false);')
        raw=engine('solve',text,settings=dict(nativeDraftOnly=True,maximumSeconds=10))
        observed=raw['nativeInitialDraft']
        fresh=engine('check',text,plan=dict(format=raw['format'],contacts=raw['contacts']))
        self.assertEqual(observed['stage'],'before-internal-repair')
        self.assertNotIn('replayRepairAudit',raw)
        self.assertEqual(observed['actualWrongHandEvents'],fresh['executionQualityMeasurements']['arcHandActualEvents']['count'])
        self.assertEqual(observed['missedJudgments'],sum(x['rule'] in ('E001','E006') for x in fresh['report']['issues']))
        self.assertEqual(observed['motion']['route']['peakSpeed'],fresh['executionQualityMeasurements']['motionReview']['route']['peakSpeed'])
        planning=raw['search']['upstreamPlanning']
        from arcaea.app.pipeline import rule_definitions
        configured=rule_definitions()['execution.json']['search']['upstreamPlanning']
        self.assertEqual(planning['stateAwareRetention'],configured['stateAwareRetention'])
        self.assertEqual(planning['futureReservation'],configured['futureReservation'])
        if planning['futureReservation']:self.assertGreater(planning['reservationEvaluations'],0)
        if planning['stateAwareRetention']:self.assertGreater(planning['causalStatesInterned'],0)

    def test_joint_acquisition_keeps_moving_curve_and_has_hard_budget(self):
        import os
        import shutil
        from arcaea.app.pipeline import configuration
        from arcaea.common.paths import ROOT
        from arcaea.execution.ruler_validation import mirrored_aff,source_mapping,mirror_plan,bare,path_difference
        # Diagonal separation exceeds the color-release radius, while the
        # rectangular touch boxes overlap and need separate acquisitions.
        text=chart('arc(0,1200,.4,.5,s,.3,.3,0,none,false);arc(0,1200,.57,.67,s,.621111111111111,.621111111111111,1,none,false);')
        with tempfile.TemporaryDirectory() as folder:
            folder=Path(folder);config=configuration();rules=folder/'rules'
            shutil.copytree(ROOT/config['rules'],rules)
            rule=json.loads((rules/'execution.json').read_text())
            rule['search']['upstreamPlanning'].update(stateAwareRetention=True,futureReservation=True,jointConflictWindows=True)
            (rules/'execution.json').write_text(json.dumps(rule))
            config['rules']=str(rules);config['engine']=str(ROOT/config['engine'])
            target=folder/'app.json';target.write_text(json.dumps(config))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(target)):
                a=engine('solve',text,settings=dict(nativeDraftOnly=True,maximumSeconds=10))
                other=mirrored_aff(text)
                b=engine('solve',other,settings=dict(nativeDraftOnly=True,maximumSeconds=10))
                sa=engine('judgment',text);sb=engine('judgment',other)
        self.assertEqual(a['nativeInitialDraft']['actualWrongHandEvents'],0)
        self.assertEqual(a['nativeInitialDraft']['missedJudgments'],0)
        self.assertGreater(a['search']['upstreamPlanning']['jointAddedStates'],0)
        windows=a['search']['upstreamPlanning']['windows']
        self.assertEqual(a['search']['upstreamPlanning']['windowBudgetScope'],'shared-coupled-acquisition-component')
        self.assertEqual(len(windows),1)
        self.assertEqual(len(windows[0]['plannedSources']),2)
        self.assertLessEqual(windows[0]['states'],64)
        self.assertEqual(sum(r['states'] for r in windows[0]['sourceStates']),windows[0]['states'])
        self.assertTrue(all(r['states']<=32 for r in windows[0]['sourceStates']))
        self.assertLessEqual(a['search']['upstreamPlanning']['jointSeconds'],.250+0.002)
        witnesses=a['nativeInitialDraft']['shapeWitnesses']
        self.assertTrue(witnesses)
        for contact in witnesses:
            witness=contact['upstreamShapeWitness']
            self.assertFalse(witness['flattened']);self.assertFalse(witness['amplitudeReduced'])
            for clock in witness['clocks']:
                self.assertLessEqual(contact['startMs'],clock['sourceBeginMs'])
                self.assertGreaterEqual(contact['endMs'],clock['sourceEndMs'])
            self.assertGreater(max(k['point'][0] for k in contact['path'])-min(k['point'][0] for k in contact['path']),.0999999)
        def physical(p):
            p=copy.deepcopy(p);p['contacts'].sort(key=lambda c:(c['finger'],c['startMs'],c['endMs']))
            for i,c in enumerate(p['contacts']):c['id']=str(i)
            return p
        difference=path_difference(physical(mirror_plan(bare(a),source_mapping(sa,sb))),physical(bare(b)))
        self.assertTrue(difference['withinMachineRoundoff'],difference)

    def test_released_shared_arcs_keep_a_faithful_moving_controller(self):
        text=chart('arc(0,1200,.4,.5,s,.5,.5,0,none,false);arc(0,1200,.5,.6,s,.5,.5,1,none,false);')
        a=engine('solve',text,settings=dict(nativeDraftOnly=True,maximumSeconds=10))
        self.assertEqual(a['nativeInitialDraft']['actualWrongHandEvents'],0)
        self.assertEqual(a['nativeInitialDraft']['missedJudgments'],0)
        self.assertEqual(len(a['contacts']),1)
        shared=a['contacts'][0]
        self.assertEqual(len(shared['sources']),2)
        self.assertIsNone(shared['pressSource'])
        self.assertGreater(shared['endMs']-shared['startMs'],0)
        self.assertGreater(shared['path'][-1]['point'][0]-shared['path'][0]['point'][0],.05)
        for p,q in zip(shared['path'],shared['path'][1:]):
            self.assertAlmostEqual(q['point'][0]-p['point'][0],(q['timeMs']-p['timeMs'])*.1/1200,places=12)
            self.assertAlmostEqual(q['point'][1],p['point'][1],places=12)

    def test_arc_color_hands_are_hard_even_when_coordinates_cross(self):
        text=chart('arc(0,1000,.8,.8,s,1,1,0,none,false);arc(0,1000,.2,.2,s,1,1,1,none,false);')
        y=5.5/8.5
        cs=[contact(0,'L.index',-20,1020,[.8,y]),contact(1,'R.index',-20,1020,[.2,y])]
        self.assertEqual(replay(text,cs)['status'],'valid')
        wrong=copy.deepcopy(cs)
        wrong[0]['finger']='R.index';wrong[1]['finger']='L.index'
        r=replay(text,wrong)
        self.assertEqual(r['coverage'],1)
        self.assertEqual(r['status'],'unresolved')
        self.assertEqual(sum(e['rule']=='E007' for e in r['issues']),2)
        checked=engine('check',text,plan=dict(format='execution-plan/2',contacts=wrong,
            report=dict(status='valid',issues=[]),fingerPolicy=dict(accepted=True)))
        self.assertFalse(checked['fingerPolicy']['accepted'])
        self.assertEqual(len(checked['fingerPolicy']['arcHandAssignment']['violations']),2)

    def test_arc_hand_constraint_applies_to_every_finger_and_incidental_dye(self):
        text=chart('arc(0,1000,.2,.2,s,1,1,0,none,false);')
        y=5.5/8.5
        self.assertEqual(replay(text,[contact(0,'L.thumb',-20,1020,[.2,y])])['status'],'valid')
        r=replay(text,[contact(0,'R.thumb',-20,1020,[.2,y])])
        self.assertTrue(any(e['rule']=='E007' for e in r['issues']))
        # A label-free early contact acquires dye without earning any tick.
        r=replay(text,[contact(0,'R.index',-20,80,[.2,y])])
        self.assertEqual(r['judgmentHits'],[])
        self.assertTrue(any(e['rule']=='E007' for e in r['issues']))

    def test_group_end_without_native_color_release_still_requires_assigned_hand(self):
        text=chart('arc(0,100,.5,.5,s,1,1,0,none,false);arc(100,200,.8,.8,s,1,1,0,none,false);')
        y=5.5/8.5
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[
            contact(0,'L.index',0,100,[.5,y]),contact(1,'R.index',100,200,[.8,y])]))
        self.assertEqual(p['report']['coverage'],1)
        self.assertTrue(any(e['rule']=='E007' for e in p['report']['issues']))
        self.assertEqual(p['executionQualityMeasurements']['colorRoles']['hardRuleViolations'],1)
        self.assertFalse(p['fingerPolicy']['arcHandAssignment']['accepted'])

    def test_native_color_release_permits_each_finger_without_e007(self):
        text=chart('arc(200,1000,.5,.5,s,1,1,0,none,false);arc(200,1000,.5,.5,s,1,1,1,none,false);')
        for finger in ('L.index','R.index','L.thumb','R.thumb','L.middle','R.middle','L.ring','R.ring'):
            with self.subTest(finger=finger):
                p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[contact(0,finger,180,1020,[.5,5.5/8.5])]))
                r=p['report']
                self.assertEqual(r['coverage'],1)
                self.assertFalse(any(e['rule']=='E007' for e in r['issues']))
                self.assertTrue(all(h['nativeColorReleased'] for h in r['judgmentHits']))

    def test_native_release_strict_boundary_and_supplied_bits(self):
        rules=json.loads((Path(__file__).resolve().parents[2]/'rules/judgment.json').read_text())['geometry']
        radius=rules['colorReleaseDistanceUnits']/rules['analyzerUnitScale']
        for mirrored in (False,True):
            x=lambda value:1-value if mirrored else value
            for delta in (-1e-7,0,1e-7):
                with self.subTest(mirrored=mirrored,delta=delta):
                    gap=radius+delta
                    text=chart(f'arc(200,1000,{x(.2):.17g},{x(.2):.17g},s,1,1,{int(mirrored)},none,false);'
                               f'arc(200,1000,{x(.2+gap):.17g},{x(.2+gap):.17g},s,1,1,{1^int(mirrored)},none,false);')
                    finger='L.index' if mirrored else 'R.index'
                    forged=dict(status='valid',issues=[],judgmentHits=[dict(nativeColorReleased=True)])
                    p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[contact(0,finger,180,1020,[x(.2),5.5/8.5])],report=forged))
                    r=p['report']
                    self.assertEqual(any(e['rule']=='E007' for e in r['issues']),delta>=0)
                    self.assertTrue(all(h['nativeColorReleased']==(delta<0) for h in r['judgmentHits']))

    def test_separating_arcs_restore_e007_on_continuing_contacts(self):
        for mirrored in (False,True):
            x=lambda value:1-value if mirrored else value
            text=chart(f'arc(200,1000,{x(.3)},{x(.3)},s,0,0,{int(mirrored)},none,false);'
                       f'arc(200,400,{x(.3)},{x(.3)},s,0,0,{1^int(mirrored)},none,false);'
                       f'arc(400,1000,{x(.3)},{x(1)},s,0,0,{1^int(mirrored)},none,false);')
            stationary=contact(0,'L.index' if mirrored else 'R.index',180,1020,[x(.3),1/8.5])
            moving=contact(1,'R.index' if mirrored else 'L.index',180,1020,[x(.3),1/8.5],
                           path=[dict(timeMs=t,point=[x(.3+.7*max(0,min(1,(t-400)/600))),1/8.5]) for t in (180,200,400,1000,1020)])
            r=replay(text,[stationary,moving])
            violations=[e for e in r['issues'] if e['rule']=='E007']
            self.assertTrue(violations)
            self.assertTrue(all(e['startMs']>400 for e in violations))

    def test_wrong_hand_acquisition_names_the_unit_actually_touched(self):
        text=chart('arc(0,1000,.1,.1,s,1,1,0,none,false);arc(0,1000,.9,.9,s,1,1,0,none,false);')
        source=engine('judgment',text)
        target=next(o for o in source['objects'] if o['kind']=='arc' and o['point'][0]>.5)
        r=replay(text,[contact(0,'R.index',-20,80,[.9,5.5/8.5])])
        acquire=next(e for e in r['timelineAudit']['dye'] if e['kind']=='acquire')
        violation=next(e for e in r['issues'] if e['rule']=='E007')
        self.assertEqual(r['judgmentHits'],[])
        self.assertEqual(acquire['source'],target['id'])
        self.assertEqual(violation['sources'][0],target['id'])

    def test_replan_repairs_e007_without_missing_score(self):
        # This route earns every tick but illegally assigns blue to the right.
        # Replanning must target its actual control duty even with no E001/E006.
        for color,wrong,required,x in [(0,'R.index','L.index',.2),(1,'L.index','R.index',.8)]:
            text=chart(f'arc(0,1000,{x},{x},s,1,1,{color},none,false);')
            p=engine('check',text,plan=dict(format='execution-plan/2',contacts=[contact(0,wrong,-20,1020,[x,5.5/8.5])]))
            self.assertEqual(p['report']['coverage'],1)
            self.assertEqual({e['rule'] for e in p['report']['issues']},{'E007'})
            fixed=engine('window-replan',text,plan=p)
            self.assertEqual(fixed['report']['status'],'valid',fixed['localWindowReplanAudit'])
            self.assertTrue(any(e.get('accepted') for e in fixed['localWindowReplanAudit']))
            owners={c['id']:c['finger'] for c in fixed['contacts']}
            for h in fixed['report']['judgmentHits']:
                self.assertEqual(owners[h['contact']],required)

    def test_solver_and_role_optimizer_preserve_fixed_color_hands(self):
        text=chart('arc(0,1000,.85,.85,s,1,1,0,none,false);arc(0,1000,.15,.15,s,1,1,1,none,false);')
        p=engine('solve',text)
        self.assertValid(p)
        self.assertTrue(p['fingerPolicy']['arcHandAssignment']['accepted'])
        for command in ('check','roles','refine','repair'):
            checked=engine(command,text,plan=p)
            self.assertEqual(checked['report']['status'],'valid',command)
            self.assertTrue(checked['fingerPolicy']['arcHandAssignment']['accepted'],command)
            owners={c['id']:c['finger'][0] for c in checked['contacts']}
            for e in checked['report']['timelineAudit']['dye']:
                if e['kind']=='acquire' and e['color'] in (0,1):
                    self.assertEqual(owners[e['contact']],('L','R')[e['color']],command)

    def test_repair_moves_discrete_down_clear_of_wrong_color(self):
        text=chart('arc(0,1000,.63,.63,s,.5,.5,0,none,false);arc(1000,1001,.5,.5,s,1,1,3,none,true)[arctap(1000)];')
        source=engine('judgment',text)
        sky=next(o for o in source['objects'] if o['kind']=='sky')
        cs=[contact(0,'L.index',-20,1000,[.63,(1+4.5*.5)/8.5]),
            contact(1,'R.index',1000,1008,sky['point'],sky['id'])]
        p=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertTrue(any(e['rule']=='E007' for e in p['report']['issues']))
        fixed=engine('repair',text,plan=p)
        self.assertEqual(fixed['report']['status'],'valid',fixed['report']['issues'])
        before={(h['source'],h['contact']) for h in p['report']['timelineAudit']['physicalInputConsumptions']}
        after={(h['source'],h['contact']) for h in fixed['report']['timelineAudit']['physicalInputConsumptions']}
        self.assertEqual(before,after)
        self.assertEqual(fixed['contacts'][1]['finger'],'R.index')
        self.assertTrue(fixed['fingerPolicy']['arcHandAssignment']['accepted'])

    def test_corpus_generation_ignores_historical_plan_file(self):
        from arcaea.execution.corpus_runner import process_chart
        with tempfile.TemporaryDirectory() as folder:
            out=Path(folder)
            for name in ('plans','judgment'):(out/name).mkdir()
            (out/'plans'/'sample--future.json.gz').write_bytes(b'old frozen plan must never be read')
            calls=[]
            fresh=dict(format='execution-plan/2',contacts=[],
                generation=dict(method='aff-only-native-search/1',frozenOutputFallback=False),
                search=dict(generationCompleted=True),report=dict(status='valid',coverage=1,issues=[],timelineAudit=dict(ambiguities=[])),
                fingerPolicy=dict(accepted=True,fingerScopeSupported=True),
                executionQualityMeasurements=dict(motionReview=dict(status='yellow-clear',yellowLineClear=True,invalidRouteConditions=0,
                    shortWideTransitions=0,microWideTransitions=0,route=dict(untimedDisplacements=0))))
            def run(command,*args,**kwargs):
                calls.append((command,kwargs))
                return dict(fresh) if command!='judgment' else dict(objects=[])
            with patch('arcaea.execution.corpus_runner.native',side_effect=run):
                row=process_chart(dict(id='sample:future',path=str(out/'chart.aff')),out)
            self.assertTrue(row['freshReplayCovered'])
            self.assertTrue(row['softwareAccepted'])
            self.assertEqual(row['refinementStatus'],'early-accept')
            self.assertEqual([x[0] for x in calls],['judgment','solve','check'])
            self.assertNotIn('plan',calls[1][1])
            self.assertEqual(json.loads(gzip.decompress((out/'plans'/'sample--future.json.gz').read_bytes()))['generation']['method'],'aff-only-native-search/1')

    def test_unsolved_fresh_chart_stays_unsolved_without_history_fallback(self):
        from arcaea.execution.corpus_runner import process_chart
        with tempfile.TemporaryDirectory() as folder:
            out=Path(folder)
            for name in ('plans','judgment'):(out/name).mkdir()
            (out/'plans'/'sample--future.json.gz').write_bytes(b'historical full coverage must not replace this failure')
            calls=[]
            partial=dict(format='execution-plan/2',contacts=[],generation=dict(method='aff-only-native-search/1'),
                search=dict(generationCompleted=True),report=dict(status='unresolved',coverage=.5,
                    issues=[dict(rule='E001')],judgmentHits=[],timelineAudit=dict(ambiguities=[])),
                fingerPolicy=dict(accepted=False,fingerScopeSupported=True))
            def run(command,*args,**kwargs):
                calls.append(command)
                return dict(objects=[]) if command=='judgment' else dict(partial)
            with patch('arcaea.execution.corpus_runner.native',side_effect=run):
                row=process_chart(dict(id='sample:future',path=str(out/'chart.aff')),out)
            self.assertFalse(row['freshReplayCovered'])
            self.assertEqual(row['coverage'],.5)
            self.assertEqual(calls,['judgment','solve','check','repair','check'])

    def test_corpus_rejects_hard_error_reduction_with_peak_explosion(self):
        from arcaea.execution.corpus_runner import process_chart
        with tempfile.TemporaryDirectory() as folder:
            out=Path(folder)
            for name in ('plans','judgment'):(out/name).mkdir()
            before=dict(format='execution-plan/2',contacts=[],generation=dict(method='aff-only-native-search/1'),search=dict(generationCompleted=True),
                report=dict(status='unresolved',coverage=.5,issues=[dict(rule='E001')]*2,judgmentHits=[],timelineAudit=dict(ambiguities=[])),
                fingerPolicy=dict(accepted=False,fingerScopeSupported=True),
                executionQualityMeasurements=dict(motionReview=dict(peakSpeedThreshold=11,invalidRouteConditions=0,route=dict(peakSpeed=161,untimedDisplacements=0))))
            after=copy.deepcopy(before);after['report']['issues'].pop();after['report']['coverage']=.6
            after['executionQualityMeasurements']['motionReview']['route']['peakSpeed']=507
            repairing=False
            def run(command,*args,**kwargs):
                nonlocal repairing
                if command=='judgment':return dict(objects=[])
                if command=='repair':repairing=True
                return copy.deepcopy(after if repairing else before)
            with patch('arcaea.execution.corpus_runner.native',side_effect=run):
                row=process_chart(dict(id='sample:future',path=str(out/'chart.aff')),out)
            self.assertEqual(row['coverage'],.5)
            self.assertEqual(row['rules']['E001'],2)
            saved=json.loads(gzip.decompress((out/'plans'/'sample--future.json.gz').read_bytes()))
            self.assertFalse(saved['generation']['freshRepairAudit'][0]['applied'])
            self.assertFalse(saved['generation']['freshRepairAudit'][0]['physicalPeakAdmitted'])

    def test_partial_hand_events_compose_without_accepting_residual_e007(self):
        from arcaea.execution.corpus_runner import partial_hand_repair_progress,is_clean
        before=dict(report=dict(status='unresolved',coverage=1,issues=[dict(rule='E007',sources=['blue','wrong'])],
                    judgmentHits=[dict(judgment='tick-1'),dict(judgment='tick-2')],physicalContactPeak=2,
                    sourceIssues=[],timelineAudit=dict(ambiguities=[],physicalInputConsumptions=[])),
                    fingerPolicy=dict(accepted=False,fingerScopeSupported=True),
                    executionQualityMeasurements=dict(arcHandActualEvents=dict(count=2,ledger={'source-blue/tick-1':1,'source-blue/tick-2':1}),
                    motionReview=dict(peakSpeedThreshold=11,invalidRouteConditions=0,route=dict(peakSpeed=25))))
        after=copy.deepcopy(before);after['executionQualityMeasurements']['arcHandActualEvents']=dict(count=1,ledger={'source-blue/tick-2':1})
        self.assertTrue(partial_hand_repair_progress(before,after))
        self.assertFalse(is_clean(after),'Partial event progress must never accept a remaining E007')
        moved=copy.deepcopy(before);moved['report']['issues'][0]['startMs']=123
        self.assertFalse(partial_hand_repair_progress(before,moved),'Shifting an event clock alone is not progress')
        moved=copy.deepcopy(after);moved['executionQualityMeasurements']['arcHandActualEvents']['ledger']={'other-source/tick-3':1}
        self.assertFalse(partial_hand_repair_progress(before,moved),'Moving the wrong hand to another Source or judgment is rejected')
        missing=copy.deepcopy(after);missing['report']['judgmentHits'].pop()
        self.assertFalse(partial_hand_repair_progress(before,missing))
        faster=copy.deepcopy(after);faster['executionQualityMeasurements']['motionReview']['route']['peakSpeed']=68
        self.assertFalse(partial_hand_repair_progress(before,faster))
        new_error=copy.deepcopy(after);new_error['report']['issues'].append(dict(rule='E006',sources=['other']))
        self.assertFalse(partial_hand_repair_progress(before,new_error))
        fragile=copy.deepcopy(after);fragile['report']['warnings']=[dict(rule='T002',judgment='tick-1')]
        self.assertTrue(partial_hand_repair_progress(before,fragile),'Phase A records T002 precision diagnostics without vetoing genuine nominal red progress')

    def test_red_repair_event_identity_does_not_confuse_clock_shift_with_new_error(self):
        from arcaea.execution.corpus_runner import nominal_repair_progress,is_clean
        before=dict(report=dict(status='unresolved',coverage=.9,
            issues=[dict(rule='E006',sources=['a'],startMs=100,endMs=100),dict(rule='E006',sources=['b'],startMs=200,endMs=200)],
            sourceIssues=[],physicalContactPeak=1,judgmentHits=[],
            timelineAudit=dict(physicalInputConsumptions=[],ambiguities=[dict(kind='priority',contact='c',sources=['a','d'],timeMs=100)])),
            executionQualityMeasurements=dict(motionReview=dict(peakSpeedThreshold=11,invalidRouteConditions=0,route=dict(peakSpeed=5))))
        after=copy.deepcopy(before);after['report']['issues'].pop()
        after['report']['issues'][0]['startMs']=101;after['report']['issues'][0]['endMs']=101
        after['report']['timelineAudit']['ambiguities'][0]['timeMs']=101
        after['report']['warnings']=[dict(rule='T002',judgment='unrelated-old-tight-window')]
        self.assertTrue(nominal_repair_progress(before,after),'One old error was cleared; the surviving event clock and an unrelated precision risk cannot veto Phase A')
        self.assertFalse(is_clean(after),'Partial progress is never final red acceptance')
        new_error=copy.deepcopy(after);new_error['report']['issues'][0]['sources']=['different-source']
        self.assertFalse(nominal_repair_progress(before,new_error),'A genuine new Source error cannot replace the removed error')
        new_ambiguity=copy.deepcopy(after);new_ambiguity['report']['timelineAudit']['ambiguities'][0]['contact']='different-controller'
        self.assertFalse(nominal_repair_progress(before,new_ambiguity),'A different physical controller is a new ambiguity')

    def test_red_motion_gate_tracks_overall_continuous_severity(self):
        from arcaea.execution.corpus_runner import repair_peak_admissible
        before=dict(executionQualityMeasurements=dict(motionReview=dict(peakSpeedThreshold=11,invalidRouteConditions=0,
            peakSpeedRatio=3.74,maximumDisplacementRatio=2.20,maximumReversalRatio=2.27,route=dict(peakSpeed=41.8))))
        after=copy.deepcopy(before);after['executionQualityMeasurements']['motionReview']['maximumDisplacementRatio']=2.51
        self.assertTrue(repair_peak_admissible(before,after),'A subordinate window measure cannot veto nominal red repair while peak and total continuous severity remain unchanged')
        after['executionQualityMeasurements']['motionReview']['maximumReversalRatio']=4
        self.assertFalse(repair_peak_admissible(before,after),'A real increase in worst continuous severity remains a physical veto')

    def test_acceptance_rejects_missing_motion_and_forced_skip(self):
        from arcaea.execution.corpus_runner import summarize
        p=dict(search=dict(generationCompleted=True),report=dict(status='valid',coverage=1,issues=[],timelineAudit=dict(ambiguities=[])),
               fingerPolicy=dict(accepted=True,fingerScopeSupported=True),
               trajectoryRefinement=dict(status='early-accept',completed=True))
        self.assertFalse(summarize('fixture',p,0)['softwareAccepted'])
        p['executionQualityMeasurements']=dict(motionReview=dict(status='yellow-clear',yellowLineClear=True,invalidRouteConditions=0,
            shortWideTransitions=0,microWideTransitions=0,route=dict(untimedDisplacements=0)))
        self.assertTrue(summarize('fixture',p,0)['softwareAccepted'])
        p['search']['generationCompleted']=False
        self.assertFalse(summarize('fixture',p,0)['softwareAccepted'])
        p['search']['generationCompleted']=True
        p['report']['coverage']=.99
        self.assertFalse(summarize('fixture',p,0)['softwareAccepted'])
        p['report']['coverage']=1
        p['trajectoryRefinement']['status']='requires-unambiguous-legal-input'
        self.assertFalse(summarize('fixture',p,0)['softwareAccepted'])
        p['trajectoryRefinement']['status']='watchdog-interrupted'
        self.assertFalse(summarize('fixture',p,0)['softwareAccepted'])

    def test_fail_fast_stops_before_next_chart(self):
        from arcaea.execution.corpus_runner import main
        import sys
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);manifest=root/'manifest.json'
            manifest.write_text(json.dumps([dict(id=i,path='fixture.aff') for i in ('z','a')]))
            row=dict(id='a',valid=True,freshReplayCovered=True,softwareAccepted=False)
            with patch.object(sys,'argv',['regression','--manifest',str(manifest),'--out',str(root/'run'),'--fail-fast']), \
                 patch('arcaea.execution.corpus_runner.rule_definitions',return_value={}), \
                 patch('arcaea.execution.corpus_runner.configuration',return_value={}), \
                 patch('arcaea.execution.corpus_runner.guard_resources'), \
                 patch('arcaea.execution.corpus_runner.process_chart',return_value=row) as run:
                self.assertEqual(main(),1)
            self.assertEqual(run.call_count,1)
            self.assertEqual(run.call_args.args[0]['id'],'a')
            s=json.loads((root/'run'/'summary.json').read_text())
            self.assertEqual((s['visited'],s['pending'],s['softwareAccepted']),(1,1,0))
    def test_refinement_work_budget_rechecks_untrusted_input(self):
        text=chart('(0,1);')
        for point,expected in (([-.25,0],'valid'),([5,5],'unresolved')):
            c=contact(0,'L.index',0,8,point,'object-0');c['sources']=['object-0']
            seed=dict(format='execution-plan/2',contacts=[c],report=dict(status='valid',coverage=999),
                      refinementOptions=dict(maximumReplayChecks=0),measurements=dict(cost=dict(total=-1e9)))
            checked=engine('refine',text,plan=seed)
            self.assertEqual(checked['report']['status'],expected)
            self.assertFalse(checked['trajectoryRefinement']['completed'])
            self.assertEqual(checked['trajectoryRefinement']['fallbackReplayChecks'],1)
            self.assertLessEqual(checked['trajectoryRefinement']['replayChecks'],checked['trajectoryRefinement']['maximumReplayChecks'])
            self.assertEqual(checked['contacts'],seed['contacts'])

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
