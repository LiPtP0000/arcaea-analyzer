"""Explicit local dual-Arc contracts against independent physical replay."""
import copy
import json
import subprocess
import tempfile
import unittest
from pathlib import Path

from tests.execution.test_schedule import contact
from tests.judgment.test_source import chart, engine


class TechniqueInvocationTest(unittest.TestCase):
    def supplement(self, plan):
        return dict(tools=[dict(tool='single-hand-dual-arc',segments=[
            {k:v for k,v in r.items() if k!='technique'} for r in plan['techniqueInvocations']])])

    def test_solve_uses_explicit_supplement_and_independent_replay(self):
        for hand in ('L','R'):
            with self.subTest(hand=hand):
                text, old = self.fixture(hand)
                supplement=self.supplement(old)
                solved=engine('solve',text,settings=dict(supplement=supplement,beamWidth=12,
                              nativeDraftOnly=True,deferTrajectoryRefinement=True))
                self.assertEqual(solved['supplement'],supplement)
                self.assertEqual(solved['report']['coverage'],1)
                self.assertFalse(solved['report']['issues'])
                self.assertEqual({c['finger'] for c in solved['contacts']},{hand+'.index',hand+'.thumb'})
                # Only input declaration and generated paths survive this replay.
                checked=engine('check',text,plan={k:solved[k] for k in ('format','contacts','supplement')})
                self.assertFalse(checked['report']['issues'])
                self.assertTrue(checked['fingerPolicy']['accepted'])
                self.assertTrue(checked['report']['arcHandExemptions']['exemptedEvents'])
                bare={k:solved[k] for k in ('format','contacts')}
                self.assertTrue(any(e['rule']=='E007' for e in engine('check',text,plan=bare)['report']['issues']))

    def test_fixed_hold_arc_hands_exempts_only_named_arc_judgments(self):
        text=chart('hold(0,1000,4);arc(0,400,.10,.10,s,1,1,0,none,false);'
                   'arc(500,900,.10,.10,s,1,1,1,none,false);'
                   'arc(1400,1800,.60,.60,s,1,1,1,none,false);')
        objects=engine('judgment',text)['objects']
        hold=next(o['id'] for o in objects if o['kind']=='hold')
        arcs=[o['id'] for o in objects if o['kind']=='arc']
        supplement=dict(tools=[dict(tool='fixed-hold-arc-hands',segments=[
            dict(id='fixed-indices',startMs=0,endMs=1000,bindings=[
                dict(finger='R.index',source=hold),dict(finger='L.index',sources=arcs[:2])])])])
        solved=engine('solve',text,settings=dict(supplement=supplement))
        self.assertTrue(solved['softwareAccepted'])
        self.assertEqual([s['passed'] for s in solved['signoff']['scenarios']],[True,True])
        self.assertEqual(solved['fingerPolicy']['extraEpisodes'],[])
        audit=solved['report']['arcHandExemptions']
        self.assertEqual({e['source'] for e in audit['exemptedEvents']},{arcs[1]})

        payload=dict(format='execution-plan/2',supplement=supplement,contacts=[
            contact('hold','R.index',0,1000,[1.25,0]),
            contact('arc','L.index',0,900,[.1,5.5/8.5]),
            contact('later','L.index',1400,1800,[.6,5.5/8.5])])
        checked=engine('check',text,plan=payload)
        errors=[e for e in checked['report']['issues'] if e['rule']=='E007']
        self.assertEqual([e['sources'][0] for e in errors],[arcs[2]])
        payload['contacts'].pop(0)
        self.assertTrue(any(e['rule']=='E001' and hold in e['sources']
                            for e in engine('check',text,plan=payload)['report']['issues']))

    def test_supplement_rejects_unknown_tools_conflicts_and_partial_source_scope(self):
        text,plan=self.fixture()
        for change in ('unknown','partial','conflict'):
            supplement=self.supplement(plan)
            tool=supplement['tools'][0]
            if change=='unknown':tool['tool']='typo-tool'
            elif change=='partial':tool['segments'][0]['startMs']=500
            else:
                extra=copy.deepcopy(tool['segments'][0]);extra['id']='conflicting'
                for b in extra['bindings']:b['finger']=b['finger'].replace('L.','R.')
                tool['segments'].append(extra)
            with self.subTest(change=change),self.assertRaises(ValueError):
                engine('solve',text,settings=dict(supplement=supplement,nativeDraftOnly=True))

    def test_solve_supplement_four_downs_keep_independent_certification(self):
        text,plan=self.fixture()
        text+='(500,2);(500,3);'
        solved=engine('solve',text,settings=dict(supplement=self.supplement(plan),beamWidth=12,
                      nativeDraftOnly=True,deferTrajectoryRefinement=True))
        checked=engine('check',text,plan={k:solved[k] for k in ('format','contacts','supplement')})
        self.assertEqual(checked['report']['coverage'],1)
        self.assertFalse(checked['report']['issues'])
        self.assertTrue(checked['fingerPolicy']['accepted'])
        self.assertEqual(checked['report']['physicalContactPeak'],4)
        peer=next(e for e in checked['fingerPolicy']['extraEpisodes'] if e['finger']=='R.thumb')
        self.assertNotIn('invocation/local-dual',peer['certificates'])

    def test_solve_supplement_does_not_bind_later_sources_or_next_solve(self):
        text,plan=self.fixture()
        text+='arc(2000,3000,.15,.15,s,1,1,0,none,false);arc(2000,3000,.75,.75,s,1,1,1,none,false);'
        solved=engine('solve',text,settings=dict(supplement=self.supplement(plan),nativeDraftOnly=True))
        source=engine('judgment',text)
        late_ids={o['id'] for o in source['objects'] if o['timeMs']>=2000}
        late=[c for c in solved['contacts'] if late_ids.intersection(c['sources'])]
        self.assertEqual({c['finger'] for c in late},{'L.index','R.index'})
        default=engine('solve',text,settings=dict(nativeDraftOnly=True))
        self.assertFalse(default.get('techniqueInvocations'))
        self.assertEqual({c['finger'] for c in default['contacts']},{'L.index','R.index'})

    def test_tool_boundary_keeps_prior_down_and_restarts_connected_arc(self):
        from arcaea.execution.ruler_validation import mirrored_aff
        notes=('(0,1);(0,2);arc(0,0,0,0,s,1,1,0,none,true)[arctap(0)];'
               '(345,1);(345,4);arc(345,345,-.25,-.25,s,1,1,0,none,true)[arctap(345)];'
               'arc(345,689,1.25,.75,si,0,0,0,none,false);'
               'arc(345,689,1.25,.75,si,1,1,1,none,false)[arctap(345)];'
               'arc(690,1724,.75,.75,s,0,0,0,none,false);'
               'arc(1725,2414,.75,1,sisi,0,.7,0,none,false);'
               'arc(2415,2760,1,.75,soso,.7,0,0,none,false);'
               'arc(690,1034,.75,.75,s,1,1,1,none,false);'
               'arc(1035,1379,.75,.25,si,1,1,1,none,false);'
               'arc(1379,1724,.25,.25,soso,1,0,1,none,false);'
               'arc(1725,2414,.25,.5,sisi,0,1,1,none,false);'
               'arc(2415,2760,.5,.25,soso,1,0,1,none,false);'
               'arc(690,690,0,0,s,1,1,0,none,true)[arctap(690)];(1035,2);'
               'arc(1379,1379,.75,.75,s,1,1,0,none,true)[arctap(1379)];(1725,1);'
               'arc(2070,2070,0,0,s,1,1,0,none,true)[arctap(2070)];(2415,3);(2587,2);'
               'arc(2760,2760,0,0,s,1,1,0,none,true)[arctap(2760)];')
        for mirror in (False,True):
            with self.subTest(mirror=mirror):
                text=mirrored_aff(chart(notes)) if mirror else chart(notes)
                source=engine('judgment',text)
                thumb='L.thumb' if mirror else 'R.thumb'
                mapping=[(1,'L.thumb'),(0,'L.index')] if mirror else [(0,'R.thumb'),(1,'R.index')]
                bindings=[dict(sources=[o['id'] for o in source['objects'] if o['kind']=='arc'
                              and not o['auxiliary'] and o['geometry']['color']==color],finger=finger)
                          for color,finger in mapping]
                supplement=dict(tools=[dict(tool='single-hand-dual-arc',segments=[dict(
                    id='bounded-entry',startMs=312,endMs=3052,bindings=bindings)])])
                solved=engine('solve',text,settings=dict(beamWidth=12,nativeDraftOnly=True,supplement=supplement))
                checked=engine('check',text,plan={k:solved[k] for k in ('format','contacts','supplement')})
                self.assertEqual(checked['report']['coverage'],1)
                self.assertFalse(checked['report']['issues'])
                self.assertTrue(checked['fingerPolicy']['accepted'])
                self.assertNotIn('scopeSanitizer',solved['search'])
                arc_ids=set(bindings[0]['sources'])
                carriers=[c for c in solved['contacts'] if arc_ids.intersection(c['sources'])]
                self.assertEqual(len(carriers),1)
                carrier=carriers[0]
                self.assertEqual(carrier['finger'],thumb)
                self.assertLessEqual(arc_ids,set(carrier['sources']))
                self.assertGreaterEqual(carrier['startMs'],312)
                self.assertLessEqual(carrier['endMs'],3052)
                fresh=next(o for o in source['objects'] if o['kind']=='tap' and o['timeMs']==345
                           and o['point'][0]==(-.25 if mirror else 1.25))
                self.assertEqual(carrier['pressSource'],fresh['id'])

    def test_cli_supplement_and_conflicting_replay_metadata(self):
        text,plan=self.fixture()
        root=Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary)
            (folder/'chart.aff').write_text(text)
            (folder/'supplement.json').write_text(json.dumps(self.supplement(plan)))
            result=subprocess.run([str(root/'analyzer'),'execution','solve','--file',str(folder/'chart.aff'),
                                   '--supplement',str(folder/'supplement.json'),'--output',str(folder/'plan.json')],
                                  cwd=root,capture_output=True,text=True,timeout=120)
            self.assertEqual(result.returncode,0,result.stderr)
            solved=json.loads((folder/'plan.json').read_text())
            self.assertTrue(solved['fingerPolicy']['accepted'])
            solved['supplement']['tools'][0]['segments'][0]['endMs']+=1
            with self.assertRaises(ValueError):engine('check',text,plan=solved)

    def test_stationary_hold_arc_cover_needs_no_e007_exemption(self):
        text=chart('hold(0,3449,2);hold(0,3449,3);'
                   'arc(0,3449,.5,.38,s,0,0,0,none,false);'
                   'arc(0,3449,.5,.63,s,0,0,1,none,false);')
        source=engine('judgment',text)
        cs=[contact(0,'L.index',0,3449,[.35,0]),contact(1,'R.index',1,3449,[.65,0])]
        for c,color in zip(cs,(0,1)):
            c['sources']=[o['id'] for o in source['objects'] if
                (o['kind']=='hold' and (o['point'][0]<.5)==(color==0)) or
                (o['kind']=='arc' and o['geometry']['color']==color)]
        checked=engine('check',text,plan=dict(format='execution-plan/2',contacts=cs))
        self.assertEqual(checked['report']['status'],'valid')
        self.assertEqual(checked['report']['coverage'],1)
        self.assertFalse(checked['report']['timelineAudit']['ambiguities'])
        self.assertTrue(checked['fingerPolicy']['accepted'])
        self.assertEqual(checked['fingerPolicy']['status'],'two-index-witness')
        self.assertTrue(checked['executionQualityMeasurements']['motionReview']['yellowLineClear'])

    def fixture(self, hand='L', wide=False, height=.7):
        x, y = (-.25, 1.25) if wide else (.15, .75)
        text = chart(f'arc(0,1000,{x},{x},s,{height},{height},0,none,false);'
                     f'arc(0,1000,{y},{y},s,{height},{height},1,none,false);')
        source = engine('judgment', text)
        blue, red = [o for o in source['objects'] if o['kind'] == 'arc']
        cs = [contact(0, 'L.index', -20, 1020, blue['point']),
              contact(1, 'R.index', -20, 1020, red['point'])]
        invocation = dict(id='local-dual', technique='single-hand-dual-arc', startMs=-20, endMs=1020,
                          bindings=[dict(source=blue['id'], finger=hand+'.index'),
                                    dict(source=red['id'], finger=hand+'.thumb')])
        return text, dict(format='execution-plan/2', contacts=cs, techniqueInvocations=[invocation])

    def test_invoke_preserves_paths_and_replays_both_hand_choices(self):
        for hand in ('L', 'R'):
            with self.subTest(hand=hand):
                text, plan = self.fixture(hand)
                result = engine('invoke', text, plan=plan)
                self.assertEqual(result['report']['status'], 'valid')
                self.assertEqual(result['report']['coverage'], 1)
                self.assertTrue(result['fingerPolicy']['accepted'])
                self.assertEqual(result['fingerPolicy']['status'], 'optional-technique-certified')
                self.assertFalse(result['report']['arcHandExemptions']['necessityClaim'])
                self.assertTrue(result['report']['arcHandExemptions']['exemptedEvents'])
                for before, after in zip(plan['contacts'], result['contacts']):
                    self.assertEqual(before['path'], after['path'])
                    self.assertEqual(before['startMs'], after['startMs'])
                    self.assertEqual(before['endMs'], after['endMs'])
                # Drop supplied success/cost claims; replay only the actual contract and contacts.
                checked = engine('check', text, plan={k: result[k] for k in ('format','contacts','techniqueInvocations')})
                self.assertTrue(checked['fingerPolicy']['accepted'])
                self.assertEqual(checked['report']['arcHandExemptions'], result['report']['arcHandExemptions'])

    def test_removing_invocation_restores_e007_and_auxiliary_rejection(self):
        text, plan = self.fixture()
        result = engine('invoke', text, plan=plan)
        del result['techniqueInvocations']
        checked = engine('check', text, plan=result)
        self.assertTrue(any(e['rule']=='E007' for e in checked['report']['issues']))
        self.assertFalse(checked['fingerPolicy']['accepted'])

    def test_scope_does_not_leak_to_other_time_source_or_finger(self):
        text, plan = self.fixture()
        result = engine('invoke', text, plan=plan)
        for change in ('time', 'finger', 'source'):
            with self.subTest(change=change):
                p = copy.deepcopy(result)
                if change == 'time':
                    p['techniqueInvocations'][0]['startMs'] = 500
                elif change == 'finger':
                    p['contacts'][1]['finger'] = 'L.middle'
                else:
                    # An unlisted red Source is never covered by the named red binding.
                    extra = 'arc(1200,1600,.75,.75,s,.7,.7,1,none,false);'
                    t = text + extra
                    p['contacts'].append(contact(2,'L.thumb',1180,1620,p['contacts'][1]['path'][0]['point']))
                    p['techniqueInvocations'][0]['endMs'] = 1700
                checked = engine('check', t if change=='source' else text, plan=p)
                self.assertTrue(any(e['rule']=='E007' for e in checked['report']['issues']))
                self.assertFalse(checked['fingerPolicy']['accepted'])

    def test_fake_certificate_and_absent_partner_do_not_grant_exemptions(self):
        text, plan = self.fixture()
        plan['contacts'][1]['finger'] = 'L.thumb'
        r = copy.deepcopy(plan['techniqueInvocations'][0])
        del plan['techniqueInvocations']
        plan['fingerPolicy'] = dict(accepted=True, certificates=[dict(r, e007LocalExemption=True)])
        checked = engine('check', text, plan=plan)
        self.assertTrue(any(e['rule']=='E007' for e in checked['report']['issues']))
        plan['techniqueInvocations'] = [r]
        plan['contacts'] = plan['contacts'][1:]
        checked = engine('check', text, plan=plan)
        self.assertTrue(any(e['rule']=='E007' for e in checked['report']['issues']))

    def test_geometry_and_missing_score_are_not_exempt(self):
        text, plan = self.fixture(wide=True)
        checked = engine('invoke', text, plan=plan)
        self.assertFalse(checked['fingerPolicy']['accepted'])
        self.assertFalse(checked['fingerPolicy']['sameHandGeometryCompliant'])
        text, plan = self.fixture()
        checked = engine('invoke', text, plan=plan)
        # Add an uncovered ground input without changing the Arc invocation.
        checked = engine('check', text+'(500,4);', plan=checked)
        self.assertTrue(any(e['rule']=='E001' for e in checked['report']['issues']))
        self.assertEqual(checked['report']['arcHandExemptions']['otherRulesExempted'], False)

    def test_tool_requires_a_low_thumb_entry_even_without_a_discrete_input(self):
        text, plan = self.fixture(height=1)
        high = engine('invoke', text, plan=plan)
        self.assertEqual(high['report']['coverage'], 1)
        self.assertFalse(high['fingerPolicy']['sameHandGeometryCompliant'])
        signed = engine('signoff', text, plan=high)['signoff']
        self.assertEqual([s['passed'] for s in signed['scenarios']], [False, False])
        carried = copy.deepcopy(plan)
        path = carried['contacts'][1]['path']
        path.insert(1, dict(timeMs=40, point=path[0]['point'].copy()))
        path[0]['point'][1] = .48
        sustained = engine('invoke', text, plan=carried)
        self.assertEqual(sustained['report']['coverage'], 1)
        self.assertTrue(sustained['fingerPolicy']['sameHandGeometryCompliant'])
        text = text.replace('1,none,false);', '1,none,false)[arctap(0)];')
        objects = engine('judgment',text)['objects']
        sky = next(o for o in objects if o['kind']=='sky')
        for color,binding in enumerate(plan['techniqueInvocations'][0]['bindings']):
            binding['source'] = next(o['id'] for o in objects if o['kind']=='arc' and
                                     not o['auxiliary'] and o['geometry']['color']==color)
        thumb = plan['contacts'][1]
        thumb.update(startMs=0,pressSource=sky['id'])
        thumb['path'][0]['timeMs']=0
        invoked = engine('invoke', text, plan=plan)
        self.assertEqual(invoked['report']['coverage'], 1)
        self.assertFalse(invoked['fingerPolicy']['sameHandGeometryCompliant'])
        signed = engine('signoff', text, plan=invoked)['signoff']
        self.assertEqual([s['passed'] for s in signed['scenarios']], [False, False])

    def test_invalid_contracts_and_crossing_episodes_fail_closed(self):
        text, plan = self.fixture()
        for field, value in [('endMs',-21), ('technique','set_false_path'), ('bindings',[])]:
            with self.subTest(field=field):
                p = copy.deepcopy(plan)
                p['techniqueInvocations'][0][field] = value
                with self.assertRaises(ValueError):
                    engine('check', text, plan=p)
        plan['techniqueInvocations'][0]['startMs'] = 0
        with self.assertRaises(ValueError):
            engine('invoke', text, plan=plan)

    def test_cli_invocation_file(self):
        text, plan = self.fixture()
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            (folder/'chart.aff').write_text(text)
            (folder/'plan.json').write_text(json.dumps(plan))
            (folder/'invocations.json').write_text(json.dumps(plan['techniqueInvocations']))
            result = subprocess.run([str(root/'analyzer'),'execution','invoke','--file',str(folder/'chart.aff'),
                '--plan',str(folder/'plan.json'),'--invocations',str(folder/'invocations.json'),
                '--output',str(folder/'result.json')], capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertTrue(json.loads((folder/'result.json').read_text())['fingerPolicy']['accepted'])

    def test_connected_sources_and_optional_explanation(self):
        from arcaea.execution.explain import explain
        text, plan = self.fixture()
        text = chart('arc(0,500,.15,.15,s,.7,.7,0,none,false);'
                     'arc(500,1000,.15,.15,s,.7,.7,0,none,false);'
                     'arc(0,1000,.75,.75,s,.7,.7,1,none,false);')
        source = engine('judgment', text)
        blue = [o['id'] for o in source['objects'] if o['geometry']['color']==0]
        red = [o['id'] for o in source['objects'] if o['geometry']['color']==1]
        plan['techniqueInvocations'][0]['bindings'] = [
            dict(sources=blue,finger='L.index'),dict(sources=red,finger='L.thumb')]
        checked = engine('invoke', text, plan=plan)
        self.assertTrue(checked['fingerPolicy']['accepted'])
        rules = json.loads((Path(__file__).resolve().parents[2]/'rules/techniques.json').read_text())
        result = explain(source, checked, checked['report'], rules)
        self.assertEqual(result['handPolicy'],'optional-technique-certified')
        self.assertEqual(result['arcHandExemptions'],checked['report']['arcHandExemptions'])
        self.assertTrue(all(e['explanationStatus']!='unresolved-necessity' for e in result['sourceSegments']))

    def test_optional_arc_thumb_composes_with_independently_certified_four_downs(self):
        text, plan = self.fixture()
        text += '(500,2);(500,3);'
        taps = [o for o in engine('judgment',text)['objects'] if o['kind']=='tap']
        plan['contacts'] += [contact(2,'R.index',500,508,[.25,0],taps[0]['id']),
                             contact(3,'R.thumb',500,508,[.75,0],taps[1]['id'])]
        checked = engine('invoke', text, plan=plan)
        self.assertEqual(checked['report']['physicalContactPeak'],4)
        self.assertTrue(checked['fingerPolicy']['accepted'])
        peer = next(e for e in checked['fingerPolicy']['extraEpisodes'] if e['contact']=='c3')
        self.assertNotIn('invocation/local-dual',peer['certificates'])

    def test_bound_arc_can_follow_a_separately_certified_opening_down(self):
        text, plan = self.fixture()
        text = text.replace('1,none,false);','1,none,false)[arctap(0)];')+'(0,2);(0,3);'
        source = engine('judgment',text)
        sky = next(o for o in source['objects'] if o['kind']=='sky')
        taps = [o for o in source['objects'] if o['kind']=='tap']
        arcs = [o for o in source['objects'] if o['kind']=='arc' and not o['auxiliary']]
        plan['techniqueInvocations'][0]['bindings'] = [
            dict(source=next(o['id'] for o in arcs if o['geometry']['color']==0),finger='L.index'),
            dict(source=next(o['id'] for o in arcs if o['geometry']['color']==1),finger='L.thumb')]
        c=plan['contacts'][1]
        c.update(startMs=0,pressSource=sky['id'])
        c['path'][0]['timeMs']=0
        plan['contacts'] += [contact(2,'R.index',0,8,[.25,0],taps[0]['id']),
                             contact(3,'R.thumb',0,8,[.75,0],taps[1]['id'])]
        checked=engine('invoke',text,plan=plan)
        self.assertTrue(checked['fingerPolicy']['accepted'])
        episode=next(e for e in checked['fingerPolicy']['extraEpisodes'] if e['contact']=='c1')
        self.assertIn('invocation/local-dual',episode['certificates'])
        self.assertTrue(any(k!='invocation/local-dual' for k in episode['certificates']))

    def test_certified_down_carries_one_connected_arc_but_grants_no_later_down(self):
        text=chart('(0,2);(0,3);(800,2);'
                   'arc(0,1,.25,.25,s,1,1,3,none,true)[arctap(0)];'
                   'arc(0,1,.75,.75,s,1,1,3,none,true)[arctap(0)];'
                   'arc(0,300,.25,.25,s,0,0,0,none,false);'
                   'arc(300,600,.25,.25,s,0,0,0,none,false);')
        objects=engine('judgment',text)['objects']
        contacts=[]
        for o in objects:
            if o['kind'] not in ('tap','sky'):
                continue
            side='L' if o['point'][0]<.5 else 'R'
            finger='index' if o['kind']=='sky' or o['timeMs']==800 else 'thumb'
            carries=side=='L' and finger=='thumb'
            end=600 if carries else o['timeMs']+8
            contacts.append(contact(len(contacts),side+'.'+finger,o['timeMs'],end,o['point'],o['id']))
        plan=dict(format='execution-plan/2',contacts=contacts)
        checked=engine('check',text,plan=plan)
        self.assertTrue(checked['fingerPolicy']['fingerScopeSupported'])
        signed=engine('signoff',text,plan=plan)['signoff']
        self.assertEqual(signed['protocol'],'dual-nominal-native/1')
        self.assertTrue(signed['passed'])
        next(c for c in contacts if c['startMs']==800)['finger']='L.thumb'
        checked=engine('check',text,plan=plan)
        self.assertFalse(checked['fingerPolicy']['fingerScopeSupported'])

    def test_refinement_preserves_invocations_in_mirrored_replay(self):
        text, plan = self.fixture()
        text += '(1300,1);(1310,4);'
        taps = [o for o in engine('judgment',text)['objects'] if o['kind']=='tap']
        plan['contacts'] += [contact(2,'L.index',1300,1308,[-.25,0],taps[0]['id']),
                             contact(3,'L.index',1310,1318,[1.25,0],taps[1]['id'])]
        checked=engine('invoke',text,plan=plan)
        self.assertTrue(checked['fingerPolicy']['accepted'])
        checked['refinementOptions']=dict(strength='small')
        refined=engine('refine',text,plan=checked)
        self.assertEqual(refined['techniqueInvocations'],checked['techniqueInvocations'])
        self.assertFalse(refined['trajectoryRefinement']['signoffIssued'])
        signed=engine('signoff',text,plan=refined)['signoff']
        self.assertTrue(signed['complete'])
        self.assertEqual(refined['report']['status'],'valid')
