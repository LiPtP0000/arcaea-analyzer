"""Full-clock retiming uses a free plateau, while occupied plateaus stay fixed."""
import copy
import os
from contextlib import contextmanager
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from arcaea.app.pipeline import configuration, rule_definitions
from arcaea.common import json_codec as json
from tests.judgment.test_source import chart, engine
from tests.execution.test_schedule import contact


class RetimeTest(unittest.TestCase):
    @contextmanager
    def settings(self, **changes):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary); rules = rule_definitions()
            rules['execution.json']['search']['motionRetiming'].update(enabled=True, **changes)
            for name, value in rules.items():
                (folder/name).write_text(json.dumps(value))
            config = configuration(); config['rules'] = str(folder)
            path = folder/'profile.json'; path.write_text(json.dumps(config))
            with patch.dict(os.environ, ANALYZER_CONFIG=str(path)):
                yield

    def fixture(self, mirror=False, shift=0, reverse=False, held=False, extra=None):
        flip = lambda x: 1-x if mirror else x
        lane = 4 if mirror else 1
        notes = [f'({shift},{lane});',
                 f'timinggroup(noinput){{arc({200+shift},{800+shift},.5,.5,s,1,1,1,none,false);}};']
        if held:
            notes.append(f'hold({shift},{1200+shift},{lane});')
        if extra == 'necessary-zero':
            notes.extend([f'({2000+shift},1);', f'({2000+shift},4);',
                f'arc({2000+shift},{2001+shift},.5,.5,s,1,1,0,none,designant)[arctap({2000+shift})];'])
        elif extra == 'optional':
            notes.append(f'({2000+shift},2);')
        elif extra == 'six':
            notes.extend(f'({2000+shift},{i});' for i in range(1,5))
            notes.extend(f'arc({2000+shift},{2001+shift},{x},{x},s,1,1,0,none,true)[arctap({2000+shift})];' for x in (0,1))
        text = chart(''.join(reversed(notes) if reverse else notes))
        source = engine('judgment', text); origin = source['timeOriginMs']
        times = [0,100,900,1000,1200]
        path = [dict(timeMs=t+shift-origin, point=[flip(-.25 if t<=900 else 1.25 if held else .25),0]) for t in times]
        first = next(o for o in source['objects'] if o['kind']=='tap' and abs(o['timeMs']+origin-shift)<1e-7)
        contacts = [contact(0,'R.index' if mirror else 'L.index',shift-origin,1200+shift-origin,path[0]['point'],first['id'],path=path)]
        later = sorted([o for o in source['objects'] if o['kind'] in ('tap','sky') and abs(o['timeMs']+origin-2000-shift)<1e-7],
                       key=lambda o:(o['kind']=='sky',o['point'][0]))
        fingers = ['L.index','R.index','L.thumb','R.thumb','L.middle','R.middle']
        for index, obj in enumerate(later):
            finger = 'L.thumb' if extra=='optional' else fingers[index]
            contacts.append(contact(len(contacts),finger,obj['timeMs'],obj['timeMs']+8,obj['point'],obj['id']))
        return text, dict(format='execution-plan/2',contacts=contacts)

    def test_free_plateau_reduces_measured_motion_with_full_final_hand_checks(self):
        text, seed = self.fixture()
        before = engine('check',text,plan=seed)
        disabled = engine('retime',text,plan=seed)
        self.assertEqual(disabled['contacts'],seed['contacts'])
        self.assertEqual(disabled['motionRetiming']['status'],'disabled-by-rule')
        with self.settings():
            result = engine('retime',text,plan=seed)
            repeated = engine('retime',text,plan=result)
        self.assertEqual(result['motionRetiming']['status'],'retimed',result['motionRetiming'])
        self.assertEqual(result['report'],before['report'])
        self.assertEqual(result['fingerPolicy'],before['fingerPolicy'])
        self.assertEqual(repeated['contacts'],result['contacts'])
        self.assertEqual(repeated['motionRetiming']['skipReason'],'existing-whole-plan-lineage-preserved')
        self.assertEqual(result['contacts'][0]['startMs'],seed['contacts'][0]['startMs'])
        self.assertEqual(result['contacts'][0]['endMs'],seed['contacts'][0]['endMs'])
        self.assertEqual([k['point'] for k in result['contacts'][0]['path']],[k['point'] for k in seed['contacts'][0]['path']])
        a = before['measurements']['ergonomics']['contactMotion']['allContacts']
        b = result['measurements']['ergonomics']['contactMotion']['allContacts']
        self.assertAlmostEqual(a['lengthCoordinates'],b['lengthCoordinates'])
        self.assertLess(b['energyCoordinateSquaredPerSecond'],a['energyCoordinateSquaredPerSecond'])
        self.assertLess(b['peakSpeedCoordinatesPerSecond'],a['peakSpeedCoordinatesPerSecond'])
        self.assertLessEqual(result['measurements']['cost']['total'],before['measurements']['cost']['total']+1e-7)
        actual = engine('check',text,plan=result)
        self.assertEqual(actual['report'],result['report'])
        for alternative in result['motionRetiming']['admittedAlternatives']:
            proposal = copy.deepcopy(seed)
            proposal['contacts'][alternative['contactIndex']]['path'][alternative['knotIndex']]['timeMs']=alternative['newDepartureMs']
            replay = engine('check',text,plan=proposal)
            self.assertEqual(replay['report'],before['report'])
            self.assertEqual(len(alternative['finalHandProbes']),6)
            self.assertTrue(all(p['actualReportAndPolicyEqualToPerturbedInput'] for p in alternative['finalHandProbes']))

    def test_mirror_translation_order_and_occupied_plateau(self):
        values=[]
        for mirrored,shift,reverse in [(False,0,False),(True,2000,True),(False,3000,True)]:
            text, seed = self.fixture(mirror=mirrored,shift=shift,reverse=reverse)
            with self.settings():result = engine('retime',text,plan=seed)
            self.assertEqual(result['motionRetiming']['status'],'retimed')
            self.assertEqual(result['report'],engine('check',text,plan=seed)['report'])
            values.append(result['measurements']['ergonomics']['contactMotion']['allContacts']['energyCoordinateSquaredPerSecond'])
        for value in values[1:]:self.assertAlmostEqual(value,values[0],places=9)
        text, seed = self.fixture(held=True)
        original=engine('check',text,plan=seed)
        source=engine('judgment',text)
        held_ids={o['id'] for o in source['objects'] if o['kind']=='hold'}
        required={j['id'] for j in source['judgments'] if j['source'] in held_ids}
        self.assertTrue(required<={h['judgment'] for h in original['report']['judgmentHits']})
        with self.settings():blocked = engine('retime',text,plan=seed)
        self.assertEqual(blocked['contacts'],seed['contacts'])
        self.assertTrue(any(a.get('reason')=='actual-full-report-changed' for a in blocked['motionRetiming']['audit']))

    def test_frozen_necessary_zero_optional_and_six_inputs(self):
        for extra in ('necessary-zero','optional','six'):
            text, seed = self.fixture(extra=extra)
            before = engine('check',text,plan=seed)
            with self.settings(allowUnresolvedExtraDiagnostic=True):result=engine('retime',text,plan=seed)
            self.assertEqual(result['report'],before['report'])
            self.assertEqual(result['fingerPolicy'],before['fingerPolicy'])
            self.assertEqual(result['contacts'][1:],seed['contacts'][1:])
            self.assertEqual(result['report']['timelineAudit']['physicalInputConsumptions'],before['report']['timelineAudit']['physicalInputConsumptions'])
            if extra=='necessary-zero':
                self.assertTrue(before['fingerPolicy']['fingerScopeSupported'])
                self.assertTrue(any(c['zeroScoreInput'] for c in result['report']['timelineAudit']['physicalInputConsumptions']))
            else:
                self.assertFalse(result['fingerPolicy']['accepted'])
            if extra=='six':self.assertEqual(len(result['contacts']),7)
            if extra=='optional':
                with self.settings():blocked=engine('retime',text,plan=seed)
                self.assertEqual(blocked['contacts'],seed['contacts'])
                self.assertEqual(blocked['motionRetiming']['status'],'extra-boundary-unresolved')

    def test_caps_and_invalid_shared_calendar_are_not_hidden_by_motion(self):
        text, seed = self.fixture()
        for ranking in ('chronological','energy-reduction'):
            for limit in (0,1):
                with self.settings(ranking=ranking,maximumNominalProposals=limit):result=engine('retime',text,plan=seed)
                self.assertLessEqual(result['motionRetiming']['nominalProposals'],limit)
                self.assertLessEqual(result['motionRetiming']['replayChecks'],260)
                self.assertEqual(result['report'],engine('check',text,plan=seed)['report'])
        collision=copy.deepcopy(seed);c=copy.deepcopy(seed['contacts'][0]);c['id']='competing';collision['contacts'].append(c)
        with self.settings():blocked=engine('retime',text,plan=collision)
        self.assertEqual(blocked['motionRetiming']['status'],'invalid-physical-path-or-finger-timeline')
        self.assertEqual(blocked['contacts'],collision['contacts'])
        early=copy.deepcopy(seed);early['contacts'][0]['endMs']=500
        with self.settings():blocked=engine('retime',text,plan=early)
        self.assertEqual(blocked['motionRetiming']['status'],'invalid-physical-path-or-finger-timeline')
