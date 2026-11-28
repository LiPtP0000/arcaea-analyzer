"""Bounded color-route exchanges keep both calendars and the complete ledger."""
import copy
import itertools
import os
from pathlib import Path
import tempfile
import unittest
from contextlib import contextmanager
from unittest.mock import patch
from arcaea.app.pipeline import configuration, rule_definitions
from arcaea.common import json_codec as json
from arcaea.execution.margin_boundary import structural_signatures
from tests.judgment.test_source import chart, engine
from tests.execution.test_schedule import contact


class RouteWindowTest(unittest.TestCase):
    def test_margin_equivalence_ignores_actor_name_and_preserves_effective_trace(self):
        text = chart('arc(0,10,.4,.6,s,1,1,0,none,false);')
        source = engine('judgment', text)
        seed = dict(format='execution-plan/2', contacts=[contact(0, 'L.index', 0, 10, [.5, 1])])
        before = engine('check', text, plan=seed)
        old = structural_signatures(source, before, before['report'], 20, True)
        self.assertTrue(old)
        renamed = copy.deepcopy(seed); renamed['contacts'][0]['id'] = 'renamed'
        actual = engine('check', text, plan=renamed)
        self.assertNotEqual(structural_signatures(source, before, before['report'], 20),
                            structural_signatures(source, actual, actual['report'], 20))
        self.assertEqual(old, structural_signatures(source, actual, actual['report'], 20, True))
        shifted = copy.deepcopy(renamed)
        for knot in shifted['contacts'][0]['path']:
            knot['point'][0] = .5001
        changed = engine('check', text, plan=shifted)
        self.assertNotEqual(old, structural_signatures(source, changed, changed['report'], 20, True))
        released = copy.deepcopy(renamed); released['contacts'][0]['endMs'] = 9; released['contacts'][0]['path'][-1]['timeMs'] = 9
        changed = engine('check', text, plan=released)
        self.assertNotEqual(old, structural_signatures(source, changed, changed['report'], 20, True))

    @contextmanager
    def settings(self, mode='window', **changes):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            rules = rule_definitions()
            options = rules['execution.json']['search']['routeWindowOptimization']
            options.update(enabled=True, mode=mode, blendMs=80, **changes)
            for name, value in rules.items():
                (folder/name).write_text(json.dumps(value))
            config = configuration(); config['rules'] = str(folder)
            profile = folder/'profile.json'; profile.write_text(json.dumps(config))
            with patch.dict(os.environ, ANALYZER_CONFIG=str(profile)):
                yield

    def fixture(self, mirror=False, shift=0, reverse=False, extra=None, auxiliary=False):
        flip = lambda x: 1-x if mirror else x
        lane = lambda k: 5-k if mirror else k
        notes = [f'arc({shift},{2000+shift},{flip(x)},{flip(x)},s,1,1,{color},none,false);'
                 for color, x in enumerate((0, 1))]
        notes.extend(f'({4000+shift+i*80},{lane(1 if i%2 == 0 else 4)});' for i in range(100))
        if auxiliary:
            notes.append(f'timinggroup(noinput){{arc({800+shift},{1200+shift},{flip(0)},{flip(1)},s,1,1,2,none,false);}};')
        if extra == 'necessary-zero':
            notes.extend([f'({3000+shift},{lane(2)});', f'({3000+shift},{lane(4)});',
                f'arc({3000+shift},{3001+shift},{flip(0)},{flip(0)},s,1,1,0,none,designant)[arctap({3000+shift})];'])
        elif extra == 'optional':
            notes.append(f'({3000+shift},{lane(1)});')
        text = chart(''.join(reversed(notes) if reverse else notes))
        source = engine('judgment', text); contacts = []; origin = source['timeOriginMs']
        def point(x, y):
            return [flip(x), y]
        for color, x in enumerate((0, 1)):
            times = (0, 480, 600, 1400, 1520, 2000)
            xs = (x, x, 1-x, 1-x, x, x)
            hand = ('R.index' if color else 'L.index')
            if mirror:
                hand = 'R.index' if hand == 'L.index' else 'L.index'
            path = [dict(timeMs=t+shift-origin, point=point(px, 550/850)) for t, px in zip(times, xs)]
            contacts.append(contact(color, hand, shift-origin, 2000+shift-origin, path[0]['point'], path=path))
        for obj in source['objects']:
            if obj['kind'] not in ('tap', 'sky'):
                continue
            raw = obj['timeMs']+origin-shift
            if raw == 3000:
                hand = 'L.middle' if obj['kind'] == 'sky' or extra == 'optional' else 'L.index' if obj['point'][0] == flip(.25) else 'R.index'
                if mirror:
                    hand = ('R' if hand[0] == 'L' else 'L')+hand[1:]
            else:
                hand = 'L.index' if obj['point'][0] < .5 else 'R.index'
            contacts.append(contact(len(contacts), hand, obj['timeMs'], obj['timeMs']+8, obj['point'], obj['id']))
        return text, source, dict(format='execution-plan/2', contacts=contacts)

    def test_window_recovers_color_control_and_keeps_outside_calendars(self):
        text, source, seed = self.fixture()
        before = engine('check', text, plan=seed)
        self.assertTrue(any(e['rule'] == 'E006' for e in before['report']['issues']))
        with self.settings():
            after = engine('route-windows', text, plan=seed)
        audit = after['routeWindowOptimization']
        self.assertEqual(audit['appliedWindows'], 1, audit['audit'])
        self.assertGreater(len(after['report']['judgmentHits']), len(before['report']['judgmentHits']))
        self.assertLessEqual(after['report']['counts']['risk'], before['report']['counts']['risk'])
        for old, new in zip(before['contacts'], after['contacts']):
            for key in ('id', 'finger', 'startMs', 'endMs', 'pressSource'):
                self.assertEqual(old[key], new[key])
        def restore_contacts(alternative):
            restored = copy.deepcopy(before['contacts'])
            for change in alternative['contactChanges']:
                restored[change['index']].update(change['set'])
            return restored
        selected = next(a for a in audit['admittedAlternatives'] if restore_contacts(a) == after['contacts'])
        interval = selected['recipe']['intervalMs']
        for old, new in zip(before['contacts'], after['contacts']):
            if old['path'] == new['path']:
                continue
            for outside in (lambda t: t < interval[0], lambda t: t > interval[1]):
                self.assertEqual([k for k in old['path'] if outside(k['timeMs'])],
                                 [k for k in new['path'] if outside(k['timeMs'])])
        for alternative in audit['admittedAlternatives']:
            variants = alternative['recipe']['phaseVariants']
            self.assertEqual({(p['startShiftMs'], p['rejoinShiftMs']) for p in variants},
                             set(itertools.product((-20, 0, 20), repeat=2)))
            self.assertTrue(all(p['valid'] for p in variants))
            restored = copy.deepcopy(before)
            for change in alternative['contactChanges']:
                self.assertEqual(restored['contacts'][change['index']]['id'], change['id'])
                restored['contacts'][change['index']].update(change['set'])
            actual = engine('check', text, plan=restored)
            self.assertEqual(actual['measurements']['cost']['total'], alternative['W'])
            self.assertTrue(set(alternative['newActualJudgments']) <= {h['judgment'] for h in actual['report']['judgmentHits']})
        self.assertLessEqual(after['measurements']['cost']['total'], audit['fixedWorkBudget']+1e-7)
        self.assertLessEqual(after['measurements']['tail2s'], audit['fixedTailLimit']+1e-7)
        self.assertLessEqual(audit['nominalProposals'], 24); self.assertLessEqual(audit['replayChecks'], 216)
        self.assertEqual(audit['priorStructuralClockComposition'], 'not-certified')
        checked = engine('check', text, plan=after)
        for key in ('report', 'measurements', 'fingerPolicy', 'executionQualityMeasurements'):
            self.assertEqual(after[key], checked[key])
        self.assertEqual(len(source['judgments']), after['measurements']['sourceJudgments'])
        with self.settings():
            again = engine('route-windows', text, plan=after)
            twice = engine('route-windows', text, plan=again)
        self.assertEqual(twice['contacts'], after['contacts'])
        self.assertEqual(twice['routeWindowOptimization']['appliedWindows'], 1)

    def test_mirror_translation_and_equivalent_source_order(self):
        values = []
        for options in ({}, dict(mirror=True, shift=2000), dict(reverse=True)):
            text, _, seed = self.fixture(**options)
            with self.settings():
                result = engine('route-windows', text, plan=seed)
            self.assertEqual(result['routeWindowOptimization']['appliedWindows'], 1)
            values.append((len(result['report']['judgmentHits']), result['measurements']['cost']['total']))
        for value in values[1:]:
            self.assertEqual(values[0][0], value[0]); self.assertAlmostEqual(values[0][1], value[1], places=7)

    def test_complete_suffix_cannot_replace_the_bounded_rejoin(self):
        text, _, seed = self.fixture()
        before = engine('check', text, plan=seed)
        with self.settings(mode='suffix'):
            suffix = engine('route-windows', text, plan=seed)
        with self.settings(mode='window'):
            window = engine('route-windows', text, plan=seed)
        self.assertEqual(suffix['contacts'], before['contacts'])
        self.assertGreater(len(window['report']['judgmentHits']), len(suffix['report']['judgmentHits']))
        for plan in (suffix, window):
            self.assertLessEqual(plan['routeWindowOptimization']['nominalProposals'], 24)
            self.assertLessEqual(plan['routeWindowOptimization']['replayChecks'], 216)

    def test_disabled_and_insufficient_joint_replay_budget_preserve_input(self):
        text, _, seed = self.fixture(); checked = engine('check', text, plan=seed)
        disabled = engine('route-windows', text, plan=seed)
        self.assertEqual(disabled['contacts'], checked['contacts'])
        with self.settings(maximumReplayChecks=1):
            budget = engine('route-windows', text, plan=seed)
        self.assertEqual(budget['contacts'], checked['contacts'])
        self.assertLessEqual(budget['routeWindowOptimization']['replayChecks'], 1)

    def test_actual_source_and_report_ignore_claimed_ownership(self):
        text, _, seed = self.fixture(); forged = copy.deepcopy(seed)
        forged['report'] = dict(status='valid', issues=[])
        for c in forged['contacts'][:2]:
            c['sources'] = ['nonexistent-source']
        with self.settings():
            clean = engine('route-windows', text, plan=seed)
            actual = engine('route-windows', text, plan=forged)
        self.assertEqual(actual['report'], clean['report'])
        self.assertEqual(actual['measurements'], clean['measurements'])

    def test_frozen_necessary_zero_score_and_optional_extra(self):
        for kind in ('necessary-zero', 'optional'):
            with self.subTest(kind=kind):
                text, source, seed = self.fixture(extra=kind)
                before = engine('check', text, plan=seed)
                with self.settings(allowUnresolvedExtraDiagnostic=True):
                    after = engine('route-windows', text, plan=seed)
                self.assertEqual(after['routeWindowOptimization']['appliedWindows'], 1)
                self.assertEqual([c for c in before['contacts'] if c['finger'].endswith('middle')],
                                 [c for c in after['contacts'] if c['finger'].endswith('middle')])
                self.assertEqual(before['fingerPolicy']['extraEpisodes'], after['fingerPolicy']['extraEpisodes'])
                if kind == 'necessary-zero':
                    self.assertTrue(any(j['scoreWeight'] == 0 for j in source['judgments']))
                else:
                    self.assertEqual(before['fingerPolicy'], after['fingerPolicy'])
                    self.assertFalse(after['fingerPolicy']['fingerScopeSupported'])
                    self.assertFalse(after['fingerPolicy']['accepted'])

    def test_auxiliary_geometry_remains_in_the_shared_replay(self):
        text, source, seed = self.fixture(auxiliary=True)
        before = engine('check', text, plan=seed)
        with self.settings():
            after = engine('route-windows', text, plan=seed)
        auxiliary = {o['id'] for o in source['objects'] if o['auxiliary']}
        self.assertTrue(auxiliary)
        self.assertFalse(any(j['source'] in auxiliary for j in source['judgments']))
        self.assertTrue({h['judgment'] for h in before['report']['judgmentHits']} <=
                        {h['judgment'] for h in after['report']['judgmentHits']})
        self.assertEqual(after['measurements']['sourceJudgments'], len(source['judgments']))
        self.assertEqual(after['fingerPolicy']['extraEpisodes'], [])
        self.assertEqual(after['report'], engine('check', text, plan=after)['report'])
