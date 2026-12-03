"""Synthetic mechanics and native-boundary retention, not biomechanical calibration."""
import copy
import json
import os
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

from arcaea.execution.hand_pose import (PoseProfile, boundary_bundle, boundary_differences,
                                       observation_frames, optimize_hand, pose_candidates, transition_features)


def profile(**changes):
    data = dict(name='synthetic-mechanics-only', provenance='Analytic synthetic fixtures; no human calibration',
                coordinateUnit='analyzer coordinate', tolerance=1e-10,
                fingers=dict(index=dict(restOffset=[0, 0], reachRadius=.25),
                             thumb=dict(restOffset=[-.25, 0], reachRadius=.25),
                             middle=dict(restOffset=[.125, 0], reachRadius=.125)),
                anglesRadians=[0], weights=dict(handTranslation=1, fingerArticulation=1, handRotation=1))
    data.update(changes)
    return PoseProfile.from_dict(data)


def frame(time, **points):
    return dict(timeMs=time, points={name.replace('_', '.'): value for name, value in points.items()})


def snapshot(time=0, active=None):
    return dict(format='execution-boundary-state/1', status='observed-canonical-event', timeMs=time,
                planningBoundaryComplete=False, compositionCertified=False, costHistoryIncluded=False,
                state=dict(activeContacts=active or [], futureContacts=[], fingerCarry=[], colorHolders=[],
                           cooldowns=[dict(color=0, expiresAtMs=time+1000)],
                           protectionTokens=[dict(color=1, nextUpProtected=True, originSource='s1')],
                           completedJudgments=['tick1'], unfinishedJudgments=[], consumedDiscreteSources=['s0'],
                           holdStartedSources=['hold'], spatiallySeenJudgments=[], activeGeometrySources=[],
                           nextPhysicalDownContact=None, nextGroupEndSource=None,
                           nextCanonicalEventMs=time+10, nextReplayTimeMs=time+5),
                history=dict(judgmentHits=[], physicalInputConsumptions=[], dye=[], ambiguities=[]))


class HandPoseTest(unittest.TestCase):
    def test_common_translation_and_relative_stretch_are_different(self):
        p = profile()
        before = dict(reference=[.5, .5], angle=0, relative=dict(index=[0, 0], thumb=[0, 0]))
        translated = copy.deepcopy(before); translated['reference'][0] += .25
        stretched = copy.deepcopy(before)
        stretched['relative'] = dict(index=[.25, 0], thumb=[-.25, 0])
        a = transition_features(before, translated, 1000, p)
        b = transition_features(before, stretched, 1000, p)
        self.assertEqual(a['features'], dict(handTranslation=.0625, fingerArticulation=0, handRotation=0))
        self.assertEqual(b['features'], dict(handTranslation=0, fingerArticulation=.125, handRotation=0))

    def test_common_motion_is_counted_once_for_two_or_three_fingers(self):
        p = profile()
        for fingers in [('index', 'thumb'), ('index', 'thumb', 'middle')]:
            before = dict(reference=[0, 0], angle=0, relative={f: [0, 0] for f in fingers})
            after = dict(reference=[.5, 0], angle=0, relative={f: [0, 0] for f in fingers})
            self.assertEqual(transition_features(before, after, 1000, p)['features']['handTranslation'], .25)

    def test_one_reference_must_fit_every_active_finger(self):
        p = profile()
        self.assertTrue(pose_candidates(dict(index=[.5, .5], thumb=[.25, .5]), 'L', p))
        self.assertFalse(pose_candidates(dict(index=[0, 0], thumb=[2, 0]), 'L', p))

    def test_finger_combinations_have_explicit_distinct_geometry(self):
        p = profile()
        self.assertTrue(pose_candidates(dict(index=[.5, 0], thumb=[-.25, 0]), 'L', p))
        self.assertFalse(pose_candidates(dict(index=[.5, 0], middle=[-.25, 0]), 'L', p))

    def test_orientation_alternatives_remain_unobserved_with_one_finger(self):
        p = profile(anglesRadians=[-.5, 0, .5])
        values = pose_candidates(dict(index=[.5, .5]), 'L', p)
        self.assertEqual({v['angle'] for v in values}, {-.5, 0, .5})

    def test_fixed_work_is_exactly_repeatable_and_dict_order_independent(self):
        frames = [frame(0, L_index=[.5, .5], L_thumb=[.25, .5]),
                  frame(100, L_index=[.625, .5], L_thumb=[.375, .5])]
        a = optimize_hand(frames, 'L', profile())
        other = copy.deepcopy(frames)
        for f in other:f['points'] = dict(reversed(list(f['points'].items())))
        self.assertEqual(a, optimize_hand(other, 'L', profile()))
        self.assertTrue(a['completed']); self.assertGreater(len(a['exits']), 1)
        self.assertFalse(a['physicalValidityEstablished'])

    def test_mirror_keeps_canonical_poses_costs_and_histories(self):
        frames = [frame(0, L_index=[.5, .5], L_thumb=[.25, .5]),
                  frame(250, L_index=[.625, .5], L_thumb=[.375, .5])]
        mirrored = [dict(timeMs=f['timeMs'], points={name.replace('L.', 'R.'): [1-p[0], p[1]]
                                                   for name, p in f['points'].items()}) for f in frames]
        a, b = optimize_hand(frames, 'L', profile()), optimize_hand(mirrored, 'R', profile())
        self.assertEqual(a['transitions'], b['transitions'])
        for left, right in zip(a['exits'], b['exits']):
            self.assertEqual(left['cost'], right['cost'])
            self.assertEqual(left['pose'], right['pose'])
            self.assertEqual(left['fingerHistory'], right['fingerHistory'])
            for x, y in zip(left['path'], right['path']):
                self.assertEqual(x['referencePoint'], [1-y['referencePoint'][0], y['referencePoint'][1]])

    def test_multiple_exits_avoid_greedy_segment_boundary(self):
        p = profile()
        exits = optimize_hand([frame(0, L_index=[.5, 0])], 'L', p, exit_limit=8)['exits']
        improvements = []
        for target in (-.5, 1.5):
            next_frame = [frame(1000, L_index=[target, 0])]
            greedy = optimize_hand(next_frame, 'L', p, entering_states=exits[:1])
            alternatives = optimize_hand(next_frame, 'L', p, entering_states=exits)
            improvements.append(greedy['exits'][0]['cost']-alternatives['exits'][0]['cost'])
        self.assertGreater(max(improvements), 0)

    def test_segment_continuation_matches_unbroken_search(self):
        p = profile()
        first = [frame(0, L_index=[.5, 0], L_thumb=[.25, 0]), frame(100, L_index=[.625, 0])]
        second = [frame(250, L_index=[.75, 0], L_thumb=[.5, 0])]
        prefix = optimize_hand(first, 'L', p, state_limit=64, exit_limit=64)
        resumed = optimize_hand(second, 'L', p, state_limit=64, exit_limit=64, entering_states=prefix['exits'])
        full = optimize_hand(first+second, 'L', p, state_limit=64, exit_limit=64)
        self.assertEqual(resumed['exits'], full['exits'])

    def test_idle_finger_history_survives_a_two_index_segment(self):
        p = profile()
        prefix = optimize_hand([frame(0, L_index=[.5, 0], L_thumb=[.25, 0]),
                                frame(100, L_index=[.625, 0])], 'L', p)
        for state in prefix['exits']:
            self.assertEqual(state['fingerHistory']['thumb']['timeMs'], 0)
            self.assertIn('relative', state['fingerHistory']['thumb'])
        continued = optimize_hand([frame(200, L_index=[.75, 0], L_thumb=[.5, 0])], 'L', p,
                                  entering_states=prefix['exits'])
        self.assertTrue(continued['exits'])
        self.assertTrue(all(s['fingerHistory']['thumb']['timeMs'] == 200 for s in continued['exits']))

    def test_an_unobserved_hand_keeps_available_transfer_time(self):
        p = profile()
        frames = [frame(0, L_index=[0, 0]), frame(500, R_index=[1, 0]), frame(1000, L_index=[1, 0])]
        a = optimize_hand(frames, 'L', p)
        b = optimize_hand([frames[0], frames[2]], 'L', p)
        self.assertEqual(a['exits'], b['exits'])

    def test_work_limit_never_returns_partial_frame_as_an_exit(self):
        result = optimize_hand([frame(0, L_index=[0, 0]), frame(1000, L_index=[1, 0])],
                               'L', profile(), maximum_transitions=1)
        self.assertEqual(result['status'], 'work-limit')
        self.assertEqual(result['transitions'], 1)
        self.assertFalse(result['completed']); self.assertEqual(result['exits'], [])

    def test_empty_candidate_set_is_not_an_impossibility_proof(self):
        result = optimize_hand([frame(0, L_index=[0, 0], L_thumb=[2, 0])], 'L', profile())
        self.assertEqual(result['status'], 'no-path-in-enumerated-pose-set')
        self.assertFalse(result['physicalValidityEstablished'])

    def test_splitting_constant_speed_does_not_change_motion_cost(self):
        p = profile()
        poses = [dict(reference=[x, 0], angle=0, relative=dict(index=[x, 0])) for x in (0, .25, .5)]
        whole = transition_features(poses[0], poses[2], 1000, p)['cost']
        split = sum(transition_features(a, b, 500, p)['cost'] for a, b in zip(poses, poses[1:]))
        self.assertEqual(whole, split)

    def test_native_boundary_is_preserved_with_protection_and_cooldown(self):
        native = snapshot(active=[dict(finger='L.index', point=[.5, .5], contact='c1')])
        poses = optimize_hand([frame(0, L_index=[.5, .5])], 'L', profile())
        bundle = boundary_bundle(native, {'L': poses})
        self.assertEqual(bundle['nativeReplay'], native)
        self.assertFalse(bundle['planningBoundaryComplete']); self.assertFalse(bundle['compositionCertified'])
        native['state']['protectionTokens'].clear()
        self.assertTrue(bundle['nativeReplay']['state']['protectionTokens'])

    def test_boundary_detects_hidden_game_state_and_idle_history_changes(self):
        poses = optimize_hand([frame(0, L_index=[.5, .5], L_thumb=[.25, .5])], 'L', profile())
        bundle = boundary_bundle(snapshot(), {'L': poses})
        other = copy.deepcopy(bundle); other['nativeReplay']['state']['cooldowns'][0]['expiresAtMs'] += 1
        self.assertEqual(boundary_differences(bundle, other), ['nativeReplay'])
        other = copy.deepcopy(bundle); other['hands']['L']['exits'][0]['fingerHistory']['thumb']['timeMs'] -= 1
        self.assertEqual(boundary_differences(bundle, other), ['hands'])
        other = json.loads(json.dumps(bundle))
        other['hands']['L']['transitions'] += 100
        other['hands']['L']['exits'].reverse()
        self.assertEqual(boundary_differences(bundle, other), [])

    def test_boundary_rejects_missing_state_and_inconsistent_contact_position(self):
        poses = optimize_hand([frame(0, L_index=[.5, .5])], 'L', profile())
        native = snapshot(active=[dict(finger='L.index', point=[.25, .5], contact='c1')])
        with self.assertRaises(ValueError):boundary_bundle(native, {'L': poses})
        native = snapshot(); del native['state']['protectionTokens']
        with self.assertRaises(ValueError):boundary_bundle(native, {'L': poses})

    def test_profile_time_and_entry_validation(self):
        with self.assertRaises(ValueError):PoseProfile.from_dict({})
        with self.assertRaises(ValueError):profile(anglesRadians=[float('nan')])
        with self.assertRaises(ValueError):profile(fingers=dict(index=dict(restOffset=[0, 0], reachRadius=.25),
                                                               little=dict(restOffset=[0, 0], reachRadius=.25)))
        with self.assertRaises(ValueError):optimize_hand([frame(0), frame(0)], 'L', profile())
        with self.assertRaises(ValueError):optimize_hand([frame(0, L_little=[0, 0])], 'L', profile())
        exits = optimize_hand([frame(0, L_index=[.5, 0])], 'L', profile())['exits']
        with self.assertRaises(ValueError):optimize_hand([frame(1, R_index=[.5, 0])], 'R', profile(), entering_states=exits)
        changed = profile(weights=dict(handTranslation=2, fingerArticulation=1, handRotation=1))
        with self.assertRaises(ValueError):optimize_hand([frame(1, L_index=[.5, 0])], 'L', changed, entering_states=exits)
        # JSON serialization must retain enough state for a later process.
        restored = json.loads(json.dumps(exits))
        self.assertEqual(optimize_hand([frame(1, L_index=[.5, 0])], 'L', profile(), entering_states=exits),
                         optimize_hand([frame(1, L_index=[.5, 0])], 'L', profile(), entering_states=restored))

    def test_plan_sampling_includes_real_knots_and_release_positions(self):
        plan = dict(contacts=[dict(id='c', finger='L.index', startMs=0, endMs=1000,
                                  path=[dict(timeMs=0, point=[0, 0]), dict(timeMs=500, point=[.5, 0]),
                                        dict(timeMs=1000, point=[.5, .5])])])
        frames = observation_frames(plan, 250, 1000)
        self.assertEqual([f['timeMs'] for f in frames], [250, 500, 1000])
        self.assertEqual(frames[0]['points']['L.index'], (.25, 0))
        self.assertEqual(frames[-1]['points']['L.index'], (.5, .5))
        with self.assertRaises(ValueError):observation_frames(plan, 0, 1000, maximum_frames=2)
        bad = copy.deepcopy(plan); bad['contacts'][0]['path'][1]['timeMs'] = 0
        with self.assertRaises(ValueError):observation_frames(bad, 0, 1000)

    def test_actual_native_snapshot_keeps_live_color_protection_and_cooldown(self):
        from arcaea.app.pipeline import configuration, native
        from arcaea.common.paths import ROOT
        with tempfile.TemporaryDirectory(prefix='hand-pose-native-') as name:
            folder = Path(name)
            config = configuration()
            rules = folder/'rules'
            shutil.copytree(ROOT/config['rules'], rules)
            execution = json.loads((rules/'execution.json').read_text())
            # Enable only the read-only observer in a private rule copy.
            execution['search']['boundaryObservation']['enabled'] = True
            (rules/'execution.json').write_text(json.dumps(execution))
            config['engine'] = str(ROOT/config['engine']); config['rules'] = str(rules)
            (folder/'app.json').write_text(json.dumps(config))
            aff = folder/'fixture.aff'
            aff.write_text('AudioOffset:0\n-\ntiming(0,150,4);'
                           'arc(0,400,.25,.25,s,.5,.5,0,none,false);'
                           'arc(0,1000,.75,.75,s,.5,.5,1,none,false);')
            with patch.dict(os.environ, ANALYZER_CONFIG=str(folder/'app.json')):
                source = native('judgment', aff, work=folder/'processes')
                arcs = {o['geometry']['color']: o for o in source['objects'] if o['kind'] == 'arc'}
                contacts = []
                for color, finger, end in [(0, 'L.index', 450), (1, 'R.index', 150)]:
                    point = arcs[color]['point']
                    contacts.append(dict(id=f'c{color}', finger=finger, startMs=-20, endMs=end,
                                         pressSource=None, sources=[], path=[dict(timeMs=-20, point=point),
                                                                          dict(timeMs=end, point=point)]))
                plan = dict(format='execution-plan/2', contacts=contacts, boundaryTimeMs=400)
                observed = native('boundary-state', aff, plan=plan, work=folder/'processes')['boundaryObservation']
            self.assertEqual(observed['status'], 'observed-canonical-event')
            self.assertTrue(observed['state']['colorHolders'])
            self.assertTrue(observed['state']['protectionTokens'])
            self.assertTrue(observed['state']['cooldowns'])
            frames = observation_frames(plan, 400, 400)
            poses = optimize_hand(frames, 'L', profile())
            bundle = boundary_bundle(observed, {'L': poses})
            self.assertEqual(bundle['nativeReplay'], observed)
            self.assertFalse(bundle['compositionCertified'])


if __name__ == '__main__':unittest.main()
