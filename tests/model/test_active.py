"""Selected model contracts; no release numbers or historical fit outputs."""
import copy
import json
import math
import unittest

from arcaea.common.paths import ROOT
from arcaea.app.independent_frontend import Snapshot
from arcaea.model.independent import point_details


class ActiveModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        version = json.loads((ROOT / 'models/active.json').read_text())['modelVersion']
        cls.model = json.loads((ROOT / 'models' / version / 'model.json').read_text())

    def test_selected_model_matches_independent_scalar_equations(self):
        model = self.model
        keys = model['features']
        count = len(keys)
        # Exercise zero, both sides of each knot, and the high-demand tail.
        for factor in (0., .5, 1., 2., 8.):
            values = {key: model['scale'][i] * factor for i, key in enumerate(keys)}
            expected = model['parameters'][0]
            for i, key in enumerate(keys):
                z = (math.log1p(values[key] / model['scale'][i]) / math.log(2.) if model.get('normalization') == 'log1-ratio' else math.log1p(values[key]) / math.log1p(model['scale'][i])) if model['observed'][i] else 0.
                knot = model.get('knots', [1.] * count)[i]
                hinge = max(0., z - knot)
                method = model['method']
                basis = min(z, knot) if method == 'spline' else z
                if method == 'floored-spline':
                    basis = min(z, knot) + model['upperSlopeFloor'] * hinge
                expected += basis * model['parameters'][i + 1]
                if method in ('spline', 'convex-spline', 'floored-spline'):
                    expected += hinge * model['parameters'][count + i + 1]
            if model.get('outerCalibration'):
                c = model['outerCalibration']
                u1, u2, ref = c['anchors']
                tau = c['tau']
                def soft(x):
                    a = x / tau
                    return tau * (max(a, 0.) + math.log1p(math.exp(-abs(a))))
                energy = expected - model['parameters'][0]
                expected += c['gammaLo'] * (soft(u1-energy)-soft(u1-ref))
                expected += c['gammaHi'] * (soft(energy-u2)-soft(ref-u2))
            if model['method'] == 'specialist':
                expected += max(math.log1p(values[k]) / math.log1p(model['scale'][i])
                                if model['observed'][i] else 0. for i, k in enumerate(keys)) * model['parameters'][-1]
            point = Snapshot.predict_features(model, values)
            self.assertAlmostEqual(point['estimate'], expected, places=10)
            self.assertAlmostEqual(point['intercept'] + sum(point['axisContributions'].values()), expected, places=10)
            self.assertEqual(len(point['radarRaw']), 8)
            self.assertAlmostEqual(sum(point['groupedContributions'].values()), expected - point['intercept'], places=10)

    def test_selected_model_monotone_per_feature_and_batch_independent(self):
        from arcaea.model.independent import predict
        model = self.model
        base = dict(zip(model['features'], model['scale']))
        baseline = point_details(base, model)['estimate']
        for key in model['features']:
            raised = dict(base, **{key: base[key] * 2})
            point = point_details(raised, model)
            self.assertGreaterEqual(point['estimate'], baseline - 1e-12, key)
            self.assertAlmostEqual(predict([base, raised], model)[1], point['estimate'], places=10)
            with self.assertRaises(ValueError):
                point_details(dict(base, **{key: -1.}), model)
        # Frozen AFF coordinates belong to the input row, independently of weights.
        snapshot = object.__new__(Snapshot)
        snapshot.rows = {'fixture': dict(features=base, affIndependentDemandIndex=.731)}
        snapshot.contract = {'fixture': dict(quality={})}
        snapshot.estimate = Snapshot.predict_features
        snapshot.model = copy.deepcopy(model)
        self.assertEqual(snapshot.point('fixture')['affIndependentDemandIndex'], .731)
        snapshot.model['parameters'] = [x * 2 for x in model['parameters']]
        self.assertEqual(snapshot.point('fixture')['affIndependentDemandIndex'], .731)

    def test_selected_training_and_test_contracts_are_disjoint(self):
        model = self.model
        if 'trainingIds' not in model:
            return
        training, test = set(model['trainingIds']), set(model['testIds'])
        self.assertFalse(training & test)
        self.assertEqual(len(training), model['trainingRows'])
        self.assertEqual(model['preprocessing']['trainingCount'], len(training))
        self.assertNotIn('occupation_two', model['features'])
        self.assertEqual(model['normalization'], 'log1-ratio')

    def test_log_ratio_coordinate_is_invariant_to_physical_units(self):
        model = self.model
        if model.get('normalization') != 'log1-ratio':
            return
        from arcaea.model.independent import predict
        values = dict(zip(model['features'], model['scale']))
        changed = copy.deepcopy(model)
        factors = [10. ** (i % 5 - 2) for i in range(len(model['features']))]
        changed['scale'] = [a * b for a, b in zip(model['scale'], factors)]
        changed['median'] = [a * b for a, b in zip(model['median'], factors)]
        raised = {key: values[key] * factors[i] for i, key in enumerate(model['features'])}
        self.assertAlmostEqual(predict([values], model)[0], predict([raised], changed)[0], places=12)
        from arcaea.model.input_transform import transform_raw
        raw = dict(values, burst_same_finger=4., bonus_event=model['preprocessing']['bonusGate'] + 2.)
        transformed = transform_raw(raw, model)
        self.assertEqual(transformed['burst_same_finger'], 2.)
        self.assertEqual(transformed['bonus_instant'], 2.)

    def test_browser_and_python_inference_share_the_selected_coordinate(self):
        import subprocess
        model = self.model
        samples = [{key: model['scale'][i] * factor for i, key in enumerate(model['features'])}
                   for factor in (0., 1e-12, .5, 1., 2., 8., 100.)]
        samples.append(dict(samples[3], **{model['features'][0]: None}))
        program = """import {evaluateClient} from './web/independent-a/app.mjs';
        let input='';for await(const part of process.stdin)input+=part;
        const {model,samples}=JSON.parse(input);
        process.stdout.write(JSON.stringify(samples.map(x=>evaluateClient(x,model))));"""
        output = subprocess.run(['node', '--single-threaded', '--input-type=module', '-e', program],
            cwd=ROOT, input=json.dumps(dict(model=model, samples=samples)), text=True,
            capture_output=True, check=True, timeout=20)
        actual = json.loads(output.stdout)
        for features, client in zip(samples, actual):
            server = point_details(features, model)
            self.assertAlmostEqual(client['estimate'], server['estimate'], places=12)
            for field in ('normalizedDemands', 'localSensitivity', 'axisContributions', 'marginalShares'):
                for key in model['features']:
                    a, b = client[field][key], server[field][key]
                    if a is None or b is None:
                        self.assertIs(a, b)
                    else:
                        self.assertAlmostEqual(a, b, places=12, msg=field + ':' + key)

    def test_calibrated_sensitivity_matches_finite_differences(self):
        model = self.model
        if not model.get('outerCalibration'):
            return
        for factor in (0., .2, 1., 4., 100.):
            features = {k: model['scale'][i]*factor for i,k in enumerate(model['features'])}
            point = point_details(features, model)
            for i,key in enumerate(model['features']):
                z = point['normalizedDemands'][key]
                step = 1e-6
                raised = dict(features, **{key:model['scale'][i]*math.expm1((z+step)*math.log(2.))})
                slope = (point_details(raised, model)['estimate']-point['estimate'])/step
                self.assertAlmostEqual(slope, point['localSensitivity'][key], delta=2e-5)
        # Missing inputs keep population terms distinct while reconciling the total.
        values = dict(zip(model['features'],model['scale']))
        values[model['features'][0]] = None
        point = point_details(values,model)
        self.assertAlmostEqual(point['intercept']+point['observedDemandContributionSum']+
                               point['imputedPopulationContributionSum'],point['estimate'],places=12)
        zero = copy.deepcopy(model)
        zero['parameters'][1:] = [0.]*(len(zero['parameters'])-1)
        point = point_details(values,zero)
        self.assertFalse(point['marginalShareDefined'])
        self.assertTrue(all(v is None for v in point['marginalShares'].values()))
