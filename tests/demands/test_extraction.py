"""Canonical extraction invariances on a deterministic, small fixture."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from arcaea.common import json_codec as json
import os
import random
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = PROJECT_ROOT
sys.path.insert(0, str(ROOT / 'src'))
import arcaea.aff.transforms as T
BINARY = Path(os.environ.get('ARCAEA_TEST_BINARY', ROOT / 'build/current/analyzer-server'))

def fixture(seed=2, events=64):
    r = random.Random(seed); s = 'AudioOffset:0\n-\ntiming(0,190.00,4.00);\n'; t0 = 1000
    for _ in range(events):
        e=t0
        t0 += r.choice([79, 158, 158, 316]); k = r.random()
        if k < .35:
            for lane in r.sample([1, 2, 3, 4], r.choice([1, 2, 2, 3])):
                s += f'({t0},{lane});\n'
        elif k < .55:
            e = t0 + r.choice([316, 632, 948]); s += f'hold({t0},{e},{r.choice([1, 2, 3, 4])});\n({t0},{r.choice([1, 2, 3, 4])});\n'
        elif k < .8:
            e = t0 + r.choice([316, 632]); c = r.choice([0, 1]); x0, x1 = r.choice([0, .25, .5, .75, 1]), r.choice([0, .25, .5, .75, 1])
            s += f'arc({t0},{e},{x0:.2f},{x1:.2f},s,1.00,1.00,{c},none,false);\n'
            if r.random() < .5:
                s += f'arc({t0},{e},{1 - x0:.2f},{1 - x1:.2f},s,1.00,1.00,{1 - c},none,false);\n'
        else:
            e = t0 + 316; s += f'arc({t0},{e},0.25,0.75,s,1.00,1.00,0,none,true)[arctap({t0}),arctap({e})];\n({t0},{r.choice([1, 4])});\n'
        t0=max(t0,e)  # Separate fixture phrases; capacity conflicts have dedicated rule tests.
    return s


FIXTURE = fixture()


def measure(text):
    with tempfile.NamedTemporaryFile('w', suffix='.aff', delete=False, dir=ROOT / 'runtime') as f:
        f.write(text); path = f.name
    try:
        command = [str(BINARY), 'features', '--file', path, '--compact', 'yes']
        return json.loads(subprocess.check_output(command, cwd=ROOT, text=True))
    finally:
        os.unlink(path)


class ExtractionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.program = T.parse_text(FIXTURE)
        cls.base = measure(T.serialize(cls.program))
    def assertSameMeasurements(self, variant):
        changed, skipped = T.transform(self.program, variant)
        self.assertIsNone(skipped)
        record = measure(T.serialize(changed))
        self.assertEqual(record['features'], self.base['features'], variant)
        self.assertEqual(record['components'], self.base['components'], variant)

    def test_lead_in_shift(self):
        self.assertSameMeasurements('shift')

    def test_statement_order(self):
        self.assertSameMeasurements('shuffle')

    def test_equivalent_timing_group(self):
        self.assertSameMeasurements('regroup')

    def test_noinput_copy(self):
        self.assertSameMeasurements('noinput')

    def test_mirror_4k(self):
        self.assertSameMeasurements('mirror')
        self.assertEqual(self.base['symmetry']['method'], 'mirror-mean')

if __name__ == '__main__':
    unittest.main()
