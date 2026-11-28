"""Sustained work and recovery, without whole-chart speed transformations."""
import unittest
from tests.demands.test_extraction import measure

HEADER = 'AudioOffset:0\n-\ntiming(0,180,4);\n'


def taps(seconds, pause=0):
    return HEADER + ''.join(f'({i*250+(pause if i>=seconds*2 else 0)},{1+i%4});\n' for i in range(seconds*4))


class EnduranceTest(unittest.TestCase):
    def test_sustained_output_exceeds_short_output(self):
        short, long = measure(taps(8)), measure(taps(40))
        for tau in (12, 30, 60):
            self.assertGreater(long['components'][f'endurance.tau{tau}'], short['components'][f'endurance.tau{tau}'])

    def test_rest_reduces_accumulation(self):
        joined, separated = measure(taps(40)), measure(taps(40, 30000))
        for tau in (12, 30, 60):
            self.assertLess(separated['components'][f'endurance.tau{tau}'], joined['components'][f'endurance.tau{tau}'])

    def test_static_holds_and_arcs_have_occupation_load(self):
        for body in ('hold(0,30000,1);', 'arc(0,30000,0,0,s,1,1,0,none,false);'):
            self.assertGreater(measure(HEADER+body)['features']['endurance'], .1)

    def test_empty_tail_does_not_add_endurance(self):
        text = taps(8)
        base, tail = measure(text), measure(text+'timing(120000,180,4);')
        for tau in (12, 30, 60):
            self.assertAlmostEqual(base['components'][f'endurance.tau{tau}'], tail['components'][f'endurance.tau{tau}'], places=10)
