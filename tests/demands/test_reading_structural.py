"""Physical color conflict and bounded SV upper-tail construct checks."""
import copy
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from arcaea.common.paths import ROOT
from arcaea.demands.independent import apply_aff_reading,DEFAULTS

class ReadingStructuralTests(unittest.TestCase):
    def native(self,blue=.75,red=.25,shift=0,bpm=120):
        with tempfile.NamedTemporaryFile('w',suffix='.aff') as f:
            text=f'AudioOffset:0\n-\ntiming({shift},{bpm},4);\n'
            for color,x in enumerate((blue,red)):
                if x is not None:text+=f'arc({1000+shift},{5000+shift},{x},{x},s,1,1,{color},none,false);\n'
            f.write(text);f.flush()
            return json.loads(subprocess.check_output([str(ROOT/'build/current/analyzer-engine'),'aff-reading',f.name]))['reading']['colorSideRows']
    def test_color_mirror_translation_and_bpm_notation(self):
        base=self.native();mirror=self.native(.75,.25) # x -> 1-x and swap color
        self.assertEqual(base,mirror)
        self.assertEqual([r['conflict'] for r in base],[r['conflict'] for r in self.native(shift=137)])
        self.assertEqual([r['conflict'] for r in base],[r['conflict'] for r in self.native(bpm=240)])
        self.assertGreater(max(r['conflict'] for r in base),0.)
        self.assertEqual(max(r['conflict'] for r in self.native(.25,.75)),0.)
    def test_unequal_color_mirror(self):
        # Unequal displacements test the full color swap rather than a fixed point.
        a=self.native(.875,.375);b=self.native(.625,.125)
        self.assertEqual([r['conflict'] for r in a],[r['conflict'] for r in b])
    def test_sv_rms_and_legacy_defaults(self):
        r=dict(evidence=[dict(startMs=0.,endMs=2000.,values={})],features={},presentation={})
        def facts(sv):return dict(executionSearchUsed=False,reading=dict(visual=dict(perNote=[dict(time=t,group=0,id=i,clearLeadMs=500.) for i,t in enumerate([500.,1000.,1500.])]),lateRows=[dict(time=t,group=0,slow=0.,sv=s) for t,s in zip([500.,1000.,1500.],sv)]))
        zero=apply_aff_reading(copy.deepcopy(r),facts([0.,0.,0.]),DEFAULTS)
        self.assertEqual(zero['evidence'][0]['values']['reading'],0.)
        shock=apply_aff_reading(copy.deepcopy(r),facts([0.,0.,1.]),DEFAULTS)
        self.assertAlmostEqual(shock['evidence'][0]['values']['reading'],(1/3)**.5)

    def test_single_color_wrong_side_and_mirror(self):
        a=self.native(.875,None);b=self.native(None,.125)
        self.assertEqual(a,b)
        self.assertEqual(max(r['conflict'] for r in a),.375)
        self.assertEqual(max(r['conflict'] for r in self.native(.125,None)),0.)
    def test_native_sharp_sv_is_bpm_notation_invariant(self):
        def facts(scale,shock):
            text=f'AudioOffset:0\n-\ntiming(0,{120*scale},4);\n'
            if shock:text+=f'timing(900,{480*scale},4);\ntiming(950,{120*scale},4);\n'
            text+='(1000,1);\n(1200,4);\n'
            with tempfile.NamedTemporaryFile('w',suffix='.aff') as f:
                f.write(text);f.flush()
                return json.loads(subprocess.check_output([str(ROOT/'build/current/analyzer-engine'),'aff-reading',f.name]))['reading']['lateRows']
        self.assertTrue(all(r['sv']==0. for r in facts(1,False)))
        a=facts(1,True);b=facts(2,True)
        self.assertGreater(max(r['sv'] for r in a),0.)
        self.assertEqual([r['sv'] for r in a],[r['sv'] for r in b])
