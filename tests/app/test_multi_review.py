"""Sampling evidence is checked independently of the multi-finger scorer."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import copy
from pathlib import Path
import sys
import unittest
ROOT=PROJECT_ROOT
sys.path.insert(0,str(ROOT/'src'))
from arcaea.model.multi_review import validate_evidence


class MultiReviewEvidenceTest(unittest.TestCase):
    def test_marker_requires_two_sustained_lanes_and_real_sky_tap(self):
        record=dict(durationMs=3000,events=[
            dict(kind='hold',time=0,end=2500,lane=1),
            dict(kind='hold',time=0,end=2500,lane=4),
            dict(kind='arc',time=0,end=2500,type='true',y0=1,y1=1,taps=[1000])])
        ref=dict(startMs=0,endMs=3000)
        evidence=dict(kind='two-holds-and-high-sky-tap-candidate',timeMs=1000)
        validate_evidence(record,ref,evidence)
        for mutation in ('noinput','tail','sky'):
            changed=copy.deepcopy(record)
            if mutation=='noinput':changed['events'][0]['noinput']=True
            if mutation=='tail':changed['events'][0]['end']=1100
            if mutation=='sky':changed['events'][-1]['taps']=[]
            with self.subTest(mutation=mutation),self.assertRaises(ValueError):
                validate_evidence(changed,ref,evidence)

    def test_control_rejects_sustained_input_and_three_contact_packet(self):
        record=dict(durationMs=4000,events=[dict(kind='tap',time=i*200,lane=i%4+1) for i in range(12)])
        ref=dict(startMs=0,endMs=4000);evidence=dict(kind='sparse-discrete-contact-control')
        validate_evidence(record,ref,evidence)
        near_chord=copy.deepcopy(record);near_chord['events'].append(dict(kind='tap',time=1,lane=2))
        validate_evidence(near_chord,ref,evidence)
        for extra in ([dict(kind='hold',time=100,end=1000,lane=1)],
                      [dict(kind='tap',time=0,lane=2),dict(kind='tap',time=0,lane=3)]):
            changed=copy.deepcopy(record);changed['events'].extend(extra)
            with self.assertRaises(ValueError):validate_evidence(changed,ref,evidence)

    def test_out_of_bounds_and_unknown_evidence_fail(self):
        record=dict(startMs=0,durationMs=4000,events=[])
        for ref,evidence in [(dict(startMs=-1,endMs=3000),dict(kind='sparse-discrete-contact-control')),
                             (dict(startMs=0,endMs=4000),dict(kind='invented'))]:
            with self.assertRaises(ValueError):validate_evidence(record,ref,evidence)

if __name__=='__main__':unittest.main()
