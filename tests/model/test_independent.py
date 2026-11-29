"""Offline A construct, isolation and constrained-combination checks."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
import sys
import subprocess
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
import numpy as np
from arcaea.demands.independent import DEFAULTS,HAND,history_increment,measure,quality,tail,_rhythm,apply_aff_reading,musical_rhythm,local_multi
from arcaea.model.independent import _canonical_aff,fit_model,predict,explain


def fixture(count=32,gap=250,distance=.5,width=1.):
    objects=[];contacts=[];hits=[]
    for i in range(count):
        t=i*gap;point=[distance*(i%4),0.];finger='L.index' if i%2==0 else 'R.index'
        objects.append(dict(id='o'+str(i),kind='tap',timeMs=t,endMs=t,point=point,width=width,
                            onsetBpm=120.,group=0,auxiliary=False))
        contacts.append(dict(id='c'+str(i),finger=finger,startMs=t,endMs=t+1,path=[dict(timeMs=t,point=point),dict(timeMs=t+1,point=point)]))
        hits.append(dict(contact='c'+str(i),source='o'+str(i),timeMs=t))
    source=dict(objects=objects,connections=[],timeOriginMs=0)
    plan=dict(contacts=contacts,report=dict(counts=dict(error=0,risk=0),coverage=1.,timelineAudit=dict(ambiguities=[]),judgmentHits=hits),fingerPolicy=dict(accepted=True,status='two-index-witness',certificates=[]))
    return source,plan,'AudioOffset:0\n-\ntiming(0,120,4);\n'


class IndependentConstructs(unittest.TestCase):
    def calc(self,*args,**kw):
        s,p,text=fixture(*args,**kw);return measure(s,p,text,quality({},p))

    def test_absence_is_real_zero(self):
        result=self.calc(count=0)
        self.assertTrue(all(v==0 for v in result['features'].values()))

    def test_unreliable_hands_stay_missing(self):
        s,p,text=fixture();p['report']['counts']['error']=1
        result=measure(s,p,text,quality({},p))
        self.assertTrue(all(result['features'][k] is None for k in HAND))
        self.assertGreater(result['features']['density'],0)


    def test_precision_and_effective_time(self):
        wide=self.calc(width=2);narrow=self.calc(width=.2);fast=self.calc(gap=125)
        self.assertLess(wide['features']['aim'],narrow['features']['aim'])
        self.assertLess(self.calc()['features']['aim'],fast['features']['aim'])


    def test_same_density_duration_changes_fatigue(self):
        short=self.calc(count=40);long=self.calc(count=240)
        self.assertAlmostEqual(short['features']['density'],long['features']['density'])
        self.assertLess(short['features']['endurance'],long['features']['endurance'])

    def test_rest_recovers_history(self):
        spec=DEFAULTS;dt=np.full(200,.25);busy=np.full(200,12.);challenge=np.ones(200)
        tired=history_increment(busy,challenge,dt,spec)
        rested=busy.copy();rested[80:160]=0
        recovered=history_increment(rested,challenge,dt,spec)
        self.assertLess(recovered[165],tired[165])
        self.assertTrue(np.all(tired[:12]<1e-12))





    def test_supported_musical_context_and_uniform_rate_change(self):
        anchors=[dict(time=0,bpm=120,beat=0)];gaps=np.tile([125.,250.,125.,500.],30);times=np.r_[0,np.cumsum(gaps)];ends=np.arange(500,times[-1]+1,250)
        a=musical_rhythm(times,anchors,ends)
        rng=np.random.default_rng(7);rng.shuffle(gaps);random=musical_rhythm(np.r_[0,np.cumsum(gaps)],anchors,ends)
        self.assertLess(a.mean(),random.mean())
        b=musical_rhythm(times*2,[dict(time=0,bpm=60,beat=0)],ends*2)
        np.testing.assert_allclose(a,b,atol=1e-10)
        regular=musical_rhythm(np.arange(100)*250,anchors,np.arange(250,24751,250))
        self.assertEqual(float(regular.max()),0.)



    def test_quality_is_not_difficulty(self):
        s,p,text=fixture();q=quality({},p);a=measure(s,p,text,q)
        q['executionWeight']=.001;b=measure(s,p,text,q)
        self.assertEqual(a['features'],b['features'])



    def test_dedup_translation_and_mirror(self):
        a='AudioOffset:0\n-\ntiming(0,120,4);\n(100,1);\n(300,2);\n'
        b='AudioOffset:0\n-\ntiming(1000,120,4);\n(1100,4);\n(1300,3);\n'
        self.assertEqual(_canonical_aff(a),_canonical_aff(b))






class StructuralExplainability(unittest.TestCase):
    def bundle(self,method='spline'):
        return dict(features=['density','aim'],method=method,median=[2.,3.],scale=[4.,8.],observed=[True,True],parameters=[7.,2.,3.,.5,1.],aggregation='tail',upperSlopeFloor=.2)

    def test_analytical_sensitivity_matches_normalized_coordinate_derivative(self):
        from arcaea.model.independent import point_details
        for method in ('spline','convex-spline','floored-spline'):
            b=self.bundle(method)
            for z in (.4,1.,1.5):
                values={key:float(np.expm1(z*np.log1p(b['scale'][i]))) for i,key in enumerate(b['features'])}
                point=point_details(values,b)
                for i,key in enumerate(b['features']):
                    shifted=dict(values);shifted[key]=float(np.expm1((z+1e-6)*np.log1p(b['scale'][i])))
                    finite=(predict([shifted],b)[0]-predict([values],b)[0])/1e-6
                    self.assertAlmostEqual(point['localSensitivity'][key],finite,places=6)
                self.assertAlmostEqual(sum(point['marginalShares'].values()),1.)
                self.assertAlmostEqual(point['intercept']+point['observedDemandContributionSum']+point['imputedPopulationContributionSum'],point['estimate'])

    def test_s_is_aff_only_and_zero_marginal_shares_are_null(self):
        from arcaea.model.independent import point_details,grouped_s_trends
        b=self.bundle();a=point_details(dict(density=2.,aim=None),b);c=point_details(dict(density=2.,aim=100.),b)
        self.assertEqual(a['affIndependentDemandIndex'],c['affIndependentDemandIndex'])
        b['parameters']=[99.,0.,0.,0.,0.];zero=point_details(dict(density=2.,aim=None),b)
        self.assertEqual(zero['affIndependentDemandIndex'],a['affIndependentDemandIndex'])
        self.assertEqual(zero['marginalShares'],dict(density=None,aim=None));self.assertFalse(zero['marginalShareDefined'])
        groups=grouped_s_trends([zero])['groups'];self.assertEqual(groups[0]['definedShareCount'],0)
        self.assertIsNone(groups[0]['marginalShares']['density'])
        self.assertIsNone(point_details(dict(density=None,aim=3.),b)['affIndependentDemandIndex'])







if __name__=='__main__':unittest.main()
