"""History bounds, physical representation invariance and clip alignment."""
import copy
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.demands.endurance_witness import PARAMETERS,activity,bounded_history,measure,summarize
from arcaea.demands.independent import DEFAULTS,history_increment


def fixture(seconds=60):
    ends=np.arange(250,seconds*1000+1,250,dtype=float);starts=ends-250
    source=dict(objects=[dict(id='arc',kind='arc')],timeOriginMs=0.)
    c=dict(id='c',finger='L.index',startMs=0.,endMs=seconds*1000,path=[dict(timeMs=0.,point=[0.,0.]),dict(timeMs=seconds*1000,point=[0.,0.])],pressSource=None)
    plan=dict(contacts=[c],report=dict(judgmentHits=[]))
    local=dict(evidence=[dict(startMs=a,endMs=b,values=dict(aim=0.,arc=0.,coordination=0.,multi=0.,endurance=0.)) for a,b in zip(starts,ends)])
    base=dict(evidence=[dict(values=dict(density=0.,occupation=1.)) for _ in starts])
    return source,plan,local,base,starts,ends


class BoundedHistoryTests(unittest.TestCase):
    def test_complete_input_matches_original_counterfactual_with_partial_bins(self):
        dt=np.r_[np.full(39,.25),.17];power=np.r_[np.full(12,8.),np.zeros(8),np.full(20,4.)];challenge=np.linspace(0,3,len(dt))
        b=bounded_history(power,np.ones(len(dt),bool),dt,PARAMETERS)
        np.testing.assert_allclose(b['extraLower'],b['extraUpper'],atol=1e-12)
        np.testing.assert_allclose(b['extraLower'][:,0]*challenge,history_increment(power,challenge,dt,DEFAULTS),atol=1e-12)

    def test_unknown_forcing_bounds_cover_completions_and_short_history_is_exact_zero(self):
        rng=np.random.default_rng(418);dt=np.full(80,.25);power=rng.uniform(0,16,80);known=np.ones(80,bool);known[:14]=False;known[35:42]=False
        b=bounded_history(power,known,dt,PARAMETERS)
        self.assertTrue((b['extraUpper'][:12]==0).all())
        for _ in range(25):
            p=power.copy();p[~known]=rng.choice([0.,1.,16.,1e6],(~known).sum());a=bounded_history(p,np.ones(80,bool),dt,PARAMETERS)
            self.assertTrue((a['extraLower']>=b['extraLower']-1e-12).all());self.assertTrue((a['extraUpper']<=b['extraUpper']+1e-12).all())

    def test_known_rest_contracts_unknown_state_and_zero_local_work_has_zero_interaction(self):
        power=np.zeros(160);known=np.ones(160,bool);known[:16]=False;b=bounded_history(power,known,np.full(160,.25),PARAMETERS)
        width=b['stateUpper']-b['stateLower'];self.assertGreater(width[15,0],0.)
        self.assertLess(width[-1,0],width[15,0]*np.exp(-35/PARAMETERS['recoverySeconds']))
        self.assertEqual(float((b['extraUpper']*power[:,None]).sum()),0.)

    def test_hand_specific_history_does_not_transfer_to_fresh_other_hand(self):
        p=np.zeros((96,2));p[:80,0]=8;p[80:,1]=8;dt=np.full(96,.25)
        hand=bounded_history(p,np.ones(96,bool),dt,PARAMETERS);global_=bounded_history(p.max(1),np.ones(96,bool),dt,PARAMETERS)
        interaction=np.max(hand['extraUpper']*(p/8),axis=1)
        self.assertTrue((interaction[80:92]<1e-12).all());self.assertGreater(global_['extraUpper'][80,0],0.)

    def test_same_rate_longer_history_and_inserted_rest(self):
        def last(power):return bounded_history(np.asarray(power,float),np.ones(len(power),bool),np.full(len(power),.25),PARAMETERS)['extraLower'][-1,0]
        self.assertGreater(last([8]*160),last([8]*64));self.assertLess(last([8]*80+[0]*80+[8]*32),last([8]*112))


class PhysicalActivityTests(unittest.TestCase):
    def test_duplicate_objects_contacts_path_subdivision_and_control_split_are_invariant(self):
        s,p,l,b,starts,ends=fixture(4);p['contacts'][0]['path'][-1]['point']=[1.,0.]
        a=activity(s,p,starts,ends,np.ones(len(starts),bool),PARAMETERS)
        ss=copy.deepcopy(s);ss['objects']*=3;pp=copy.deepcopy(p);pp['contacts']*=2
        aa=activity(ss,pp,starts,ends,np.ones(len(starts),bool),PARAMETERS);np.testing.assert_allclose(a['power'],aa['power'])
        pp=copy.deepcopy(p);pp['contacts'][0]['path'].insert(1,dict(timeMs=2000.,point=[.5,0.]));aa=activity(s,pp,starts,ends,np.ones(len(starts),bool),PARAMETERS);np.testing.assert_allclose(a['power'],aa['power'])
        left=copy.deepcopy(p['contacts'][0]);right=copy.deepcopy(left);left.update(endMs=2000.,path=[dict(timeMs=0.,point=[0.,0.]),dict(timeMs=2000.,point=[.5,0.])]);right.update(id='right',startMs=2000.,path=[dict(timeMs=2000.,point=[.5,0.]),dict(timeMs=4000.,point=[1.,0.])])
        aa=activity(s,dict(contacts=[left,right],report=p['report']),starts,ends,np.ones(len(starts),bool),PARAMETERS);np.testing.assert_allclose(a['power'],aa['power'])

    def test_conflicting_same_finger_geometry_is_unknown(self):
        s,p,l,b,starts,ends=fixture(2);c=copy.deepcopy(p['contacts'][0]);c['id']='other'
        for point in c['path']:point['point']=[1.,1.]
        p['contacts'].append(c);a=activity(s,p,starts,ends,np.ones(len(starts),bool),PARAMETERS)
        self.assertFalse(a['known'].any());self.assertTrue(a['issues'])

    def test_clipping_does_not_import_preclip_presses_from_a_partial_frame(self):
        s=dict(objects=[dict(id='tap',kind='tap')]);p=dict(contacts=[dict(id='c',finger='L.index',startMs=100.,endMs=101.,pressSource='tap',path=[dict(timeMs=100.,point=[0.,0.]),dict(timeMs=101.,point=[0.,0.])])],report=dict(judgmentHits=[dict(contact='c',source='tap',timeMs=100.)]))
        a=activity(s,p,[125.],[250.],[True],PARAMETERS);self.assertEqual(float(a['power'].sum()),0.)
        b=activity(s,p,[0.],[250.],[True],PARAMETERS);self.assertGreater(float(b['power'].sum()),0.)

    def test_focused_clip_resets_history_and_unknown_prefix_is_not_a_point(self):
        s,p,l,b,starts,ends=fixture();whole=measure(s,p,l,b,PARAMETERS);short=measure(s,p,l,b,PARAMETERS,start=48000,end=56000)
        self.assertGreater(summarize(whole,'activity-local-interaction',48000,56000)['value'],summarize(short,'activity-local-interaction',48000,56000)['value'])
        for e in l['evidence'][20:24]:e['values']['aim']=None
        unknown=measure(s,p,l,b,PARAMETERS);clip=summarize(unknown,'activity-local-interaction',10000,18000)
        self.assertIsNone(clip['value']);self.assertIsNotNone(clip['lower']);self.assertGreater(clip['upper'],clip['lower'])
        dirty=summarize(unknown,'activity-local-interaction',5000,6000);self.assertIsNone(dirty['lower'])

    def test_mirror_hand_swap_and_time_translation_preserve_activity(self):
        s,p,l,b,starts,ends=fixture(2);p['contacts'][0]['path'][-1]['point']=[1.,.2]
        a=activity(s,p,starts,ends,np.ones(len(starts),bool),PARAMETERS)
        pp=copy.deepcopy(p);pp['contacts'][0]['finger']='R.index'
        for point in pp['contacts'][0]['path']:point['point'][0]=1-point['point'][0];point['timeMs']+=10000
        pp['contacts'][0]['startMs']+=10000;pp['contacts'][0]['endMs']+=10000
        aa=activity(s,pp,starts+10000,ends+10000,np.ones(len(starts),bool),PARAMETERS);np.testing.assert_allclose(a['power'][:,0],aa['power'][:,1])


if __name__=='__main__':unittest.main()
