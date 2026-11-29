"""Mechanism controls and saved-fold leakage/accounting audit."""
import unittest,copy
from pruned import *
COORD=p4.COORD;RHYTHM=p4.RHYTHM;ph=p4.ph;setup=p4.setup;clock_for=p4.clock_for
VARIANTS.update(s.read(OUT/"variants.json"));configure()
sys.path.insert(0,str(r.p2.BASE))
from test_features import plan,kinds,shift,mirror

def measure(p):return ph.measure(p,kinds(p),f)

class Physical(unittest.TestCase):
    def test_single_short_contact(self):
        x=measure(plan([(0,'L.index',[.2,0])]))
        self.assertTrue(all(np.isfinite(v) and v>=0 for v in x.values()))
        self.assertEqual(x['coord_role_split'],0)

    def test_saved_physical_features_match_extractor(self):
        rows,_=setup();features=s.read(OUT/'features.json')
        for cid in ['aethercrest:future','tasogare:eternal','worldender:beyond']:
            p,source=s.plan_source(cid);kk={o['id']:o['kind'] for o in source['objects']}
            x=ph.measure(p,kk,f,clock_for(cid,min(c['startMs'] for c in p['contacts'])))
            for key,value in x.items():self.assertAlmostEqual(value,features[cid][key],places=9,msg=cid+' '+key)
            self.assertAlmostEqual(intensity.measure(p,kk,f),features[cid]['coord_role_split_intensity'],places=9)

    def test_regular_alternation_and_uniform_rhythm(self):
        p=plan([(i*100,h,[.2 if h[0]=='L' else .8,0]) for i,h in enumerate(['L.index','R.index']*30)])
        x=measure(p)
        for k in COORD+RHYTHM:self.assertAlmostEqual(x[k],0.,places=10,msg=k)

    def test_uniform_accented_subdivisions_have_no_false_syncopation(self):
        times=np.arange(64)*100000
        clock=lambda t:t/400000
        self.assertEqual(ph.rhythm(times,[True]*len(times),clock)['rhythm_syncopation'],0)
        accents=[i%4==2 for i in range(len(times))]
        self.assertGreater(ph.rhythm(times,accents,clock)['rhythm_syncopation'],0)

    def test_irregular_phrase_rhythm_and_rest_reset(self):
        uniform=np.arange(30)*100000
        a=ph.rhythm(uniform,[False]*30)
        irregular=np.cumsum([0]+[100000,200000,150000,50000,100000,100000]*5)
        b=ph.rhythm(irregular,[True]*len(irregular))
        self.assertEqual(a['rhythm_jump'],0);self.assertEqual(a['rhythm_entropy'],0)
        self.assertGreater(b['rhythm_jump'],0);self.assertGreater(b['rhythm_entropy'],0)
        rest=np.r_[uniform,uniform+10000000]
        self.assertEqual(ph.rhythm(rest,[False]*len(rest))['rhythm_jump'],0)

    def test_mirror_time_shift_and_label_independence(self):
        p=plan([(i*83,h,[.1+(i%3)*.3,.2]) for i,h in enumerate(['L.index','R.index']*15)])
        a=measure(p)
        for q in [mirror(p),shift(p,123456.125),dict(p,official=100,community=-1)]:
            for k,v in measure(q).items():self.assertAlmostEqual(a[k],v,places=7,msg=k)

    def test_heterogeneous_hold_and_tap(self):
        p=plan([(0,'L.index',[.2,0])]+[(100+i*100,'R.index',[.8,0]) for i in range(30)])
        p['contacts'][0]['endMs']=4000;p['contacts'][0]['path'][-1]['timeMs']=4000
        kk=kinds(p);kk['s0']='hold'
        a=ph.measure(p,kk,f);self.assertGreater(a['coord_role_split'],0)
        q=plan([(i*100,'R.index',[.8,0]) for i in range(30)])
        self.assertEqual(measure(q)['coord_role_split'],0)

    def test_mirror_motion_neutral_and_asymmetry_positive(self):
        p=plan([(0,'L.index',[.2,0]),(0,'R.index',[.8,0])],duration=4000)
        p['contacts'][0]['path'][-1]['point']=[.4,0]
        p['contacts'][1]['path'][-1]['point']=[.6,0]
        self.assertAlmostEqual(measure(p)['coord_kinematic_decouple'],0,places=9)
        p['contacts'][1]['path'][-1]['point']=[.8,.4]
        self.assertGreater(measure(p)['coord_kinematic_decouple'],0)

    def test_bonus_training_only_and_batch_invariance(self):
        rows,_=setup();features=s.read(OUT/'features.json');ids=[q['id'] for q in rows]
        train=np.arange(len(ids))<500
        a,mapping,state=inputs(features,ids,train,'unregularized')
        changed=copy.deepcopy(features)
        for cid in ids[500:]:
            changed[cid]['bonus_event']=1e9;changed[cid]['bonus_dynamic']=1e9
        b,_,other=inputs(changed,ids,train,'unregularized')
        self.assertEqual(state,other);self.assertEqual(a[:500],b[:500])
        smallids=ids[:500]+ids[505:506]
        small,_,smallstate=inputs(features,smallids,np.r_[np.ones(500,bool),False],'unregularized')
        self.assertEqual(state,smallstate);self.assertEqual(a[505],small[-1])

    def test_arc_turns_without_opposite_hand_counting(self):
        p=plan([(0,'L.index',[0,.2])],duration=4000)
        p['contacts'][0]['path'][-1]['point']=[1,.2]
        p['report']['timelineAudit']['dye']=[dict(kind='acquire',contact='c0',color=0,timeMs=0)]
        kk={'s0':'arc'};a=ph.measure(p,kk,f)['arc_fixed']
        q=copy.deepcopy(p)
        q['contacts'][0]['path']=[dict(timeMs=0,point=[0,.2]),dict(timeMs=2000,point=[.5,.2]),dict(timeMs=4000,point=[0,.2])]
        self.assertGreater(ph.measure(q,kk,f)['arc_fixed'],a)
        taps=plan([(i*100,'R.index',[.8,0]) for i in range(1,30)])
        for c in taps['contacts']:c['id']='other'+c['id']
        for h in taps['report']['judgmentHits']:
            h['contact']='other'+h['contact'];h['source']='other'+h['source'];kk[h['source']]='tap'
        for h in taps['report']['timelineAudit']['physicalInputConsumptions']:h['contact']='other'+h['contact']
        p['contacts']+=taps['contacts'];p['report']['judgmentHits']+=taps['report']['judgmentHits']
        p['report']['timelineAudit']['physicalInputConsumptions']+=taps['report']['timelineAudit']['physicalInputConsumptions']
        self.assertAlmostEqual(ph.measure(p,kk,f)['arc_fixed'],a,places=12)

    def test_intensity_rate_motion_and_invariance(self):
        def case(spacing,moving=False):
            p=plan([(0,'L.index',[.2,0])]+[(100+i*spacing,'R.index',[.3+(i%2)*.5,0]) for i in range(int(3000/spacing))])
            p['contacts'][0]['endMs']=4000;p['contacts'][0]['path'][-1]['timeMs']=4000
            if moving:p['contacts'][0]['path'][-1]['point']=[.8,.7]
            kk=kinds(p);kk['s0']='hold'
            if moving:
                kk['s0']='arc';p['report']['timelineAudit']['dye']=[dict(kind='acquire',contact='c0',color=0,timeMs=0)]
            return p,kk
        slow,kk=case(500);fast,fk=case(100);moving,mk=case(100,True)
        a=intensity.measure(slow,kk,f);b=intensity.measure(fast,fk,f)
        self.assertGreater(b,a);self.assertGreater(intensity.measure(moving,mk,f),b)
        self.assertAlmostEqual(intensity.measure(mirror(fast),fk,f),b,places=7)
        self.assertAlmostEqual(intensity.measure(shift(fast,12345),fk,f),b,places=7)
        for q in [dict(fast,community=-99,official=99)]:self.assertEqual(intensity.measure(q,fk,f),b)
        single=plan([(0,'R.index',[.2,0])]);self.assertEqual(intensity.measure(single,kinds(single),f),0)

    def test_saved_folds_training_only_scales_and_accounting(self):
        rows,parent=setup();features=s.read(OUT/'features.json');ids=[q['id'] for q in rows]
        paths=list((OUT/'cv').glob('*/*.json'));self.assertEqual(len(paths),24*len(VARIANTS))
        for path in paths:
            name=path.parent.name;rec=s.read(path);b=rec['model'];train=np.array([cid in rec['trainIds'] for cid in ids])
            ff,mapping,state=inputs(features,ids,train,name)
            self.assertEqual(state,rec['state'])
            self.assertFalse({q['group'] for q,t in zip(rows,train) if t}&{q['group'] for q,t in zip(rows,train) if not t})
            xx=[x for x,t in zip(ff,train) if t]
            # Refit normalization from training rows only, independent of OOF.
            raw=ind.matrix(xx,b['features'])
            expected=np.array([max(.01,float(np.quantile(col[col>0],.9))) if np.any(col>0) else 1. for col in raw.T])
            np.testing.assert_allclose(b['scale'],expected,atol=1e-12)
            knots=np.log1p(np.maximum(.01,np.quantile(raw,.75,axis=0)))/np.log1p(expected)
            np.testing.assert_allclose(b['knots'],knots,atol=1e-12)
            aa,cc=r.grouped([x for x,t in zip(ff,train) if not t],b)
            np.testing.assert_allclose(aa,rec['contributions'],atol=1e-10)
            np.testing.assert_allclose(aa.sum(1)+cc,rec['predictions'],atol=1e-9)
            self.assertGreaterEqual(min(b['parameters'][1:]),-1e-9)
            origin=np.ones((1,len(b['features'])));perturbed=np.repeat(origin,len(b['features']),axis=0)
            perturbed[np.arange(len(b['features'])),np.arange(len(b['features']))]+=1e-3
            self.assertTrue(np.all(ind.design(perturbed,b)@b['parameters']>=float((ind.design(origin,b)@b['parameters'])[0])-1e-10))
            x={k:1. for k in b['features']};self.assertIsNone(r.point_details(x,b)['affIndependentDemandIndex'])
            self.assertEqual(r.point_details(x,b,frozen_aff_index=.7)['affIndependentDemandIndex'],.7)

if __name__=='__main__':
    r.OUT=OUT;r.VARIANTS.update(VARIANTS);r.inputs=inputs
    unittest.main()
