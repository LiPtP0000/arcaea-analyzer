"""Physical, numerical, leakage and complete saved-artifact acceptance audits."""
import unittest
from common import *
from model import aggregate,design,forward,predict,point_details,objective_state,linear_fit
from run import transformed,features_for
from local_physics import positions,spatial,peak
from p6_report import all_names,support,masks,statistics
sys.path.insert(0,str(r.p2.BASE))
from test_features import plan,kinds,shift,mirror

class P6(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows,cls.parent=setup();cls.ids=[q['id'] for q in cls.rows];cls.features=s.read(P5/'features.json');cls.variants=s.read(OUT/'physical-features.json')

    def test_lp_origin_smooth_monotone_and_gradient(self):
        rng=np.random.default_rng(617);c=rng.uniform(.001,4,(12,8))
        for p in (1.,1.15,1.3,1.5,1.75,2.):
            for alpha in (.5,.75,1.):
                value,grad=aggregate(c,p,alpha);zero,zgrad=aggregate(np.zeros_like(c),p,alpha)
                np.testing.assert_allclose(zero,0,atol=1e-14);self.assertTrue(np.isfinite(zgrad).all());self.assertTrue((grad>=0).all())
                for j in range(8):
                    bump=np.zeros_like(c);bump[:,j]=1e-6
                    num=(aggregate(c+bump,p,alpha)[0]-aggregate(c-bump,p,alpha)[0])/2e-6
                    np.testing.assert_allclose(num,grad[:,j],atol=1e-8)
        # Nonhomogeneity is material: Euler must retain the epsilon correction.
        value,grad=aggregate(c,2,1);self.assertGreater(np.max(abs(value-(c*grad).sum(1))),1e-5)

    def test_geometry_static_crossing_reflection_translation(self):
        pp=plan([(0,'L.index',[.9,.2]),(0,'R.index',[.1,.2])],duration=4000)
        # The legacy fixture aliases its two knot point lists; real JSON does
        # not. Detach before mirroring so each coordinate is reflected once.
        pp=json.loads(json.dumps(pp))
        original=None
        for q in (pp,mirror(pp),shift(pp,123456.25)):
            d=f.canonical(q,kinds(q));tt=np.arange(125000,4000000,250000)
            value=spatial(positions(d,tt),len(tt))
            if original is None:original=value
            else:np.testing.assert_allclose(value,original,atol=1e-12)
        self.assertGreater(original.mean(),0)

    def test_climax_contiguity_and_fixed_duration(self):
        seconds=np.full(160,.25);contiguous=np.zeros(160);contiguous[40:80]=8
        fragmented=np.tile([8.,0.,0.,0.],40)
        # Same total action mass; only the contiguous10s window retains full load.
        self.assertEqual(contiguous.sum(),fragmented.sum())
        self.assertGreater(peak(contiguous,seconds,10)['value'],peak(fragmented,seconds,10)['value'])
        self.assertEqual(peak(np.ones(8),np.full(8,.25),10)['value'],0)

    def test_physical_discounts_bounded_and_no_new_axis(self):
        for cid in self.ids:
            original=self.features[cid]
            for name in ('B2-rate','B2-hybrid'):
                for key,value in self.variants[name][cid].items():
                    self.assertGreaterEqual(value,.2*original[key]-2e-9)
                    self.assertLessEqual(value,original[key]+2e-9)
            for name,gamma in [('B1-g10-rate',.1),('B1-g20-rate',.2),('B1-g20-hybrid',.2)]:
                for key,value in self.variants[name][cid].items():
                    reference=self.variants['B0-short-window'][cid][key]
                    self.assertGreaterEqual(value,gamma*reference-2e-9)
                    self.assertLessEqual(value,reference+2e-9)
            self.assertLessEqual(self.variants['C-climax12'][cid]['burst_climax'],2*self.variants['C-climax8'][cid]['burst_climax']+1e-9)

    def test_gate_train_only_and_batch_invariance(self):
        train=s.folds(self.rows,0)!=0;ids=self.ids
        ff,m,state=transformed(self.features,ids,train)
        changed=copy.deepcopy(self.features)
        for cid,t in zip(ids,train):
            if not t:
                for key in changed[cid]:changed[cid][key]=1e8
        other,_,os=transformed(changed,ids,train)
        self.assertEqual(state,os);self.assertEqual([x for x,t in zip(ff,train) if t],[x for x,t in zip(other,train) if t])
        b=s.read(OUT/'cv/A1-p1.50/0-0.json')['model'];test=np.flatnonzero(~train)
        small=predict([ff[test[0]]],b,b['p6Specification']);batch=predict([ff[i] for i in test],b,b['p6Specification'])
        self.assertAlmostEqual(small['predictions'][0],batch['predictions'][0],places=11)
        point=point_details(ff[test[0]],b,frozen_aff_index=.7)
        self.assertEqual(point['affIndependentDemandIndex'],.7)
        b2=copy.deepcopy(b);b2['parameters']=[a*1.1 for a in b2['parameters']]
        self.assertEqual(point_details(ff[test[0]],b2,frozen_aff_index=.7)['affIndependentDemandIndex'],.7)
        self.assertIsNone(point_details(ff[test[0]],b)['affIndependentDemandIndex'])
        inside=s.read(OUT/'cv/A3-nontrivial-density-inside/0-0.json')['model']
        layout=point_details(ff[test[0]],inside)
        self.assertIn('density',layout['aggregatedDomains']);self.assertEqual(set(layout['externalRaw']),{'bonus'})
        self.assertEqual(set(layout['radarRaw']),set(RADAR))
        zero=copy.deepcopy(b);zero['parameters']=[0.]*len(b['parameters'])
        empty=point_details(ff[test[0]],zero);self.assertAlmostEqual(empty['estimate'],0.,places=14)
        self.assertTrue(all(v is None for v in empty['marginalShares'].values()))

    def test_full_objective_and_endpoint_jacobians(self):
        rec=s.read(OUT/'cv/A1-p1.50/0-0.json');b=rec['model'];train=np.array([cid in rec['trainIds'] for cid in self.ids]);ff,_,_=transformed(self.features,self.ids,train)
        loss,con,cjac=objective_state([x for x,t in zip(ff,train) if t],[q for q,t in zip(self.rows,train) if t],b,b['p6Specification'])
        beta=np.maximum(np.array(b['parameters']),.001);analytical=loss(beta)[1];cj=cjac(beta)
        for j in range(len(beta)):
            h=np.zeros(len(beta));h[j]=1e-6
            self.assertAlmostEqual((loss(beta+h)[0]-loss(beta-h)[0])/2e-6,analytical[j],places=7)
            np.testing.assert_allclose((con(beta+h)-con(beta-h))/2e-6,cj[:,j],atol=1e-7)

    def check_preprocessing(self,b,ff,train):
        raw=ind.matrix([q for q,t in zip(ff,train) if t],b['features'])
        scale=np.array([max(.01,float(np.quantile(c[c>0],.9))) if np.any(c>0) else 1. for c in raw.T])
        np.testing.assert_allclose(b['scale'],scale,atol=1e-12)
        knots=np.log1p(np.maximum(.01,np.quantile(raw,.75,axis=0)))/np.log1p(scale)
        np.testing.assert_allclose(b['knots'],knots,atol=1e-12)

    def test_every_outer_fold_complete_grouped_preprocessing_and_accounting(self):
        count=0;certs=[]
        forbidden={'bonus_dynamic_component','bonus_dynamic','coord_kinematic_decouple','coord_role_split','coord_role_split_intensity','rhythm_jump','rhythm_syncopation'}
        for name in all_names():
            if name in ('P2','P5'):continue
            bundle=s.read(OUT/(name+'.json'));paths=sorted((OUT/'cv'/name).glob('*.json'));self.assertEqual(len(paths),24)
            spec=bundle['spec'];values=features_for(self.features,spec,self.variants)
            for path in paths:
                count+=1;rec=s.read(path);b=rec['model'];train=np.array([cid in rec['trainIds'] for cid in self.ids]);ff,mapping,state=transformed(values,self.ids,train)
                self.assertEqual(state,rec['state']);self.assertEqual(mapping,b['groupMapping']);self.check_preprocessing(b,ff,train)
                self.assertFalse(set(b['features'])&forbidden);self.assertGreaterEqual(min(b['parameters'][1:]),-1e-9)
                self.assertFalse({q['group'] for q,t in zip(self.rows,train) if t}&{q['group'] for q,t in zip(self.rows,train) if not t})
                geometry=b['p6Specification'];actual=predict([q for q,t in zip(ff,train) if not t],b,geometry)
                for k in ('predictions','contributions','euler','eulerCorrection'):np.testing.assert_allclose(actual[k],rec[k],atol=1e-9)
                np.testing.assert_allclose(np.array(rec['euler']).sum(1)+rec['intercepts']+np.array(rec['eulerCorrection']),rec['predictions'],atol=1e-9)
                # Declared coordinate-space monotonicity, including tiny axes.
                sample={key:1. for key in b['features']};pp=point_details(sample,b)
                for key in b['features']:
                    perturbed=dict(sample);perturbed[key]+=.001
                    self.assertGreaterEqual(point_details(perturbed,b)['estimate'],pp['estimate']-1e-10)
                if 'p6Optimizer' in b:
                    certificate=b['p6Optimizer']['certificate'];self.assertLess(certificate['stationarity'],3e-5);self.assertLess(certificate['primalViolation'],1e-7)
                    if len(b['p6Optimizer']['trials'])>1:self.assertTrue(b['p6Optimizer']['multistartConsistent'])
                    certs.append(dict(variant=name,fold=path.stem,**certificate))
        write('outer-artifact-audit.json',dict(folds=count,optimizerCertificates=certs,passed=True))

    def test_all_inner_splits_exclude_outer_tests_and_refit_scales(self):
        count=0
        for path in sorted((OUT/'inner').glob('*.json')):
            rec=s.read(path);seed,fold,infold=map(int,path.stem.split('-')[:3]);outer=s.folds(self.rows,seed)!=fold
            allowed={cid for cid,t in zip(self.ids,outer) if t};trainids=set(rec['trainIds']);testids=set(rec['testIds'])
            self.assertEqual(trainids|testids,allowed);self.assertFalse(trainids&testids)
            selected=[q for q in self.rows if q['id'] in allowed];ii=[q['id'] for q in selected];train=np.array([cid in trainids for cid in ii]);ff,_,state=transformed(self.features,ii,train)
            self.assertEqual(state,rec['state']);self.check_preprocessing(rec['model'],ff,train)
            self.assertFalse({q['group'] for q in selected if q['id'] in trainids}&{q['group'] for q in selected if q['id'] in testids})
            count+=1
        self.assertGreaterEqual(count,24*3*14)
        write('inner-artifact-audit.json',dict(folds=count,passed=True))

    def test_p1_is_exact_p5_and_firewall_outputs(self):
        base=s.read(OUT/'P5.json');p1=s.read(OUT/'A1-p1.00.json')
        np.testing.assert_allclose(base['pred'],p1['pred'],atol=1e-10)
        panel=s.read(OUT/'metrics.json')['metrics'];self.assertGreaterEqual(len(panel),28)
        for name,metric in panel.items():
            self.assertEqual(set(metric),set(['communityMAE','communityRMSE','communitySpearman','highBias','extremeCount','p90','p95','officialMAE','officialRMSE']))
            for k,value in metric.items():
                self.assertEqual(len(value['vsP5']['ci95']),2);self.assertEqual(len(value['vsP2']['ci95']),2)
        self.assertEqual(panel['P5']['extremeCount']['value'],14)

if __name__=='__main__':unittest.main()
