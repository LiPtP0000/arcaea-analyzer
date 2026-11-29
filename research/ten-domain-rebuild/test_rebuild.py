"""Mechanism, no-leakage, monotonicity and geometry invariance checks."""
import unittest
from rebuild import *
from refine import register
register()
sys.path.insert(0,str(p2.BASE))
from test_features import plan,kinds,shift,mirror

def reflected(p):
    q=copy.deepcopy(p)
    for c in q['contacts']:
        c['finger']=('R' if c['finger'][0]=='L' else 'L')+c['finger'][1:]
        for v in c['path']:v['point']=[1-v['point'][0],v['point'][1]]
    return q

def measured(p):
    p=copy.deepcopy(p);p.setdefault('measurements',{})
    m=f.measure(p,kinds(p),include_curves=True)
    curves=np.array([m['curves'][key] if key in m['curves'] else np.zeros(len(m['frameSeconds'])) for key in p2.KEYS]).T
    return geo.measure(p,kinds(p),dict(x=curves),f)

class Rebuild(unittest.TestCase):
    def test_spatial_mirror_and_translation(self):
        p=plan([(i*110,h,[.1+(i%3)*.4,.2]) for i,h in enumerate(['L.index','R.index']*20)])
        a=measured(p)['features']
        for pp in (shift(p,123456.125),reflected(p)):
            b=measured(pp)['features']
            for key in a:self.assertAlmostEqual(a[key],b[key],places=8,msg=key)

    def test_crowding_and_crossing(self):
        wide=plan([(0,'L.index',[.1,0]),(0,'R.index',[.9,0])],duration=4000)
        close=plan([(0,'L.index',[.48,0]),(0,'R.index',[.52,0])],duration=4000)
        crossed=plan([(0,'L.index',[.9,0]),(0,'R.index',[.1,0])],duration=4000)
        self.assertGreater(measured(close)['features']['tech_crowd'],measured(wide)['features']['tech_crowd'])
        self.assertGreater(measured(crossed)['features']['tech_side'],measured(wide)['features']['tech_side'])

    def test_short_multi_and_two_finger_negative_control(self):
        events=[(i*100,h,[j*.3,0]) for i in range(10) for j,h in enumerate(['L.index','R.index','L.thumb','R.thumb'])]
        m=measured(plan(events))
        self.assertGreater(m['features']['bonus_event'],0)
        self.assertLess(m['audit']['multiSeconds'],.1)
        m=measured(plan([e for e in events if e[1].endswith('.index')]))
        self.assertEqual(m['features']['bonus_event'],0)
        self.assertEqual(m['features']['bonus_dynamic'],0)

    def test_static_multi_has_no_dynamic_load(self):
        m=measured(plan([(0,h,[i*.3,0]) for i,h in enumerate(['L.index','R.index','L.thumb'])],duration=4000))
        self.assertEqual(m['features']['bonus_event'],0)
        # A single initial extra down occupies only .25s of minimum1s tail.
        self.assertLessEqual(m['features']['bonus_dynamic'],1.)

    def test_irrelevant_labels_do_not_enter_extraction(self):
        p=plan([(i*90,h,[i%2,.2]) for i,h in enumerate(['L.index','R.index']*10)])
        a=measured(p)['features'];p.update(community=99,official=-100)
        self.assertEqual(a,measured(p)['features'])

    def test_gate_training_only(self):
        x={str(i):dict(input_rate=1,occupation_two=1,burst_same_finger=1,endurance=1,rhythm=1,
             aim_pure=1,aim_transfer=1,coordination=1,coord_context=1,arc_control=1,arc_complex=1,
             tech_side=1,tech_crowd=1,tech_event=1,bonus_event=i,bonus_dynamic=i,
             visual_scroll=1,visual_occlusion=1,visual_short_lead=1) for i in range(20)}
        train=np.arange(20)<15;ids=list(x)
        a,_,state=inputs(x,ids,train,'full-medium')
        for i in range(15,20):x[str(i)]['bonus_event']=1e9
        b,_,other=inputs(x,ids,train,'full-medium')
        self.assertEqual(state,other);self.assertEqual(a[:15],b[:15])

    def test_all_saved_models_monotone_and_accounted(self):
        features=s.read(OUT/'features.json');rows,_=setup();ids=[r['id'] for r in rows]
        for path in (OUT/'cv').glob('*/*.json'):
            rec=s.read(path);b=rec['model']
            self.assertGreaterEqual(min(b['parameters'][1:]),-1e-9)
            c=np.array(rec['contributions']);self.assertLess(np.max(abs(c.sum(1)+rec['intercepts']-np.array(rec['predictions']))),1e-8)
            # Monotone coordinate perturbations in declared fitted feature space.
            a=np.ones((1,len(b['features'])));original=float((ind.design(a,b)@np.array(b['parameters']))[0])
            for j in range(a.shape[1]):
                aa=a.copy();aa[0,j]*=1.01
                self.assertGreaterEqual(float((ind.design(aa,b)@np.array(b['parameters']))[0]),original-1e-10)

    def test_b_feature_names_cannot_define_aff_index(self):
        path=next((OUT/'cv').glob('*/*.json'));b=s.read(path)['model']
        x={key:1. for key in b['features']}
        self.assertIsNone(point_details(x,b)['affIndependentDemandIndex'])
        self.assertEqual(point_details(x,b,frozen_aff_index=.7)['affIndependentDemandIndex'],.7)
        changed=dict(b,parameters=[p*1.2 for p in b['parameters']])
        self.assertEqual(point_details(x,changed,frozen_aff_index=.7)['affIndependentDemandIndex'],.7)
if __name__=='__main__':unittest.main()
