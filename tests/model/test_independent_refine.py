"""Local evidence reliability and training-only endpoint constraints."""
import copy
from pathlib import Path
import unittest
import sys
import json
import tempfile
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
import numpy as np
from arcaea.demands.local_evidence import local_support,measure_local,clip
from arcaea.demands.independent import DEFAULTS,measure,quality
from arcaea.model.independent_refine import fit_balanced
from arcaea.model.independent import predict
from tests.model.test_independent import fixture


def replay(count=80):
    source,plan,text=fixture(count=count)
    source['judgments']=[]
    for i,(o,hit) in enumerate(zip(source['objects'],plan['report']['judgmentHits'])):
        hit['judgment']='judge-'+str(i);source['judgments'].append(dict(id=hit['judgment'],source=o['id'],timeMs=o['timeMs'],deadlineMs=o['timeMs']+25,contactWindows=[[o['timeMs']-25,o['timeMs']+25]]))
    base=measure(source,plan,text,quality({},plan));return source,plan,base


class LocalSupportTests(unittest.TestCase):
    def test_local_missing_hit_is_not_hidden_by_global_report_claim(self):
        source,plan,base=replay();del plan['report']['judgmentHits'][40]
        support=local_support(source,plan,base['evidence']);t=np.asarray([e['startMs'] for e in base['evidence']])
        self.assertFalse(support['mask'][np.argmin(abs(t-10000))]);self.assertTrue(support['mask'][0])
        self.assertTrue(any(d['reason']=='missing-or-inconsistent-source-hit' for d in support['dirty']))

    def test_point_ambiguity_and_shifted_aff_times(self):
        source,plan,base=replay();plan['report']['timelineAudit']['ambiguities']=[dict(timeMs=10000,kind='simultaneous-color-priority')]
        a=local_support(source,plan,base['evidence'])['mask'];source['timeOriginMs']=12345
        for e in base['evidence']:e['startMs']+=12345;e['endMs']+=12345
        b=local_support(source,plan,base['evidence'])['mask'];np.testing.assert_array_equal(a,b)
        self.assertTrue(a[0]);self.assertFalse(a[40])

    def test_risk_is_separate_from_missing_and_unlocated_error_is_unknown(self):
        source,plan,base=replay();plan['report']['warnings']=[dict(startMs=10000,endMs=10001,rule='T002')]
        support=local_support(source,plan,base['evidence']);self.assertTrue(support['mask'].all());self.assertGreater(support['risks'].sum(),0)
        plan['report']['sourceIssues']=[dict(reason='Unlocated unsupported semantics')]
        self.assertFalse(local_support(source,plan,base['evidence'])['mask'].any())

    def test_local_recovery_does_not_invent_known_fatigue_history(self):
        source,plan,base=replay();plan['report']['issues']=[dict(startMs=6000,endMs=6001,rule='E001')]
        local=measure_local(source,plan,base,DEFAULTS);late=local['evidence'][-2]
        self.assertIsNotNone(late['values']['aim']);self.assertIsNone(late['values']['endurance'])
        unknown=clip(local,dict(startMs=5000,endMs=7000),'aim',DEFAULTS);self.assertIsNone(unknown['value'])
        known=clip(local,dict(startMs=12000,endMs=18000),'aim',DEFAULTS);self.assertIsNotNone(known['value'])

    def test_supported_measurements_match_full_replay_measurements(self):
        source,plan,base=replay();local=measure_local(source,plan,base,DEFAULTS)
        for a,b in zip(base['evidence'],local['evidence']):
            for axis in b['values']:self.assertAlmostEqual(a['values'][axis],b['values'][axis],places=10)
        self.assertTrue(all(s['wholeChartObserved'] for s in local['summary'].values()))


class HeldoutIsolationTests(unittest.TestCase):
    def test_preparation_excludes_final_rows_and_dataset_refuses_them(self):
        from arcaea.model.independent_refine import prepare,dataset
        with tempfile.TemporaryDirectory() as temp:
            parent=Path(temp)/'parent';directory=Path(temp)/'development';parent.mkdir()
            original=dict(featureVersion='fixture',formulas={},rows=[dict(id='train',split='train',input='a'),dict(id='valid',split='validation',input='b'),dict(id='final',split='heldout',input='must-not-read')])
            def load(path):return original if Path(path).name=='contract.json' else dict(modelVersion='fixture')
            with patch('arcaea.model.independent_refine.read',side_effect=load),patch('arcaea.model.independent_refine.protections',return_value={}):prepare(directory,parent)
            contract=json.loads((directory/'contract.json').read_text());self.assertEqual([r['id'] for r in contract['rows']],['train','valid'])
            contract['rows']=[dict(id='final',split='heldout',frozenInput='must-not-read')]
            with patch('arcaea.model.independent_refine.read',return_value=contract) as reader:
                with self.assertRaises(ValueError):dataset(directory)
                self.assertEqual(reader.call_count,1)



class AimGeometryTests(unittest.TestCase):
    def test_target_overlap_is_zero_without_erasing_required_vertical_travel(self):
        from arcaea.demands.aim_witness import region,entry_load,SPEC
        target=dict(kind='tap',point=[.1,0.])
        bounds=region(target,0,SPEC)
        self.assertEqual(entry_load([0.,0.],bounds,.2,SPEC)['value'],0.)
        vertical=entry_load([.1,1.],bounds,.2,SPEC)
        self.assertGreater(vertical['movement'],0);self.assertEqual(vertical['precision'],0)
        self.assertGreater(vertical['value'],0)

    def test_same_time_precision_displacement_and_mirror(self):
        from arcaea.demands.aim_witness import region,entry_load,SPEC
        target=dict(kind='sky',point=[1.,.4],width=1.)
        wide=entry_load([0.,0.],region(target,0,SPEC),.2,SPEC)
        target['width']=.5;narrow=entry_load([0.,0.],region(target,0,SPEC),.2,SPEC)
        self.assertGreater(narrow['value'],wide['value'])
        doubled=entry_load([0.,0.],region(target,0,SPEC),.4,SPEC)
        self.assertAlmostEqual(narrow['value']/2,doubled['value'])
        mirrored=dict(target,point=[0.,.4])
        self.assertAlmostEqual(narrow['value'],entry_load([1.,0.],region(mirrored,0,SPEC),.2,SPEC)['value'])

    def test_post_tail_moving_arc_is_unknown_not_a_clamped_target(self):
        from arcaea.demands.aim_witness import region,SPEC
        arc=dict(kind='arc',timeMs=0,endMs=1000,geometry=dict(x0=0.,x1=1.,y0=0.,y1=1.,curve='s'))
        self.assertIsNone(region(arc,1100,SPEC));self.assertIsNotNone(region(arc,500,SPEC))



class CoordinationGeometryTests(unittest.TestCase):
    def plan(self):
        def c(name,finger,a,b,points):return dict(id=name,finger=finger,startMs=a,endMs=b,path=[dict(timeMs=t,point=p) for t,p in points])
        return dict(contacts=[c('left','L.index',0,2000,[(0,[1.,.4]),(1000,[0.,.4]),(2000,[0.,.4])]),
            c('right','R.index',1000,1020,[(1000,[.8,.4]),(1020,[.8,.4])])])

    def test_current_time_corrects_false_crossing_and_is_path_subdivision_invariant(self):
        from arcaea.demands.coordination_witness import series,PARAMETERS
        plan=self.plan();starts=np.arange(0,2000,250);ends=starts+250
        old=series(plan,starts,ends,PARAMETERS,'contact-start');new=series(plan,starts,ends,PARAMETERS,'current-time')
        self.assertGreater(old['events'][0]['value'],0);self.assertEqual(new['events'][0]['value'],0)
        subdivided=copy.deepcopy(plan);subdivided['contacts'][0]['path'].insert(1,dict(timeMs=500,point=[.5,.4]))
        np.testing.assert_allclose(new['values'],series(subdivided,starts,ends,PARAMETERS,'current-time')['values'])

    def test_release_uses_endpoint_and_long_rest_excludes_event(self):
        from arcaea.demands.coordination_witness import series,PARAMETERS
        plan=self.plan();plan['contacts'][0]['endMs']=900;plan['contacts'][0]['path']=[dict(timeMs=0,point=[1.,.4]),dict(timeMs=900,point=[0.,.4])]
        result=series(plan,[0,1000],[1000,2000],PARAMETERS,'current-time')
        self.assertEqual(result['events'][0]['value'],0);self.assertTrue(result['events'][0]['otherContactAlreadyReleased'])
        plan['contacts'][0]['endMs']=600
        self.assertFalse(series(plan,[0,1000],[1000,2000],PARAMETERS,'current-time')['events'])

    def test_mirror_hand_swap_preserves_geometry(self):
        from arcaea.demands.coordination_witness import series,PARAMETERS
        plan=self.plan();mirror=copy.deepcopy(plan)
        for c in mirror['contacts']:
            c['finger']=('R.' if c['finger'].startswith('L.') else 'L.')+c['finger'].split('.')[1]
            for p in c['path']:p['point'][0]=1-p['point'][0]
        a=series(plan,[0,1000],[1000,2000],PARAMETERS,'current-time');b=series(mirror,[0,1000],[1000,2000],PARAMETERS,'current-time')
        np.testing.assert_allclose(a['values'],b['values'])

    def test_geometry_repair_does_not_claim_to_fix_independent_motion_duplication(self):
        from arcaea.demands.coordination_witness import series,PARAMETERS
        plan=self.plan();plan['contacts'][0]['path']=[dict(timeMs=0,point=[.2,.4]),dict(timeMs=2000,point=[0.,.4])]
        right=plan['contacts'][1];right.update(startMs=0,endMs=2000,path=[dict(timeMs=0,point=[.8,.4]),dict(timeMs=2000,point=[1.,.4])])
        result=series(plan,[0,1000],[1000,2000],PARAMETERS,'current-time')
        self.assertTrue((result['continuous']>0).all())


class SupportedBurstTests(unittest.TestCase):
    def data(self,times,hands=None,kind='tap'):
        objects=[];contacts=[];hits=[]
        for i,t in enumerate(times):
            source='s'+str(i);contact='c'+str(i);objects.append(dict(id=source,kind=kind))
            contacts.append(dict(id=contact,finger=('L.' if hands is None or hands[i]==0 else 'R.')+'index',startMs=t,pressSource=source if kind=='tap' else None))
            hits.append(dict(source=source,contact=contact,timeMs=t))
        return dict(objects=objects),dict(contacts=contacts,report=dict(judgmentHits=hits))

    def values(self,times,hands=None,kind='tap'):
        from arcaea.demands.burst_witness import opportunities,PARAMETERS
        s,p=self.data(times,hands,kind);return opportunities(s,p,'packet-press-supported-opportunity',PARAMETERS)[0]

    def test_real_zero_and_partial_support_without_rest_dilution(self):
        self.assertEqual(self.values([0])[0]['value'],0)
        self.assertTrue(all(e['value']==0 for e in self.values([0,250,500,750])))
        short=self.values([0,100]);long=self.values([0,100,200,300])
        self.assertGreater(short[0]['value'],0);self.assertGreater(long[0]['value'],short[0]['value'])
        from arcaea.demands.independent import tail
        self.assertLess(tail([e['value'] for e in short],np.ones(2),.2,8.),short[0]['value'])
        np.testing.assert_allclose([e['value'] for e in self.values([0,100,200,3000])[:3]],[e['value'] for e in self.values([0,100,200])])

    def test_same_density_different_hand_distribution_and_mirror(self):
        times=list(range(0,1000,100));one=self.values(times);balanced=self.values(times,[i%2 for i in range(len(times))])
        self.assertGreater(np.mean([e['value'] for e in one]),np.mean([e['value'] for e in balanced]))
        mirror=self.values(times,[1]*len(times));np.testing.assert_allclose([e['value'] for e in one],[e['value'] for e in mirror])

    def test_source_control_splitting_does_not_manufacture_presses(self):
        self.assertFalse(self.values([0,50,100,150,200],kind='arc'))
        self.assertFalse(self.values([0,50,100,150,200],kind='hold'))

    def test_simultaneous_same_hand_multifinger_packet_is_one_activation(self):
        from arcaea.demands.burst_witness import opportunities,PARAMETERS
        s,p=self.data([0,0,100,100]);p['contacts'][1]['finger']='L.middle';p['contacts'][3]['finger']='L.middle'
        events,missing=opportunities(s,p,'packet-press-supported-opportunity',PARAMETERS)
        self.assertFalse(missing);self.assertEqual(len(events),2);self.assertEqual(len(events[0]['contactIds']),2)
        self.assertAlmostEqual(events[0]['value'],self.values([0,100])[0]['value'])

    def test_missing_press_provenance_stays_unknown(self):
        from arcaea.demands.burst_witness import measure,PARAMETERS
        s,p=self.data([0,100,200,300]);p['contacts'][1]['pressSource']=None
        local=dict(evidence=[dict(startMs=i,endMs=i+250,values=dict(burst=0)) for i in range(0,4000,250)])
        result=measure(s,p,local,'packet-press-supported-opportunity',PARAMETERS,DEFAULTS)
        self.assertIsNone(result['whole']['value']);self.assertTrue(result['missingPressProvenance'])

    def test_time_shift_order_and_same_density_duration(self):
        from arcaea.demands.burst_witness import opportunities,PARAMETERS
        a=self.values(list(range(0,2000,100)));b=self.values(list(range(10000,14000,100)))
        self.assertAlmostEqual(max(e['value'] for e in a),max(e['value'] for e in b))
        from arcaea.demands.independent import tail
        self.assertAlmostEqual(tail([e['value'] for e in a],np.ones(len(a)),.2,8.),tail([e['value'] for e in b],np.ones(len(b)),.2,8.))
        s,p=self.data(list(range(10000,12000,100)));p['contacts'].reverse();p['report']['judgmentHits'].reverse()
        c,_=opportunities(s,p,'packet-press-supported-opportunity',PARAMETERS)
        np.testing.assert_allclose([e['value'] for e in a],[e['value'] for e in c])


class EndpointFitTests(unittest.TestCase):
    def data(self):
        features=[dict(density=(i+1)/10) for i in range(60)];rows=[]
        for i in range(60):
            y=7+(i+1)/10;rows.append(dict(official=y,community=y if y>=9 else None,quality=dict(executionWeight=.75)))
        return features,rows

    def test_endpoint_constraints_are_training_statistics_not_features(self):
        features,rows=self.data();train=np.arange(60)%5!=0
        b=fit_balanced(features,rows,train,['density'],{},endpoint_bound=.1)
        self.assertTrue(all(abs(v['trainingBias'])<=.1000001 for v in b['endpointConstraints']))
        changed=copy.deepcopy(rows)
        for i,u in enumerate(train):
            if not u:changed[i]['official']=999;changed[i]['community']=-999
        c=fit_balanced(features,changed,train,['density'],{},endpoint_bound=.1)
        np.testing.assert_allclose(b['parameters'],c['parameters'],atol=1e-9)
        np.testing.assert_allclose(predict(features,b),predict(features,c),atol=1e-9)

    def test_convex_combination_stays_monotone_and_convex_in_log_units(self):
        features,rows=self.data();b=fit_balanced(features,rows,np.ones(60,bool),['density'],{},kind='convex-spline')
        z=np.linspace(0,2,50);values=[dict(density=np.expm1(v*np.log1p(b['scale'][0]))) for v in z];p=predict(values,b)
        self.assertTrue((np.diff(p)>=-1e-10).all());self.assertTrue((np.diff(p,2)>=-1e-10).all())

    def test_fixed_base_burst_stage_preserves_other_axis_ratios_and_flattens_exactly(self):
        from arcaea.model.burst_study import fit_stage
        from arcaea.model.independent import design,matrix
        features,rows=self.data()
        for i,f in enumerate(features):f['burst']=(i%7)**2/10
        train=np.arange(60)%5!=0;base=fit_balanced(features,rows,train,['density'],{},endpoint_bound=.1)
        b=fit_stage(features,rows,train,base);offset,gain,low,high=b['stageParameters']
        self.assertAlmostEqual(b['parameters'][1],gain*base['parameters'][1]);self.assertAlmostEqual(b['parameters'][3],gain*base['parameters'][2])
        norm=dict(method='spline',median=[b['median'][-1]],scale=[b['scale'][-1]],observed=[b['observed'][-1]])
        z=design(matrix(features,['burst']),norm)
        np.testing.assert_allclose(predict(features,b),offset+gain*predict(features,base)+z[:,1]*low+z[:,2]*high,atol=1e-10)
        self.assertTrue(all(abs(v['trainingBias'])<=.1000001 for v in b['endpointConstraints']))

    def test_fixed_base_stage_preprocessing_and_fit_ignore_validation_labels_and_values(self):
        from arcaea.model.burst_study import fit_stage
        features,rows=self.data()
        for i,f in enumerate(features):f['burst']=(i%7)**2/10
        train=np.arange(60)%5!=0;base=fit_balanced(features,rows,train,['density'],{},endpoint_bound=.1);b=fit_stage(features,rows,train,base)
        changed=copy.deepcopy(rows);ff=copy.deepcopy(features)
        for i,u in enumerate(train):
            if not u:changed[i]['official']=-999;changed[i]['community']=999;ff[i]['burst']=99999
        c=fit_stage(ff,changed,train,base)
        self.assertEqual(b['scale'],c['scale']);self.assertEqual(b['median'],c['median']);np.testing.assert_allclose(b['parameters'],c['parameters'],atol=1e-8)

    def test_reconstructed_axis_name_does_not_change_fixed_base_calibration(self):
        from arcaea.model.burst_study import fit_stage
        features,rows=self.data()
        for i,f in enumerate(features):f.update(burst=(i%7)**2/10,endurance=(i%7)**2/10)
        train=np.arange(60)%5!=0;base=fit_balanced(features,rows,train,['density'],{},endpoint_bound=.1)
        burst=fit_stage(features,rows,train,base);endurance=fit_stage(features,rows,train,base,axis='endurance')
        self.assertEqual(endurance['features'],['density','endurance']);self.assertEqual(endurance['stageAxis'],'endurance')
        np.testing.assert_allclose(predict(features,burst),predict(features,endurance),atol=1e-10)


if __name__=='__main__':unittest.main()
