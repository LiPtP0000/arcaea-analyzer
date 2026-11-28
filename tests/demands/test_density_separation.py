"""Density invariances, no-leakage decomposition and honest human coverage."""
import copy,sys,unittest,subprocess,tempfile
import numpy as np
from tests.common.test_support import ROOT
from tests.demands.test_endurance_ablation import design_fixture
from tests.demands.test_extraction import BINARY,fixture
sys.path.insert(0,str(ROOT/'src'))
from arcaea.demands.density_study import SeparationDesign,aim_measure,projection,reading_measure,rhythm_measure,state_summary,study_arms,matched_density_pairs,density_pair_metrics,measure_evidence,contact_bin_counts,fresh_clip_rows
import arcaea.common.json_codec as json
from arcaea.demands.fatigue_pairs import evaluate

def trajectory(seconds,power=4,rest_after=None):
    return [dict(time=i*250,end=(i+1)*250,active=rest_after is None or i/4<rest_after,contact=[power if rest_after is None or i/4<rest_after else 0,0],occupied=[0,0]) for i in range(int(seconds*4))]

class DensitySeparationTest(unittest.TestCase):
    def test_native_evidence_preserves_authored_and_mirror_facts_without_scores(self):
        from pathlib import Path
        with tempfile.TemporaryDirectory(dir=ROOT/'runtime') as d:
            p=Path(d)/'facts.aff';p.write_text(fixture(events=16));r=json.loads(subprocess.check_output([str(BINARY),'mechanism-evidence','--file',str(p)],cwd=ROOT))
        self.assertEqual(len(r['branches']),2);self.assertNotIn('estimate',r);self.assertNotIn('official',r)
        for branch in r['branches']:
            self.assertTrue(branch['input']);self.assertTrue(branch['tempo']['anchors'])
            self.assertTrue(all(0<=a['dt']<=2 for a in branch['aim']))
        m=measure_evidence(r);self.assertTrue(np.isfinite(m['density']));self.assertEqual(len(m['axes']['reading']),3)
    def test_persistence_has_zero_short_burst_scale_invariance_and_recovery(self):
        self.assertEqual(state_summary(trajectory(3))['persistence'],0.)
        a=state_summary(trajectory(16));b=state_summary(trajectory(40));dense=state_summary(trajectory(40,8))
        self.assertGreater(b['persistence'],a['persistence']);self.assertAlmostEqual(b['persistence'],dense['persistence']);self.assertAlmostEqual(dense['density'],2*b['density'])
        joined=trajectory(40);separated=trajectory(60)
        for i,r in enumerate(separated):
            if 20<=i/4<40:r['contact']=[0,0];r['active']=False
        self.assertLess(state_summary(separated)['persistence'],state_summary(joined)['persistence'])
        self.assertEqual(state_summary(trajectory(40,0))['persistence'],0.)

    def test_statistical_decomposition_reconstructs_and_never_uses_held_out(self):
        density=np.array([1.,2.,3.,4.]);state=np.array([.5,1.4,1.2,9.]);mask=np.array([True,True,True,False]);r,m=projection(density,state,mask)
        np.testing.assert_allclose(r+m['intercept']+m['slope']*np.log1p(density),state)
        other=state.copy();other[-1]=1000.;rr,mm=projection(density,other,mask);self.assertEqual(m,mm);np.testing.assert_array_equal(r[mask],rr[mask]);self.assertLess(r[mask].min(),0)

    def test_clipped_contact_window_does_not_import_invisible_previous_actions(self):
        counts=np.zeros((32,2));counts[:8,0]=2;prefix=np.vstack((np.zeros(2),np.cumsum(counts,axis=0)));rows=trajectory(8)
        for i,r in enumerate(rows):r['contact']=((prefix[i+1]-prefix[max(0,i-7)])/2).tolist()
        observed=contact_bin_counts(rows);np.testing.assert_allclose(counts,observed)
        cold=fresh_clip_rows(rows,observed,2000,8000);self.assertEqual(state_summary(cold)['state'],0.);self.assertEqual(state_summary(cold)['density'],0.)
        self.assertGreater(state_summary(rows,start=2000,end=8000)['state'],0.)

    def test_last_eight_second_question_only_scores_that_target(self):
        rows=trajectory(40,rest_after=20);whole=state_summary(rows);last=state_summary(rows,target_start=32000)
        self.assertGreater(whole['persistence'],0.);self.assertEqual(last['persistence'],0.);self.assertLess(last['state'],whole['state'])

    def test_axis_revisions_keep_unmodified_columns_and_original_column_counts(self):
        d=design_fixture();measurements=[dict(density=i+1,occupation=.3,activeSeconds=60,persistence={t:.2 for t in (12,30,60)},axes=dict(aim=[1.,2.],reading=[.2,.3,.4],rhythm=[.3,.5])) for i in range(45)]
        s=SeparationDesign(d.records,d.low,measurements,(12,30,60));mask=np.arange(45)<30
        self.assertEqual(len(study_arms()),14)
        arm=next(a for a in study_arms() if a['id']=='density-residual-rebuild-aim');x,meta=s.matrix(arm,30,mask)
        for col,definition in enumerate(meta['columns']):
            if definition['axis'] not in ('aim','endurance',None):
                original=next(i+1 for i,v in enumerate(d.low['definition']) if v['feature']==definition['feature']);np.testing.assert_array_equal(x[:,col],s.base[:,original])
        before=copy.deepcopy(meta);s.legacy[30][-1]=9999.;_,changed=s.matrix(arm,30,mask);self.assertEqual(before,changed)

    def test_per_transfer_aim_and_reading_do_not_count_duplicate_density_twice(self):
        events=[dict(time=1000,dt=.2,bits=1.),dict(time=1200,dt=.2,bits=3.)]
        self.assertEqual(aim_measure(events),aim_measure(events*2));self.assertEqual(aim_measure([dict(time=1000,dt=3.,bits=8.)]),[0.,0.])
        notes=[dict(time=0,speed=.3,svError=.1,clearLeadMs=200,occludedFraction=.4)];rows=trajectory(1)
        np.testing.assert_allclose(reading_measure(notes,rows),reading_measure(notes*2,rows));self.assertEqual(reading_measure([],rows),[0.,0.,0.])

    def test_rhythm_uses_beat_structure_and_uniform_spacing_has_no_pattern(self):
        tempo=dict(anchors=[dict(time=0,bpm=120,beat=0)])
        self.assertEqual(rhythm_measure(list(range(0,8000,250)),tempo,0,8000),[0.,0.])
        mixed=np.cumsum([125,250,375,250]*8).tolist();value=rhythm_measure(mixed,tempo,0,8000);self.assertGreater(value[1],0.)
        shifted=[x+10000 for x in mixed];other=dict(anchors=[dict(time=10000,bpm=120,beat=0)]);np.testing.assert_allclose(value,rhythm_measure(shifted,other,10000,18000))

    def test_density_matching_never_puts_one_pair_member_in_the_others_training(self):
        charts=[dict(id=str(i),song_id=str(i)) for i in range(4)];density=np.array([2.,2.01,2.05,7.]);outer=np.array([0,1,0,0])
        pairs=matched_density_pairs(charts,density,outer);self.assertEqual(pairs,[(0,2)])
        result=density_pair_metrics([8.,8.5,9.,10.],[8.,8.5,9.,10.],pairs);self.assertEqual(result['deltaMAE'],0.);self.assertEqual(result['orderAccuracy'],1.)

    def test_no_answers_is_pending_not_zero_accuracy_and_repeats_are_not_new_labels(self):
        tasks=[]
        for i,role in enumerate(('validation','repeat')):
            task=dict(role=role,public=dict(id=str(i),left=dict(chartId='a',startMs=0,endMs=100),right=dict(chartId='b',startMs=0,endMs=100)),private=dict(songs=['a','b'],frozenPredictions=[dict(persistence=.3),dict(persistence=.1)]))
            if role=='repeat':task['private']['repeatOf']='0'
            tasks.append(task)
        manifest=dict(tasks=tasks);empty=evaluate(manifest,{},20);self.assertIsNone(empty['models']['persistence']['accuracy']);self.assertEqual(empty['status'],'pending-human-answers')
        partial=evaluate(manifest,{'0':dict(answer='left')},20);self.assertEqual(partial['status'],'primary-complete-repeats-pending')
        result=evaluate(manifest,{'0':dict(answer='left'),'1':dict(answer='right')},20);self.assertEqual(result['models']['persistence']['n'],1);self.assertFalse(result['repeats'][0]['consistent']);self.assertEqual(result['coverage']['answered'],1)

if __name__=='__main__':unittest.main()
