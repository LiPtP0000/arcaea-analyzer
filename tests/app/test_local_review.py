"""Blind information boundaries, idempotent answers and phase locks."""
from arcaea.common import json_codec as json
import sqlite3,sys,unittest,urllib.error
from tests.app.test_http import NativeServer,AFF
from tests.common.test_support import ROOT
sys.path.insert(0,str(ROOT/'src'))
from arcaea.model.local_review import install,confirm_anchors

class LocalReviewApiTest(NativeServer):
    @classmethod
    def setUpClass(cls):
        super().setUpClass();db=sqlite3.connect(cls.temp.name+'/analyzer.sqlite3')
        tasks=[]
        for i in range(25):
            public=dict(id=f'blind-{i}',position=i,axis='endurance',kind='pair',left=dict(chartId='a',title='A',difficulty='custom',startMs=0,endMs=200,contextStartMs=0),right=dict(chartId='b',title='B',difficulty='custom',startMs=0,endMs=200,contextStartMs=0),privateSamplingIdentity='must-not-leak')
            if i==2:public['left'].update(startMs=500,focusEndMs=1000,endMs=5000)
            if i==3:public.update(kind='anchor',anchorLevel='medium');public.pop('right')
            tasks.append(dict(role='development' if i<16 else 'validation',public=public,private=dict(sources=[dict(aff=AFF+'timing(500,120,4);(600,1);(1000,2);(5000,4);'),dict(aff=AFF)],songs=['song-a','song-b'],expectedAnswer='must-not-leak')))
        manifest=dict(id='test-study',tasks=tasks);install(db,manifest);db.close()

    def test_information_boundary_scene_and_lock(self):
        data=self.call('aspect-study');self.assertEqual(len(data['tasks']),16)
        self.assertNotIn('must-not-leak',json.dumps(data));self.assertNotIn('role',json.dumps(data))
        frame=self.call('aspect-study/scene',dict(taskId='blind-0',side='left',time=100))
        self.assertTrue(frame['items']);self.assertNotIn('score',frame);self.assertNotIn('covered',json.dumps(frame))
        with self.assertRaises(urllib.error.HTTPError):self.call('aspect-study/scene',dict(taskId='blind-16',side='left',time=100))
        with self.assertRaises(urllib.error.HTTPError):self.call('aspect-study/open',{})

    def test_quarter_lines_crop_and_ratings(self):
        frame=self.call('aspect-study/scene',dict(taskId='blind-2',side='left',time=500))
        lines=[i for i in frame['items'] if i['type']=='quarter']
        self.assertTrue(lines)
        self.assertTrue(all(500<=i['time']<=1000 for i in lines))
        self.assertTrue(all(500<=i['time']<=1000 for i in frame['items'] if i['type'] in ('tap','arctap','archead')))
        with self.assertRaises(urllib.error.HTTPError):self.call('aspect-study/scene',dict(taskId='blind-2',side='left',time=100))
        with self.assertRaises(urllib.error.HTTPError):self.call('aspect-study/scene',dict(taskId='blind-2',side='left',time=1001))
        for rating in range(1,6):self.assertTrue(self.call('aspect-study/answer',dict(taskId='blind-3',submissionId=f'rating-{rating}',rating=rating,notes=''))['saved'])
        with self.assertRaises(urllib.error.HTTPError):self.call('aspect-study/answer',dict(taskId='blind-3',submissionId='bad-rating',rating=6))

    def test_answer_retries_and_revision(self):
        answer=dict(taskId='blind-1',submissionId='retry-one',answer='left',notes='mechanism')
        a=self.call('aspect-study/answer',answer);b=self.call('aspect-study/answer',answer);self.assertEqual(a,b)
        c=self.call('aspect-study/answer',dict(answer,submissionId='retry-two',answer='unsure'))
        self.assertEqual(c['revision'],a['revision']+1)
        with self.assertRaises(urllib.error.HTTPError):self.call('aspect-study/answer',dict(answer,answer='right'))
        with self.assertRaises(urllib.error.HTTPError):self.call('aspect-study/answer',dict(answer,submissionId='invalid',rating=6))

    def test_empty_anchors_cannot_be_fabricated(self):
        db=sqlite3.connect(':memory:');install(db,dict(id='empty',tasks=[dict(role='anchor',public=dict(id='anchor',position=0,axis='aim',kind='anchor',anchorLevel='high'),private=dict(rawValue=1))]))
        with self.assertRaises(ValueError):confirm_anchors(db,dict(tasks=[dict(role='anchor',public=dict(id='anchor',axis='aim',anchorLevel='high'),private=dict(rawValue=1))]),dict(aim=1))
