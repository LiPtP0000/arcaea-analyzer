"""Private expert review lifecycle on a disposable native SQLite server."""
from arcaea.common import json_codec as json
import os,runpy,sqlite3,subprocess,unittest,urllib.error,uuid
from pathlib import Path
from tests.app.test_http import NativeServer,ROOT

def fixture(batch):
    return dict(id=batch,definitionVersion='expert-total-review/1',tasks=[dict(id=batch+f'-{i:02d}',public=dict(title=f'Review {i}',difficulty='future',chartSha='a'*64,official=99,predictions=[99],cohort='DO NOT EXPOSE'),private=dict(chartId=f'chart-{i}',cohort='case' if i%2 else 'control',official=9.9,predictions={'secret':9.1},group=f'song-{i}',pairIndex=i//2)) for i in range(74)])

def answer(task,**extra):
    return dict(taskId=task,definitionVersion='expert-total-review/1',revision=1700000000000000,baseRevision=0,submissionId=uuid.uuid4().hex,
                estimate=None,confidence='unsure',familiarity='unfamiliar',remembersOfficial='no',basis='unsure',source='',notes='中文依据 🎵',window='',tags=['unsure'],**extra)

class ReviewTest(NativeServer):
    def setUp(self):
        self.batch='review-'+uuid.uuid4().hex[:10];self.data=fixture(self.batch);path=Path(self.temp.name)/(self.batch+'.json');path.write_text(json.dumps(self.data))
        subprocess.run([os.environ.get('ANALYZER_TEST_BINARY',str(ROOT/'build/current/analyzer-server')),'import-review','--root',str(self.root),'--state',self.temp.name,'--input',str(path)],check=True,capture_output=True,text=True)
        self.prefix='reviews/'+self.batch
    def post_answer(self,value):return self.call(self.prefix+'/answers/'+value['taskId'],value)
    def fail_status(self,status,fn):
        with self.assertRaises(urllib.error.HTTPError) as error:fn()
        self.assertEqual(error.exception.code,status)
    def test_public_payload_is_whitelisted(self):
        for route in ('reviews',self.prefix+'/tasks',self.prefix+'/export'):
            payload=self.call(route);text=json.dumps(payload)
            for forbidden in ('DO NOT EXPOSE','cohort','official','predictions','pairIndex','chartId','group'):
                self.assertNotIn(forbidden,text)
        self.assertEqual(len(self.call(self.prefix+'/tasks')['tasks']),20)
        unopened=answer(self.batch+'-20');self.fail_status(404,lambda:self.post_answer(unopened))
    def test_revision_conflicts_and_submission_idempotency(self):
        value=answer(self.batch+'-00');path=self.prefix+'/drafts/'+value['taskId']+'/client'
        self.call(path,value,'PUT');older={**value,'revision':value['revision']-1};self.fail_status(409,lambda:self.call(path,older,'PUT'))
        changed={**value,'notes':'changed'};self.fail_status(409,lambda:self.call(path,changed,'PUT'))
        self.assertEqual(self.call(path)['notes'],value['notes'])
        receipt=self.post_answer(value);self.assertTrue(receipt['saved']);self.assertEqual(self.post_answer(value),receipt)
        self.fail_status(409,lambda:self.post_answer(changed))
        changed['submissionId']=uuid.uuid4().hex;self.fail_status(409,lambda:self.post_answer(changed))
        changed['baseRevision']=1;self.assertEqual(self.post_answer(changed)['revision'],2)
        db=sqlite3.connect(Path(self.temp.name)/'analyzer.sqlite3');self.assertEqual(db.execute('SELECT COUNT(*) FROM review_answers WHERE task_id=?',(value['taskId'],)).fetchone()[0],2)
        self.assertEqual(db.execute('SELECT COUNT(*) FROM annotations').fetchone()[0],0);self.assertEqual(db.execute('SELECT COUNT(*) FROM drafts').fetchone()[0],0);db.close()
    def test_invalid_fields_cannot_enter_answers(self):
        value=answer(self.batch+'-00')
        for patch in ({'estimate':9.91},{'estimate':True},{'tags':['garbage']},{'confidence':''},{'official':9.9},{'notes':None}):
            with self.subTest(patch=patch):self.fail_status(400,lambda:self.post_answer({**value,**patch}))
    def test_expert_report_refuses_unsealed_identity(self):
        report=runpy.run_path(str(ROOT/'src/arcaea/app/reviews.py'))['report']
        with self.assertRaises(ValueError):report(Path(self.temp.name)/'analyzer.sqlite3',self.batch)
    def test_unlock_seal_and_immutable_export(self):
        self.fail_status(409,lambda:self.call(self.prefix+'/open',dict(expectedOpen=20)))
        self.fail_status(409,lambda:self.call(self.prefix+'/seal',dict(expectedOpen=20)))
        first=None
        for lo,hi in ((0,20),(20,40),(40,60),(60,74)):
            for i in range(lo,hi):
                value=answer(self.batch+f'-{i:02d}');value['estimate']=9.8 if i<2 else None;self.post_answer(value)
                if first is None:first=value
            if hi<74:
                self.assertEqual(self.call(self.prefix+'/open',dict(expectedOpen=hi))['opened'],min(74,hi+20))
                self.fail_status(409,lambda:self.call(self.prefix+'/open',dict(expectedOpen=hi)))
        self.assertTrue(self.call(self.prefix+'/seal',dict(expectedOpen=74))['sealed'])
        exported=self.call(self.prefix+'/export');self.assertEqual(len(exported['tasks']),74);self.assertIn('cohort',exported['tasks'][0]['evidence'])
        report=runpy.run_path(str(ROOT/'src/arcaea/app/reviews.py'))['report'](Path(self.temp.name)/'analyzer.sqlite3',self.batch)
        self.assertEqual(len(report['records']),74);self.assertEqual(report['summaries']['case']['n'],37)
        self.assertEqual(report['pairedTagDifferences']['unsure']['ci95'],[0.,0.]);self.assertTrue(all(not r['trainingEligible'] and r['delta'] is None for r in report['records']))
        self.assertEqual(report['pairedExpertOfficialMAEDifference']['eligiblePairs'],1)
        self.assertIsNone(report['pairedExpertOfficialMAEDifference']['ci95'])
        self.assertTrue(self.post_answer(first)['saved'])
        changed={**first,'baseRevision':1,'submissionId':uuid.uuid4().hex};self.fail_status(409,lambda:self.post_answer(changed))
        self.fail_status(409,lambda:self.call(self.prefix+'/drafts/'+first['taskId']+'/client',changed,'PUT'))
