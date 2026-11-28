"""Native feedback must remain durable, atomic and separate from model training."""
from arcaea.common import json_codec as json
from pathlib import Path
import sqlite3
import unittest
import urllib.error
import urllib.request

from tests.app.test_http import NativeServer,HTTP,ROOT


class CalibrationTest(NativeServer):
    def setUp(self):
        cases=[dict(id=f'test{i}:future',title=f'Test {i}',difficulty='FTR',official=8,
                    estimate=9,error=1,feedback=None) for i in range(5)]
        self.state=dict(goal=dict(maeMax=.2),questions=[],rounds=[dict(round=1,
                        modelVersion='fixture',status='awaiting-user-feedback',cases=cases)])
        with sqlite3.connect(Path(self.temp.name)/'analyzer.sqlite3') as db:
            db.execute("UPDATE settings SET value=? WHERE key='calibrationState'",(json.dumps(self.state),))
            db.execute("DELETE FROM drafts WHERE client_id LIKE 'calibration:%'")

    @classmethod
    def calibration(cls,path='',body=None):
        req=urllib.request.Request(cls.base+'/api/calibration'+path,
            data=None if body is None else json.dumps(body).encode(),headers={'Content-Type':'application/json'})
        with HTTP.open(req,timeout=10) as response:return json.load(response)

    def test_feedback_history_and_rejected_receipt(self):
        answer=dict(chartId='test0:future',judgment='comment',notes='one')
        result=self.calibration('/feedback',dict(round=1,answers=[answer]))
        self.assertTrue(result['receiptId'])
        answer['notes']='two';self.calibration('/feedback',dict(round=1,answers=[answer]))
        state=self.calibration();case=state['rounds'][0]['cases'][0]
        self.assertEqual(case['feedbackHistory'][0]['notes'],'one')
        self.assertEqual(case['official'],8)
        with self.assertRaises(urllib.error.HTTPError) as raised:
            self.calibration('/feedback',dict(round=1,answers=[answer,dict(chartId='missing',judgment='official')]))
        rejected=json.load(raised.exception)
        self.assertTrue(rejected['receiptId'])
        self.assertEqual(self.calibration()['rounds'][0]['cases'][0]['feedback']['notes'],'two')
        self.assertEqual(self.calibration()['recentSubmissions'][0]['status'],'rejected')

    def test_confirmed_submission_clears_draft_at_same_revision(self):
        draft=dict(round=1,modelVersion='fixture',clientId='draft-test',revision=2,answers=[],question='')
        self.calibration('/drafts',draft)
        self.calibration('/feedback',dict(round=1,modelVersion='fixture',answers=[],question='保留问题',clientId='draft-test',draftRevision=2))
        remote=self.calibration('/drafts?round=1&clientId=draft-test')
        self.assertIsNone(remote['draft']);self.assertEqual(remote['revision'],2)
        self.assertTrue(self.calibration('/drafts',draft)['staleRevision'])
        draft['revision']=3
        self.assertTrue(self.calibration('/drafts',draft)['saved'])

    def test_incomplete_round_cannot_be_completed(self):
        with self.assertRaises(urllib.error.HTTPError) as raised:
            self.calibration('/complete',dict(round=1,modelVersion=json.loads((self.root/'models/active.json').read_text())['modelVersion']))
        self.assertEqual(raised.exception.code,409)


if __name__=='__main__':unittest.main()
