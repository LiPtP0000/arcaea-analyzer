"""Isolated native API tests; no production database or migration receipt."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from arcaea.common import json_codec as json
import os
from pathlib import Path
import signal
import shutil
import socket
import subprocess
import tempfile
import time
import unittest
import urllib.error
import urllib.request
from tests.common.test_support import model_bundle

ROOT = PROJECT_ROOT
HTTP = urllib.request.build_opener(urllib.request.ProxyHandler({}))
AFF = 'AudioOffset:0\n-\ntiming(0,180,4);(0,1);(100,2);(200,3);'


class NativeServer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(dir=ROOT / 'runtime', prefix='http-test-')
        cls.root = Path(cls.temp.name) / 'source'
        cls.root.mkdir()
        for source in ROOT.iterdir():
            if source.name not in ('runtime', 'build', '.git', 'models'):
                (cls.root / source.name).symlink_to(source, target_is_directory=source.is_dir())
        shutil.copytree(ROOT/'models', cls.root/'models')
        chosen = model_bundle()
        target=cls.root/'models'/chosen['modelVersion']/'model.json';target.parent.mkdir(parents=True,exist_ok=True);target.write_text(json.dumps(chosen))
        (cls.root/'models/active.json').write_text(json.dumps(dict(modelVersion=chosen['modelVersion'])))
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            cls.port = sock.getsockname()[1]
        cls.base = f'http://127.0.0.1:{cls.port}'
        cls.log = open(Path(cls.temp.name) / 'server.log', 'w')
        cls.process = subprocess.Popen([os.environ.get('ANALYZER_TEST_BINARY', str(ROOT / 'build/current/analyzer-server')), 'serve',
                                        '--root', str(cls.root), '--state', cls.temp.name,
                                        '--port', str(cls.port)], stdout=cls.log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        for _ in range(200):
            try:
                cls.call('health')
                break
            except Exception:
                if cls.process.poll() is not None:
                    raise RuntimeError((Path(cls.temp.name) / 'server.log').read_text())
                time.sleep(.05)
        else:
            cls.tearDownClass()
            raise RuntimeError('Native test server failed to become ready')

    @classmethod
    def tearDownClass(cls):
        if cls.process.poll() is None:
            os.killpg(cls.process.pid, signal.SIGTERM)
            try:
                cls.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(cls.process.pid, signal.SIGKILL)
                cls.process.wait()
        cls.log.close()
        cls.temp.cleanup()

    @classmethod
    def call(cls, path, body=None, method=None, origin=None):
        headers = {'Content-Type': 'application/json'}
        if origin:
            headers['Origin'] = origin
        req = urllib.request.Request(cls.base + '/api/v1/' + path,
                                     data=None if body is None else json.dumps(body).encode(),
                                     headers=headers, method=method)
        with HTTP.open(req, timeout=10) as response:
            return json.load(response)

class ApiTest(NativeServer):
    def test_health_reports_configured_model(self):
        self.assertEqual(self.call('health')['modelVersion'], json.loads((self.root/'models/active.json').read_text())['modelVersion'])
        self.assertNotIn('migration', self.call('health'))

    def test_upload_modify_delete_preserves_aff(self):
        chart = self.call('charts', dict(aff=AFF, title='Test', difficulty='custom'))
        path = Path(chart['path'])
        self.assertTrue(path.is_file())
        changed = self.call('charts/' + chart['id'], dict(title='Changed'), 'PUT')
        self.assertEqual(changed['title'], 'Changed')
        self.call('charts/' + chart['id'], {}, 'DELETE')
        self.assertTrue(path.is_file())
        self.assertNotIn(chart['id'], [c['id'] for c in self.call('charts')['charts']])

    def test_raw_analysis_and_unsafe_inputs(self):
        result = self.call('measurements', dict(aff=AFF))
        self.assertIsNone(result['score'])
        self.assertEqual(result['measurements']['legalityStatus'], 'not-evaluated')
        with self.assertRaises(urllib.error.HTTPError) as raised:
            self.call('measurements', dict(aff=AFF), origin='https://other.example')
        self.assertEqual(raised.exception.code, 403)
        with self.assertRaises(urllib.error.HTTPError) as raised:
            self.call('measurements', dict(aff='broken'))
        self.assertEqual(raised.exception.code, 400)

    def test_drafts_reject_stale_revision(self):
        self.call('drafts/test', dict(revision=2, text='new'), 'PUT')
        self.call('drafts/test', dict(revision=1, text='old'), 'PUT')
        self.assertEqual(self.call('drafts/test')['text'], 'new')

    def test_nested_model_and_public_reference_assets_are_registered(self):
        with HTTP.open(self.base+'/api/model',timeout=10) as response:
            self.assertEqual(json.load(response)['modelVersion'],model_bundle()['modelVersion'])
        with HTTP.open(self.base+'/data/reference/feature-rankings.json',timeout=10) as response:
            self.assertIn('cohort',json.load(response))

    def test_activation_uses_configured_model_and_files_are_private(self):
        active = json.loads((self.root/'models/active.json').read_text())['modelVersion']
        bundle = json.loads((self.root/'models'/active/'model.json').read_text())
        bundle['modelVersion'] = 'next-model'
        (self.root/'models/next-model').mkdir();(self.root/'models/next-model/model.json').write_text(json.dumps(bundle))
        try:
            self.assertEqual(self.call('models/next-model/activate', {})['activated'], 'next-model')
            self.assertEqual(self.call('health')['modelVersion'], 'next-model')
            self.assertEqual(self.call('analyses', dict(aff=AFF,options={}))['scored']['modelVersion'], 'next-model')
        finally:
            self.call('models/'+active+'/activate', {})
        for path in ('/.git/config', '/config/app.json', '/runtime/analyzer.sqlite3', '/src/arcaea/app/server.cpp',
                     '/vendor/katex/../../config/app.json', '/vendor/katex/%2e%2e/%2e%2e/config/app.json'):
            with self.subTest(path=path), self.assertRaises(urllib.error.HTTPError):
                HTTP.open(self.base + path, timeout=10)

    def test_rejects_foreign_host_header(self):
        req = urllib.request.Request(self.base + '/api/v1/health', headers={'Host': 'untrusted.example'})
        with self.assertRaises(urllib.error.HTTPError) as raised:
            HTTP.open(req, timeout=10)
        self.assertEqual(raised.exception.code, 403)

    def test_native_preview_analysis_selection_and_scene(self):
        result=self.call('analyses',dict(aff=AFF,options={}))
        self.assertEqual(result['backend'],'cpp17')
        self.assertEqual(result['scored']['modelVersion'],model_bundle()['modelVersion'])
        self.assertEqual(result['result']['summary']['count'],3)
        self.assertEqual(len(result['scored']['profile']['grades']),8)
        summary=self.call('summaries',dict(analysisId=result['analysisId'],start=0,end=150,options={}))
        self.assertEqual(summary['summary']['count'],2)
        scene=self.call('scenes',dict(analysisId=result['analysisId'],time=0))
        self.assertTrue(any(item['type']=='judge' for item in scene['items']))

    def test_comparison_scene_clips_notes_and_quarter_lines_to_requested_segment(self):
        result=self.call('analyses',dict(aff=AFF,options={}))
        args=dict(analysisId=result['analysisId'],time=0,start=0,end=150,quarterLines=True)
        scene=self.call('scenes',args)
        self.assertEqual(scene['range'],dict(start=0,end=150))
        notes=[r for r in scene['items'] if r['type']=='tap']
        self.assertEqual(sorted(r['time'] for r in notes),[0,100])
        self.assertTrue(any(r['type']=='quarter' for r in scene['items']))
        self.assertTrue(all(0<=r['time']<=150 for r in scene['items'] if 'time' in r))
        for override in (dict(time=200),dict(end=-1),dict(end=30001)):
            with self.assertRaises(urllib.error.HTTPError) as error:self.call('scenes',dict(args,**override))
            self.assertEqual(error.exception.code,400)
        with self.assertRaises(urllib.error.HTTPError):self.call('scenes',dict(analysisId=result['analysisId'],time=0,start=0))

    def test_reused_analysis_stays_available_when_loading_a_comparison(self):
        first=self.call('analyses',dict(aff=AFF,options={}))
        other=self.call('analyses',dict(aff=AFF+'(400,1);',options={}))
        reused=self.call('analyses',dict(aff=AFF,options={}))
        self.assertEqual(reused['analysisId'],first['analysisId'])
        self.call('analyses',dict(aff=AFF+'(500,4);',options={}))
        self.assertTrue(self.call('scenes',dict(analysisId=first['analysisId'],time=0))['items'])
        with self.assertRaises(urllib.error.HTTPError) as error:self.call('scenes',dict(analysisId=other['analysisId'],time=0))
        self.assertEqual(error.exception.code,404)

    def test_job_environment_and_insufficient_labels(self):
        job = self.call('jobs', dict(kind='train', request=dict(device='cpu')))
        for _ in range(200):
            result = self.call('jobs/' + job['id'])
            if result['status'] not in ('queued', 'running'):
                break
            time.sleep(.05)
        self.assertEqual(result['status'], 'completed', result)
        self.assertEqual(result['progress']['status'], 'insufficient-labels')
        self.assertFalse(result['progress']['publicationEligible'])

    def test_recompute_reuses_feature_cache(self):
        self.call('charts',dict(id='cache-check',aff=AFF,title='Cache',difficulty='custom'))
        results=[]
        for _ in range(2):
            job=self.call('jobs',dict(kind='recompute'))
            for attempt in range(200):
                result=self.call('jobs/'+job['id'])
                if result['status'] not in ('queued','running'):break
                time.sleep(.02)
            self.assertEqual(result['status'],'completed',result)
            results.append(result['progress'])
        self.assertGreater(results[1]['cacheHits'],0)
        self.assertEqual(results[0]['charts'],results[1]['charts'])
        if model_bundle()['predictor']['method']=='calibrated-risk':
            import sqlite3
            with sqlite3.connect(Path(self.temp.name)/'analyzer.sqlite3') as db:
                paths=[Path(r[0]) for r in db.execute("SELECT path FROM artifacts WHERE stage='physical-features'")]
            damaged=next(p for p in paths if json.loads(p.read_text())['risk'].get('rows'))
            cached=json.loads(damaged.read_text());del cached['risk']['ledger']['reading'];damaged.write_text(json.dumps(cached))
            job=self.call('jobs',dict(kind='recompute'))
            for attempt in range(200):
                result=self.call('jobs/'+job['id'])
                if result['status'] not in ('queued','running'):break
                time.sleep(.02)
            self.assertEqual(result['status'],'completed',result)
            self.assertIn('reading',json.loads(damaged.read_text())['risk']['ledger'])


class IsolatedStateTest(unittest.TestCase):
    def test_copied_reviews_survive_without_resuming_original_jobs(self):
        import sqlite3
        from arcaea.app.state import copy_isolated_state
        with tempfile.TemporaryDirectory(dir=ROOT/'runtime') as directory:
            original=Path(directory)/'original.sqlite3';target=Path(directory)/'preview.sqlite3'
            with sqlite3.connect(original) as source:
                source.executescript('CREATE TABLE jobs(status TEXT,cancel_requested INTEGER,progress TEXT); CREATE TABLE artifacts(id TEXT); CREATE TABLE aspect_answers(payload TEXT);')
                source.execute('INSERT INTO jobs VALUES(?,?,?)',('running',0,json.dumps(dict(pid=os.getpid(),pgid=os.getpid()))))
                source.execute('INSERT INTO artifacts VALUES(?)',('old-cache',))
                source.execute('INSERT INTO aspect_answers VALUES(?)',('saved judgment',))
            copy_isolated_state(original,target)
            with sqlite3.connect(target) as copied:
                status,canceled,progress=copied.execute('SELECT * FROM jobs').fetchone()
                self.assertEqual((status,canceled),('canceled',1));self.assertNotIn('pgid',json.loads(progress))
                self.assertEqual(copied.execute('SELECT * FROM aspect_answers').fetchone()[0],'saved judgment')
                self.assertEqual(copied.execute('SELECT count(*) FROM artifacts').fetchone()[0],0)
            with sqlite3.connect(original) as source:self.assertEqual(source.execute('SELECT status FROM jobs').fetchone()[0],'running')
            with self.assertRaises(ValueError):copy_isolated_state(original,target)


if __name__ == '__main__':
    unittest.main()
